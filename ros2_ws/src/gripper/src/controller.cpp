#include "controller.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <iostream>

namespace gripper_demo {
Controller::Controller(std::unique_ptr<Hardware> hardware, double current_threshold_a, int motor_id, double approach, double holding, double grip_timeout_s)
    : grip_timeout_s_(grip_timeout_s), approach_(approach), holding_(holding), hardware_(std::move(hardware)), motor_id_(motor_id), current_threshold_a_(current_threshold_a) {
    if (!(approach > 0 && approach <= holding && holding <= 100))
        throw std::invalid_argument("require 0 < approach <= holding <= 100 percent");
    if (!std::isfinite(grip_timeout_s_) || grip_timeout_s_ <= 0)
        throw std::invalid_argument("grip timeout must be finite and positive");
    if (!hardware_) throw std::invalid_argument("hardware is null");
    if (!std::isfinite(current_threshold_a_) || current_threshold_a_ <= 0)
        throw std::invalid_argument("current threshold must be finite and positive");
}
Controller::~Controller() { hardware_->shutdown(); }
void Controller::init(bool use_existing_zero) {
    hardware_->init();
    if (use_existing_zero) {
        const auto f = sample();
        if (!f.valid || f.error_code != 0 || f.enabled)
            throw std::runtime_error("cannot use existing zero: device state unhealthy");
        homed_ = true;
    }
}
void Controller::leave_torque() {
    if (grip_ == Grip::Off) return;
    hardware_->torque(0);
    hardware_->disable();
    grip_ = Grip::Off;
    hardware_->enable_position(false);
    HardwareState s{};
    if (!hardware_->read(s) || !s.enabled || s.error_code)
        throw std::runtime_error("position enable not confirmed");
}

// Advance on serial polls so the other gripper continues to receive feedback.
void Controller::update_grip(const HardwareState& s) {
    const auto now = Clock::now();
    if (!s.enabled) throw std::runtime_error("torque gripper disabled");
    if (grip_ == Grip::Empty) return;
    if ((grip_ == Grip::Approach || grip_ == Grip::Ramp) &&
        std::chrono::duration<double>(now - started_).count() >= grip_timeout_s_ &&
        (!allow_empty_ || output_ == holding_)) {
        if (!allow_empty_) {
            hardware_->torque(0);
            throw std::runtime_error("torque current threshold not confirmed before timeout");
        }
        grip_ = Grip::Empty;
        std::cerr << "[GRIPPER] unconfirmed torque hold motor_id=" << motor_id_
                  << " command_id=" << last_command_id_ << " current_a=" << s.motor_current_a
                  << " threshold_a=" << current_threshold_a_ << '\n';
        return;
    }
    const bool loaded = std::abs(s.motor_current_a) >= current_threshold_a_;
    if (grip_ == Grip::Approach) {
        settled_ = loaded ? settled_ + 1 : 0;
        if (!allow_empty_ && settled_ < 3) return;
        ramp_ = now;
        grip_ = Grip::Ramp;
    }
    if (grip_ == Grip::Lost) return;
    if (grip_ == Grip::Holding) {
        settled_ = loaded ? 0 : settled_ + 1;
        if (settled_ < 3) return;
        grip_ = Grip::Lost;
        std::cerr << "[GRIPPER] torque current hold lost motor_id=" << motor_id_
                  << " command_id=" << last_command_id_ << " current_a=" << s.motor_current_a
                  << " threshold_a=" << current_threshold_a_ << '\n';
        // A2/A3 retain holding torque until their explicit release command.
        if (allow_empty_) {
            grip_ = Grip::Empty;
        }
        return;
    }
    if (grip_ == Grip::Ramp) {
        if (!allow_empty_ && !loaded) return;
        if (output_ == holding_) {
            if (allow_empty_) {
                settled_ = loaded ? settled_ + 1 : 0;
                if (settled_ < 3) return;
            }
            grip_ = Grip::Holding;
            settled_ = 0;
            std::cerr << "[GRIPPER] torque current hold motor_id=" << motor_id_
                      << " command_id=" << last_command_id_ << " current_a=" << s.motor_current_a
                      << " threshold_a=" << current_threshold_a_ << '\n';
            return;
        }
        // A late poll must not turn the 0.5 s ramp into one large step.
        const double fraction = std::min(.2, std::chrono::duration<double>(now - ramp_).count() / .5);
        if (fraction <= 0) return;
        ramp_ = now;
        output_ = std::min(holding_, output_ + (holding_ - approach_) * fraction);
        hardware_->torque(torque_direction_ * output_);
    }
}

void Controller::fail_safe() noexcept {
    grip_ = Grip::Off;
    restore_enable_ = false;
    target_valid_ = false;
    current_limit_reached_ = false;
    homed_ = false;
    try { hardware_->disable(); } catch (...) {} // Communication loss may prevent disable.
}
Feedback Controller::sample() {
    Feedback f;
    f.command_id = last_command_id_;
    HardwareState state{};
    try {
        if (!hardware_->read(state)) throw std::runtime_error("state refresh failed");
        if (!std::isfinite(state.position_m) || !std::isfinite(state.motor_position_rad) || !std::isfinite(state.motor_current_a) || !std::isfinite(state.motor_torque_percent) ||
            !std::isfinite(state.force_n)) throw std::runtime_error("non-finite feedback");
        f.valid = true;
        f.position_m = state.position_m;
        f.motor_position_rad = state.motor_position_rad;
        f.motor_current_a = state.motor_current_a;
        f.motor_torque_percent = state.motor_torque_percent;
        f.force_n = state.force_n;
        f.error_code = state.error_code;
        f.enabled = state.enabled;
        if (state.error_code != 0) {
            // Never suppress a disable on a new fault, uncertain read or re-enable.
            const bool already_disabled = have_previous_ && previous_.error_code == state.error_code
                && !previous_.enabled && !state.enabled && !homed_ && !target_valid_;
            if (!already_disabled) {
                reported_fault_ = 0;
                const bool was_ready = homed_ && have_previous_ && previous_.enabled &&
                                       !clear_attempted_;
                const bool active = target_valid_;
                const bool holding = current_limit_reached_ || grip_ == Grip::Holding;
                fail_safe();
                std::cerr << "[GRIPPER FAULT] motor_id=" << motor_id_
                          << " command_id=" << last_command_id_ << " error_code=" << state.error_code
                          << " enabled_before_disable=" << state.enabled << " target_active=" << active
                          << " target_m=" << target_m_ << " holding=" << holding
                          << " position_m=" << state.position_m << " current_a=" << state.motor_current_a
                          << " speed_rad_s=" << state.motor_speed_rad_s;
                if (have_previous_)
                    std::cerr << " previous_position_m=" << previous_.position_m
                              << " previous_current_a=" << previous_.motor_current_a
                              << " previous_speed_rad_s=" << previous_.motor_speed_rad_s;
                std::cerr << '\n';
                HardwareState stopped{};
                if (hardware_->read(stopped)) f.enabled = stopped.enabled;
                else f.valid = false;
                restore_enable_ = was_ready && f.valid && !f.enabled &&
                                  stopped.error_code == state.error_code;
            }
        } else if (state.enabled && clear_attempted_ && !homed_) {
            // Do not accept an unexpected re-enable during or after fault clearing.
            fail_safe();
            f.valid = false;
        } else if (grip_ != Grip::Off) {
            update_grip(state);
        } else if (state.enabled && target_valid_ && !current_limit_reached_ &&
                   std::abs(state.motor_current_a) >= current_threshold_a_) {
            hardware_->hold_position(state.motor_position_rad, target_speed_mps_);
            target_m_ = state.position_m;
            current_limit_reached_ = true;
            std::cerr << "[CURRENT HOLD] current_a=" << state.motor_current_a
                      << " motor_id=" << motor_id_ << " command_id=" << last_command_id_
                      << " captured_position_m=" << target_m_ << '\n';
        }
    } catch (const std::exception& e) {
        std::cerr << "[FEEDBACK ERROR] motor_id=" << motor_id_ << " " << e.what() << " raw_motor_rad=" << state.motor_position_rad << '\n';
        fail_safe(); f.valid = false;
    } catch (...) { fail_safe(); f.valid = false; }
    have_previous_ = f.valid;
    if (f.valid) {
        previous_ = state;
        previous_.enabled = f.enabled;
    }
    f.homed = homed_;
    f.current_threshold_a = current_threshold_a_;
    f.current_limit_reached = current_limit_reached_;
    f.target_active = f.valid && target_valid_ && grip_ != Grip::Lost;
    f.target_position_m = target_m_;
    f.torque_cycle_completed = f.valid && f.enabled && (grip_ == Grip::Holding || grip_ == Grip::Empty ||
        (allow_empty_ && grip_ == Grip::Ramp && output_ == holding_));
    f.torque_expanding = f.valid && f.enabled && grip_ != Grip::Off && torque_direction_ < 0;
    f.torque_holding = f.valid && f.enabled && grip_ == Grip::Holding;
    f.holding_position = f.valid && f.enabled && current_limit_reached_ && target_valid_;
    f.at_target = grip_ == Grip::Off && f.valid && f.error_code == 0 && f.enabled && target_valid_ &&
                  !current_limit_reached_ &&
                  std::abs(f.position_m - target_m_) <= 0.001; // Position tolerance only.
    f.stamp_ns = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
    return f;
}
Feedback Controller::poll(bool auto_clear_error) {
    auto f = sample();
    if (!auto_clear_error || !f.valid || !f.error_code || f.enabled || clear_attempted_) {
        reported_fault_ = 0;
        return f;
    }
    // Publish the fault before attempting recovery. Confirm it on a separate poll.
    if (reported_fault_ != f.error_code) {
        reported_fault_ = f.error_code;
        return f;
    }
    clear_attempted_ = true;
    const bool restore = std::exchange(restore_enable_, false);
    const auto code = f.error_code;
    std::cerr << "[AUTO CLEAR] motor_id=" << motor_id_ << " error_code=" << code
              << " command_id=" << f.command_id << " disabled; attempting once\n";
    try {
        hardware_->clear();
        f = sample();
        if (f.enabled) f.valid = false;
        if (restore && f.valid && !f.error_code) {
            // Reuse the confirmed zero only. fail_safe discarded the interrupted target.
            homed_ = true;
            hardware_->enable_position();
            f = sample();
            if (!f.valid || f.error_code || !f.enabled || !f.homed) {
                fail_safe();
                f.homed = false;
                f.valid = false;
            }
        }
    } catch (...) {
        fail_safe();
        f.valid = false;
    }
    std::cerr << "[AUTO CLEAR] motor_id=" << motor_id_
              << " restore_requested=" << restore << " enabled_confirmed=" << (f.valid && f.enabled)
              << " valid=" << f.valid << " error_code=" << f.error_code
              << " target discarded\n";
    return f;
}

Result Controller::command(const Command& cmd) {
    reported_fault_ = 0;
    if (cmd.action == Action::SetCurrentThreshold &&
        (!std::isfinite(cmd.current_threshold_a) || cmd.current_threshold_a <= 0))
        return {false, "current threshold must be finite and positive"};
    if ((cmd.action == Action::Move || cmd.action == Action::TorqueGrip || cmd.action == Action::TorqueExpand) &&
        (!std::isfinite(cmd.position_m) || cmd.position_m < hardware_->min_position_m() ||
         cmd.position_m > hardware_->max_position_m() ||
         !std::isfinite(cmd.speed_mps) || cmd.speed_mps <= 0))
        return {false, "position must be " + std::to_string(hardware_->min_position_m()) +
                           ".." + std::to_string(hardware_->max_position_m()) +
                           " m; speed must be finite and positive"};
    try {
        if (cmd.action == Action::SetCurrentThreshold) {
            current_threshold_a_ = cmd.current_threshold_a;
        } else if (cmd.action == Action::Disable) {
            restore_enable_ = false;
            grip_ = Grip::Off;
            previous_.enabled = false;
            hardware_->disable(); target_valid_ = false; current_limit_reached_ = false;
        } else if (cmd.action == Action::Clear) {
            restore_enable_ = false;
            hardware_->clear();
            const auto f = sample();
            if (!f.valid || f.error_code != 0) return {false, "fault or communication failure remains"};
        } else if (cmd.action == Action::Zero) {
            restore_enable_ = false;
            grip_ = Grip::Off;
            // The old calibration may be outside its stroke after a multi-turn reset.
            // Hardware::zero checks raw device feedback before moving; do not run
            // sample() against an origin known to be untrusted.
            target_valid_ = false; homed_ = false; current_limit_reached_ = false;
            if (!hardware_->zero()) { fail_safe(); return {false, "zero failed"}; }
            hardware_->disable();
            const auto zeroed = sample();
            if (!zeroed.valid || zeroed.error_code != 0 || zeroed.enabled ||
                std::abs(zeroed.motor_position_rad) > 0.03) {
                fail_safe(); return {false, "zero completion state not confirmed"};
            }
            homed_ = true;
            clear_attempted_ = false;
        } else {
            const auto f = sample();
            if (!f.valid || f.error_code != 0) return {false, "feedback unavailable or driver fault"};
            switch (cmd.action) {
            case Action::Enable:
                if (grip_ != Grip::Off) return {false, "torque grip active"};
                if (!homed_) return {false, "ZERO required before enable"};
                hardware_->enable_position();
                {
                    const auto enabled = sample();
                    if (!enabled.valid || enabled.error_code != 0 || !enabled.enabled || !enabled.homed) {
                        fail_safe(); return {false, "enable not confirmed"};
                    }
                }
                break;
            case Action::TorqueGrip:
            case Action::TorqueExpand:
                if (!homed_ || !f.enabled || grip_ != Grip::Off)
                    return {false, "torque grip requires enabled, homed gripper"};
                hardware_->enable_torque();
                torque_direction_ = cmd.action == Action::TorqueExpand ? -1 : 1;
                hardware_->torque(torque_direction_ * approach_);
                allow_empty_ = cmd.allow_empty;
                output_ = approach_;
                settled_ = 0;
                started_ = Clock::now();
                grip_ = Grip::Approach;
                target_m_ = cmd.position_m;
                target_speed_mps_ = cmd.speed_mps;
                target_valid_ = true;
                current_limit_reached_ = clear_attempted_ = false;
                break;
            case Action::Move:
                if (!homed_ || !f.enabled) return {false, "ZERO and ENABLE required before MOVE"};
                leave_torque();
                hardware_->move(cmd.position_m, cmd.speed_mps);
                clear_attempted_ = false; // Only a new accepted motion rearms runtime recovery.
                target_m_ = cmd.position_m; target_valid_ = true;
                target_speed_mps_ = cmd.speed_mps; current_limit_reached_ = false;
                break;
            default: return {false, "unknown action"};
            }
        }
        last_command_id_ = cmd.command_id;
        return {true, "accepted"};
    } catch (const std::exception& e) { fail_safe(); return {false, e.what()}; }
}
} // namespace gripper_demo
