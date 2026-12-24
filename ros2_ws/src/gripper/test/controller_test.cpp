#include "serial_poll.hpp"
#include "../src/controller.hpp"
#include <cmath>
#include <thread>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace gripper_demo;
class Fake final : public Hardware {
public:
    HardwareState state{0.085, 0, 0, 0, false};
    bool connected{true}, zero_ok{true}, throw_move{false}, throw_hold{false}, follow_moves{true};
    bool invalid_until_zero{false};
    int clears{0}, zeros{0}, enables{0};
    bool ignore_enable{false};
    bool persistent{false}, throw_clear{false}, enable_on_clear{false};
    int holds{0}; double held_angle{0};
    int moves{0}, shutdowns{0}, reads{0}, disables{0};
    double minimum_position_m{0};
    double min_position_m() const override { return minimum_position_m; }
    void init() override {}
    bool read(HardwareState& out) override {
        ++reads;
        if (invalid_until_zero) throw std::runtime_error("feedback outside calibrated stroke");
        out = state; return connected;
    }
    bool zero() override { ++zeros; if (zero_ok) invalid_until_zero = false; return zero_ok; }
    void enable_position(bool = true) override { ++enables; state.enabled = !ignore_enable; }
    float output{0};
    void enable_torque() override { state.enabled = true; }
    void torque(float p) override { output = p; state.motor_torque_percent = p; }
    void disable() override { ++disables; state.enabled = false; }
    void clear() override {
        ++clears;
        if (throw_clear) throw std::runtime_error("clear failed");
        if (!persistent) state.error_code = 0;
        if (enable_on_clear) state.enabled = true;
    }
    void move(double p, float) override {
        if (throw_move) throw std::runtime_error("transport failure");
        ++moves; if (follow_moves) state.position_m = p;
    }
    void hold_position(double angle, float) override {
        if (throw_hold) throw std::runtime_error("hold transport failure");
        ++holds; held_angle = angle;
    }
    void shutdown() noexcept override { ++shutdowns; state.enabled = false; }
};
void check(bool passed, const char* what) { if (!passed) throw std::runtime_error(what); }
int main() {
    try {
        {
            SerialPoll single(1, 10.), dual(2, 10.);
            check(single.interval() == std::chrono::milliseconds(100), "single poll period");
            check(dual.interval() == std::chrono::milliseconds(50), "dual poll period");
            for (unsigned i = 0; i < 200; ++i) {
                check(single.next() == 0 && dual.next() == i % 2, "poll fairness");
            }
        }
        {
            auto hardware = std::make_unique<Fake>();
            auto* h = hardware.get();
            Controller c(std::move(hardware), 1.5, 2);
            c.init(true);
            check(c.command({Action::Enable}).accepted, "test enable");
            check(c.command({Action::Move, .02, .01f, 12}).accepted, "test move");
            h->state.motor_current_a = -5.68;
            check(c.sample().holding_position, "initial hold");
            h->state.error_code = 128;
            h->reads = 0;
            const auto fault = c.sample();
            check(fault.valid && fault.error_code == 128 && !fault.enabled && !fault.homed &&
                  !fault.target_active && !fault.holding_position && fault.command_id == 12 &&
                  h->reads == 2 && h->disables == 1, "first fault requires disable and verification");
            for (int i = 0; i < 10; ++i) {
                const auto repeated = c.sample();
                check(repeated.valid && !repeated.enabled && repeated.error_code == 128,
                      "persistent fault must still be reported");
            }
            check(h->reads == 12 && h->disables == 1, "duplicate fault transactions");
            h->state.enabled = true;
            check(!c.sample().enabled && h->disables == 2, "re-enable during fault");
            h->state.error_code = 4;
            check(c.sample().error_code == 4 && h->disables == 3, "fault code changed");
            h->connected = false;
            check(!c.sample().valid && h->disables == 4, "lost connection during fault");
            h->connected = true;
            check(c.sample().valid && h->disables == 5, "reconfirm after invalid read");
            check(c.command({Action::Clear}).accepted && !c.sample().homed, "no automatic zero");
            check(!c.command({Action::Enable}).accepted, "no enable after lost zero");
        }
        {
            auto hardware = std::make_unique<Fake>(); auto* h = hardware.get();
            Controller c(std::move(hardware)); c.init(true);
            check(c.command({Action::Enable}).accepted, "enable before auto clear");
            check(c.command({Action::Move, .02, .01f, 12}).accepted, "move before fault");
            h->state.error_code = 128;
            check(c.poll(false).error_code == 128 && c.poll(false).error_code == 128 &&
                  h->clears == 0, "disabled auto clear touched the device");
            check(c.poll(true).error_code == 128 && h->clears == 0, "fault must be visible first");
            h->connected = false;
            check(!c.poll(true).valid && h->clears == 0, "cleared during communication loss");
            h->connected = true;
            check(c.poll(true).error_code == 128 && h->clears == 0, "lost fault confirmation");
            const auto cleared = c.poll(true);
            check(h->clears == 1 && cleared.valid && !cleared.error_code && !cleared.enabled &&
                  !cleared.homed && !cleared.target_active && !cleared.holding_position &&
                  cleared.command_id == 12, "unsafe state after auto clear");
            check(!c.command({Action::Enable}).accepted &&
                  !c.command({Action::Move, .02, .01f}).accepted && h->moves == 1,
                  "auto clear allowed motion without zero");
            check(c.command({Action::Zero}).accepted && c.command({Action::Enable}).accepted,
                  "explicit recovery failed");
            h->state.error_code = 128;
            c.poll(true); c.poll(true);
            check(h->clears == 2, "successful ZERO did not rearm auto clear");
        }
        for (int mode = 0; mode < 3; ++mode) {
            auto hardware = std::make_unique<Fake>(); auto* h = hardware.get();
            Controller c(std::move(hardware)); c.init(true);
            check(c.command({Action::Enable}).accepted, "initial enable");
            check(c.command({Action::Move, .02, .01f, 12}).accepted, "initial move");
            h->state.motor_current_a = 2;
            check(c.sample().holding_position, "hold before recovery");
            h->state.error_code = 128;
            c.poll(true);
            if (mode == 1) h->ignore_enable = true;
            if (mode == 2) {
                check(c.command({Action::Disable}).accepted, "manual disable");
                c.poll(true);
            }
            const auto f = c.poll(true);
            check(h->clears == 1 && !h->zeros && h->moves == 1 && h->holds == 1 &&
                  !f.target_active && !f.holding_position, "unexpected recovery motion");
            if (mode == 0) {
                check(f.valid && f.enabled && f.homed && !f.error_code && h->enables == 2,
                      "existing zero not restored");
                check(c.command({Action::Move, .03, .01f, 13}).accepted, "new move rejected");
            } else {
                check(!f.homed && !h->state.enabled && h->enables == (mode == 1 ? 2 : 1),
                      "failed enable or manual disable ignored");
            }
        }
        for (int mode = 0; mode < 3; ++mode) {
            auto hardware = std::make_unique<Fake>(); auto* h = hardware.get();
            Controller c(std::move(hardware)); c.init(true);
            h->persistent = mode == 0;
            h->throw_clear = mode == 1;
            h->enable_on_clear = mode == 2;
            h->state.error_code = 128;
            c.poll(true);
            h->state.error_code = 4;
            check(c.poll(true).error_code == 4 && h->clears == 0, "changed code cleared early");
            const auto result = c.poll(true);
            check((!result.valid || result.error_code) && !h->state.enabled,
                  "clear failure hidden or motor enabled");
            for (int i = 0; i < 5; ++i) c.poll(true);
            check(h->clears == 1 && !h->state.enabled, "repeated automatic clear");
        }
        for (double threshold : {0.0, -0.1, std::numeric_limits<double>::infinity(),
                                 std::numeric_limits<double>::quiet_NaN()}) {
            bool rejected = false;
            try { Controller invalid(std::make_unique<Fake>(), threshold); }
            catch (const std::invalid_argument&) { rejected = true; }
            check(rejected, "invalid threshold accepted");
        }
        {
            auto hardware = std::make_unique<Fake>(); auto* h = hardware.get();
            h->follow_moves = false; h->state.position_m = 0.050; h->state.motor_position_rad = 3.4;
            Controller guarded(std::move(hardware), 0.25); guarded.init(true);
            check(guarded.command({Action::Enable}).accepted, "guarded enable failed");
            check(guarded.command({Action::Move, 0.010, 0.01f}).accepted, "guarded move failed");
            h->state.motor_current_a = 0.249;
            check(!guarded.sample().current_limit_reached && h->holds == 0, "below threshold hold");
            h->state.motor_current_a = 0.25;
            const auto stopped = guarded.sample();
            check(stopped.current_limit_reached && stopped.holding_position && !stopped.at_target,
                  "threshold did not switch to hold");
            check(stopped.target_active && stopped.target_position_m == 0.050 &&
                  h->held_angle == 3.4 && h->holds == 1 && h->moves == 1, "hold capture incorrect");
            h->state.position_m = 0.049; h->state.motor_position_rad = 3.5; h->state.motor_current_a = 0.1;
            check(guarded.sample().target_position_m == 0.050 && h->holds == 1, "hold target drifted");
            check(guarded.command({Action::Move, 0.070, 0.01f}).accepted, "new move rejected");
            check(!guarded.sample().current_limit_reached, "new move failed to reset hold");
            h->state.motor_current_a = -0.25;
            check(guarded.sample().holding_position && h->holds == 2, "negative current ignored");
            check(guarded.command({Action::Disable}).accepted && !guarded.sample().holding_position,
                  "disable failed to cancel hold");
            h->state.motor_current_a = 0;
            check(guarded.command({Action::Enable}).accepted, "enable after disable failed");
            check(guarded.command({Action::Move, 0.010, 0.01f}).accepted, "retry move failed");
            h->throw_hold = true; h->state.motor_current_a = 0.3;
            check(!guarded.sample().valid && !h->state.enabled, "failed hold did not fail safe");
        }
        {
            auto reused = std::make_unique<Fake>();
            Controller c(std::move(reused)); c.init(true);
            check(c.sample().homed && !c.sample().enabled, "reuse zero must not enable");
            check(c.command({Action::Enable}).accepted, "confirmed existing zero cannot enable");
        }
        {
            auto bad = std::make_unique<Fake>(); bad->connected = false;
            Controller c(std::move(bad));
            bool rejected = false;
            try { c.init(true); } catch (const std::runtime_error&) { rejected = true; }
            check(rejected, "existing zero accepted without communication");
        }
        {
            auto hardware = std::make_unique<Fake>();
            hardware->invalid_until_zero = true;
            Controller recovery(std::move(hardware)); recovery.init();
            check(recovery.command({Action::Zero}).accepted,
                  "ZERO cannot recover when old calibration rejects raw feedback");
            check(recovery.sample().homed, "recovered zero not marked valid");
        }
        auto fake = std::make_unique<Fake>(); auto* hw = fake.get();
        Controller c(std::move(fake)); c.init();
        check(c.command({Action::SetCurrentThreshold, 0, 0.01f, 42, 0.8}).accepted,
              "topic threshold update rejected");
        check(c.sample().command_id == 42 && c.sample().current_threshold_a == 0.8,
              "threshold or command ID not reflected in feedback");
        check(!c.command({Action::SetCurrentThreshold, 0, 0.01f, 43, -1}).accepted &&
              c.sample().command_id == 42, "invalid threshold changed state");
        check(!c.command({Action::Move, 0.06, 0.01f}).accepted, "unhomed movement accepted");
        check(hw->moves == 0, "unhomed command reached hardware");
        check(c.command({Action::Zero}).accepted, "zero failed");
        check(c.sample().homed && !c.sample().enabled, "zero must leave disabled");
        check(!c.command({Action::Move, 0.06, 0.01f}).accepted, "disabled movement accepted");
        check(c.command({Action::Enable}).accepted, "enable failed");
        check(!c.command({Action::Move, 0.099, 0.01f}).accepted, "range check failed");
        check(!c.command({Action::Move, 0.06, 0}).accepted, "zero speed accepted");
        check(!c.command({Action::Move, std::numeric_limits<double>::quiet_NaN(), 0.01f}).accepted, "NaN accepted");
        check(!c.command({Action::Move, 0.06, std::numeric_limits<float>::infinity()}).accepted, "infinity accepted");
        check(hw->moves == 0, "invalid movement reached hardware");
        check(c.command({Action::Move, 0.06, 0.01f}).accepted, "valid move failed");
        check(c.sample().at_target, "feedback target tracking failed");
        hw->connected = false;
        check(!c.sample().valid && !hw->state.enabled, "communication failure did not disable");
        hw->connected = true;
        check(!c.command({Action::Enable}).accepted, "communication failure must invalidate zero");
        check(c.command({Action::Zero}).accepted, "re-zero failed");
        check(c.command({Action::Enable}).accepted, "re-enable failed");
        hw->state.error_code = 4;
        check(c.sample().error_code == 4 && !hw->state.enabled, "fault failed to disable");
        check(c.command({Action::Clear}).accepted, "clear failed");
        hw->zero_ok = false;
        check(!c.command({Action::Zero}).accepted && !c.sample().homed, "failed zero accepted");
        hw->zero_ok = true;
        check(c.command({Action::Zero}).accepted, "zero failed");
        check(c.command({Action::Enable}).accepted, "enable failed");
        hw->throw_move = true;
        check(!c.command({Action::Move, 0.02, 0.01f}).accepted && !hw->state.enabled,
              "exception failed to disable");
        check(c.command({Action::Disable}).accepted, "disable failed");
        {
            auto l = std::make_unique<Fake>(); auto* left_hw = l.get();
            auto r = std::make_unique<Fake>(); auto* right_hw = r.get();
            Controller left(std::move(l)), right(std::move(r));
            left.init(true); right.init(true);
            check(left.command({Action::Enable}).accepted && right.command({Action::Enable}).accepted,
                  "dual enable failed");
            check(left.command({Action::Move, 0.06, 0.01f}).accepted &&
                  right.command({Action::Move, 0.03, 0.01f}).accepted, "dual move failed");
            left_hw->state.motor_current_a = 0.6;
            check(left.sample().holding_position && !right.sample().holding_position && right_hw->holds == 0,
                  "left current hold affected right");
            check(right.sample().target_position_m == 0.03, "right target overwritten");
            left_hw->connected = false;
            check(!left.sample().valid && right.sample().valid && right.sample().enabled,
                  "left fault affected independent right controller");
        }
        {
            auto fake = std::make_unique<Fake>();
            auto* hw = fake.get();
            Controller c(std::move(fake));
            c.init(true);
            Command close{Action::TorqueGrip, 0., .01f, 42};
            check(!c.command(close).accepted, "disabled torque accepted");
            check(c.command({Action::Enable}).accepted && c.command(close).accepted, "start grip");
            hw->state.motor_current_a = 3.;
            hw->state.position_m = .018;
            for (int i = 0; i < 3; ++i)
                check(!c.sample().torque_holding, "premature confirmation");
            check(hw->output == 15 && hw->holds == 0, "approach override");
            for (int i = 1; i <= 5; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(105));
                check(!c.sample().torque_holding && hw->output == 15 + i * 3, "ramp feedback");
            }
            auto held = c.sample();
            check(held.torque_holding && held.command_id == 42 && !held.at_target &&
                  !held.current_limit_reached && !held.holding_position, "torque feedback");
            // Position, speed and torque telemetry cannot revoke current confirmation.
            hw->state.motor_torque_percent = 0;
            hw->state.motor_speed_rad_s = 9;
            hw->state.position_m = -.003;
            check(c.sample().torque_holding, "position telemetry revoked current hold");
            hw->state.motor_current_a = 0;
            check(c.sample().torque_holding && c.sample().torque_holding,
                  "single current dip revoked hold");
            check(!c.sample().torque_holding && hw->state.enabled, "sustained low current");
            check(c.command({Action::Move, .04}).accepted && hw->output == 0 &&
                  hw->state.position_m == .04, "release mode");
            check(c.command({Action::Move, .04}).accepted && c.command(close).accepted, "retry");
            hw->state.error_code = 128;
            check(c.poll(true).error_code == 128 && !hw->state.enabled, "torque fault");
            auto restored = c.poll(true);
            check(restored.enabled && !restored.target_active && !restored.torque_holding &&
                  c.command(close).accepted, "explicit torque retry after restore");
            check(c.command({Action::Disable}).accepted && !c.sample().target_active, "cancel");
        }
        {
            auto fake = std::make_unique<Fake>();
            auto* hw = fake.get();
            Controller c(std::move(fake), 2., 1, 15., 30., .65);
            c.init(true);
            check(c.command({Action::Enable}).accepted, "enable empty torque");
            Command close{Action::TorqueGrip, 0., .01f, 55};
            close.allow_empty = true;
            check(c.command(close).accepted, "empty torque command");
            hw->state.position_m = -.003;
            hw->state.motor_speed_rad_s = 10.;
            hw->state.motor_current_a = 1.;
            check(!c.sample().torque_cycle_completed, "below threshold confirmed contact");
            for (int i = 0; i < 7; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(105));
                auto ramped = c.sample();
                if (i == 4)
                    check(ramped.torque_cycle_completed && !ramped.torque_holding &&
                          hw->output == 30, "ramp completion waited for contact timeout");
            }
            auto f = c.sample();
            check(f.valid && f.enabled && f.target_active && f.torque_cycle_completed &&
                  !f.torque_holding && hw->output == 30 && hw->moves == 0 && hw->holds == 0,
                  "unconfirmed cycle did not retain holding torque");
            check(c.command({Action::Move, .04}).accepted && c.sample().at_target && hw->output == 0,
                  "release from uncalibrated reported position");
            close.allow_empty = false;
            check(c.command(close).accepted, "helper torque command");
            std::this_thread::sleep_for(std::chrono::milliseconds(660));
            check(!c.sample().valid && !hw->state.enabled && hw->output == 0,
                  "helper falsely accepted empty grip");
        }
        {
            auto fake = std::make_unique<Fake>();
            auto* hw = fake.get();
            Controller c(std::move(fake), 2.);
            c.init(true);
            Command expand{Action::TorqueExpand, .027, .01f, 77};
            expand.allow_empty = true;
            check(!c.command(expand).accepted, "disabled expansion accepted");
            check(c.command({Action::Enable}).accepted && c.command(expand).accepted, "start expansion");
            check(hw->output == -15 && hw->moves == 0 && hw->holds == 0, "wrong expansion direction");
            check(!c.sample().torque_cycle_completed, "expansion confirmed before ramp");
            for (int i = 1; i <= 5; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(105));
                c.sample();
                check(hw->output == -15 - 3*i, "expansion ramp sign");
            }
            hw->state.position_m = .055;
            hw->state.motor_current_a = -.7;
            auto holding = c.sample();
            check(holding.valid && holding.torque_expanding && holding.torque_cycle_completed &&
                  !holding.at_target && !holding.holding_position && hw->output == -30 &&
                  hw->moves == 0 && hw->holds == 0, "expansion incorrectly used position hold");
            hw->state.error_code = 128;
            check(c.poll(true).error_code == 128 && !hw->state.enabled, "expansion fault disable");
            auto restored = c.poll(true);
            check(restored.valid && restored.enabled && !restored.target_active &&
                  !restored.torque_expanding && !restored.torque_cycle_completed, "fault replayed expansion");
            check(c.command(expand).accepted && hw->output == -15, "explicit expansion recovery");
            check(c.command({Action::Move, 0.}).accepted && hw->output == 0 && c.sample().at_target,
                  "inner release did not cancel torque");
            check(c.command({Action::TorqueGrip, 0.}).accepted && hw->output == 15,
                  "opening direction leaked to external grip");
        }
        std::cout << "Controller state machine checks passed\n";
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
