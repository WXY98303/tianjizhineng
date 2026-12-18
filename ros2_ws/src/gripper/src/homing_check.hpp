#pragma once

#include <chrono>
#include <cmath>
#include <ostream>
#include <stdexcept>
#include <string>

namespace gripper_demo {
// Retry only observations while disabled. Never repeat the SDK homing motion.
template<class Motor, class Pause, class Running>
void wait_for_homing_ready(Motor& motor, int id, Pause pause, Running running, std::ostream& log) {
    constexpr int attempts = 6;  // initial read plus five retries
    int stable = 0;
    for (int i = 1; i <= attempts; ++i) {
        if (i > 1) pause(std::chrono::milliseconds(200));
        if (!running()) throw std::runtime_error("homing cancelled during startup");
        bool refreshed = false;
        std::string detail;
        try {
            refreshed = motor.refresh_state();
        } catch (const std::exception& e) {
            detail = e.what();
        }
        log << "[HOMING] motor_id=" << id << " sample=" << i << "/" << attempts
            << " refresh_ok=" << refreshed;
        if (!refreshed) {
            stable = 0;
            log << " feedback unavailable " << detail << '\n';
            continue;
        }
        const double angle = motor.get_motor_pos();
        const double speed = motor.get_motor_spd();
        const bool enabled = motor.enabled();
        const auto error = motor.get_error_id();
        const bool still = !enabled && std::isfinite(angle) && std::isfinite(speed)
                           && std::abs(speed) <= 0.05;
        stable = still ? stable + 1 : 0;
        log << " position_rad=" << angle << " speed_rad_s=" << speed
            << " enabled=" << enabled << " error_code=" << error
            << " stable=" << stable << "/2\n";
        if (stable == 2 && running()) return;
    }
    throw std::runtime_error("motor " + std::to_string(id) +
                             " homing precheck failed: no two consecutive disabled, stationary samples");
}
} // namespace gripper_demo
