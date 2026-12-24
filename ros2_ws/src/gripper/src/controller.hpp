#pragma once
#include "messages.hpp"
#include <memory>
#include <chrono>
#include <string>

namespace gripper_demo {
struct HardwareState {
    double position_m, motor_torque_percent, force_n;
    std::uint32_t error_code;
    bool enabled;
    double motor_position_rad{0};
    double motor_current_a{0};
    double motor_speed_rad_s{0};
};
// All methods called by one serial owner. No ROS or terminal dependencies.
class Hardware {
public:
    virtual ~Hardware() = default;
    virtual void init() = 0;
    virtual bool read(HardwareState& state) = 0;
    virtual bool zero() = 0;
    virtual void enable_position(bool wait = true) = 0;
    virtual void enable_torque() = 0;
    virtual void torque(float percent) = 0;
    virtual void disable() = 0;
    virtual void clear() = 0;
    virtual void move(double position_m, float speed_mps) = 0;
    virtual void hold_position(double motor_position_rad, float speed_mps) = 0;
    virtual double min_position_m() const { return 0.0; }
    virtual double max_position_m() const { return 0.098; }
    virtual void shutdown() noexcept = 0;
};
std::unique_ptr<Hardware> make_hardware(const std::string& port, int id, int baud, const std::string& calibration_path = "");

class Controller {
public:
    explicit Controller(std::unique_ptr<Hardware> hardware, double current_threshold_a = 0.5, int motor_id = 0,
                        double approach = 15., double holding = 30., double grip_timeout_s = 10.);
    ~Controller();
    Controller(const Controller&) = delete;
    Controller& operator=(const Controller&) = delete;
    // Caller explicitly declares that the existing device zero is still valid.
    void init(bool use_existing_zero = false);
    Result command(const Command& command);
    Feedback sample();
    // Only periodic feedback may trigger automatic clearing, never command prechecks.
    Feedback poll(bool auto_clear_error);
private:
    using Clock = std::chrono::steady_clock;
    enum class Grip { Off, Approach, Ramp, Holding, Lost, Empty };
    Grip grip_{Grip::Off};
    Clock::time_point started_{}, ramp_{};
    int settled_{0};
    int torque_direction_{1};
    bool allow_empty_{false};
    double grip_timeout_s_;
    double approach_, holding_, output_{0};
    void update_grip(const HardwareState& state);
    void leave_torque();
    void fail_safe() noexcept;
    std::unique_ptr<Hardware> hardware_;
    int motor_id_;
    HardwareState previous_{};
    bool have_previous_{false};
    std::uint32_t reported_fault_{0};
    bool clear_attempted_{false};
    bool restore_enable_{false};
    bool homed_{false};
    bool target_valid_{false};
    double target_m_{0.0};
    float target_speed_mps_{0.01f};
    double current_threshold_a_{0.5};
    bool current_limit_reached_{false};
    std::uint64_t last_command_id_{0};
};
} // namespace gripper_demo
