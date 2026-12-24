#include "serial_poll.hpp"
#include <algorithm>
#include "controller.hpp"
#include "calibration.hpp"
#include <vector>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <gripper/msg/gripper_command.hpp>
#include <gripper/msg/gripper_state.hpp>
#include <gripper/msg/gripper_ack.hpp>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

// A single-threaded executor owns all SDK operations, including blocking ZERO.
class GripperNode : public rclcpp::Node {
 public:
  GripperNode() : Node("gripper") {
    rcl_interfaces::msg::ParameterDescriptor clear_descriptor;
    clear_descriptor.read_only = true;
    auto_clear_error_ = declare_parameter<bool>("auto_clear_error", false, clear_descriptor);
    const auto port = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const bool dual = declare_parameter<bool>("dual_gripper", false);
    const bool auto_enable = declare_parameter<bool>("auto_enable", false);
    const int baud = declare_parameter<int>("baud_rate", 115200);
    const double rate = declare_parameter<double>("feedback_rate_hz", 10.0);
    if (!std::isfinite(rate) || rate < 0.1 || rate > 100.0)
      throw std::invalid_argument("feedback_rate_hz must be 0.1..100");
    const auto default_calibration = ament_index_cpp::get_package_share_directory("gripper") + "/config/calibration.csv";
    if (dual) {
      const int left_id = declare_parameter<int>("left.motor_id", 1);
      const int right_id = declare_parameter<int>("right.motor_id", 2);
      if (left_id == right_id || left_id < 1 || left_id > 247 || right_id < 1 || right_id > 247)
        throw std::invalid_argument("left/right motor IDs must be distinct and within 1..247");
      const auto left_cal = declare_parameter<std::string>("left.calibration_path", default_calibration);
      const auto right_cal = declare_parameter<std::string>("right.calibration_path", default_calibration);
      // Validate both tables before opening the bus or initializing either device.
      gripper_demo::Calibration left_table(left_cal), right_table(right_cal);
      add_gripper("left", "left_gripper/", port, left_id, baud, left_cal);
      add_gripper("right", "right_gripper/", port, right_id, baud, right_cal);
    } else {
      const int id = declare_parameter<int>("motor_id", 1);
      const auto calibration = declare_parameter<std::string>("calibration_path",
          default_calibration);
      add_gripper("", "", port, id, baud, calibration);
    }
    if (auto_enable) {
      for (auto& side : sides_) {
        const auto result = side->controller->command({gripper_demo::Action::Enable});
        if (!result.accepted)
          throw std::runtime_error((side->name.empty() ? "gripper" : side->name) +
                                   " automatic enable failed: " + result.detail);
        RCLCPP_INFO(get_logger(), "%s automatic enable confirmed",
                    side->name.empty() ? "gripper" : side->name.c_str());
      }
    }
    auto poll = std::make_shared<gripper_demo::SerialPoll>(sides_.size(), rate);
    timer_ = create_wall_timer(poll->interval(), [this, poll]() {
      publish_state(*sides_[poll->next()]);
    });
    RCLCPP_INFO(get_logger(), "Ready on %s with %zu device(s); auto_enable=%s auto_clear_error=%s",
                port.c_str(), sides_.size(), auto_enable ? "true" : "false", auto_clear_error_ ? "true" : "false");
  }
 private:
  struct Side {
    std::string name;
    float speed_mps;
    using Clock = std::chrono::steady_clock;
    Clock::time_point last_sample{}, window_start{};
    unsigned intervals{0}, invalid{0};
    double max_sample_ms{0}, max_gap_ms{0};
    std::uint64_t next_command_id{1};
    std::unique_ptr<gripper_demo::Controller> controller;
    rclcpp::Publisher<gripper::msg::GripperState>::SharedPtr state;
    rclcpp::Publisher<gripper::msg::GripperAck>::SharedPtr ack;
    rclcpp::Subscription<gripper::msg::GripperCommand>::SharedPtr command;
  };
  void add_gripper(const std::string& name, const std::string& topic,
                   const std::string& port, int id, int baud, const std::string& calibration) {
    const auto prefix = name.empty() ? "" : name + ".";
    const bool zero = declare_parameter<bool>(prefix + "use_existing_zero", false);
    const bool auto_home = declare_parameter<bool>(prefix + "auto_home", false);
    if (zero && auto_home)
      throw std::invalid_argument(prefix + "use_existing_zero and auto_home cannot both be true");
    const double threshold = declare_parameter<double>(prefix + "current_threshold_a", 0.5);
    rcl_interfaces::msg::ParameterDescriptor speed_descriptor;
    speed_descriptor.read_only = true;
    speed_descriptor.description = "Gripper opening speed in m/s; set at launch and restart to change";
    const double configured_speed = declare_parameter<double>(prefix + "speed_mps", 0.005, speed_descriptor);
    if (!std::isfinite(configured_speed) || configured_speed <= 0 ||
        configured_speed > std::numeric_limits<float>::max())
      throw std::invalid_argument(prefix + "speed_mps must be finite, positive and representable as float");
    const float speed = static_cast<float>(configured_speed);
    if (speed <= 0) throw std::invalid_argument(prefix + "speed_mps is too small");
    auto side = std::make_unique<Side>();
    side->name = name;
    side->speed_mps = speed;
    speed_descriptor.description = "Gripping torque as percent of rated torque, shared by inward and outward gripping";
    side->controller = std::make_unique<gripper_demo::Controller>(
        gripper_demo::make_hardware(port, id, baud, calibration), threshold, id,
        declare_parameter<double>(prefix + "approach_torque_percent", 15., speed_descriptor),
        declare_parameter<double>(prefix + "holding_torque_percent", 30., speed_descriptor),
        declare_parameter<double>(prefix + "torque_grip_timeout_s", 10., speed_descriptor));
    side->controller->init(zero);
    if (auto_home) {
      RCLCPP_WARN(get_logger(), "%s automatic opening homing started; keep the gripper clear",
                  name.empty() ? "gripper" : name.c_str());
      const auto result = side->controller->command({gripper_demo::Action::Zero});
      if (!result.accepted) throw std::runtime_error(prefix + "automatic homing failed: " + result.detail);
      RCLCPP_INFO(get_logger(), "%s automatic opening homing complete",
                  name.empty() ? "gripper" : name.c_str());
    }
    side->state = create_publisher<gripper::msg::GripperState>(topic + "state", 10);
    side->ack = create_publisher<gripper::msg::GripperAck>(topic + "ack", 10);
    auto* target = side.get();
    side->command = create_subscription<gripper::msg::GripperCommand>(topic + "command", 10,
      [target](gripper::msg::GripperCommand::ConstSharedPtr msg) {
        gripper::msg::GripperAck ack;
        ack.command_id = target->next_command_id++;
        if (msg->action > gripper::msg::GripperCommand::TORQUE_EXPAND) {
          ack.accepted = false; ack.detail = "unknown action";
        } else {
          gripper_demo::Command command;
          command.command_id = ack.command_id;
          command.action = static_cast<gripper_demo::Action>(msg->action);
          command.allow_empty = msg->allow_empty;
          command.position_m = msg->position_m;
          command.speed_mps = target->speed_mps;
          command.current_threshold_a = msg->current_threshold_a;
          const auto result = target->controller->command(command);
          ack.accepted = result.accepted; ack.detail = result.detail;
        }
        target->ack->publish(ack);
      });
    sides_.push_back(std::move(side));
  }
  void publish_state(Side& side) {
    const auto start = Side::Clock::now();
    const auto f = side.controller->poll(auto_clear_error_);
    const auto end = Side::Clock::now();
    gripper::msg::GripperState out;
    out.stamp = now();
    out.command_id = f.command_id;
    out.valid = f.valid;
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    out.position_m = f.valid ? f.position_m : invalid;
    out.motor_position_rad = f.valid ? f.motor_position_rad : invalid;
    out.motor_current_a = f.valid ? f.motor_current_a : invalid;
    out.motor_torque_percent = f.valid ? f.motor_torque_percent : invalid;
    out.force_n = f.valid ? f.force_n : invalid;
    out.error_code = f.error_code;
    out.enabled = f.valid && f.enabled;
    out.homed = f.homed;
    out.at_target = f.at_target;
    out.current_threshold_a = f.current_threshold_a;
    out.current_limit_reached = f.current_limit_reached;
    out.torque_cycle_completed = f.torque_cycle_completed;
    out.torque_expanding = f.torque_expanding;
    out.torque_holding = f.torque_holding;
    out.holding_position = f.holding_position;
    out.target_active = f.target_active;
    out.target_position_m = f.target_active ? f.target_position_m : invalid;
    side.state->publish(out);
    using Millis = std::chrono::duration<double, std::milli>;
    if (side.last_sample == Side::Clock::time_point{}) {
      side.window_start = end;
    } else {
      ++side.intervals;
      side.max_gap_ms = std::max(side.max_gap_ms, Millis(end - side.last_sample).count());
    }
    side.last_sample = end;
    side.max_sample_ms = std::max(side.max_sample_ms, Millis(end - start).count());
    if (!f.valid) ++side.invalid;
    const double seconds = std::chrono::duration<double>(end - side.window_start).count();
    if (seconds >= 10.) {
      constexpr auto format =
          "RS485 %s feedback_hz=%.2f max_gap_ms=%.1f max_sample_ms=%.1f invalid=%u";
      const auto *name = side.name.empty() ? "single" : side.name.c_str();
      if (side.invalid > 0 || side.max_gap_ms >= 1000.) {
        RCLCPP_WARN(get_logger(), format, name, side.intervals / seconds,
                    side.max_gap_ms, side.max_sample_ms, side.invalid);
      } else {
        RCLCPP_DEBUG(get_logger(), format, name, side.intervals / seconds,
                     side.max_gap_ms, side.max_sample_ms, side.invalid);
      }
      side.window_start = end;
      side.intervals = side.invalid = 0;
      side.max_gap_ms = side.max_sample_ms = 0.;
    }
  }
  bool auto_clear_error_{false};
  std::vector<std::unique_ptr<Side>> sides_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<GripperNode>();
    rclcpp::spin(node);
    node.reset(); // Controller destruction attempts disable and closes the serial port.
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("gripper"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
