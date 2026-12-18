#pragma once
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace gripper_demo {
// One SDK transaction group per callback. Keep the configured rate per device.
class SerialPoll {
public:
    SerialPoll(std::size_t count, double rate_hz) : count_(count) {
        if (!count || !std::isfinite(rate_hz) || rate_hz <= 0)
            throw std::invalid_argument("invalid serial poll schedule");
        interval_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1. / (rate_hz * count)));
    }
    std::chrono::nanoseconds interval() const { return interval_; }
    std::size_t next() {
        const auto current = next_;
        next_ = (next_ + 1) % count_;
        return current;
    }
private:
    std::size_t count_, next_{0};
    std::chrono::nanoseconds interval_;
};
} // namespace gripper_demo
