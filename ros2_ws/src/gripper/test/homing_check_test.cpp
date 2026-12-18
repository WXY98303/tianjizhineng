#include "homing_check.hpp"
#include <sstream>
#include <vector>

struct Sample {
    double speed = 0;
    double angle = 0;
    bool enabled = false;
    bool valid = true;
    bool throws = false;
};

struct Motor {
    std::vector<Sample> samples;
    size_t reads = 0;
    bool refresh_state() {
        auto sample = samples.at(reads++);
        if (sample.throws) throw std::runtime_error("serial timeout");
        return sample.valid;
    }
    double get_motor_pos() { return samples.at(reads-1).angle; }
    double get_motor_spd() { return samples.at(reads-1).speed; }
    bool enabled() { return samples.at(reads-1).enabled; }
    unsigned get_error_id() { return 0; }
};

void check(std::vector<Sample> samples, bool expected, size_t reads, bool cancel = false) {
    Motor motor{samples};
    std::ostringstream log;
    size_t pauses = 0;
    bool ready = false;
    try {
        gripper_demo::wait_for_homing_ready(motor, 2, [&](auto delay) {
            if (delay.count() != 200) throw std::logic_error("wrong retry interval");
            ++pauses;
        }, [&] { return !cancel || pauses == 0; }, log);
        ready = true;
    } catch (const std::runtime_error&) {}
    if (ready != expected || reads != motor.reads || pauses != reads - 1 + cancel ||
        log.str().find("motor_id=2") == std::string::npos)
        throw std::logic_error(log.str());
}

int main() {
    const Sample missing{0,0,false,false}, timeout{0,0,false,false,true};
    check({{.05},{-.05}}, true, 2);
    check({{},missing,timeout,{.08},{},{}}, true, 6);
    check({{}, {NAN}, {}, {0,INFINITY}, {}, {}}, true, 6);
    check({{}, {0,0,true}, {}, {}}, true, 4);
    check({{},missing,{},missing,missing,{}}, false, 6);
    check(std::vector<Sample>(6, missing), false, 6);
    check(std::vector<Sample>(6, Sample{-.051}), false, 6);
    check({{}}, false, 1, true);
}
