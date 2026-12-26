#pragma once
#include "tt/bike_motion.h"
#include "tt/rider_spring.h"

namespace tt::riding {

// 2EE3B8 is a cue for the rider's feet. It never requests a gear
// change from the transmission. Even a CPU has a separate cue.
struct ShiftCue {
    bool up{},down{},lower_gear{};
};
ShiftCue anticipate(const motion::Input& bike);

struct Controls {
    unsigned selected{},last{};      // J+04,+08
    unsigned brake{},clutch{},foot{};// J+28,+2C,+30
    F release_brake{},release_clutch{},release_foot{}; // J+2C0/4/8
    std::array<F,5> velocity{};      // J+40..50, positions R+00..10

    struct Targets {
        F throttle{},front{},rear{},pull{},change{},request{};
        bool engaged{};
    };
    Targets prepare(const motion::Input& bike,const RidingRecord& pose,bool riding,bool gesture);
    void advance(RidingRecord& pose,const Targets& targets);
    void finish(RidingRecord& pose,const motion::Input& bike,const Targets& targets,bool gesture);
};

} // namespace tt::riding
