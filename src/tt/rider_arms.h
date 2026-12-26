#pragma once

#include "tt/rider_spring.h"
#include "tt/rider_grips.h"

namespace tt::riding {

// 3B6F44..3B7440, 3B8494..3B8608 and the hand components at 3B8C50.
// Hands are anchored to the bars every tick, even when their velocities
// are retained. The left hand can move away with a timed gesture.
struct Arms {
    std::array<V3,2> velocity{};       // J+A8/C0
    std::array<F,2> elbow_velocity{}; // J+1C4/1C8
    F gesture{},gesture_rate{};      // J+208/20C
    F lift{},lift_rate{};            // J+210/214

    void advance(RidingRecord& pose,const grips::Targets& bars,V3 base,F opening,
                 bool tucked,bool steep_pitch,bool standing,bool steep_bank,bool raised);
};

} // namespace tt::riding
