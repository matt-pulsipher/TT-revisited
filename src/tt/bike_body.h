#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
using Triple = std::array<F,3>;
using Axes = std::array<Triple,3>;
struct Attitude {
    F height,pitch,roll,yaw,pitch_rate,roll_rate,moment,acceleration;
    Axes basis;
    Triple velocity;
    std::array<F,2> load;
    bool aligned=false,returning=false;
};
struct Ground {
    Triple position;
    F pitch,bank,cosine;
    Axes basis;
};
struct Speed {
    F forward,side,absolute,peak,display,filtered_rate,filtered;
    F distance,fraction,mode_distance;
    u32 metres;
    std::array<F,3> wear;
    std::array<F,2> hub,lateral,rim,angular;
};
struct RoadProbe {
    int flags,timer;
    bool notify_player=false;
    std::array<Triple,2> point,hub;
    std::array<F,2> blend;
};
struct OutputPose {
    Triple angle,previous,body,road;
    F pitch_rate,weight;
    std::array<F,2> spin,previous_spin,feedback;
};
Axes axes(F pitch,F roll,F yaw);
Triple hub_offset(const Input& b,unsigned i);
RoadProbe road_probe(const Input& b);
OutputPose pose(const Input& b);
Ground ground(const Input& b,bool snap);
Speed speeds(const Input& b);
Attitude attitude(const Input& b,F grid_heading);
} // namespace tt::motion
