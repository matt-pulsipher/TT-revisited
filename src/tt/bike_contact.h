#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
// Position and velocity (course coordinates), Euler angles and rates,
// then the road hint. See the TT collision manager in opponents.md.
using ContactPose=std::array<u32,13>;
ContactPose contact_pose(const Input& b);

struct ContactResult {
    std::array<F,3> position,velocity;
    F yaw,pitch_rate,roll_rate,yaw_rate;
    F kick_forward,kick_side;
    bool kicked;
};
ContactResult receive(const Input& b, Record pose, Record view);
struct Impact {
    F level;
    u8 kind,other;
};
Impact impact(Impact old,int kind,int other,F strength,bool special);

struct RaceLimits {
    u8 pair_threshold,wall_threshold,seconds,max_objects;
    int objects;
};
struct Penalty {
    int ticks,objects;
    u8 flagged,invalid;
};
Penalty penalty(const Input& b,RaceLimits limits,bool immediate,int kind,int part,F strength);
} // namespace tt::motion
