#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
struct Terrain {
    F alignment;
    std::array<F,2> cosine, travel;
    int stops=0;
};
struct Response {
    F normal_speed, travel, speed, spring, damper, load, support;
    int transition;
    bool free=false, bottomed=false, clipped=false;
};

Terrain terrain(const Input& b,bool recheck=false);
F damper(const Input& b,unsigned i,F speed);
Response suspension(const Input& b,unsigned i);
} // namespace tt::motion
