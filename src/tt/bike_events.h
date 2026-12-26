#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
// History uses the same mixed SoA and AoS arrangement as the race's
// interpolation buffer. Preserve even angle bits and signed zero.
struct Sample {
    u32 offset;
    F value;
};
std::array<Sample,33> history(const Input& b);
struct Recovery {
    int ticks;
    u8 flags;
    bool relocate;
};
Recovery recovery(const Input& b,bool allow_contact,unsigned slots);
F heat(const Input& b,unsigned i,Record coefficients);
u32 last_hit(const Input& b);

struct ServiceContext {
    bool enabled;
    u32 time_thirds,minutes;
    int laps;
    F track_length, next_service;
    bool wear;
    F threshold;
};
struct Service {
    u8 flags;
    bool tire;
};
Service service(const Input& b,const ServiceContext& event);

struct Flap {
    F displacement,velocity;
};
struct Flaps {
    u32 seed;
    std::array<Flap,2> wheels;
};
Flaps flaps(const Input& b,u32 seed,std::array<u32,2> clocks);
} // namespace tt::motion
