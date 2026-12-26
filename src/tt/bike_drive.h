#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
// Common values changed by 2F9150 either in the axle solve (linked)
// or in the engine-speed update (open). Read at the relevant entry.
struct Engine {
    F omega,load,last_load,used,economy_used,economy_distance,remaining,extra,left;
    int limiter,spool,steps,interval,economy;
};
struct Transmission {
    Engine engine;
    F ratio,coupling,front_drive,rear_drive,front_speed,rear_speed;
    int flags;
};
struct Rotation {
    Engine engine;
    std::array<F,2> axle,rim;
    int clutch,lockout,shift,rpm;
};
struct Tach {F value,rate;};

struct Engagement {
    F throttle,engine,wheel,request;
    int clutch;
};
Engagement engage(const Input& b);
F wheel_torque(const Input& b,unsigned i);
F rim_speed(const Input& b,unsigned i);
F cvt(const Input& b,F omega,F clutch_torque);
Transmission axle_step(const Input& b);
Rotation engine_speed(const Input& b);
struct Shift {int gear,clutch,direction,lockout;};
Shift shift(const Input& b);
int scooter_gear(const Input& b);
Tach tachometer(const Input& b);
} // namespace tt::motion
