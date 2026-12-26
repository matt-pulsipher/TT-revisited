#pragma once
#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
struct WheelSteer {
    F steer,offset,rate,compliance,compliance_rate;
};
std::array<WheelSteer,2> wheel_steer(const Input& b);

struct Handling {F under,under_rate,over,over_rate;};
struct Limits {
    int regular,alternate,penalty_kmh,fuel;
    int pace,speed;
    F length;
};
struct Cap {
    F throttle,main,rear;
    std::array<F,2> pressure;
    unsigned countdown;
    int pace,speed,limit=0;
};
Handling indicators(const Input& b);
Cap speed_cap(const Input& b,const Limits& limits);

struct Traction {
    F throttle;
    int status,latch;
};
Traction traction(const Input& b,Record aid);

struct Antilock {
    std::array<F,2> pressure;
    F throttle;
    int status,latch,action;
    std::array<int,4> mark;
};
Antilock brake_control(const Input& b,Record aid,Record settings,bool enabled);

struct Pedals {
    F throttle, brake, rear, clutch;
    int reverse, shift, mode;
    F selected;
};
Pedals pedals(const Input& b,Record frame);
int auto_tuck(const Input& b,bool full,bool released);
int rider_flags(const Input& b,Record frame,bool inhibit);
struct Gauges {int steer,full;};
Gauges gauges(Record frame);

} // namespace tt::motion
