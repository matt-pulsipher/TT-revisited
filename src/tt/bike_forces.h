#pragma once

#include "tt/bike_motion.h"

#include <array>

namespace tt::motion {
struct Conditions {
    Record wear;  // 6C-byte event settings at conductor + 4
    std::array<F,3> driver;
    int handicap=0;  // signed percent from C+238F8+P[31]
};
struct Contact {
    F tread,secondary,grip,peak,slope;
    int level,hud,mode;
};
struct Preparation {
    F dt,frequency,mass,sprung,draft,drag,down_front,down_rear,torque,friction,resistance;
    std::array<Contact,2> tires;
};

struct Forward {
    F drive,acceleration,speed;
};
struct Yaw {
    std::array<F,2> force;
    F acceleration,rate,follow,velocity,lateral,ratio;
};
struct Movement {
    F forward,side,yaw_rate,drive,ax,ay,ratio;
    std::array<F,3> velocity;
    int flags;
    bool stopped=false;
};
Forward forward(const Input& b);
Yaw yaw(const Input& b,const Conditions& event,bool airborne);
Movement move(const Input& b,bool airborne);
F driver_factor(const Input& b,const Conditions& event,unsigned i);
std::array<F,9> condition_limits(Record tuning);
Preparation prepare(const Input& b,const Conditions& event);
std::array<Contact,2> wear(const Input& b,const Conditions& event);
} // namespace tt::motion
