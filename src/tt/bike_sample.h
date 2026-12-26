#pragma once
#include "tt/bike_motion.h"

namespace tt::motion {
// 2E5E40, 2E5EA0, 2E5ED0 and 2E5E70. The scene, replay and audio
// observers ask for the body anchor or station at an offset in ticks.
// The extra fraction in F+470 applies even at offset zero.
struct BikeSample {
    Record state;
    F interpolate(u32 now,u32 before,F offset) const {
        const F t=offset+state(0x470);
        return state(before)*t+state(now)*(F(1.f)-t);
    }
    F station(F offset) const {return interpolate(0x4c4,0x908,offset);}
    F position(u32 axis,F offset) const {return interpolate(0x7f0+axis,0x80c+axis,offset);}
    // 2E6690 samples the height of the wheel contact from W+8C.
    // The previous point for each end is a packed XYZ at F+8B8.
    F contact(unsigned end,u32 axis,F offset)const {
        const u32 at=axis==4?0xec+0xf4*end:0x720+0x34*end+axis;
        return interpolate(at,0x8b8+12*end+axis,offset);
    }
    F displacement(u32 axis) const {return position(axis,F{})-position(axis,F(1.f));}
};
} // namespace tt::motion
