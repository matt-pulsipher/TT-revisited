#pragma once

#include "tt/rider_targets.h"

namespace tt::riding {
using posture::F;
using posture::V3;

// 3B4424, 3B8C50..3B91D8 and the other scalar followers. Acceleration
// starts at zero on the stack. Both updates multiply by the chopped dt.
inline void follow(F& x,F& velocity,F goal,F k,F damping,F dt=F::raw(0x3c888888)) {
    F acceleration=F{}+(goal-x)*k;
    acceleration=acceleration-velocity*damping;
    velocity=velocity+acceleration*dt;
    x=x+velocity*dt;
}

struct Rate {
    int k,damping;
    void track(RidingRecord& record,unsigned offset,V3& velocity,V3 goal,bool reset)const {
        auto* x=&record.values.at(offset/4);
        if(reset) {
            x[0]=goal.x;x[1]=goal.y;x[2]=goal.z;
        }
        follow(x[0],velocity.x,goal.x,posture::f(k),posture::f(damping));
        follow(x[1],velocity.y,goal.y,posture::f(k),posture::f(damping));
        follow(x[2],velocity.z,goal.z,posture::f(k),posture::f(damping));
    }
};
} // namespace tt::riding
