#include "tt/rider_arms.h"

namespace tt::riding {
using namespace posture;

void Arms::advance(RidingRecord& pose,const grips::Targets& bars,V3 base,F opening,
                   bool tucked,bool steep_pitch,bool standing,bool steep_bank,bool raised) {
    constexpr F tenth=F::raw(0x3dcccccc),lift_limit=F::raw(0x3ccccccc);
    follow(lift,lift_rate,tucked?-lift_limit:lift_limit,f(64),f(16));
    constexpr F limit=F::raw(0x3d4ccccc);
    if(lift>limit || lift<-limit) {
        lift=clamp(lift,-limit,limit);
        lift_rate={};
    }
    const auto left=bars.grip[0];
    const V3 offset=V3{left.x-limit,left.y+lift,base.z*f(.5f)+left.z*f(.5f)}-left;
    const F normal=tucked || steep_pitch ? F::raw(0x3e199999) : standing?tenth:opening;
    const auto k=raised?f(400):f(25),d=raised?f(40):f(10);
    for(unsigned i=0;i<2;++i) {
        auto& elbow=pose.values[0x80/4+i];
        const auto goal=(!i && raised && !tucked && !steep_pitch && !steep_bank)
            ? gt3r::ee::max(tenth,normal-F::raw(0x3e4ccccc)) : normal;
        follow(elbow,elbow_velocity[i],goal,k,d);
        elbow=clamp(elbow,F{},f(1));
    }
    follow(gesture,gesture_rate,raised?f(1):F{},f(100),f(20));
    Rate{25,10}.track(pose,0x38,velocity[0],left+offset*gesture,true);
    Rate{25,10}.track(pose,0x44,velocity[1],bars.grip[1],true);
}

} // namespace tt::riding
