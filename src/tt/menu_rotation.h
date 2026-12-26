#pragma once

#include "base/ee_math.h"
#include <algorithm>
#include <vector>

namespace tt::studio {
// TT mRotateActor, vf80 2703C0 (Online 437A40). The cursor sets a
// timed list on a named actor. Prize cards turn around the X axis.
// Each actor owns its event clock, even when cloned from one layout.
struct Rotation {
    using F=gt3r::ee::F;
    struct Event {float angle,seconds;};
    std::vector<Event> events;
    size_t at=0;
    float elapsed=0;
    float source=0,destination=0,angle=0,velocity=360,ratio=F::raw(0x3e4ccccc).host();
    int axis=2; // X, Y, Z
    bool out=false,cw=true,by_velocity=false,repeat=false,flip=true;

    // 26FD98. A reversal partway through an event mirrors its clock.
    void direction(bool next) {
        if(next==out)return;
        if(at<events.size())elapsed=std::max(0.f,(F(events[at].seconds)-F(elapsed)).host());
        out=next;
    }
    void reverse() {
        direction(!out);
        cw=!cw;
    }
    void warp() {
        at=out && !events.empty()?events.size()-1:0;
        angle=out?(events.empty()?destination:events.back().angle):source;
        elapsed=events.empty()?0:events[at].seconds;
    }

    // 270010. Travel between adjacent keys. TT compares with the
    // duration less one frame and snaps before advancing the index.
    void sequence() {
        constexpr F dt=F::raw(0x3c888888);
        const auto& key=events[at];
        const F before(at?events[at-1].angle:source),after(key.angle);
        const F to=out?after:before;
        const F change=to-(out?before:after);
        const F duration(key.seconds),frames=duration*F(60);
        if(change!=F{} && frames!=F{})angle=(F(angle)+change/frames).host();
        elapsed=(F(elapsed)+dt).host();
        if(F(elapsed)<=duration-dt)return;
        angle=to.host();
        if(out?at+1<events.size():at!=0) {
            at=out?at+1:at-1;
            elapsed=0;
        } else if(repeat)reverse();
    }
    void advance() {
        if(!events.empty()) {
            if(at>=events.size())warp();
            return sequence();
        }
        const F target(out?destination:source),now(angle);
        if(by_velocity) {
            // 270138 tests the rounded step against the destination.
            const F stride=F(velocity)/F(60);
            const F next=cw?now+stride:now-stride;
            if(cw?(target-now>=F{} && target-now<=next-now):
                  (target-next>=F{} && target-next<=now-next)) {
                angle=target.host();
                if(repeat)reverse();
            } else angle=next.host();
        } else {
            // 270220 uses the long way round when the sign disagrees.
            F d=target-now;
            const F turn(360);
            if(cw)while(d<F{})d+=turn;
            else while(d>F{})d-=turn;
            F next=now+d*F(ratio);
            if(next<F{})next+=turn;
            if(next>=turn)next-=turn;
            angle=next.host();
        }
    }
    float scale()const {
        return gt3r::ee::cos(F(angle)*F::raw(0x3c8efa34)).host();
    }
};
} // namespace tt::studio
