#include "tt/rider_controls.h"
#include "tt/bike_driver.h"

namespace tt::riding {
using namespace posture;
namespace ee=gt3r::ee;
namespace {
constexpr F dt=F::raw(0x3c888888),tenth=F::raw(0x3dcccccc);
constexpr F one=F::raw(0x3f800000);

void pedal(F& value,F& rate,F goal,bool throttle) {
    follow(value,rate,goal,throttle?f(400):f(30),throttle?f(40):f(5));
    if((F{}<rate && goal<value) || (rate<F{} && value<goal)) {
        // 3B7E50 applies a second spring to gas on overshoot. The
        // two brakes snap straight to their targets at 3B8024/81A0.
        if(throttle)follow(value,rate,goal,f(69),F::raw(0x418a8f5c));
        else {value=goal;rate={};}
    }
    if(value<F{} || one<value) {
        value=clamp(value,F{},one);
        rate={};
    }
}

// 3ADA90 and 3BAC84..3BAFD4. Open the hand before driving the
// lever. Once closed, give the released lever half a second to settle.
void fingers(unsigned& phase,F& time,F& value,F request,F lever) {
    if(phase==0) {
        time={};
        value=ee::min(one,value+dt*f(8));
        if(tenth<request)phase=1;
    } else if(phase==1) {
        value=ee::max(F{},value-dt*f(8));
        if(request<tenth)phase=0;
        else if(value<=F{})phase=2;
    } else if(phase==2) {
        value=lever;
        if(request<tenth) {
            time=time+dt;
            if(f(.5f)<=time)phase=0;
        } else time={};
    }
}
} // namespace

ShiftCue anticipate(const motion::Input& bike) {
    const auto s=bike.state,p=bike.params,h=bike.hit;
    const int gear=s.byte(0x540),rpm=ee::to_int(s(0x650));
    const int wanted=motion::gear_for_speed(bike,ee::min(h(0x24),h(0x28)));
    // 314640 and 314688 apply the driver multiplier with distinct gates.
    int up=99999,down=-99999;
    if(gear>0 && gear!=p.byte(0x242)) {
        up=gt3r::u16(p.half(0x26e));
        if(s.byte(0x486)==1 && !s.byte(0x487))up=(up*h.byte(0x6f))>>7;
    }
    if(gear>1) {
        down=gt3r::u16(p.half(0x26c+2*gear));
        if(s.byte(0x486)==1)down=(down*h.byte(0x6f))>>7;
    }
    const bool separate=p.byte(0x30)==1;
    const F gas=separate && !gear?F{}:s(0x4a8);
    const F brake=separate?ee::max(s(0x4ac),s(0x6ac)):s(0x4ac);
    const auto threshold=gear==1?F::raw(0x3e4ccccc):F::raw(0x3f333333);
    const int margin=gear==wanted?-1000:F{}<gas?0:brake==F{}?500:1000;
    return {rpm>up-(gear==1?1000:300) && threshold<gas,
            rpm<down+margin,gas<=F{} && brake!=F{} && wanted>0 && wanted<gear};
}

Controls::Targets Controls::prepare(const motion::Input& bike,const RidingRecord& pose,bool riding,bool gesture) {
    const auto cue=anticipate(bike);
    const bool separate=bike.params.byte(0x30)==1;
    Targets t;
    t.front=separate?bike.state(0x4ac):F{};
    t.engaged=clutch>=2 && F::raw(0x3f666666)<pose.at(0x0c);
    if(riding) {
        t.throttle=bike.state(0x4b4);
        t.rear=separate?bike.rear_pedal():F{};
        if(selected!=last && !gesture)t.request=one;
        if(t.engaged) t.change=selected<last?one:last<selected?-one:F{};
    }
    // f26 is the requested clutch amount before the lever gate.
    t.pull=clutch>=2?t.request:F{};
    if(brake<2)t.front={};
    if(!foot) {
        if(cue.up || cue.down) {foot=1;release_foot={};}
    } else if(foot==1) {
        release_foot=release_foot+dt;
        if(cue.up || cue.down)release_foot={};
        if(f(2)<release_foot || (t.engaged && t.change==F{}))foot=2;
    } else if(foot==2) {
        release_foot={};
        foot=cue.lower_gear?1:0;
    }
    return t;
}

void Controls::advance(RidingRecord& pose,const Targets& t) {
    auto& r=pose.values;
    pedal(r[0],velocity[0],t.throttle,true);
    pedal(r[1],velocity[1],t.front,false);
    pedal(r[2],velocity[2],t.rear,false);
    follow(r[4],velocity[4],t.change,f(400),f(40));
    if(t.engaged && ee::abs(r[4]-t.change)<tenth)selected=last;
    follow(r[3],velocity[3],t.pull,f(100),f(20));
    if(r[3]<F{} || one<r[3]) {
        r[3]=clamp(r[3],F{},one);
        velocity[3]={};
    }
}

void Controls::finish(RidingRecord& pose,const motion::Input& bike,const Targets& t,bool gesture) {
    last=bike.state.byte(0x540);
    if(gesture)clutch=0;
    else fingers(clutch,release_clutch,pose.values[0xe8/4],t.request,pose.at(0x0c));
    const auto request=bike.params.byte(0x30)==1?bike.state(0x4ac):F{};
    fingers(brake,release_brake,pose.values[0xec/4],request,pose.at(4));
}

} // namespace tt::riding
