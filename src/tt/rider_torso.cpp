#include "tt/rider_torso.h"
#include "base/ee_math.h"
#include <cmath>

namespace tt::riding {
using namespace posture;
namespace ee=gt3r::ee;
namespace {
constexpr F one=F::raw(0x3f800000);
constexpr F five=F::raw(0x3db2b8c1),twenty=F::raw(0x3eb2b8c1);
constexpr F twenty_five=F::raw(0x3edf66f1),thirty=F::raw(0x3f060a90);
constexpr F forty=F::raw(0x3f32b8c1),fifty=F::raw(0x3f5f66f1),sixty=F::raw(0x3f860a90);
constexpr F five_cm=F::raw(0x3d4ccccc);

F setting(const Form& form,int index) {
    const auto field=limits(index,form.type);
    F x=ee::int_to_f(int(std::lround((form.*field.member)*field.scale)));
    for(int i=0;i<field.precision;++i)x=x*F::raw(0x3dcccccc);
    return x;
}
F rad(F angle) {return (angle/f(180))*F::raw(0x40490fda);}
} // namespace

F length_setting(const Form& form,int index) {return setting(form,index)*F::raw(0x3c23d70a);}
F angle_setting(const Form& form,int index) {return rad(setting(form,index));}

F pelvis_angle(F hang) {return rad(clamp(hang*f(150)-f(21),F{},f(25)));} // 382670

void Torso::advance(RidingRecord& pose,const Form& form,const TorsoInput& in) {
    auto& r=pose.values;
    const F pitch=pose.at(0x20),roll=pose.at(0x28);
    const F hang=length_setting(form,10);
    if(in.placed)lean.pitch=lean.pitch_alt=angle_setting(form,7);
    // 3B74B8..3B76D0. Tuck here is the incoming fraction, not its
    // command. Limit lean first against vertical, then against the bike.
    const auto scale=clamp(F::raw(0xbf9c931c)*tuck+F::raw(0x3fa2f983),five_cm,F::raw(0x3fa2f983));
    auto side=clamp(angle_setting(form,6)*roll*scale,-forty,forty);
    const auto delta=side-roll;
    if(sixty<delta)side=roll+sixty;
    else if(delta<-sixty)side=roll-sixty;
    auto twist=angle_setting(form,11)*roll*scale;
    if(in.raised && ee::abs(twist)<twenty_five)twist=twenty_five;
    if(in.steep_bank) {
        side=F{}<roll?ee::max(side,twenty_five):ee::min(side,-twenty_five);
        twist=F{}<roll?-twenty_five:twenty_five;
    }
    fall::TorsoLeanInput target;
    target.lean_drive=fall::drive_400(side,lean.lean);
    target.lean_alt_drive=fall::drive_400(side,lean.lean_alt);
    target.twist_drive=fall::drive_400(twist,lean.twist);
    target.head_level_scale=length_setting(form,3);
    target.pitch_angle=pitch;
    target.roll_angle=roll;
    target.previous_pitch=in.previous.x;
    target.previous_roll=in.previous.z;
    target.near_bank_limit=in.steep_bank;
    target.mode=mode;

    // 3B76CC..3B7B50. A boot swinging back to its peg changes the
    // first pitch goal only. The alternate springs are used on carry ticks.
    const bool fold=in.tucked || in.steep_pitch || in.steep_bank;
    auto base=in.base;
    if(!fold) {
        const auto w=clamp(ee::abs(in.followed/hang),F{},one);
        const auto bend=in.standing?(F::raw(0xbe8e38e3)<in.speed?five:twenty):
            angle_setting(form,7)*w+angle_setting(form,9)*(one-w);
        pitch_alt_goal=fifty*tuck+bend*(one-tuck);
        if(in.standing)base.y=base.y+F::raw(0xbd0f5c28);
    } else {
        pitch_alt_goal=in.steep_bank?five:fifty;
        if(in.steep_bank){target.stiffness=f(400);target.damping=f(20);}
        base.z=base.z+five_cm;
    }
    pitch_goal=pitch_alt_goal+(in.swing?F::raw(0x3d32b8c1):F{});
    target.pitch_goal=pitch_goal;
    target.pitch_alt_goal=pitch_alt_goal;
    const auto k=fold?f(25):F::raw(0x43992000),d=fold?f(10):f(35);
    follow(r[0x2c/4],saddle_velocity.x,base.x,k,d);
    follow(r[0x30/4],saddle_velocity.y,base.y,k,d);
    follow(r[0x34/4],saddle_velocity.z,base.z,k,d);

    // 3B7B50..3B7D58. Head pitch follows only the excess above 20 degrees.
    head_goal=mode==3?-five:angle_setting(form,5);
    if(in.steep_pitch)head_goal=thirty;
    else if(in.steep_bank)head_goal=twenty_five;
    else if(twenty<pitch)head_goal=ee::min(twenty,head_goal+(pitch-twenty)*f(.75f));
    else if(pitch<-twenty)head_goal=ee::max(F::raw(0xbe32b8c1),head_goal+(pitch+twenty)*f(.75f));
    const bool fast=!fold && in.braking;
    follow(tuck,tuck_rate,fold?one:F{},fast?f(256):f(144),fast?f(32):f(24));
    if(one<tuck || tuck<F{}) {tuck=clamp(tuck,F{},one);tuck_rate={};}

    follow(r[0xb0/4],hip_yaw_rate,in.hip_turn,f(400),f(40));
    const auto bank=pelvis_angle(hang);
    follow(r[0xb4/4],hip_roll_rate,in.shift*bank,f(400),f(40));
    if(in.placed)r[0xa0/4]=head_goal;
    else follow(r[0xa0/4],head_rate,head_goal,f(16),f(8));
    const auto out=fall::torso_lean(lean,target);
    r[0xa4/4]=out.lean;
    r[0xa8/4]=out.pitch;
    r[0xac/4]=out.twist;
    r[0xbc/4]=out.head_level;
}

} // namespace tt::riding
