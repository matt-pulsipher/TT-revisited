// Representative contact and sound outputs for TT motorcycles. These
// routines produce parameters for the consumers, not rendered audio.
#include "tt/bike_cues.h"

#include "tt/bike_tire.h"
#include <algorithm>
#include "gt4r/sim/rules_effects.h"
#include "gt4r/sim/rules_feel.h"
#include "gt4r/sim/rules_drive.h"

namespace tt::motion {
namespace {
namespace rules=gt4r::sim::rules;
namespace ex=gt3r::sim::exact;
namespace ee=gt3r::ee;
constexpr F zero{},one=F::raw(0x3f800000);
} // namespace

namespace {
// Adapt the three groups of four tire curves and loose-ground tail
// to the pinned builder. TT expanded the middle sound records.
rules::SlideTables generate(Record raw) {
    if (raw.data.size()<0x21e) throw gt3r::FormatError("Missing TT effects tables");
    std::array<u8,0x210> bytes{};
    std::copy_n(raw.data.begin(),0x200,bytes.begin());
    std::copy_n(raw.data.begin()+0x214,5,bytes.begin()+0x200);
    return rules::slide_tables(bytes.data());
}
} // namespace

CueSetup cue_setup(Record raw) {
    CueSetup result{};
    result.slides=generate(raw);
    // 3A5D78 orders the threshold pairs in-place before 2F3D30.
    std::array<u8,0x3e> q;
    std::copy_n(raw.data.begin()+0x1e0,q.size(),q.begin());
    auto order=[&](u32 a,u32 b){
        if (q[a]<q[b]) return;
        if (q[a]==255) q[a]=u8(q[b]-1);
        else q[b]=u8(q[a]+1);
    };
    order(0xb,0xc);
    for (u32 j:{0x10,0x20}) {
        order(j+2,j+3);
        order(j+0xa,j+0xb);
    }
    if (!q[2]) q[2]=1;
    auto u=[&](u32 offset){return ee::int_to_f(q[offset]);};
    const F ten(10),hundred(100),speed=F::raw(0x4031c71b);
    auto& v=result.sound;
    for (u32 j=0;j<2;++j) {
        const u32 a=0x10+j*0x10,k=13*j;
        const F e=u(a)/ten,f=u(a+1)/ten/hundred,h=u(a+9)/ten/hundred;
        v[k]=e*f*f;
        v[k+1]=u(a+2)*speed;
        v[k+2]=u(a+3)*speed;
        v[k+3]=ee::int_to_f(q[a+4]*100);
        v[k+4]=ee::int_to_f(q[a+5]*100);
        v[k+5]=u(a+6)/ten;
        v[k+6]=u(a+7)/hundred;
        v[k+7]=e*h*h;
        v[k+8]=u(a+10)*speed;
        v[k+9]=u(a+11)*speed;
        v[k+10]=u(a+12)/hundred;
        v[k+11]=u(a+13)/hundred;
        v[k+12]=u(a+14)/ten;
    }
    for (u32 j=0;j<3;++j) v[26+j]=u(8+j)/hundred;
    v[29]=u(11)*speed;
    v[30]=u(12)*speed;
    v[31]=u(13)/hundred;
    v[32]=u(14)/hundred;
    v[33]=u(15)/ten;
    v[34]=u(0)/hundred;
    v[35]=u(1)/hundred;
    v[36]=u(2)*F::raw(0x411ccccc);
    v[38]=u(4)/ten;
    v[37]=(u(3)/ten-v[38])/F::raw(0x4482e651);
    for (u32 j=0;j<3;++j) v[39+j]=u(0x30+j)/hundred;
    v[42]=u(0x33)/ten;
    v[43]=u(0x3a)/hundred;
    v[44]=u(0x3c)/hundred;
    v[45]=u(0x3d)/hundred;
    return result;
}

// 30E928. The test for a negative timer precedes the slot gate.
int draw_mode(const Input& b,const CueContext& x) {
    return draw_mode(b.state,b.state.byte(0x461),x.display,x.quiet);
}

int draw_mode(Record s,bool ghost,bool display,bool quiet) {
    if (s.half(0x69e)<0) return 3;
    if (!ghost) return 4;
    if (!display) return 1;
    const auto k=s.byte(0x487);
    if (s.byte(0x4dc) || quiet || s.byte(0x486)==2 || k==1 || k==6 || k==8) return 0;
    return 2;
}

// 315548. Only the front wheel has a positive fore/aft tag. The
// motorcycle uses load-scaled response and a separate hit gain.
std::array<int,2> rumble(const Input& b,const CueContext& x) {
    const auto s=b.state,p=b.params,w=wheel(b,0);
    if (b.alternate() || s.half(0x69e)>0) return {};
    const F cap=F::raw(0x3eaa7ef9);
    const F drive=ee::abs((zero+w(0x70))*((zero+w(0x38)*w(0x38))/one+F::raw(0x3dcccccc)));
    const F brake=(zero+w(0x74))/(p(0x1088)*F(5));
    const F force=ee::min(cap,drive*F::raw(0x3a2a7ef9))+ee::min(cap,brake*brake);
    const F hit=s(0x62c)>F::raw(0x3c23d70a)?s(0x62c)*F(16)+F(.25f):zero;
    F damp{},loose{};
    if (!s.byte(0x4dc)) {
        for (unsigned i=0;i<2;++i) {
            const auto t=wheel(b,i);
            if (t(0xa0)>zero && t(0x48)>zero)
                damp+=ee::min(one,t(0xa0)/(p(0x108c+4*i)*F(5)));
        }
        const auto surface=w.byte(0x89);
        if (surface==1 || surface==10 || surface==11 || surface==21)
            loose=ee::min(F(.25f),ee::abs((w(0x48)/F::raw(0x4537bfff))*(s(0x55c)*F::raw(0x3c800000))));
    }
    const F level=ee::max(ee::max(damp+loose,force),hit);
    return {x.pad.byte(0),std::min(127,ee::to_int(level*F(256)))};
}

// 30F2C0. The source tables live at 584CF0 in this build. Convert
// them through the same curve builder as GT4, preserving EE rounding.
Slide slide(const Input& b,const CueContext& x) {
    const auto s=b.state;
    rules::WheelLayout l{};
    l.count=2;
    l.kind=1;
    ex::Car c{};
    c.x408[1]=s.byte(0x608);
    c.dirt=s(0x600);
    c.dt=s(0x468);
    for (unsigned i=0;i<2;++i) {
        auto& d=c.w[i];
        const auto w=wheel(b,i);
        d.smoke_count=w.byte(0xb3);
        d.steer=w(0);
        d.load=w(0x48);
        d.surface=w.byte(0x89);
        d.hub_vx=w(0x28);
        d.hub_vy=w(0x2c);
        d.rim_speed=w(0x20);
        d.slip_ratio=w(0x38);
        d.speed_ramp=w(0x40);
        d.slip_intensity=w(0xb4);
        c.t[i].slip_angle=w(0x34);
    }
    // The standalone session caches the native conversion. The
    // instruction checker has only the source row and rebuilds it.
    if(x.slides)rules::slide_effects(c,l,*x.slides,x.course);
    else {
        if(b.tuning.data.size()<0x4f0e)throw gt3r::FormatError("Missing TT effects tables");
        rules::slide_effects(c,l,generate({b.tuning.data.subspan(0x4cf0)}),x.course);
    }
    Slide v{};
    v.dirt=c.dirt;
    for (unsigned i=0;i<2;++i) {
        const auto& w=c.w[i];
        v.tires[i]={w.smoke_count,w.slip_intensity,w.skid_pitch,w.smoke_emit};
    }
    return v;
}

// 2F4808. 30E9D8 follows and clears the tire effects on modes 0..2.
Sound sound(const Input& b,const CueContext& x) {
    rules::FeelTables settings{};
    settings.online_test=true;
    for (unsigned i=25;i<29;++i) settings.cue[i]=b.direct(0x154+4*(i-25));
    const auto s=b.state;
    ex::Car c{};
    c.p.e.idle=b.params.half(0x20e);
    c.torque_wot=s(0x508);
    c.torque_friction=s(0x50c);
    c.turbo_load=s(0x510);
    c.omega=s(0x51c);
    c.clutch=s.byte(0x542);
    c.blowoff=s(0x524);
    c.x4e4=s.byte(0x620);
    c.x4e5=s.byte(0x621);
    c.turbo_spool=s.byte(0x622);
    rules::engine_sound(c,settings,b.params.byte(0x252),draw_mode(b,x));
    return {c.x4e4,c.x4e5,c.turbo_spool,c.blowoff};
}

// 2E7068. 2FED98 selects row one for a motorcycle, independent of
// which rider is under control. Feed that row into the shared math.
View follow(const Input& b,const CueContext& x) {
    const auto s=b.state,v=x.view;
    ex::Car c{};
    c.heading=s(0x590);
    c.pitch=s(0x588);
    c.vel.x=s(0x564);
    c.vel.y=s(0x568);
    rules::ViewState view{v(0),v(4),v(8),v(12),v(16)};
    rules::FeelTables settings{};
    settings.online_test=true;
    settings.view_mode[0]=b.tuning.byte(0x4999);
    for (unsigned i=0;i<2;++i) {
        settings.view_gain[i]=x.rates(8+4*i);
        settings.view_damp[i]=x.rates(0x18+4*i);
    }
    rules::view_follow(c,view,settings);
    return {view.heading,view.heading_rate,view.heading_acc,view.pitch,view.pitch_rate,c.lag_heading_diff,c.lag_pitch_diff};
}

// 2ECA48. With smoothing off the angle goes straight to the blended
// absolute roll. A fall bypasses only the scale, keeping the spring.
Sway sway(const Input& b,const CueContext& x) {
    const auto s=b.state,g=b.tuning;
    const F t=zero+s(0x470);
    F desired=s(0x828)*t+s(0x58c)*(one-t);
    if (!g.byte(0x2e25)) return {zero,desired};
    if (!b.flag(4)) desired*=g(0x2e58);
    const F dt=F::raw(0x3c888888),prev=x.view(0x2c),rate=x.view(0x28);
    const F next=rate+(g(0x2e50)*(desired-prev)-g(0x2e54)*rate)*dt;
    return {next,prev+next*dt};
}
} // namespace tt::motion
