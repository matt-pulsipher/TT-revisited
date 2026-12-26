// TT US production drivetrains. All 132 stock setups are layout 0
// (rear drive), independent front and locked rear. 124 use a stepped
// transmission. The other eight add kind 7 in the shared GT4 paths.
#include "tt/bike_drive.h"

#include "tt/bike_tire.h"
#include "gt4r/sim/rules_drive.h"

namespace tt::motion {
namespace {
namespace rules=gt4r::sim::rules;
namespace ex=gt3r::sim::exact;
namespace ee=gt3r::ee;
constexpr F zero{},one=F::raw(0x3f800000);
constexpr F kmh=F::raw(0x3e8e38e3);

struct Drive {
    ex::Car c{};
    rules::DriveExtra x{};
    rules::WheelLayout layout{};
    explicit Drive(const Input& b) {
        const auto s=b.state,p=b.params;
        const u8 kind=p.byte(0x252);
        if ((kind!=0 && kind!=7) || p.byte(0x240) || p.byte(0x241) || p.byte(0x243)!=1 ||
            p.byte(0x250)!=0 || p.byte(0x251)!=1 || p(0x23c)!=zero)
            throw gt3r::FormatError("Expected stock TT driveline");
        layout.count=layout.groups=2;
        layout.kind=1;
        layout.axle_wheels=layout.group_wheels={1,1};
        layout.axle={0,1};
        layout.side={2,2};
        layout.fore_aft={8,0xf8};
        layout.group_first=layout.group_axle={0,1};
        layout.partner={127,127};
        c.dt=s(0x468);
        c.speed=s(0x55c);
        c.omega=s(0x51c);
        c.gear=s.byte(0x540);
        c.clutch=s.byte(0x542);
        c.rpm=s.half(0x51a);
        c.rev_limiter=s.byte(0x541);
        c.torque_wot=s(0x508);
        c.torque_friction=s(0x50c);
        c.turbo_load=s(0x510);
        c.turbo_load_prev=s(0x520);
        c.turbo_spool=s.byte(0x622);
        c.dist_total=s(0x5ec);
        c.hold=s.half(0x4da);
        c.race_hold=s.byte(0x4dc);
        c.driver_kind=s.byte(0x487);
        c.control=s.byte(0x486);
        c.pedal_style=s.byte(0x462);
        c.shift_lockout=s.byte(0x546);
        c.clutch_engine=s(0x52c);
        c.clutch_wheel=s(0x530);
        c.clutch_req=s(0x534);
        c.throttle=c.gear?s(0x4b4):zero;
        c.brake_pedal=b.rear_pedal();
        // 2F63F0 skips the four-wheel handbrake test. 2E9F78
        // already supplied the selected motorcycle brake channel.
        c.handbrake=zero;
        if (c.gear>=10) throw gt3r::FormatError("Invalid TT gear");
        x.e.rev_limit=p.half(0x20c);
        x.e.idle=p.half(0x20e);
        x.e.power_cap_on=p.byte(0x21b);
        x.e.power_cap=p(0x21c);
        x.e.power_cap_soft=p(0x220);
        x.marks[0]=s.byte(0x6cc);
        x.ratio_word=s(0x538);
        // For the engine-speed reader 39F080, 7 acts like 1. The
        // torque path at 316058 is different and is handled below.
        x.d.kind=kind==7?1:0;
        x.d.driven_axle=1;
        x.d.inv_engine_inertia=p(0x308);
        x.d.ratio[c.gear]=p(0x280+4*c.gear);
        for (unsigned i=0;i<2;++i) {
            c.axle_speed[i]=s(0x54c+4*i);
            c.w[i].rim_speed=wheel(b,i)(0x20);
            x.d.tire_radius[i]=p(0x2d0+4*i);
        }
        auto& f=x.fuel;
        f.used=s(0x4e0);
        f.economy_used=s(0x4e4);
        f.economy_distance=s(0x4e8);
        f.economy_count=s.byte(0x4dd);
        f.economy=s.half(0x4de);
        f.capacity=s(0x4ec);
        f.fuel=s(0x4f0);
        f.nitrous_power=s(0x4fc);
        f.nitrous_left=s(0x500);
        f.nitrous_steps=s.byte(0x504);
        f.rate=p(0x1098);
        f.nitrous_share=p(0x1120);
    }
    Engine engine() const {
        const auto& f=x.fuel;
        return {c.omega,c.turbo_load,c.turbo_load_prev,f.used,f.economy_used,f.economy_distance,f.fuel,
                f.nitrous_power,f.nitrous_left,c.rev_limiter,c.turbo_spool,f.nitrous_steps,f.economy_count,f.economy};
    }
};
} // namespace

// 2F57B8. Only a type-7 transmission scales the launch threshold.
// This phase precedes 2F9150's special case for zero gear.
Engagement engage(const Input& b) {
    Drive d(b);
    auto& c=d.c;
    c.throttle=b.state(0x4b4);
    auto launch=gt3r::read_le<gt3r::u16>(b.params.data,0x26c);
    if (b.params.byte(0x252)==7)
        launch=gt3r::u16(ee::to_int(ee::int_to_f(launch)*b.state(0x538)));
    d.x.d.launch_rpm=launch;
    rules::brakes_and_clutch(c,d.x,d.layout);
    return {c.throttle,c.clutch_engine,c.clutch_wheel,c.clutch_req,c.clutch};
}

// 315A70. Separate the two reaction channels from the unscaled
// longitudinal forces. 315B38 has no opposite wheel to redistribute to.
F wheel_torque(const Input& b,unsigned i) {
    const auto w=wheel(b,i);
    const F t=-b.params(0x2d0+4*i)*(w(0x7c)+w(0x80));
    return w(0x20)>zero?t-w(0x78):w(0x20)<zero?t+w(0x78):t;
}

F rim_speed(const Input& b,unsigned i) {
    const auto w=wheel(b,i);
    if (i) return b.params(0x2d4)*b.state(0x550);
    const F current=w(0x20);
    const F next=current+(w(0x84)*b.params(0x2f4))*b.state(0x468);
    if (w(0x78)!=zero && (current==zero || (current>zero?next<zero:next>zero))) return zero;
    return next;
}

// 306CC8 takes the signed clutch torque before the final reduction.
// The wheel torque used the *incoming* ratio. The reflected inertia
// and the subsequent locked engine-speed reader see the new one.
F cvt(const Input& b,F omega,F clutch_torque) {
    const auto p=b.params,s=b.state;
    const F old=s(0x538),lo=p(0x280+4*p.byte(0x242));
    const F extra=clutch_torque>zero?ee::min(p(0x2a0),clutch_torque*p(0x2a4))*p(0x29c):zero;
    const F change=(((-p(0x2cc)*omega)+p(0x2c8)*(one-old))+p(0x2c4))+extra;
    const F next=old+change*s(0x468);
    return next>one?one:next<lo?lo:next;
}

// 316058. Single driven wheel reduction of the general axle solver.
Transmission axle_step(const Input& b) {
    Drive d(b);
    auto& c=d.c;
    const auto s=b.state,p=b.params,rear=wheel(b,1);
    const bool scooter=p.byte(0x252)==7;
    F tc{};
    if (c.clutch) {
        F te=rules::engine_torque(c,d.x,c.throttle);
        if (scooter) te=s(0x538)*te;
        if (c.clutch==1) tc=te;
        else {
            if (c.clutch==3) tc=p(0x2f0);
            else {
                tc=c.torque_wot*F::raw(0x3d4ccccc);
                if (te>zero) {
                    const F diff=ee::abs(c.clutch_engine-c.clutch_wheel);
                    const F gain=ee::max(zero,diff-F::raw(0x42517082))/F::raw(0x44517082)+one;
                    tc+=ee::min(gain,F(1.125f))*te;
                }
            }
            if (c.clutch_engine<c.clutch_wheel) tc=-tc;
            c.omega+=((te-tc)*p(0x308))*c.dt;
        }
    }
    rules::fuel_economy(c,d.x.fuel,b.tuning.word(0x65e0));
    const F factor=scooter?cvt(b,c.omega,tc):s(0x538);
    const F ratio=d.x.d.ratio[c.gear];
    F reflected{};
    if (c.clutch==1) {
        reflected=p(0x24c)*ratio;
        if (!c.gear) reflected=-reflected;
        if (scooter) reflected*=factor;
    }
    const F torque=tc*ratio,inertia=p(0x300)+reflected;
    const F dt=c.dt,prev=s(0x550);
    const F delta=inertia==zero?zero:((torque+(zero+rear(0x84)))/inertia)*dt;
    F next=prev+delta;
    if (rear(0x78)!=zero && (next*prev<zero || prev==zero)) next=zero;
    return {d.engine(),factor,tc<zero?-tc:tc,zero,torque,s(0x54c),next,rear.byte(0x46)|(c.clutch?8:0)};
}

Rotation engine_speed(const Input& b) {
    Drive d(b);
    rules::DriveTables settings{};
    settings.online_test=true;
    rules::engine_speed(d.c,d.x,d.layout,&settings);
    const auto& c=d.c;
    return {d.engine(),c.axle_speed,{c.w[0].rim_speed,c.w[1].rim_speed},c.clutch,c.shift_lockout,d.x.marks[0],c.rpm};
}

// 314F38 checks fall state before delegating to the online test's
// selectors, including the held-button and traction vetoes.
Shift shift(const Input& b) {
    Drive d(b);
    const auto s=b.state,p=b.params,g=b.tuning;
    auto& c=d.c;
    auto& x=d.x;
    if (!b.flag(4)) {
        x.d.gears=p.byte(0x242);
        if (!x.d.gears || x.d.gears>=10) throw gt3r::FormatError("Invalid TT gearbox");
        for (int i=0;i<8;++i) x.d.down_rpm[i]=p.half(0x270+2*i);
        for (int i=1;i<=x.d.gears;++i) x.d.gear_speed[i]=p(0x2a8+4*i);
        x.d.up_rpm=p.half(0x26e);
        x.shift_factor=b.hit.byte(0x83-0x14);
        c.throttle=s(0x4b4);
        c.throttle_pedal=s(0x4a8);
        c.brake_pedal=s(0x4ac);
        c.reverse_req=gt3r::s8(s.byte(0x482));
        c.shift_req=gt3r::s8(s.byte(0x483));
        rules::TireExtra tires{};
        const auto w=wheel(b,1);
        c.w[1].load=w(0x48);
        c.w[1].slip_ratio=w(0x38);
        c.w[1].slip_gain=w(0x3c);
        tires.tire[0].slip_drive=p(tire_base(b,1)+0x164);
        rules::DriveTables t{};
        t.online_test=true;
        t.gears.mode=g.byte(0x49a8);
        t.gears.down_throttle=g.byte(0x49a9);
        t.gears.down_lift=g.byte(0x49aa);
        t.gears.down_brake=g.byte(0x49ab);
        rules::gear_step(c,x,d.layout,tires,t);
    }
    return {c.gear,c.clutch,x.marks[0],c.shift_lockout};
}

int scooter_gear(const Input& b) {
    const auto s=b.state;
    if (s.half(0x4da)) return 1;
    if (s.byte(0x482)) return 0;
    const F speed=s(0x55c);
    if (speed>kmh || s(0x4b4)>zero) return s.byte(0x540)?s.byte(0x540):1;
    if (speed< -kmh) return 0;
    return s.byte(0x540);
}

Tach tachometer(const Input& b) {
    const auto s=b.state;
    const F rpm=ee::int_to_f(s.half(0x51a));
    const F v=s(0x654)+((rpm-s(0x650))*F(1000.f)-s(0x654)*F(50.f))*s(0x468);
    return {s(0x650)+v*s(0x468),v};
}
} // namespace tt::motion
