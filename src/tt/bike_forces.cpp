// 2FB528 and 2F7C20. Use the pinned engine's math for common
// routines. Translate TT fields explicitly at the phase boundary.
#include "tt/bike_forces.h"

#include "tt/bike_tire.h"
#include "gt4r/race/posture_math.h"
#include "gt4r/sim/rules_drive.h"
#include "gt4r/sim/rules_chassis.h"
#include "gt4r/sim/rules_wear.h"
#include "sim/exact/tick.h"

namespace tt::motion {
namespace {
namespace rules=gt4r::sim::rules;
namespace ex=gt3r::sim::exact;
namespace ee=gt3r::ee;
constexpr F zero{},one=F::raw(0x3f800000);

// 3A0198. The draft follower caps only the end being approached.
void aero(const Input& b,Preparation& out) {
    const auto s=b.state,p=b.params,g=b.tuning;
    const F draft=s(0x5bc),speed=s(0x55c),v2=speed*speed;
    if (draft!=zero) out.draft=ee::min(one,s(0x5c0)+(draft*g(0x4ba4))*out.dt);
    else out.draft=ee::max(zero,s(0x5c0)-g(0x4ba8)*out.dt);
    const F vertical=(s(0x564)*s(0x24)+s(0x568)*s(0x28))+s(0x56c)*s(0x2c);
    const F angle=ee::abs(gt4r::race::posture::atan2(vertical,speed));
    auto scale=[&](F k){return k+(one-k)*(one-out.draft);};
    const F drag=s.byte(0x5df)==2?F(20.f):scale(g(0x4b9c));
    out.drag=p(0x10b4)*(drag*v2);
    if (!b.flag(2)) out.drag*=F(1.5f);
    if (speed>=zero) out.drag=-out.drag;
    const F start=F::raw(0x3db2b8c1),end=F::raw(0x3e32b8c1);
    F lift=scale(g(0x4ba0));
    if (angle>end) lift=zero;
    else if (angle>start) lift*=(end-angle)/start;
    lift*=v2;
    out.down_front=p(0x10b8)*lift;
    out.down_rear=p(0x10bc)*lift;
    const auto mode=p.byte(0x10c3);
    if (mode==1 || mode==2 || mode==5 || mode==6) out.down_rear+=(p(0x10d0)*lift)*s(0x5b4);
}

void engine(const Input& b,Preparation& out) {
    const auto p=b.params,s=b.state,g=b.tuning;
    const F omega=s(0x51c);
    const int count=p.half(0x140);
    if (count<=0 || count>24) throw gt3r::FormatError("Invalid TT torque curve");
    std::array<F,24> x,y;
    for (int i=0;i<count;++i) {
        x[i]=p(0x14c+4*i);
        y[i]=p(0x1ac+4*i);
    }
    ex::Car car{};
    car.x408[1]=s.byte(0x608);
    car.engine_wear=s(0x5f8);
    car.oil=s(0x5fc);
    const F condition=rules::condition_factor(car,condition_limits(g));
    out.torque=ex::lookup_bisect(gt3r::s16(count),x.data(),y.data(),omega)*condition;
    if (g.byte(0x39a4)) {
        const F end2=x[count-1]*x[count-1];
        out.friction=(p(0x210)*(omega*omega+end2*F::raw(0x3de38e38)))/end2;
    } else out.friction=p(0x210)*omega;
}

// Convert only the common fields used by the two wear phases. In
// particular, 2FABE8 treats the tread as fresh for alternate control
// and 2F7C20 skips tread accumulation for those slots.
struct WearState {
    rules::WearRules settings;
    rules::WheelLayout layout{};
    rules::WearExtra extra{};
    rules::TireExtra tires{};
    ex::Car car{};
    bool neutral=false;
    WearState(const Input& b,const Conditions& event) {
        if (event.wear.data.size()<0x6c) throw gt3r::FormatError("Missing TT wear settings");
        settings=rules::wear_rules(event.wear.data.data());
        neutral=b.alternate() && settings.tread_on;
        if (neutral) settings.tread_on=0;
        // 2F7EF0 skips the generic skid multiplier for a motorcycle.
        settings.tread_skid=zero;
        layout.kind=1;
        layout.count=2;
        layout.axle={0,1};
        extra.category=b.params.byte(0x32);
        car.x535=b.state.byte(0x4d1);
        car.dt=b.state(0x468);
        for (unsigned i=0;i<2;++i) {
            const auto w=wheel(b,i),p=b.params;
            auto& d=car.w[i];
            d.surface=w.byte(0x89);
            const u32 row=tire_base(b,i);
            tires.tire_index[i][d.surface]=u8(i);
            tires.tire[i].wear_floor=p(row+0x68);
            tires.tire[i].wear_rate=p(row+4);
            tires.width[i]=p(0x2e0+4*i);
            tires.camber_force[i]=b.state(0x450+4*i);
            d.wear=w(0xac);
            d.wear_grip=w(0x50);
            d.wear_level=gt3r::s8(w.byte(0xb1));
            d.load=w(0x48);
            d.fx_drive=w(0x70);
            d.fx_brake=w(0x74);
            d.force_a=w(0x68);
            d.slip_intensity=w(0xb4);
            d.peak_force=w(0x4c);
            car.p.wear_load_offset[i]=p(0x10d4+4*i);
            car.p.wear_load_gain[i]=p(0x10dc+4*i);
            extra.second[i]=w(0xa8);
            extra.hud[i]=w.byte(0xb0);
        }
    }
    bool grip() {
        if (neutral && !(car.x535&0x10) && !settings.second_on) {
            for (unsigned i=0;i<2;++i) car.w[i].wear_grip=ee::max(one,tires.tire[i].wear_floor);
            return true;
        }
        if (neutral && !(car.x535&0x10)) {
            // Tread still contributes an explicit factor of one *before*
            // the floor. This can change the last bit on the EE.
            const auto floors=std::array{tires.tire[0].wear_floor,tires.tire[1].wear_floor};
            for (unsigned i=0;i<2;++i) tires.tire[i].wear_floor=F::raw(0xffffffff);
            rules::wear_grip(car,extra,tires,layout,settings);
            for (unsigned i=0;i<2;++i) car.w[i].wear_grip=ee::max(floors[i],one*car.w[i].wear_grip);
            return true;
        }
        return rules::wear_grip(car,extra,tires,layout,settings);
    }
    Contact get(unsigned i) const {
        const auto& w=car.w[i];
        return {w.wear,extra.second[i],w.wear_grip,w.peak_force,{},w.wear_level,extra.hud[i],0};
    }
};
} // namespace

// 2F4E60. The live table is initialized lazily, including on a
// condition read. Preserve all scales if the first read has not run.
std::array<F,9> condition_limits(Record g) {
    std::array<F,9> a;
    if (g.byte(0x3934)) {
        for (u32 i=0;i<9;++i) a[i]=g(0x2e98+4*i);
    } else {
        const auto cap=[&](unsigned i){return ee::int_to_f(g.byte(0x3938+i)*100000);};
        const auto gain=[&](unsigned i){return ee::int_to_f(g.byte(0x3938+i))*F::raw(0x3a83126e);};
        a={-cap(0),gain(1),cap(2),cap(3)+cap(2),gain(4),-cap(5)*F(.5f),gain(6),cap(7),cap(8)};
    }
    return a;
}

F driver_factor(const Input& b,const Conditions& event,unsigned i) {
    if (!b.alternate()) return one;
    const auto surface=wheel(b,i).byte(0x89);
    const auto row=b.params.byte(0xfdc+surface);
    if (surface>=24 || row>=3) throw gt3r::FormatError("Invalid TT driver surface");
    return event.driver[row];
}

Preparation prepare(const Input& b,const Conditions& event) {
    const auto s=b.state,p=b.params;
    Preparation out{};
    out.dt=s(0x464)*F::raw(0x3c888888);
    out.frequency=F(60.f)/s(0x464);
    const F fuel=s(0x4f0)*F::raw(0x3f3d70a3);
    out.mass=p(0x48)+fuel;
    out.sprung=p(0x4c)+fuel;
    aero(b,out);
    engine(b,out);
    WearState life(b,event);
    const bool active=life.grip();
    F slope{};
    for (unsigned i=0;i<2;++i) {
        auto& t=out.tires[i];
        t=life.get(i);
        const auto w=wheel(b,i);
        const u32 r=tire_base(b,i);
        t.mode=p.byte(r+0x1da);
        t.peak=w(0x48)*curve(p,r+0x1ac,w(0x48)/p(0x2e0+4*i),b.params_base);
        if (active) t.peak*=t.grip;
        t.peak*=b.alternate()?ee::max(p(0x1014),p(0x1018)):p(0x1014+4*i);
        t.peak*=p(r+8+4*w.byte(0x89));
        t.peak*=curve(p,0x3fc+12*i,zero,b.params_base);
        t.peak*=driver_factor(b,event,i);
        const u32 n=0x73c+i*0x34;
        const F a=s(n+4);
        t.slope=(s(0xc)*(a*s(n))+s(0x10)*(a*-s(n+8)))+s(0x14)*(a*a+(-one));
        slope+=t.slope*w(0x48);
    }
    out.resistance=-((s(0x5d0)+out.drag)+slope);
    return out;
}

std::array<Contact,2> wear(const Input& b,const Conditions& event) {
    WearState life(b,event);
    rules::tire_wear(life.car,life.extra,life.tires,life.layout,life.settings,true);
    return {life.get(0),life.get(1)};
}
namespace {
// Translate the two physical wheels for the GT4 force routines.
struct Chassis {
    rules::WheelLayout layout{};
    rules::TireExtra tires{};
    rules::ChassisExtra body{};
    ex::Car c{};
    Chassis(const Input& b) {
        const auto s=b.state,p=b.params;
        layout.kind=1;
        layout.count=2;
        layout.side={2,2};
        layout.geometry=layout.axle={0,1};
        layout.fore_aft={8,0xf8};
        c.dt=s(0x468);
        c.inv_dt=s(0x46c);
        c.p.dist_front=p(0x10);
        c.p.dist_rear=p(0x14);
        c.p.inv_yaw_inertia=p(0x124);
        body.mass=s(0x4f4);
        for (unsigned i=0;i<2;++i) {
            const auto w=wheel(b,i);
            c.p.wheel_mass[i]=p(0x30c+4*i);
            auto& d=c.w[i];
            d.steer=w(0);
            d.rim_speed=w(0x20);
            d.hub_vx=w(0x28);
            d.hub_vy=w(0x2c);
            d.slip_dir=w(0x30);
            d.flags=w.byte(0x46);
            d.peak_force=w(0x4c);
            d.force_a=w(0x68);
            d.force_b=w(0x6c);
            d.fx_drive=w(0x70);
            d.fx_brake=w(0x74);
            d.surface=w.byte(0x89);
            const u32 r=tire_base(b,i);
            const u8 row=p.byte(0xfdc+24*i+d.surface);
            tires.tire_index[0][d.surface]=p.byte(0xfdc+d.surface);
            tires.tire_index[i][d.surface]=row;
            tires.tire[row].mu[d.surface]=p(r+8+4*d.surface);
            tires.tire[row].grip=p(r);
            tires.wheel_xdd[i]=w.byte(0xe5);
            tires.steer_offset[i]=w(0x1c);
            tires.camber_force[i]=s(0x450+4*i);
        }
    }
};
} // namespace

Forward forward(const Input& b) {
    const auto s=b.state;
    Chassis data(b);
    auto& c=data.c;
    c.speed=s(0x55c);
    c.a_x=s(0x570);
    c.drive_sum=s(0x584);
    c.drag=s(0x5c4);
    c.rolling=s(0x5d0);
    // 2F6B08 applies the extra term after rolling resistance.
    if (s.byte(0x540)) rules::forward_step(c,data.body,data.tires,data.layout);
    else {
        F total{};
        for (unsigned i=0;i<2;++i) total+=ee::cos(c.w[i].steer)*c.w[i].fx_drive;
        c.drive_sum=((c.drive_sum+total)+c.rolling)-(b.params(0x48)*F::raw(0x401ccccc))*s(0x4b4);
        c.rolling=zero;
        for (unsigned i=0;i<2;++i) c.w[i].fx_drive=zero;
        rules::forward_step(c,data.body,data.tires,data.layout);
    }
    return {c.drive_sum,c.a_x,c.speed};
}

Yaw yaw(const Input& b,const Conditions& event,bool airborne) {
    const auto s=b.state;
    Chassis data(b);
    auto& c=data.c;
    auto& x=data.body;
    c.yaw_accel=s(0x5a8);
    c.yaw_rate=s(0x59c);
    x.yaw_follow=s(0x658);
    x.yaw_follow_v=s(0x65c);
    rules::SlipForceGlobals g{};
    g.steer_mode=b.direct.word(0x98);
    rules::lateral_yaw(c,x,data.tires,data.layout,airborne,g,b.alternate()?&event.driver:nullptr);
    return {{x.wheel_lat[0],x.wheel_lat[1]},c.yaw_accel,c.yaw_rate,x.yaw_follow,x.yaw_follow_v,c.a_y,c.lat_g};
}

// 2F7870. Start hold and zero net load both bypass the low-speed latch.
// A normal stopped bike can still enter it in this step.
Movement move(const Input& b,bool airborne) {
    const auto s=b.state;
    Movement out{s(0x55c),s(0x560),s(0x59c),s(0x584),s(0x570),s(0x574),s(0x5ac),
                 {s(0x564),s(0x568),s(0x56c)},s.byte(0x69d)};
    if (s.half(0x4da)) {
        out.velocity[0]=out.velocity[1]=out.drive=out.yaw_rate=zero;
        return out;
    }
    if (airborne) return out;
    constexpr F slow=F::raw(0x3e8e38e3),release=F::raw(0x3f0e38e3),back=F::raw(0x3fb1c71b);
    const int kind=s.byte(0x487),source=s.byte(0x486);
    bool stopped=s.byte(0x4dc) || kind==8;
    if (!stopped && kind!=1 && kind!=2 && kind!=4 && source!=1 && source!=2 && ee::abs(out.forward)<slow)
        stopped=wheel(b,0)(0x60)==zero && wheel(b,1)(0x60)==zero &&
                (s(0x4ac)>zero || s(0x4b0)>zero || s(0x6ac)>zero);
    out.stopped=stopped;
    if (stopped) {
        out.forward=out.side=out.drive=out.yaw_rate=out.ax=out.ay=out.ratio=zero;
        out.velocity[0]=out.velocity[1]=zero;
    } else {
        const F dx=out.ax*s(0x468),dy=out.ay*s(0x468);
        if (b.tuning.word(0x3268)) {
            for (u32 k=0;k<3;++k) {
                out.velocity[k]+=dx*s(0xc+4*k);
                if (b.tuning.byte(0x397c)) out.velocity[k]+=dy*s(0x48+4*k);
            }
        } else {
            for (u32 k=0;k<2;++k) out.velocity[k]+=dx*s(0xc+4*k)+dy*s(0x18+4*k);
        }
    }
    if (!b.flag(4)) {
        if (b.flag(1)) {
            if (out.forward>release) out.flags&=~1;
        } else if (out.forward<slow && out.forward> -back && ee::abs(out.side)<release) out.flags|=1;
    }
    return out;
}
} // namespace tt::motion
