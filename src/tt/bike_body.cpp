// 3137C0, TT layout 1. Loads change a second time after the contact
// solve. Use those new values for pitch damping and the next roll moment.
#include "tt/bike_body.h"

#include "base/ee_math.h"
#include "gt4r/race/posture_math.h"
#include "tt/bike_tire.h"
#include "tt/bike_forces.h"

namespace tt::motion {
namespace {
namespace ee=gt3r::ee;
constexpr F zero{},one=F::raw(0x3f800000),half=F::raw(0x3f000000),gravity=F::raw(0x411ccccc);
constexpr F pitch_limit=F::raw(0x3f490fd9),roll_limit=F::raw(0x3f860a90);
F bounded(F x,F limit) {return x>limit?limit:x< -limit?-limit:x;}

// 312720, 3127A0 and 313330. Front and rear schedules differ by 15.
void start_hold(const Input& b,F heading,Attitude& a) {
    const auto p=b.params,s=b.state;
    const unsigned timer=gt3r::u16(s.half(0x4da));
    if (!timer) return;
    const F distance=F::raw(0x3eeb851d)-(p(0x320)-p(0x360));
    auto minimum=[&](unsigned n) {
        F x{};
        if (n>=660 && n<720) x=(distance*ee::int_to_f(720-n))/F(60.f);
        else if (n>=60 && n<660) x=distance;
        return s(0x38)+x;
    };
    const F front=a.height+s(0x14)*p(0x10), rear=a.height-s(0x14)*p(0x14);
    const F lo0=minimum(timer),lo1=minimum(timer+15);
    if (front>=lo0 && rear>=lo1) return;
    const F f=ee::max(front,lo0),r=ee::max(rear,lo1);
    a.aligned=true;
    a.height=f*p(0x24)+r*p(0x20);
    a.pitch=gt4r::race::posture::atan2(f-r,p(0x18));
    a.roll=a.velocity[2]=a.roll_rate=a.pitch_rate=zero;
    const F step=s(0x468)*F::raw(0x3f060a90);
    const F turn=wrap(wrap(heading)-wrap(a.yaw));
    if (turn!=zero) a.yaw=turn>step?a.yaw+step:turn< -step?a.yaw-step:heading;
}

void moment(const Input& b,Attitude& a) {
    const auto p=b.params,s=b.state,g=b.tuning;
    if (b.flag(0x20)) {
        // The two side tags are 2. Both left-minus-right sums are zero.
        const F cap=F::raw(0x41490fda);
        a.roll_rate=bounded(a.roll_rate+(zero*p(0x130)+zero*p(0x134))*s(0x468),cap);
        a.roll+=a.roll_rate*s(0x468);
        if (!g.word(0x2d1c) && ee::abs(a.roll)>roll_limit) {
            a.roll=bounded(a.roll,roll_limit);
            a.roll_rate=zero;
        }
        return;
    }
    F sn,cs;
    ee::sincos(a.roll-s(0x598),sn,cs);
    F normal{},damping{},side{};
    std::array<F,2> spin;
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        const F radius=p(0x2d0+4*i),h=p(0x2e0+4*i)*half;
        const F arm=((radius-p(0x320+0x74*i))+w(0x94))-h;
        const F lever=-(arm*cs+h);
        normal+=(a.load[i]*arm)*sn;
        const F speed=i?a.roll_rate:a.roll_rate-p(0x1050)*s(0x4a0);
        damping+=(g(0x3234)*lever)*(speed*w(0x4c));
        side+=w(0xd4)*lever;
        spin[i]=(w(0x20)/radius)*ee::cos(w(0));
    }
    a.moment=((zero+normal)+damping)+side;
    a.moment+=(g(0x324c)*spin[0])*s(0x4a0);
    const F yaw=s(0x59c)*ee::cos(a.roll);
    a.moment+=(g(0x3250)*spin[0])*yaw;
    a.moment+=(g(0x3254)*spin[1])*yaw;
}

F dot(const Triple& v,const Triple& w) {
    F d{};
    for (int k=0;k<3;++k) d+=v[k]*w[k];
    return d;
}
void lift(const Input& b,Attitude& a,F transfer,const std::array<F,2>& damping) {
    const auto s=b.state,p=b.params;
    const auto& up=a.basis[2];
    const F mass=s(0x4f8),dt=s(0x468);
    const u8 mode=b.tuning.byte(0x397c);
    if (!mode) {
        F force=(zero+s(0x440))+s(0x444);
        force+=damping[0];
        force+=damping[1];
        const F accel=(force+transfer)/mass;
        a.acceleration=accel-up[2]*gravity;
        for (int k=0;k<3;++k) a.velocity[k]+=up[k]*(accel*dt);
        a.velocity[2]-=dt*gravity;
        return;
    }
    Triple force{};
    for (unsigned i=0;i<2;++i) {
        const u32 n=0x73c+0x34*i;
        const Triple normal=mode==2?Triple{s(n),-s(n+8),s(n+4)}:Triple{s(0x54),s(0x58),s(0x5c)};
        const F load=ee::max(zero,a.load[i]-p(0x358+i*0x74));
        const F value=dot(normal,up)*load;
        for (int k=0;k<3;++k) force[k]+=value*normal[k];
    }
    transfer-=s(0x5c8)+s(0x5cc);
    if (p.byte(0x10c3)==7) {
        const F threshold=F::raw(0x3dcccccc);
        const F diff=(a.height-s(0x38))-(p(0x3c)+threshold);
        if (diff<=zero) transfer-=p(0x10d0);
        else if (diff<=threshold) transfer-=p(0x10d0)*(one-diff*F(10.f));
    }
    for (int k=0;k<3;++k) {
        F accel=(force[k]+transfer*up[k])/mass;
        if (k==2) accel-=gravity;
        a.velocity[k]+=accel*dt;
        a.acceleration+=accel*up[k];
    }
}
} // namespace

// 315058 uses six separate calls, unlike 4A6328 for the lean torque.
Axes axes(F pitch,F roll,F yaw) {
    const F a=ee::sin(pitch),b=ee::cos(pitch),c=ee::sin(roll),d=ee::cos(roll),e=ee::sin(yaw),f=ee::cos(yaw);
    return {{{-e*b,f*b,a},{f*d-(e*a)*c,e*d+(f*a)*c,-b*c},{f*c+(e*a)*d,e*c-(f*a)*d,b*d}}};
}

Attitude attitude(const Input& b,F grid_heading) {
    const auto p=b.params,s=b.state,g=b.tuning;
    Attitude out{};
    out.height=s(8);
    out.pitch=s(0x588);
    out.roll=s(0x58c);
    out.yaw=s(0x590);
    out.pitch_rate=s(0x5a0);
    out.roll_rate=s(0x5a4);
    out.velocity={s(0x564),s(0x568),s(0x56c)};
    std::array<F,2> damping{},support{};
    F torque{},transfer{};
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        F& load=out.load[i];
        load=w(0x48);
        if (load!=zero) {
            const F radius=p(0x2d0+4*i), arm=p(0x10+4*i);
            const F lift=(((ee::cos(w(0))*(w(0x70)+w(0x74)))*radius)/arm)*radius;
            torque+=lift*p(0x138+4*i);
            const F delta=lift/arm;
            transfer=i?transfer+delta:transfer-delta;
            load=ee::max(zero,load+(i?zero+delta:zero-delta));
        }
        damping[i]=load==zero?zero:w(0xa0);
        support[i]=(zero+s(0x440+4*i))+damping[i];
    }
    start_hold(b,grid_heading,out);
    if (out.aligned) {
        out.basis=axes(out.pitch,out.roll,out.yaw);
        out.acceleration=(out.height-s(8))*s(0x46c);
        out.moment=s(0x6bc);
        return out;
    }
    F pitch=(support[0]*p(0x128)-support[1]*p(0x12c))+torque;
    const F error=out.pitch-s(0x594);
    if (!b.flag(4) && error*out.pitch_rate<zero &&
        ((error>zero && out.load[0]==zero && out.load[1]>zero) ||
         (error<zero && out.load[0]>zero && out.load[1]==zero))) {
        out.returning=true;
        pitch-=out.pitch_rate*g(0x3354);
    }
    const F dt=s(0x468);
    out.pitch_rate=bounded(out.pitch_rate+pitch*dt,F::raw(0x40490fda));
    out.pitch+=out.pitch_rate*dt;
    if (!g.word(0x2d1c) && ee::abs(out.pitch)>pitch_limit) {
        out.pitch=bounded(out.pitch,pitch_limit);
        out.pitch_rate=zero;
    }
    moment(b,out);
    out.basis=axes(out.pitch,out.roll,out.yaw);
    lift(b,out,transfer,damping);
    return out;
}
// 302AA0. Project each normal into the plane perpendicular to the
// unbanked road direction before interpolating the two angles.
Ground ground(const Input& b,bool snap) {
    const auto s=b.state,p=b.params;
    Ground out{};
    out.position={s(0),s(4),s(0x730)};
    out.pitch=s(0x594);
    out.bank=s(0x598);
    if (!b.tuning.word(0x2d1c) || !b.flag(0x20)) {
        const F front=wheel(b,0)(0x8c),rear=wheel(b,1)(0x8c);
        out.pitch=gt4r::race::posture::atan2(front-rear,p(0x18));
        const auto level=axes(out.pitch,zero,s(0x590));
        std::array<F,2> bank;
        for (unsigned i=0;i<2;++i) {
            const u32 n=0x73c+0x34*i;
            Triple normal{s(n),-s(n+8),s(n+4)};
            const F d=dot(normal,level[0]);
            for (int k=0;k<3;++k) normal[k]-=d*level[0][k];
            const F scale=one/ee::sqrt(dot(normal,normal));
            for (auto& x:normal) x*=scale;
            bank[i]=gt4r::race::posture::atan2(dot(normal,level[1]),one);
        }
        const F next=bank[0]+(bank[1]-bank[0])*p(0x20);
        out.bank=snap?next:(out.bank+next)*half;
        out.position[2]=front+(rear-front)*p(0x20);
    }
    out.cosine=ee::cos(s(0x58c)-out.bank);
    out.basis=axes(out.pitch,out.bank,s(0x590));
    return out;
}

// 303668 including 303110, 302EC0, 303548, 303450 and 3031D8.
Speed speeds(const Input& b) {
    const auto s=b.state,p=b.params,g=b.tuning;
    const F dt=s(0x468);
    Speed v{};
    for (u32 k=0;k<12;k+=4) {
        v.forward+=s(0x3c+k)*s(0x564+k);
        v.side+=s(0x48+k)*s(0x564+k);
    }
    if (g.word(0x3264)) v.side*=s(0x6a8);
    v.absolute=v.forward<zero?-v.forward:v.forward;
    v.peak=s.byte(0x4d2)?s(0x5e4):ee::max(s(0x5e4),v.absolute);
    const F ramp=dt*F::raw(0x42de38e2);
    v.display=s(0x5e8)<v.absolute?ee::min(s(0x5e8)+ramp,v.absolute):ee::max(s(0x5e8)-ramp,v.absolute);
    const F tick=F::raw(0x3c888888);
    v.filtered_rate=s(0x57c)+((s(0x574)-s(0x580))*F(200.f)-s(0x57c)*F(20.f))*tick;
    v.filtered=s(0x580)+v.filtered_rate*tick;
    v.distance=s(0x5ec);
    v.fraction=s(0x5f0);
    v.metres=s.word(0x5f4);
    v.mode_distance=s(0x68c);
    if (v.forward>=zero) {
        const F dx=v.forward*dt;
        const F ceiling=F::raw(0x4c989680);
        const F mixed=v.fraction+dx;
        const auto whole=ee::to_int(mixed);
        v.fraction=zero;
        if (mixed>zero) {
            v.metres+=whole;
            if (v.metres>=0x5f5e1000) v.metres=0x5f5e1000;
            else v.fraction=mixed-ee::int_to_f(whole);
        }
        v.distance+=dx;
        if (v.distance>=ceiling) v.distance-=ceiling;
        if (s.byte(0x486)==1) {
            v.mode_distance+=dx;
            if (v.mode_distance>=ceiling) v.mode_distance-=ceiling;
        }
    }
    v.wear={s(0x5f8),s(0x5fc),s(0x604)};
    if (!s.byte(0x608)) {
        const F dx=v.absolute*dt;
        const auto limits=condition_limits(g);
        const F l0=limits[3],l1=limits[7],neg=limits[5];
        v.wear[0]=ee::min(v.wear[0]+dx,l0);
        const F next=v.wear[1]+dx;
        v.wear[1]=ee::min(v.wear[1]<zero && next>=zero?-(neg*F(3.f)):next,l1);
        v.wear[2]=ee::min(v.wear[2]+dx,g(0x36a8));
    }
    const bool hold=p.byte(0x240)==3 && s(0x4b0)!=zero && ee::abs(v.forward)<F::raw(0x3e8e38e3);
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        F delta=(i?p(0x14):-p(0x10))*s(0x59c);
        if (!i && g.word(0x325c)) delta+=(s(0x4a0)*p(0x1134))*ee::cos(s(0x58c));
        if (g.word(0x3258)) delta-=(s(0x5a4)*p(0x40+4*i))*s(0x2c);
        v.lateral[i]=v.side+delta;
        v.hub[i]=v.forward+zero;
        if (g.word(0x326c)) {
            const F r=p(0x2d0+4*i),h=p(0x2e0+4*i)*half;
            v.hub[i]=(v.hub[i]*(r-h*(one-s(0x6a8))))/r;
        }
        v.angular[i]=s(0x54c+4*i);
        v.rim[i]=w(0x20);
        if (hold) continue;
        if (!w.byte(0x46)) v.rim[i]=ee::cos(w(0))*v.hub[i]-ee::sin(w(0))*v.lateral[i];
        else if (p.byte(0x250+i)) continue;
        const unsigned axle=p.byte(0x241)?p.byte(0x243):i;
        if (axle>=2) throw gt3r::FormatError("Invalid TT drive axle");
        v.angular[i]=p(0x2d8+4*axle)*((v.rim[i]+v.rim[i])*half);
    }
    return v;
}
// 2E7768 and 2E7888. No lateral pair on a TT axle.
Triple hub_offset(const Input& b,unsigned i) {
    Triple result{};
    const F arm=b.params(0x10+i*4);
    for (u32 k=0;k<3;++k) {
        const F v=b.state(0xc+4*k)*arm;
        result[k]=i?zero-v:zero+v;
    }
    return result;
}

// 2E57F0. This phase picks the origin(s) for the subsequent road
// search. Only horizontal hub offsets are refreshed here.
RoadProbe road_probe(const Input& b) {
    const auto p=b.params,s=b.state;
    RoadProbe out{};
    out.flags=s.byte(0x69d);
    out.timer=s.half(0x69e);
    bool single=false;
    if (b.tuning.word(0x2d1c)) {
        constexpr F lower=F::raw(0x3dcccccc),start=F::raw(0x3e199999);
        const F d=s(0x5c)<half?s(0x2c):(s(0x24)*s(0x54)+s(0x28)*s(0x58))+s(0x2c)*s(0x5c);
        if (!b.flag(4) && (d<lower || (d<start && (zero+wheel(b,0)(0x48))+wheel(b,1)(0x48)==zero))) {
            out.flags|=0x24;
            out.timer=b.tuning.half(0x333c);
            out.notify_player=s.byte(0x486)==2 && s.half(0x6a0);
        }
        if (out.flags&4) {
            if (out.flags&0x20) {
                if (d>half) out.flags&=~0x20;
            } else if (d<start) out.flags|=0x20;
        }
        single=(out.flags&0x20)!=0;
    }
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        auto& h=out.hub[i];
        if (single) {
            h={w(0xc),w(0x10),w(0x14)};
            out.blend[i]=w(0x40);
            out.point[i]=i?Triple{s(0x754),s(0x758),s(0x75c)}:Triple{s(0),s(8)+half,-s(4)};
        } else {
            h=hub_offset(b,i);
            h[2]=w(0x14);
            const F speed=ee::sqrt(w(0x28)*w(0x28)+w(0x2c)*w(0x2c));
            out.blend[i]=ee::min(one,speed*F::raw(0x3ca3d70b));
            const auto a=0x314+i*0x74;
            const F offset=(-p(a+0x10)-(p(0x2d0+4*i)-p(0x2e8+4*i)))+p(a+0xc);
            const auto at=[&](u32 k){return (s(4*k)+h[k])+s(0x24+4*k)*offset;};
            out.point[i]={at(0),at(2),-at(1)};
        }
    }
    return out;
}

// 2E51D0 and its tail 2EE5B8. Advance phase and keep the previous
// sample on the same turn for interpolation across a discontinuity.
OutputPose pose(const Input& b) {
    const auto s=b.state,p=b.params;
    constexpr F pi=F::raw(0x40490fda),tau=F::raw(0x40c90fda);
    OutputPose out{};
    out.angle={s(0x588),s(0x58c),s(0x590)};
    out.previous={s(0x824),s(0x828),s(0x82c)};
    out.pitch_rate=s(0x5a0);
    const bool flip=b.tuning.word(0x2d1c);
    if (flip && ee::abs(out.angle[0])>F::raw(0x3fc90fda)) {
        for (Triple* angles:{&out.angle,&out.previous}) {
            (*angles)[0]=pi-(*angles)[0];
            (*angles)[1]+=pi;
            (*angles)[2]+=pi;
        }
        out.pitch_rate=-out.pitch_rate;
    }
    auto turn=[&](int i,F limit){
        if (out.angle[i]>=limit) {
            out.angle[i]-=tau;
            out.previous[i]-=tau;
        } else if (out.angle[i]<=-limit) {
            out.angle[i]+=tau;
            out.previous[i]+=tau;
        }
    };
    turn(2,tau);
    if (flip) {
        turn(0,pi);
        turn(1,pi);
    }
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        const F step=s.byte(0x4dc)?zero:(w(0x20)*p(0x2d8+4*i))*s(0x468);
        F& angle=out.spin[i];
        F& previous=out.previous_spin[i];
        angle=w(0x24)+step;
        previous=s(0x878+4*i);
        // Damaged snapshots can be too large for a turn to change a word.
        if (ee::abs(angle)>F(65536.f)) throw gt3r::FormatError("Invalid TT wheel spin");
        while (angle>=tau) {
            angle-=tau;
            previous-=tau;
        }
        while (angle<=-tau) {
            angle+=tau;
            previous+=tau;
        }
        const F k=b.tuning(0x2e8c+i*4);
        out.feedback[i]=s(i?0x4ac:0x4b4)*k+s(0x6d8+i*4)*(one-k);
    }
    out.body={s(0)-p(0x50)*s(0xc),s(8)-p(0x50)*s(0x14),-(s(4)-p(0x50)*s(0x10))};
    out.body[0]+=p(0x54)*s(0x24);
    out.body[1]+=p(0x54)*s(0x2c);
    out.body[2]-=p(0x54)*s(0x28);
    out.road={s(0x30)-p(0x50)*s(0x3c),s(0x38)-p(0x50)*s(0x44),-(s(0x34)-p(0x50)*s(0x40))};
    out.weight=weight_position(s(0x678));
    return out;
}
} // namespace tt::motion
