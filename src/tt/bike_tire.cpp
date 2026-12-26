// Per-wheel TT US tire phases. Inputs can change between calls. In
// particular, slip precedes roll control, camber follows it, and the
// newly queried ground load belongs to the next force step.
#include "tt/bike_tire.h"

#include "base/ee_math.h"
#include "gt4r/race/posture_math.h"

namespace tt::motion {
namespace {
namespace ee=gt3r::ee;
constexpr F zero{}, one=F::raw(0x3f800000), kmh=F::raw(0x3e8e38e3);
constexpr F pi=F::raw(0x40490fda), tau=F::raw(0x40c90fda), right_angle=F::raw(0x3fc90fda);
F bound(F v, F cap) {return v>cap?cap:v< -cap?-cap:v;}
} // namespace

F wrap(F x) {
    constexpr F wide=F::raw(0x4116cbe3);
    if (x < -wide || x>wide) return gt4r::race::posture::wrap(x,-pi);
    return x < -pi ? x+tau : x>=pi ? x-tau : x;
}

namespace {
// 2F5B78. The slower side of the contact selects a different row.
F multiplier(Record g,F forward,bool driven) {
    const u32 i=driven?1:0;
    if (!g.byte(0x391e + i)) return one;
    const F threshold=ee::int_to_f(g.byte(0x3922+i))*kmh;
    if (ee::abs(forward)>=threshold) return one;
    const F low=ee::int_to_f(g.byte(0x3920+i))*F::raw(0x3c23d70a);
    return low+((one-low)*ee::abs(forward))/threshold;
}

// 2FEFB8 and 2FF020 have separate inputs, slopes and end conditions.
F speed_weight(Record g,F speed) {
    const F x=ee::abs(speed);
    if (x<=g(0x3224)) return zero;
    if (x>=g(0x3228)) return one;
    return (x-g(0x3224))*g(0x322c);
}
F lateral_weight(Record r,F speed) {
    const F x=ee::abs(speed);
    if (x<=r(0x1d4)) return one;
    if (x>=r(0x1d8)) return r(0x1dc);
    // 2FF07C subtracts a product whose slope is negative in Free Run.
    // Keep the resulting overshoot below the upper breakpoint.
    return one-(x-r(0x1d4))*r(0x1e0);
}
} // namespace

Record wheel(const Input& b,unsigned i) {
    if (i>=2) throw gt3r::FormatError("Invalid TT wheel");
    const auto d=b.state.data;
    if (d.size()<wheel_offset(i)+0xf4) throw gt3r::FormatError("Short TT wheel");
    return {d.subspan(wheel_offset(i),0xf4)};
}

// 308058. The surface byte selects a curve set through a separate
// 24-byte map per axle. Six curve sets fit in the parameter record.
u32 tire_base(const Input& b,unsigned i) {
    const u32 tag=wheel(b,i).byte(0x89);
    if (tag>=24) throw gt3r::FormatError("Invalid TT surface tag");
    u32 row=b.params.byte(0xfdc+24*i+tag);
    if (row>=6) throw gt3r::FormatError("Invalid TT tire row");
    return 0x454+0x1ec*row;
}

// 2FD698 and 2FD760. The second curve of a pair uses the first
// curve's X brackets even when it has a separate table descriptor.
F curve(Record data,u32 table,F x,u32 base,u32 y_table) {
    const int count=data.half(table);
    if (count<=0 || size_t(count)>data.data.size()/4) throw gt3r::FormatError("Bad TT curve count");
    const auto offset=[&](u32 a) {
        const auto p=data.word(a);
        if (p<base || (p-base)%4 || p-base>data.data.size()-4*size_t(count))
            throw gt3r::FormatError("Invalid TT curve pointer");
        return p-base;
    };
    const u32 xs=offset(table+4), ys=offset((y_table?y_table:table)+8);
    const u32 last=u32(count-1)*4;
    if (x<=data(xs)) return data(ys);
    if (x>=data(xs+last)) return data(ys+last);
    u32 j=4;
    while(j<last && x>=data(xs+j)) j+=4;
    const F x0=data(xs+j-4), y0=data(ys+j-4);
    return y0+((x-x0)*(data(ys+j)-y0))/(data(xs+j)-x0);
}

// 2FB3A8, 2FB458. Use the body speed rather than the hub's forward speed.
Drift drift(const Input& b,unsigned i) {
    const F forward=b.state(0x55c), side=wheel(b,i)(0x2c);
    const F speed=ee::sqrt(side*side+forward*forward);
    const F fade=speed>=F::raw(0x4031c71b) ? one : speed<=kmh ? zero :
        (speed-kmh)*F::raw(0x3ecccccf);
    return {fade==zero?zero:gt4r::race::posture::atan2(-side,forward),fade};
}

// 2F5F98, 2F5C18. Reverse changes the sign of the scaled difference,
// and the reference speed in the ratio path follows the winning side.
Slip slip(const Input& b,unsigned i) {
    constexpr F tiny=F::raw(0x3c8e38e3);
    const auto w=wheel(b,i), p=b.params, g=b.tuning;
    const F forward=w(0x28), rim=w(0x20);
    const F road=ee::cos(w(0))*forward-ee::sin(w(0))*w(0x2c);
    const bool positive=rim>=zero;
    const bool driven=positive ? road<=rim : road>=rim;
    int sign=(positive==driven)?1:-1;
    if (p.byte(tire_base(b,i)+0x1d8)) {
        const F difference=road-rim;
        return {bound((positive?difference:-difference)*p(0x100c),one),one,driven?1:-1,sign};
    }
    const bool stalled=ee::abs(rim)<tiny;
    const bool use_rim=!stalled && driven;
    const F factor=multiplier(g,forward,use_rim);
    const F reference=use_rim?rim:road;
    F ratio;
    if (stalled) {
        sign=rim<road?-1:road<rim?1:0;
        ratio=sign?one:zero;
    } else if (use_rim || ee::abs(road)>=tiny) {
        ratio=bound(((road-rim)*factor)/reference,one);
    }
    const auto threshold=g.byte(use_rim?0x391d:0x391c);
    const F full=ee::int_to_f(threshold)*kmh;
    if (threshold && ee::abs(reference)<full) ratio=ratio*(ee::abs(reference)/full);
    return {ratio,factor,use_rim?1:-1,sign};
}

// 2F59C0, after the clutch work.
Brake brake(const Input& b,unsigned i) {
    const auto w=wheel(b,i);
    F torque=w(0x64)*b.params(0x105c+4*i);
    if (i) torque=torque+b.state(0x4b0)*b.params(0x1064);
    return {torque,(torque!=zero?2:0)|(w(0x48)==zero?1:0)};
}

// 2F6070. The rider/AI selection affects the first curve. The two
// rear-wheel modifiers only change the second, lateral allowance.
Grip grip(const Input& b,unsigned i) {
    const auto w=wheel(b,i),p=b.params,s=b.state,g=b.tuning;
    const u32 base=tire_base(b,i);
    const F r=w(0x38);
    F longitudinal=curve(p,base+0xf8,r,b.params_base);
    F allowance=curve(p,base+0xf8,r,b.params_base,base+0x170);
    const auto policy=b.flag(4)?0:g.word(b.alternate()?0x33b4:0x33b0);
    if (policy==2 || (policy && r<zero)) longitudinal=longitudinal*ee::cos(s(0x58c)-s(0x598));
    if (i && s.byte(0x6b8)) {
        if (s.byte(0x6c9) && r>zero && g(0x33d4)>zero && s(0x6ac)==one)
            allowance=allowance*ee::max(zero,one-g(0x33d4)*r);
        if (s.byte(0x6ca) && r<zero && g(0x33e0)>zero && s(0x4a8)==one)
            allowance=allowance*ee::max(zero,g(0x33e0)*r+one);
    }
    return {longitudinal,allowance};
}

// 2F62C0. Keep both unscaled and scaled channels.
Longitudinal longitudinal(const Input& b,unsigned i) {
    const auto w=wheel(b,i);
    F force=w(0x54)*w(0x4c);
    if (gt3r::s8(w.byte(0x45))<0) force=-force;
    const F scaled=w(0x3c)*force;
    if (gt3r::s8(w.byte(0x44))>0)
        return {b.tuning.byte(0x391f)==2?scaled:force, zero, scaled, zero};
    return {zero,b.tuning.byte(0x391e)==2?scaled:force,zero,scaled};
}

// 2F6EF0. A zero fade clears ordinary forces and the relative angle.
// The old curve output and separate camber channel survive that early exit.
Lateral lateral(const Input& b,unsigned i) {
    const auto w=wheel(b,i),p=b.params,s=b.state,g=b.tuning;
    const u32 base=tire_base(b,i), offset=b.direct.word(0x98);
    if (w(0x60)==zero) return {zero,w(0x5c),zero,zero,s(0x450+4*i),zero};
    const F steer=offset==1?w(0)+w(0x1c):offset==2?w(0x1c):w(0);
    const F angle=wrap(wrap(w(0x28)<zero ? steer+pi : steer)-wrap(w(0x30)));
    const bool velocity=p.byte(base+0x1d9)!=0;
    const auto variant=p.byte(base+0x1da);
    F x, sign=one;
    if (velocity) {
        x=(ee::cos(steer)*w(0x2c)+ee::sin(steer)*w(0x28))*p(0x1010);
        if (x<zero) {x=-x;sign=-one;}
    } else if (angle < -right_angle) x=angle+pi;
    else if (angle<zero) {sign=-one;x=-angle;}
    else if (angle<right_angle) x=angle;
    else {sign=-one;x=pi-angle;}
    if ((velocity ? variant==0 : variant==1) && w(0x20)<zero) sign=-sign;
    const F coefficient=curve(p,base+0x6c,x,b.params_base);
    F side=sign*coefficient;
    const F rake=i ? zero : s(0x488)*(p(0x1050)*s(0x6a8));
    const F bank=(s(0x58c)-s(0x598))-rake;
    F camber=bound(bank*(g(0x321c)*F::raw(0xc2652ee2)),one);
    camber=(camber*g(0x3220))*speed_weight(g,w(0x20));
    if (w(0x2c)*camber>zero) {
        const F gain=lateral_weight(b.direct,w(0x2c));
        camber=camber*gain;
        if (g.word(0x3350)) side=side*gain;
    }
    if (!velocity) {
        camber=camber*w(0x60);
        side=side*w(0x60);
    }
    const F allowance=w(0x58), peak=w(0x4c);
    F secondary;
    if (variant==1) {
        side=bound(side,allowance);
        camber=g.word(0x3274)?bound(side+camber,allowance)-side:bound(camber,allowance);
    } else {
        secondary=curve(p,base+0xbc,x,b.params_base);
        if (!velocity) secondary=secondary*w(0x60);
        const F length=ee::sqrt(side*side+secondary*secondary);
        if (length>allowance) {
            const F factor=allowance/length;
            secondary=secondary*factor;
            side=side*factor;
        }
        secondary=secondary*peak;
    }
    return {angle,coefficient,side*peak,secondary,camber*peak,x};
}
} // namespace tt::motion
