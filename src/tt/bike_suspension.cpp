// TT US, layout 1. The contact solver predicts extension first.
// The signed stop distances, unloaded spring and supported mass
// contribution are three separate quantities.
#include "tt/bike_suspension.h"

#include "base/ee_math.h"
#include "tt/bike_tire.h"

namespace tt::motion {
namespace {
namespace ee=gt3r::ee;
constexpr F zero{}, one=F::raw(0x3f800000), half=F::raw(0x3f000000), two=F::raw(0x40000000);
Record axle(const Input& b,unsigned i) {
    constexpr u32 width=0x74;
    if (i>=2 || b.params.data.size()<0x314+(i+1)*width) throw gt3r::FormatError("Missing TT axle");
    return {b.params.data.subspan(0x314+i*width,width)};
}
F clamp(F x,F bottom,F top) {return x>top?top:x<bottom?bottom:x;}

// 302998. The order reverses in the second set of four slots.
F stiffness(const Input& b,Record a,unsigned i) {
    const auto s=b.state;
    const unsigned slot=s.byte(0x460);
    unsigned order=(slot+i)&3;
    if (slot&4) order=3-order;
    if (b.params.byte(0x32)==1 && s.byte(0x6e0)>order*7) return a(0x14)*zero;
    return a(0x14);
}

// 39F758 and 39F5A8 use the original paired-wheel index even
// under the two-wheel layout. The stock bike selector is zero.
F extra(const Input& b,unsigned i,F x) {
    const auto p=b.params,g=b.tuning,a=axle(b,i/2);
    const u32 t=0x4af8+0x20*p.byte(0x10c2);
    const u8 policy=g.byte(t);
    if (!policy) return zero;
    F shift{};
    if (policy==2) {
        const F speed=b.state(0x55c), lo=g(t+0x18), hi=g(t+0x1c);
        if (speed>=hi) shift=g(t+0x14);
        else if (speed>lo) shift=(g(t+0x14)*(speed-lo))/(hi-lo);
    } else if (policy==3 && !g.byte(0x2df8+wheel(b,i).byte(0x89))) shift=g(t+0x14);
    const F gap=x-a(0);
    const F correction=gap<zero?-((gap*gap)*a(0x3c)):zero;
    const F stroke=(x-a(0x10))+shift;
    F force{};
    if (stroke<zero) {
        F response=g(t+8)/g(t+0xc);
        if (stroke> -g(t+4)) response=(response*stroke)/-g(t+4);
        force=(response*p(0x108c))*half;
    }
    return (force-a(0x14)*shift)+correction;
}
} // namespace

// 312918, 312420 and 312660. World coordinates are (X, -Z, Y)
// in the local dot products. The old wheel centre is still live.
Terrain terrain(const Input& b,bool recheck) {
    const auto p=b.params,s=b.state;
    Terrain v{};
    if (b.flag(0x20)) {
        v.alignment=one;
        v.cosine.fill(one);
        v.travel.fill(F::raw(0x40400000));
    } else {
        F a{};
        for (int k=0;k<12;k+=4) a+=s(0x54+k)*s(0x24+k);
        v.alignment=ee::max(half,a);
        for (unsigned i=0;i<2;++i) {
            const auto w=wheel(b,i), j=axle(b,i);
            const u32 n=0x73c+0x34*i;
            const F dot=(s(n)*s(0x24)-s(n+8)*s(0x28))+s(n+4)*s(0x2c);
            // The bump recheck calls 312420 directly, keeping W+C8.
            v.cosine[i]=recheck?w(0xc8):ee::max(half,dot);
            const F r=p(0x2d0+4*i), h=p(0x2e0+4*i)*half;
            const F offset=(-j(0x10)-(r-p(0x2e8+4*i)))+j(0xc);
            const F center=(s(8)+w(0x14))+s(0x2c)*offset;
            const F ground=(((w(0x8c)+w(0x90))+h*s(0x5c))+(r-h)*ee::cos(s(0x58c)))-r*s(0x2c);
            v.travel[i]=((((center-ground)*s(0x5c))/v.cosine[i]-r)+j(0xc))-offset;
        }
    }
    for (unsigned i=0;i<2;++i)
        if (v.travel[i]<axle(b,i)(4)) v.stops|=1<<i;
    return v;
}

// 311D70. The two-breakpoint setting uses different input data
// from the fitted square-root curves. Only the latter clamps speed.
F damper(const Input& b,unsigned i,F speed) {
    const auto a=axle(b,i),g=b.tuning;
    const bool push=speed<zero;
    const u32 side=push?0:0x10;
    const F x1=a(0x18+side), y1=a(0x1c+side), x2=a(0x20+side);
    if (g.byte(0x3969)) {
        if (speed==zero) return zero;
        const F x=push?-speed:speed, y2=a(0x24+side);
        if (x>=x2) return push?y2:-y2;
        if (x<=x1) return (-speed*y1)/x1;
        const F value=y1+((x-x1)*(y2-y1))/(x2-x1);
        return push?value:-value;
    }
    const F x=ee::min(one,push?-speed:speed);
    const auto curve=[&](F z){
        const F y=x2*ee::sqrt(z-x1);
        return push?y1+y:-y1-y;
    };
    F value=curve(x);
    const u32 row=0x3848+side+4*i;
    const F cut=g(row);
    if (g.word(0x3840) && x<cut) {
        const F blend=g(row+8);
        value=(one-blend)*value+blend*((curve(cut)*(x*x))/(cut*cut));
    }
    return value;
}

// 312C40 including 312010. Evaluate from the state after terrain.
Response suspension(const Input& b,unsigned i) {
    const auto w=wheel(b,i),j=axle(b,i),s=b.state,p=b.params,g=b.tuning;
    Response out{};
    const u32 n=0x73c+i*0x34;
    const F pitch=i?zero-p(0x14)*s(0x5a0):zero+p(0x10)*s(0x5a0);
    const auto velocity=[&](u32 k){return s(0x564+k)+s(0x24+k)*pitch;};
    out.normal_speed=(velocity(0)*s(n)+velocity(4)*-s(n+8))+velocity(8)*s(n+4);
    const F dt=s(0x468), goal=s(0x430+4*i), x=w(0x94), v=w(0x98);
    const F k=stiffness(b,j,i), lower=j(4), upper=s.half(0x4da)?j(0x4c):j(8);
    const F gravity=s(0x2c)*F::raw(0x411ccccc);
    F a=(w(0x9c)+w(0xa0))/j(0x40)+gravity;
    F y=x+(v+(a*half)*dt)*dt;
    if (y<goal) {
        const F u=v+a*dt;
        const F next=(-y*k+damper(b,i,v))/j(0x40)+gravity;
        a=(a+next)*half;
        y=x+(u+(a*half)*dt)*dt;
    }
    y=clamp(y,lower,upper);
    if (y<goal) {
        out.free=true;
        out.travel=y;
        out.spring=-y*k;
        // 312190 really adds dt here. Multiplication changes lift-off.
        out.speed=y==upper?zero:clamp(v+(a+dt),-one,one);
        out.damper=damper(b,i,out.speed);
    } else {
        out.travel=ee::max(goal,lower);
        const F stop=out.travel-j(0);
        out.spring=-out.travel*k;
        out.bottomed=stop<zero;
        if (out.bottomed) out.spring+=(stop*stop)*j(0x3c);
        out.speed=s(0x46c)*(goal-x);
        out.damper=damper(b,i,out.speed);
        if (out.speed<zero && out.bottomed) out.damper-=j(0x48)*ee::max(-one,out.speed);
        if (p.byte(0x10c2)) out.damper+=extra(b,i,out.travel);
        if (g.word(0x3270) && g.byte(0x397c)) {
            out.damper=out.damper/s(0x6a8);
            out.spring=out.spring/s(0x6a8);
        }
        F sum=out.spring+out.damper;
        if (g.word(0x3270) && !g.byte(0x397c)) sum*=s(0x6a8);
        out.load=sum+j(0x44);
        if (out.load<zero) {
            out.clipped=true;
            out.load=out.damper=zero;
            out.spring=-j(0x44);
        }
    }
    out.transition=w(0x48)>zero?(out.load==zero?3:1):(out.load>zero?2:0);
    F accel=s(0x584);
    if (b.flag(8) && accel<zero) accel*=g(0x3334);
    else if (b.flag(0x10) && accel>zero) accel*=g(0x3338);
    const F transfer=(p(0x38)*accel)*(two/one);
    const F base=(out.load==zero?-j(0x44):out.spring)-s(0x5c8+4*i)/one;
    out.support=i?base-transfer:base+transfer;
    return out;
}
} // namespace tt::motion
