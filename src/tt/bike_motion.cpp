// The TT motorcycle input, steering and balance phases. See the race
// specification for the different times at which these read tire loads.
#include "tt/bike_motion.h"

#include "base/ee_math.h"
#include "gt4r/race/posture_math.h"

namespace tt::motion {
namespace {
namespace ee = gt3r::ee;
constexpr F zero{}, one = F::raw(0x3f800000), half = F::raw(0x3f000000);
constexpr F ten_kmh = F::raw(0x4031c71b), per_ten_kmh = F::raw(0x3eb851ed);
constexpr F pi = F::raw(0x40490fda), right_angle = F::raw(0x3fc90fda);
constexpr F tick = F::raw(0x3c888888);
constexpr F small_angle = F::raw(0x3f060a90), max_angle = F::raw(0x3f860a90);

F limit(F value, F low, F high) { return value > high ? high : value < low ? low : value; }
F bound(F value, F max) { return limit(value, -max, max); }
bool toward(F difference, F speed) {
    return (difference > zero && speed > zero) || (difference < zero && speed < zero);
}

// 2EA3D8, bike call with zero reference, row 0 and column 0.
Steering direct(const Input& b, int request) {
    auto [s,p,hit,g,t,base] = b;
    const F goal = (p(0x58)*ee::int_to_f(request))*F::raw(0x39800000);
    const F x = s(0x488), v = s(0x4a4), dt = s(0x468);
    F a = (goal-x)*t(0) - v*t(0x18);
    u32 row = 0;
    if (toward(goal-x, -x)) {
        if (t(0x10) != zero) {
            a = a + (zero-x)*t(0x10);
            row = 0x20;
        } else {
            a = a - x*t(8);
            row = 0x10;
        }
    }
    F max = t(0x20+row);
    if (t.word(0x50) && s(0x55c) > t(0x58)) {
        const F high = t(0x68+row);
        if (s(0x55c) >= t(0x60)) max = high;
        else max = max + ((high-max)*(s(0x55c)-t(0x58)))/(t(0x60)-t(0x58));
    }
    F rate = bound(v+a*dt, max);
    F command = x+rate*dt;
    if ((x <= goal && goal <= command) || (goal <= x && command <= goal)) {
        command = goal;
        rate = zero;
    }
    return {command, rate, zero, s(0x4b8), s(0x4bc), rate};
}

// 2FDD60, 2FDE48. Only the animation follower gets the hit bias here.
void shift(const Input& b, F demand, F bank, Roll& out) {
    const auto& [s,p,h,g,t,base] = b;
    const F dt = s(0x468), x = out.follower, v = out.velocity;
    const F blend = g(0x3204);
    F goal = blend*s(0x6a4)+(one-blend)*demand;
    out.collision = 0;
    if (b.flag(2)) {
        goal = goal*half;
    } else if ((h.byte(0x1e)==3 || h.byte(0x1e)==4) && s(0x55c)-h(0x28) >= g(0x334c)) {
        if (h.byte(0x1f)==1) {
            goal = ee::min(one,goal+g(0x3348));
            out.collision = -1;
        } else if (h.byte(0x1f)==2) {
            goal = ee::max(-one,goal-g(0x3348));
            out.collision = 1;
        }
    }
    F a = (goal-x)*g(0x3208)-v*g(0x320c);
    if (toward(goal-x,-x) && ee::abs(bank)<g(0x3214)) a = a-v*g(0x3218);
    out.velocity = bound(v+a*dt, g(0x3210));
    out.follower = x+out.velocity*dt;
    if ((x<goal && goal<out.follower) || (out.follower<goal && goal<x)) {
        out.follower=goal;
        out.velocity=zero;
    }
}
} // namespace

bool Input::alternate() const {
    return state.byte(0x486)==1 || state.byte(0x486)==2 || state.byte(0x487)!=0;
}

// 2FEB48. Nonpositive products force row zero regardless of the selector.
F projection(const Input& b) {
    const auto& s = b.state;
    const F k = b.params(0x104c), cos_bank = s(0x6a8);
    const auto mode = s(0x488)*(s(0x58c)-s(0x598))>zero ? b.tuning.word(0x327c) : 0;
    if (mode==0) return k*(F(3)-(cos_bank+cos_bank));
    return mode==1 ? k*cos_bank : one;
}

// 2EB130. The stick argument is the negative of the signed request.
Steering handlebar(const Input& b, F stick, bool skip_damping) {
    const auto& [s,p,hit,g,t,base] = b;
    const auto w = [&](u32 off){ return s(0x60+off); };
    const F cmd=s(0x488), dt=s(0x468), rate=s(0x4a0), speed=s(0x55c);
    F sn,cs;
    ee::sincos(cmd,sn,cs);
    const F rake=p(0x104c), bank=s(0x6a8), arm=cs*rake, peak=w(0x4c);
    const F band=b.flag(4) ? p(0x58) : g(0x3200);
    const F trail=p.byte(0x252)==7 ? g(0x332c) : g(0x31ec);
    F a = zero-(((p(0x1140)*g(0x31e8))*ee::sin(s(0x58c)))*arm);
    a = a-(((w(0x68)*trail)*bank)*arm);
    a = a-(((bound(s(0x584),peak)*sn)*g(0x3330))*rake);
    a = (a+(((-g(0x31fc)*(rate*rake))*peak)*bank)*rake)*p(0x1144);
    F center;
    if (!b.flag(4)) {
        F drift=w(0x30);
        if (drift>right_angle) drift=drift-pi;
        else if (drift < -right_angle) drift=drift+pi;
        if (speed <= ten_kmh) drift=zero;
        else if (speed < F::raw(0x40b1c71b)) drift=drift*((speed-ten_kmh)*per_ten_kmh);
        const F correction=stick-(speed*s(0x59c))/F::raw(0x411ccccc);
        center=bound(-g(0x3298)*correction+drift/projection(b),p(0x58)-band);
        const F difference=center-cmd;
        const u32 which=toward(difference,rate) ? 4 : 0;
        if (!g.byte(0x3317) || w(0x48)==zero)
            a=a+difference*g((b.alternate() ? 0x33b8 : 0x3280)+which);
        if (!skip_damping) a=a-rate*g(0x3288+which);
    }
    a=a-(((s(0x5a4)*((w(0x20)/p(0x2d0))*arm))*g(0x31f0))*p(0x1144));
    F next=bound(rate+a*dt,g(0x3294));
    const F reference=g.word(0x3260) ? next : rate;
    next=next-(reference*g(0x3290))*dt;
    const bool reversed=reference*next<zero;
    if (reversed) next=next*limit(-reference/(next-reference),zero,one);
    const F low=center-band, high=center+band;
    const F angle=cmd+next*dt;
    if (reversed || angle<low || angle>high) next=zero;
    return {limit(angle,low,high), next, s(0x6a4), low, high, s(0x4a4)};
}

// 2EAFE8. The lean follower and the physical handlebar have separate inputs.
Steering steer(const Input& b, int raw) {
    if (b.flag(1)) return direct(b,raw);
    const auto& s = b.state;
    const F stick=-ee::int_to_f(raw)*F::raw(0x39800000);
    Steering result=handlebar(b,stick);
    const F previous=result.request;
    result.request=-stick;
    if (ee::abs(s(0x58c)-s(0x598)) < b.tuning(0x335c)) {
        const F step=b.tuning(0x3358)*s(0x468);
        result.request=limit(result.request,previous-step,previous+step);
        if (previous == -stick) result.request=previous;
    }
    return result;
}

// 2EE658, 2E55F0. Visual steering and lateral displacement.
Filter bars(const Input& b) {
    const auto& s=b.state;
    const F target=s(0x488), k=b.tuning(0x3340);
    if (k==zero) return {target,zero,zero};
    const F a=k*(target-s(0x680))-b.tuning(0x3344)*s(0x684);
    F v=s(0x684)+a*tick;
    F x=s(0x680)+v*tick;
    if (toward(x-target,v)) {
        x=target;
        v=zero;
    }
    return {x,v,a};
}
F weight_position(F follower) { return limit(half-follower*half,zero,one); }

// 2FDF60 and 3136C8. During a fall the actuator and animation follower
// are bypassed, but the stored moment can still accelerate the roll.
Roll balance(const Input& b) {
    const auto& [s,p,h,g,t,base] = b;
    const F dt=s(0x468), moment=s(0x6bc);
    Roll out{s(0x58c),s(0x5a4),s(0x678),s(0x67c),int(gt3r::s8(s.byte(0x6cb)))};
    F torque;
    if (!b.flag(4)) {
        const F bank=out.angle-s(0x598), speed=s(0x55c), request=s(0x6a4);
        const bool slow=speed>zero && speed<ten_kmh, alt=b.alternate();
        F tangent=request*p(0x1138);
        if (slow) tangent=tangent*(speed*per_ten_kmh);
        const F target=b.flag(1) ? zero : -gt4r::race::posture::atan2(tangent,one);
        const F cap=g(alt?0x3388:0x3384);
        F load=moment/g(0x3230);
        F error=(limit(target,-cap-s(0x598),cap-s(0x598))-bank)*(alt?g(0x337c):s(0x6c0));
        F rate=((alt?g(0x3380):s(0x6c4))*out.rate)*F::raw(0x3e22f984);
        if (!b.flag(1)) {
            const u32 row=alt?0x338c:s.byte(0x6b8)?0x3398:0x3240;
            if ((slow && !alt && ee::abs(bank)>small_angle) ||
                ee::abs(gt4r::race::posture::atan2(s(0x560),speed))>g(row)) {
                load=load*g(row+4);
                error=error*g(row+8);
                rate=zero;
                out.reduced=true;
            }
        }
        const F q=bound((load-error)+rate,one);
        F drive=q;
        if (s.byte(0x648)) drive=q*g(alt?0x33a8:0x33a4)+request*F::raw(0x3e4ccccc);
        if (b.flag(2)) drive=drive*F::raw(0x3f4ccccc);
        torque=-(drive*g(0x3230));
        shift(b,q,bank,out);
    }
    out.rate=bound(out.rate+((p(0x130)+p(0x134))*(moment+torque))*dt,F::raw(0x41490fda));
    out.angle=out.angle+out.rate*dt;
    if (!g.word(0x2d1c) && ee::abs(out.angle)>max_angle) {
        out.angle=bound(out.angle,max_angle);
        out.rate=zero;
    }
    return out;
}
} // namespace tt::motion
