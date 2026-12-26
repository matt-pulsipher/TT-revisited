#include "tt/rider_lean.h"

#include "base/ee_math.h"

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
constexpr F kZero{};
constexpr F kThird = F::raw(0x3eaaaaab);       // 1/3
constexpr F kFiveDeg = F::raw(0x3db2b8c1);     // 0.0872665 = 5 deg
constexpr F kMinusFiveDeg = F::raw(0xbdb2b8c0); // -5 deg, one ulp short of -kFiveDeg (3B9918)
constexpr F kTenDeg = F::raw(0x3e32b8c1);
constexpr F kMinusTenDeg = F::raw(0xbe32b8c1);
constexpr F kThirtyDeg = F::raw(0x3f060a90);
constexpr F kMinusThirtyDeg = F::raw(0xbf060a90);
constexpr F kFiftyDeg = F::raw(0x3f5f66f1);
constexpr F kRate = F::raw(0x3f860a90);        // 60 deg/s
constexpr F kRate2 = F::raw(0x3f8c5e1e);       // 1.0966227 ~ kRate^2
constexpr F k400 = F::raw(0x43c80000);
constexpr F k256 = F::raw(0x43800000);
constexpr F k40 = F::raw(0x42200000);
constexpr F k32 = F::raw(0x42000000);
constexpr F k25 = F::raw(0x41c80000);
constexpr F k10 = F::raw(0x41200000);

// The tail every follower in this block shares: acc -= v*d, then v and x
// semi-implicitly. acc is the stack slot after its stiffness term.
void settle(F acc, F& v, F& x, F d, F dt) {
    acc = acc - (v * d);
    v = v + (acc * dt);
    x = x + (v * dt);
}
} // namespace

F drive_400(F goal, F x) { return kZero + ((goal - x) * k400); }

F head_level_goal(F roll_angle, F scale) { return (-roll_angle) * scale; }

F roll_limit(F roll_angle) {
    const F a = (kThird * ee::abs(roll_angle)) + kMinusFiveDeg; // 3B9964..3B997C
    return ee::min(ee::max(a, kZero), kFiveDeg);                 // max.s f0,f0,f4 ; min.s f5,f0,f5
}

F pitch_goal_limit(F goal) {
    if (goal < kZero) return kZero;            // 3B972C / 3B9A0C: +0 from f20 / f0
    return (kFiftyDeg < goal) ? kFiftyDeg : goal; // 3B974C / 3B9A24
}

TorsoLeanResult torso_lean(TorsoLean& s, const TorsoLeanInput& in) {
    TorsoLeanResult r;
    const F dt = in.step;

    // 3B953C..3B9624: finish lean (J+23C/240), lean_alt (J+24C/250) and twist
    // (R+AC/J+1FC) at d = 40. Their 400 terms were added at 3B7668..3B76D0.
    settle(in.lean_drive, s.lean_velocity, s.lean, k40, dt);
    settle(in.lean_alt_drive, s.lean_alt_velocity, s.lean_alt, k40, dt);
    settle(in.twist_drive, s.twist_velocity, s.twist, k40, dt);

    // 3B9620..3B9724: head level R+BC / J+18C at 400/40 toward the limited goal.
    // The new velocity is held to 60 deg/s before the position moves.
    const F goal = head_level_goal(in.roll_angle, in.head_level_scale);
    r.head_level_goal = goal;
    {
        const F g = ee::min(ee::max(goal, kMinusThirtyDeg), kThirtyDeg);
        F acc = kZero + ((g - s.head_level) * k400);
        acc = acc - (s.head_level_velocity * k40);
        F v = s.head_level_velocity + (acc * dt);
        if (kRate2 < v * v) v = (kZero < v) ? kRate : -kRate; // 3B96D8..3B96F8
        s.head_level_velocity = v;
        s.head_level = s.head_level + (s.head_level_velocity * dt);
    }

    // 3B9720..3B97E4: forward pitch J+218 / J+21C toward J+220 within [0, 50 deg].
    {
        const F g = pitch_goal_limit(in.pitch_goal);
        const F acc = kZero + ((g - s.pitch) * in.stiffness); // sp+6D0 is 0 from 3B3EA0
        settle(acc, s.pitch_velocity, s.pitch, in.damping, dt);
        if (in.near_bank_limit && s.pitch < kZero) s.pitch_velocity = kZero; // 3B97C4..3B97E4
    }

    // 3B97E8..3B98C8: the pitch transient J+224 takes this tick's pitch change,
    // then decays toward 0 at 25/10 and is held within +-10 deg.
    s.pitch_transient = s.pitch_transient + (in.pitch_angle - in.previous_pitch);
    settle(kZero + ((kZero - s.pitch_transient) * k25), s.pitch_transient_velocity, s.pitch_transient, k10, dt);
    if (kTenDeg < s.pitch_transient) s.pitch_transient = kTenDeg;
    else if (s.pitch_transient < kMinusTenDeg) s.pitch_transient = kMinusTenDeg;

    // 3B98CC..3B99F8: the roll transient J+244 takes the roll change, decays at
    // 256/32 and is held within +-roll_limit. With a limit of +0 the lower
    // bound is -0 (neg.s at 3B99E0).
    s.roll_transient = s.roll_transient + (in.roll_angle - in.previous_roll);
    const F limit = roll_limit(in.roll_angle);
    r.roll_limit = limit;
    settle(kZero + ((kZero - s.roll_transient) * k256), s.roll_transient_velocity, s.roll_transient, k32, dt);
    if (limit < s.roll_transient) s.roll_transient = limit;
    else if (s.roll_transient < -limit) s.roll_transient = -limit;

    // 3B99FC..3B9AA0: J+230 / J+234 toward J+238 within [0, 50 deg].
    {
        const F g = pitch_goal_limit(in.pitch_alt_goal);
        const F acc = kZero + ((g - s.pitch_alt) * in.stiffness); // sp+6F0 is 0 from 3B3EE0
        settle(acc, s.pitch_alt_velocity, s.pitch_alt, in.damping, dt);
    }

    // 3B9AA4..3B9B50: the record angles.
    if (in.mode != 3) r.pitch = ee::min(ee::max(kZero, kFiftyDeg), s.pitch + s.pitch_transient);
    else r.pitch = kFiveDeg;
    r.lean = s.lean + s.roll_transient;
    r.twist = s.twist;
    r.head_level = s.head_level;
    return r;
}
} // namespace tt::fall
