// Synthetic checks for the torso angle block of the primary riding producer
// (3B0F80, 3B953C..3B9B50). They test the decoded arithmetic and control flow;
// they are not a comparison against captured records.
#include "tt/rider_lean.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
using tt::fall::TorsoLean;
using tt::fall::TorsoLeanInput;
using tt::fall::TorsoLeanResult;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
bool near(F a, double b, double tolerance = 1e-5) { return std::fabs(a.value() - b) <= tolerance; }

constexpr double kDeg = 3.14159265358979 / 180;
const F kZero{};
const F kDt = F::raw(0x3c888888);
const F kFiveDeg = F::raw(0x3db2b8c1);
const F kTenDeg = F::raw(0x3e32b8c1);
const F kFiftyDeg = F::raw(0x3f5f66f1);
const F kRate = F::raw(0x3f860a90);

TorsoLeanResult run(TorsoLean& s, const TorsoLeanInput& in, int ticks) {
    TorsoLeanResult r;
    for (int i = 0; i < ticks; ++i) r = tt::fall::torso_lean(s, in);
    return r;
}

void constants() {
    // 3F8C5E1E is the square of 3F860A90 (60 deg) to within the EE product.
    check(std::fabs((kRate * kRate).value() - F::raw(0x3f8c5e1e).value()) < 1e-6, "rate bound squared");
    check(near(kFiftyDeg, 50 * kDeg, 1e-6) && near(kTenDeg, 10 * kDeg, 1e-6) && near(kRate, 60 * kDeg, 1e-6),
          "angles");
    check(tt::fall::drive_400(f(0.25f), f(0.05f)).bits == (kZero + ((f(0.25f) - f(0.05f)) * f(400))).bits,
          "drive_400 is 0 + (goal - x) * 400");
}

void at_rest_after_placement() {
    TorsoLean s;
    TorsoLeanInput in;
    const auto r = run(s, in, 30);
    check(r.lean.bits == 0 && r.pitch.bits == 0 && r.twist.bits == 0 && r.head_level.bits == 0, "rest stays at zero");
    check(s.pitch_velocity.bits == 0 && s.roll_transient.bits == 0 && s.head_level_velocity.bits == 0,
          "no motion at rest");
}

void limits() {
    using tt::fall::pitch_goal_limit;
    using tt::fall::roll_limit;
    check(pitch_goal_limit(f(-0.2f)).bits == 0, "a negative goal becomes +0");
    check(pitch_goal_limit(F::raw(0x80000000)).bits == 0x80000000, "-0 is not below 0 and passes");
    check(pitch_goal_limit(f(2)).bits == kFiftyDeg.bits && pitch_goal_limit(f(0.5f)).bits == f(0.5f).bits,
          "upper bound 50 deg");
    check(roll_limit(f(0)).bits == 0, "no roll, no room");
    check(roll_limit(f(1)).bits == kFiveDeg.bits && roll_limit(f(-1)).bits == kFiveDeg.bits, "capped at 5 deg");
    // Between 15 and 30 deg of roll the bound rises from 0 to 5 deg.
    check(near(roll_limit(f(22.5 * kDeg)), 22.5 * kDeg / 3 - 5 * kDeg, 1e-6), "ramp");
    check(tt::fall::head_level_goal(f(0.2f), f(0.5f)).bits == ((-f(0.2f)) * f(0.5f)).bits, "head goal");
}

void lean_and_twist_tail() {
    // The block only finishes these springs: acc - v*40, then v and x.
    TorsoLean s;
    s.lean = f(0.1f);
    s.lean_velocity = f(0.2f);
    s.twist = f(-0.05f);
    TorsoLeanInput in;
    in.lean_drive = tt::fall::drive_400(f(0.3f), s.lean);
    in.lean_alt_drive = tt::fall::drive_400(f(0.3f), s.lean_alt);
    in.twist_drive = tt::fall::drive_400(f(0), s.twist);
    const F acc = in.lean_drive - (f(0.2f) * f(40));
    const F v = f(0.2f) + (acc * kDt);
    const F x = f(0.1f) + (v * kDt);
    const auto r = tt::fall::torso_lean(s, in);
    check(s.lean_velocity.bits == v.bits && s.lean.bits == x.bits, "lean tail order");
    check(r.lean.bits == (x + kZero).bits, "R+A4 = J+23C + J+244");
    check(kZero < s.lean_alt && s.lean_alt < s.lean, "lean_alt starts from 0 toward the same goal");
    check(r.twist.bits == s.twist.bits && f(-0.05f) < s.twist, "twist moves toward 0");
}

void head_level() {
    // A large roll asks for more than 30 deg; the first tick hits the 60 deg/s bound.
    TorsoLean s;
    TorsoLeanInput in;
    in.roll_angle = f(-1);
    in.previous_roll = in.roll_angle;
    in.head_level_scale = f(1);
    auto r = tt::fall::torso_lean(s, in);
    check(r.head_level_goal.bits == f(1).bits, "goal is -R+28 * scale, unlimited");
    check(s.head_level_velocity.bits == kRate.bits, "velocity held at +60 deg/s");
    check(r.head_level.bits == (kZero + (kRate * kDt)).bits, "position moves after the bound");
    in.roll_angle = f(1);
    in.previous_roll = in.roll_angle;
    TorsoLean t;
    tt::fall::torso_lean(t, in);
    check(t.head_level_velocity.bits == (-kRate).bits, "velocity held at -60 deg/s");
    // Long run: settles on the +-30 deg limit.
    r = run(s, TorsoLeanInput{.head_level_scale = f(1), .roll_angle = f(-1), .previous_roll = f(-1)}, 600);
    check(near(r.head_level, 30 * kDeg, 1e-5), "settles at 30 deg");
}

void pitch() {
    TorsoLean s;
    TorsoLeanInput in;
    in.pitch_goal = f(0.3f);
    auto r = run(s, in, 600);
    check(near(s.pitch, 0.3, 1e-5) && r.pitch.bits == (s.pitch + s.pitch_transient).bits, "R+A8 follows J+220");
    in.pitch_goal = f(2);
    r = run(s, in, 600);
    check(near(s.pitch, 50 * kDeg, 1e-5) && r.pitch.bits <= kFiftyDeg.bits, "goal and output held at 50 deg");
    in.mode = 3;
    r = tt::fall::torso_lean(s, in);
    check(r.pitch.bits == kFiveDeg.bits, "mode 3 writes 5 deg");

    // Near the bank limit a pitch below 0 loses its velocity, not its position.
    TorsoLean a;
    a.pitch = f(-0.1f);
    TorsoLean b = a;
    TorsoLeanInput flat;
    flat.near_bank_limit = true;
    tt::fall::torso_lean(a, flat);
    flat.near_bank_limit = false;
    tt::fall::torso_lean(b, flat);
    check(a.pitch.bits == b.pitch.bits && a.pitch < kZero, "same position");
    check(a.pitch_velocity.bits == 0 && kZero < b.pitch_velocity, "velocity zeroed only near the bank limit");

    // J+230 follows J+238 with the same gains and no velocity rule.
    TorsoLean c;
    c.pitch_alt = f(-0.1f);
    TorsoLeanInput alt;
    alt.near_bank_limit = true;
    alt.stiffness = f(400);
    alt.damping = f(20);
    tt::fall::torso_lean(c, alt);
    check(c.pitch_alt < kZero && kZero < c.pitch_alt_velocity, "pitch_alt keeps its velocity");
}

void transients() {
    // A 0.5 rad pitch step overruns the +-10 deg hold; the velocity is kept.
    TorsoLean s;
    TorsoLeanInput in;
    in.pitch_angle = f(0.5f);
    in.previous_pitch = f(0);
    auto r = tt::fall::torso_lean(s, in);
    check(s.pitch_transient.bits == kTenDeg.bits, "pitch transient held at 10 deg");
    check(s.pitch_transient_velocity < kZero, "its velocity is not cleared");
    check(r.pitch.bits == (s.pitch + kTenDeg).bits, "R+A8 includes the transient");

    // It then decays back to 0 when the pitch stops changing.
    in.previous_pitch = in.pitch_angle;
    run(s, in, 600);
    check(near(s.pitch_transient, 0, 1e-5), "pitch transient decays");

    // With no roll the bound is +0, and a negative transient is stored as -0.
    TorsoLean t;
    TorsoLeanInput roll;
    roll.roll_angle = f(0);
    roll.previous_roll = f(0.1f);
    r = tt::fall::torso_lean(t, roll);
    check(r.roll_limit.bits == 0 && t.roll_transient.bits == 0x80000000, "-0 from neg.s of the +0 bound");
    check(kZero < t.roll_transient_velocity, "roll transient velocity kept (restoring, positive)");

    // At 45 deg of roll the bound is 5 deg; a step of 0.2 rad is held there.
    TorsoLean u;
    roll.roll_angle = f(45 * kDeg);
    roll.previous_roll = roll.roll_angle - f(0.2f);
    r = tt::fall::torso_lean(u, roll);
    check(r.roll_limit.bits == kFiveDeg.bits && u.roll_transient.bits == kFiveDeg.bits, "held at +5 deg");
    check(r.lean.bits == (u.lean + kFiveDeg).bits, "R+A4 includes the roll transient");
    roll.previous_roll = roll.roll_angle + f(0.2f);
    TorsoLean w;
    tt::fall::torso_lean(w, roll);
    check(w.roll_transient.bits == (-kFiveDeg).bits, "held at -5 deg");
}
} // namespace

int main() {
    try {
        constants();
        at_rest_after_placement();
        limits();
        lean_and_twist_tail();
        head_level();
        pitch();
        transients();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "rider lean: ok\n";
    return 0;
}
