// Synthetic checks for the seated motion record (3B0F80, 3B2D90..3B31D0),
// the producer of J+6C (velocity) and J+78 (spin) read by the launch block.
#include "tt/rider_velocity.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
using tt::fall::SeatedInput;
using tt::fall::SeatedMotion;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
bool near(F a, double b, double tolerance = 1e-5) { return std::fabs(a.value() - b) <= tolerance; }
bool is_zero(V3 v) { return (v.x.bits | v.y.bits | v.z.bits) == 0; }
bool same(V3 a, V3 b) { return a.x.bits == b.x.bits && a.y.bits == b.y.bits && a.z.bits == b.z.bits; }

struct D4 {
    double x, y, z, w;
};
D4 d(Quat q) { return {q.x.value(), q.y.value(), q.z.value(), q.w.value()}; }
D4 mul(D4 a, D4 b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

void product_is_hamilton() {
    const Quat a = from_euler(f(0.3f), f(-1.1f), f(0.4f)), b = from_euler(f(-0.2f), f(0.5f), f(0.9f));
    const D4 got = d(tt::fall::quat_product(a, b)), want = mul(d(a), d(b));
    check(std::fabs(got.x - want.x) < 1e-6 && std::fabs(got.y - want.y) < 1e-6 &&
              std::fabs(got.z - want.z) < 1e-6 && std::fabs(got.w - want.w) < 1e-6,
          "4509C0 is the Hamilton product a*b with w last");
    // Order matters: a*b differs from b*a for these two.
    const D4 other = d(tt::fall::quat_product(b, a));
    check(std::fabs(other.x - want.x) > 1e-3 || std::fabs(other.y - want.y) > 1e-3 ||
              std::fabs(other.z - want.z) > 1e-3,
          "the product is not commutative");
}

void axis_angle() {
    V3 axis;
    F angle;
    // asinf(1) is one place below pi/2 (the EE's product 1 * pi/2 loses its last
    // bit), so the identity's angle is 2^-22, not 0. Its axis is still exactly zero.
    tt::fall::axis_angle_of(identity(), axis, angle);
    check(is_zero(axis) && angle.bits == 0x34800000, "identity gives a zero axis and an angle of 2^-22");

    tt::fall::axis_angle_of(about_y(f(0.25f)), axis, angle);
    check(near(angle, 0.25, 1e-5) && near(axis.x, 0) && near(axis.y, 1, 1e-5) && near(axis.z, 0),
          "a turn of 0.25 about y");

    // w beyond 1 is clamped (max.s/min.s), so no NaN from asinf.
    tt::fall::axis_angle_of({f(0), f(0), f(0), F::raw(0x3f800001)}, axis, angle);
    check(is_zero(axis) && angle.bits == 0x34800000, "w just above 1 clamps to the identity");

    // No shortest-path flip: w < 0 yields an angle above pi.
    const Quat q = about_x(f(0.5f));
    tt::fall::axis_angle_of({-q.x, -q.y, -q.z, -q.w}, axis, angle);
    check(angle.value() > 3.14159 && near(axis.x, -1, 1e-5), "the negated quaternion is not flipped");
}

SeatedInput input(V3 angles, V3 origin, bool reset) {
    SeatedInput in;
    in.bike_angles = angles;
    in.bike_origin = origin;
    in.seat_shift = {f(0.01f), f(-0.02f), f(0.03f)};
    in.seat_base = tt::fall::seat_base(true, f(0.f), f(0.62f), f(-0.18f), f(0.04f));
    in.reset = reset;
    return in;
}

void placement_frame_and_steady_state() {
    SeatedMotion s;
    const V3 angles{f(0.02f), f(1.3f), f(-0.4f)}, origin{f(100.f), f(5.f), f(-20.f)};
    s.angles = angles; // as the placement would leave R+20
    tt::fall::remember(s);
    tt::fall::seated_motion(s, input(angles, origin, true));
    check(is_zero(s.point_velocity) && is_zero(s.velocity), "J+10 zeroes the point velocity");
    check(is_zero(s.spin), "unchanged angles give zero spin exactly (44EE18 and 452918 agree)");
    check(same(s.origin, origin) && same(s.angles, angles), "R+14 and R+20 follow the bike");

    // A parked bike: the next tick reproduces the same point.
    tt::fall::remember(s);
    tt::fall::seated_motion(s, input(angles, origin, false));
    check(is_zero(s.velocity) && is_zero(s.spin) && is_zero(s.acceleration), "a parked bike has no motion");
}

void translation() {
    SeatedMotion s;
    const V3 angles{f(0.f), f(0.7f), f(0.f)};
    s.angles = angles;
    tt::fall::seated_motion(s, input(angles, {f(0), f(0), f(0)}, true));
    tt::fall::remember(s);
    // 0.2 m in x per tick at 60 Hz is 12 m/s.
    tt::fall::seated_motion(s, input(angles, {f(0.2f), f(0), f(0)}, false));
    check(near(s.velocity.x, 12, 1e-3) && near(s.velocity.y, 0, 1e-4) && near(s.velocity.z, 0, 1e-4),
          "velocity is 60 times the seat point's displacement");
    check(same(s.velocity, s.point_velocity), "J+6C is a copy of J+60");
    check(near(s.acceleration.x, 720, 0.1), "acceleration is 60 times the change from J+1A8");
    tt::fall::remember(s);
    check(same(s.previous_velocity, s.velocity), "remember copies J+6C to J+1A8");
}

void rotation() {
    SeatedMotion s;
    const V3 before{f(0.1f), f(0.6f), f(-0.3f)}, after{f(0.1f), f(0.62f), f(-0.31f)};
    s.angles = before;
    tt::fall::seated_motion(s, input(after, {f(0), f(0), f(0)}, true));
    // Reference: rotation vector of q_after * conj(q_before), times 60.
    const D4 a = d(from_euler(after.x, after.y, after.z)), b = d(from_euler(before.x, before.y, before.z));
    const D4 r = mul(a, {-b.x, -b.y, -b.z, b.w});
    const double half = std::acos(std::fmin(1.0, std::fmax(-1.0, r.w))), k = 2 * half * 60 / std::sin(half);
    check(near(s.spin.x, r.x * k, 2e-3) && near(s.spin.y, r.y * k, 2e-3) && near(s.spin.z, r.z * k, 2e-3),
          "spin is the rotation vector of new * conj(old) per 1/60 s");
    check(s.spin.y.value() > 1.0, "a yaw step of 0.02 rad per tick is about 1.2 rad/s");
}

void gate() {
    using tt::fall::seated_runs;
    const F idle{}, detached = F::raw(0x3c888888);
    check(seated_runs(true, 3, detached), "J+10 overrides the mode and detachment");
    check(!seated_runs(false, 3, idle), "mode 3 skips the block");
    check(!seated_runs(false, 0, detached), "a running detach timer skips the block");
    check(seated_runs(false, 2, idle), "the seated rider runs the block");
}

void seat_offsets() {
    const V3 a = tt::fall::seat_base(true, f(0.1f), f(0.5f), f(-0.2f), f(0.03f));
    check(a.x.bits == f(0.1f).bits && near(a.y, 0.55) && near(a.z, -0.17), "seat zero adds 0.05 and the fit");
    const V3 b = tt::fall::seat_base(false, f(0.1f), f(0.5f), f(-0.2f), f(0.03f));
    check(near(b.y, 0.6) && near(b.z, 0.15), "the other seat adds 0.05 twice and 0.35");
}
} // namespace

int main() {
    try {
        product_is_hamilton();
        axis_angle();
        placement_frame_and_steady_state();
        translation();
        rotation();
        gate();
        seat_offsets();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "rider velocity: ok\n";
    return 0;
}
