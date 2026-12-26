// Synthetic checks for the seated stride (3D14B8, 3D13C0) and its call at
// 3B5F00..3B5FB8. Expected values are hand-derived from the listing with
// flat or tilted planes; nothing is fitted to recorded motion.
#include "tt/rider_stride.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace tt::posture;
namespace stride = tt::stride;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
bool near(F a, double b, double tolerance = 1e-5) { return std::fabs(a.value() - b) <= tolerance; }
bool near(V3 a, double x, double y, double z, double tolerance = 1e-5) {
    return near(a.x, x, tolerance) && near(a.y, y, tolerance) && near(a.z, z, tolerance);
}
bool same(V3 a, V3 b) { return a.x.bits == b.x.bits && a.y.bits == b.y.bits && a.z.bits == b.z.bits; }

const F kLength = F::raw(0x3eb33333), kLift = F::raw(0x3dcccccc);
constexpr double kDeg = 3.14159265358979 / 180;

stride::Ground flat(float height, std::vector<V3>* seen = nullptr) {
    return [height, seen](V3 p) {
        if (seen) seen->push_back(p);
        return stride::Plane{axis_y(), f(-height)};
    };
}

// A walking input: fast enough for the full stride, bike frame at the origin.
stride::Input walking() {
    stride::Input in;
    in.velocity = {f(1), f(0), f(0)};
    in.seat = {f(0), f(0.7f), f(0.1f)};
    in.pegs = {V3{f(-0.2f), f(0.3f), f(0.2f)}, V3{f(0.2f), f(0.3f), f(0.2f)}};
    in.support = {true, false};
    return in;
}

void shapes() {
    stride::Shape s = stride::shape({f(1), f(0), f(0)});
    check(s.length.bits == 0x3eb33333 && s.lift.bits == 0x3dcccccc, "1 m/s keeps L = 0.35 and H = 0.1");
    s = stride::shape({f(0), f(0), f(0)});
    check(s.length.bits == 0x3e333333 && s.lift.bits == 0, "at rest L = 0.175 and H = 0");
    // 0.75 km/h: r = 0.75, L = 0.75 * 0.35, H = 2 (0.75 - 0.5) 0.1.
    s = stride::shape({f(0), f(0.75f / 3.6f), f(0)});
    check(near(s.length, 0.2625) && near(s.lift, 0.05), "between 0.5 and 1 km/h the stride scales");
    s = stride::shape({f(0.3f / 3.6f), f(0), f(0.3f / 3.6f)});
    check(s.length.bits == 0x3e333333 && s.lift.bits == 0, "below 0.5 km/h of |v| the short stride holds");
}

void steps() {
    // side 1 at d = 0: u = 0, on the ground at the front of the stance.
    V3 v = stride::step_offset(f(0), kLength, kLift, 1);
    check(v.x.bits == 0 && v.y.bits == 0 && v.z.value() == 0, "u = 0 is the origin");
    // side 0 is half a period later: u = 0.5, top of the swing.
    v = stride::step_offset(f(0), kLength, kLift, 0);
    check(v.x.bits == 0 && near(v, 0, 0.00625, 0), "u = 0.5 lifts by H / 16");
    // u = 0.125: stance moves back by 2 L u.
    v = stride::step_offset(f(0.0875f), kLength, kLift, 1);
    check(near(v, 0, 0, -0.0875), "stance phase");
    // u = 0.625: swing, y = (u - .25)(.75 - u) H, z = L (2u - 1).
    v = stride::step_offset(f(0.0875f), kLength, kLift, 0);
    check(near(v, 0, 0.0046875, 0.0875), "swing phase");
    // A negative distance wraps up: t = -0.1 gives u = 0.9, z = L/2 - 2 (u - .75) L.
    v = stride::step_offset(f(-0.07f), kLength, kLift, 1);
    check(near(v, 0, 0, 0.07), "negative distance, return phase");
    // The three pieces meet at u = .25 and .75.
    check(near(stride::step_offset(f(0.175f), kLength, kLift, 1).z, -0.175, 2e-5) &&
              near(stride::step_offset(f(0.525f), kLength, kLift, 1).z, 0.175, 2e-5),
          "the phases are continuous");
}

void wraps() {
    check(near(stride::wrap(f(0.8f), kLength), 0.1), "wrap by 2L");
    check(near(stride::wrap(f(-0.8f), kLength), -0.1), "the wrap truncates toward zero, keeping the sign");
    check(stride::wrap(f(0.3f), kLength).bits == f(0.3f).bits, "inside one period nothing changes");
}

void idle() {
    stride::Input in = walking();
    in.support = {false, false};
    in.speed = f(1);
    F distance = f(0.25f);
    int calls = 0;
    const auto r = stride::advance(distance, in, [&](V3) { ++calls; return stride::Plane{axis_y(), f(0)}; });
    check(!r.ran && r.turn.bits == 0 && distance.bits == f(0.25f).bits && calls == 0,
          "without support 3D14B8 returns 0 and writes nothing");
}

void speed_cap() {
    const F cap = F::raw(0x3fb1c71c), dt = F::raw(0x3c888888);
    stride::Input in = walking();
    F distance{};
    in.speed = f(10);
    stride::advance(distance, in, flat(0));
    check(distance.bits == (F{} + (cap * dt)).bits, "the distance advances by 5 km/h at most");
    distance = F{};
    in.speed = f(-10);
    stride::advance(distance, in, flat(0));
    check(distance.bits == (F{} + ((-cap) * dt)).bits, "and by -5 km/h backing up");
    distance = f(0.69f);
    in.speed = f(1);
    const auto r = stride::advance(distance, in, flat(0));
    const F unwrapped = f(0.69f) + (f(1) * dt);
    check(same(r.steps[1], stride::step_offset(unwrapped, kLength, kLift, 1)), "steps use the distance before the wrap");
    check(distance.bits == stride::wrap(unwrapped, kLength).bits, "J+268 is stored wrapped");
}

void flat_ground() {
    stride::Input in = walking();
    in.origin = {f(10), f(2), f(-5)};
    in.support = {true, true};
    F distance = f(0.0875f);
    std::vector<V3> seen;
    const auto r = stride::advance(distance, in, flat(1.5f, &seen));
    check(r.ran, "ran");
    // steps: boot 0 at u = 0.625, boot 1 at u = 0.125 (see steps()).
    check(near(r.steps[0], 0, 0.0046875, 0.0875) && near(r.steps[1], 0, 0, -0.0875), "both phases");
    // Queries are world points of (peg.x, peg.y, seat.z) + step, before the lift.
    check(seen.size() == 2 && near(seen[0], 9.8, 2.3046875, -4.8125) && near(seen[1], 10.2, 2.3, -4.9875),
          "the ground sees the stepped boots in the world, left first");
    // Ground at world y 1.5 is local y -0.5; then +5 cm up, 5 cm out, and the step again.
    check(near(r.boots[0], -0.25, -0.45 + 0.0046875, 0.1 + 2 * 0.0875), "boot 0 on the ground");
    check(near(r.boots[1], 0.25, -0.45, 0.1 - 2 * 0.0875), "boot 1 on the ground");
    // The turn is measured before the projection: atan2(dz, -dx) of boot 0 from the seat.
    check(near(r.turn, std::atan2(0.0875, 0.2)) && r.turn.value() < 25 * kDeg, "both boots allow 25 degrees");
    in.support = {true, false};
    distance = f(0.0875f);
    const auto one = stride::advance(distance, in, flat(1.5f));
    check(one.turn.bits == F::raw(0x3e32b8c1).bits, "one boot limits the turn to 10 degrees");
    check(same(one.boots[1], r.boots[1]), "an unsupported boot is still written");
}

void tilted_ground() {
    // Plane through the origin rising along +x: y = 0.2 x.
    const double n = 1 / std::sqrt(1.04);
    const stride::Plane plane{{f(float(-0.2 * n)), f(float(n)), f(0)}, f(0)};
    stride::Input in = walking();
    F distance{};
    const auto r = stride::advance(distance, in, [&](V3) { return plane; });
    // boot 1: step (0,0,-0), world x = 0.2, ground y = 0.04.
    check(near(r.boots[1], 0.25, 0.04 + 0.05, 0.1), "the boot sits on the tilted plane");
    check(near(r.planes[0].normal.y, n), "the planes are kept for diagnostics");
}

void yawed_frame() {
    stride::Input in = walking();
    in.support = {true, true};
    F d0 = f(0.0875f), d1 = d0;
    const auto straight = stride::advance(d0, in, flat(0));
    in.angles = {f(0), f(0.7f), f(0)};
    in.origin = {f(3), f(0), f(4)};
    const auto turned = stride::advance(d1, in, flat(0));
    for (int i = 0; i < 2; ++i)
        check(near(turned.boots[i], straight.boots[i].x.value(), straight.boots[i].y.value(),
                   straight.boots[i].z.value(), 2e-5),
              "a yaw on flat ground leaves the bike-frame boots unchanged");
    check(turned.turn.bits == straight.turn.bits, "the turn is taken in the bike frame");
}

void far_from_peg() {
    stride::Input in = walking();
    in.pegs[0].y = f(3);
    in.pegs[1].y = f(3);
    F distance{};
    const auto r = stride::advance(distance, in, flat(0));
    check(same(r.boots[0], in.pegs[0]), "a supported boot 2.5 m or more from its peg returns to the peg");
    check(near(r.boots[1].y, 0.05), "an unsupported one keeps the ground point");
}

void spreads() {
    // The EE's 1 * x drops the last place, so the end points are one below
    // the constants 3CCCCCCC and 3DA3D70A.
    check(stride::spread(f(0)).bits == 0x3ccccccb, "short riders spread 25 mm");
    check(stride::spread(f(1)).bits == 0x3da3d709, "tall riders spread 80 mm");
    check(near(stride::spread(f(0.5f)), 0.0525), "linear between");
}

void call_site() {
    stride::Seat seat;
    seat.boots = {V3{f(1), f(2), f(3)}, V3{f(4), f(5), f(6)}};
    const auto before = seat;
    stride::Call call;
    call.input = walking();
    call.spread = true;
    auto r = stride::seat_stride(seat, call, flat(0));
    check(!r.called && same(seat.boots[0], before.boots[0]) && same(seat.boots[1], before.boots[1]) &&
              seat.distance.bits == 0,
          "the call is skipped unless sp+9D8");

    call.standing = true;
    seat.distance = f(0.0875f);
    r = stride::seat_stride(seat, call, flat(0));
    check(r.called && r.stride.ran && r.hip_turn.bits == (r.stride.turn * F::raw(0x3f000000)).bits, "sp+A24 = turn / 2");
    check(seat.boots[0].x.bits == (r.stride.boots[0].x - F::raw(0x3ccccccc)).bits &&
              seat.boots[1].x.bits == (r.stride.boots[1].x + F::raw(0x3ccccccc)).bits &&
              seat.boots[0].y.bits == r.stride.boots[0].y.bits,
          "the spread moves only x, outward");

    // Without support 3D14B8 writes nothing, but the spread still applies.
    call.input.support = {false, false};
    const auto held = seat;
    r = stride::seat_stride(seat, call, flat(0));
    check(r.called && !r.stride.ran && r.hip_turn.bits == 0, "no support: hip turn 0");
    check(seat.boots[0].x.bits == (held.boots[0].x - F::raw(0x3ccccccc)).bits &&
              seat.boots[1].x.bits == (held.boots[1].x + F::raw(0x3ccccccc)).bits,
          "the spread accumulates on the stored boots");
}
} // namespace

int main() {
    try {
        shapes();
        steps();
        wraps();
        idle();
        speed_cap();
        flat_ground();
        tilted_ground();
        yawed_frame();
        far_from_peg();
        spreads();
        call_site();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "rider stride: ok\n";
    return 0;
}
