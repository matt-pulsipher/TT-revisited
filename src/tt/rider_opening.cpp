#include "tt/rider_opening.h"

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
constexpr F kZero{};
constexpr F kMinusOne = F::raw(0xbf800000);
constexpr F kOne = F::raw(0x3f800000);
constexpr F kHalfPiBits = F::raw(0x3fc90fda);  // 3B364C, 3AD934, 3E73E4
constexpr F kPiBits = F::raw(0x40490fda);      // 3AD914, 3E74EC
constexpr F kMinusFive = F::raw(0xbd4ccccc);   // -0.05, chopped (3B34DC)
constexpr F kPegLift = F::raw(0x3cf5c28f);     // 0.03 (3B2A50 / 3B2B58)
constexpr F kRearLift = F::raw(0x3e0f5c28);    // 0.14 (3407D0)
constexpr F kRearBack = F::raw(0x3e75c28f);    // 0.24 (340800)

// 3E73A0(out, x = f12, y = f13, xx = f14, yy = f15, zz = f16). Writes out only when
// 0 < x*y.
bool cosine_rule(F x, F y, F xx, F yy, F zz, F& out) {
    if (!(kZero < x * y)) return false;                     // 3E73A0..3E73B8
    const F t = ((xx + yy) - zz) / ((x + x) * y);           // 3E73C0..3E73D8
    out = kHalfPiBits - posture::asin(t);                   // 4EE530 -> 4EFB20, 3E73E4..3E73F8
    return true;
}
} // namespace

OpeningInput opening_input(const Skeleton& previous, V3 seat, V3 peg) {
    OpeningInput in;
    in.hip_joint = previous[kPelvis].left;                  // S+50 (3E4648: node 0 at S+0, plate +50)
    in.thigh = previous[kLThigh].len;                       // S+70 (node 1), vf5 reads +40
    in.shank = previous[kLShank].len;                       // S+110 (node 2)
    in.seat = seat;
    in.peg = peg;
    return in;
}

V3 peg_point(V3 g, bool seat_zero, bool option) {
    F y = option ? kZero + g.y : g.y;                       // 3406E8..340728: 4171B8 returns +0
    if (seat_zero) return {g.x, y + kPegLift, g.z};         // 340690, 3406D0 + 0.03, 340768
    y = y + kRearLift;                                      // 3407C0
    return {g.x, y + kPegLift, g.z + kRearBack};            // 3407A8, + 0.03 at 3B2BD4, 3407F0
}

LegTriangle leg_triangle(F a, F b, F c) {
    LegTriangle t;
    if (a < kZero || b < kZero || c < kZero) return t;      // 3E7420..3E7464
    if (a + b < c || b + c < a || c + a < b) return t;     // 3E746C..3E7494
    const F aa = a * a, bb = b * b, cc = c * c;             // f22, f21, f20
    // Both calls write 3E7410's sp+0. A failed call leaves the previous word there.
    F slot = kZero;
    t.undefined = !cosine_rule(a, b, aa, bb, cc, slot);     // 3E74C0
    t.angle[0] = slot;                                      // 3E74DC
    cosine_rule(b, c, bb, cc, aa, slot);                    // 3E74E4
    t.angle[1] = slot;                                      // 3E7500
    t.angle[2] = (kPiBits - t.angle[0]) - t.angle[1];       // 3E7510 / 3E7518
    t.formed = true;
    return t;
}

F bounded_acos(F a, F b, F c) {
    const F t = (c - a) / b;                                // 3AD8E0 / 3AD8FC
    if (kOne < t) return kZero;                             // 3AD900
    if (t < kMinusOne) return kPiBits;                      // 3AD920
    return kHalfPiBits - posture::asin(t);                  // 3AD92C..3AD940
}

OpeningResult knee_opening(const OpeningInput& in) {
    OpeningResult r;

    // 3B3240..3B3300: hip = (-S+50) + seat.
    r.hip = -in.hip_joint + in.seat;

    // 3B3304..3B33BC: unit direction from the hip to the peg, by sqrt.s and division.
    const V3 d = in.peg - r.hip;
    r.distance = ee::sqrt(dot(d, d));                       // 3B3344..3B3374
    r.direction = {d.x / r.distance, d.y / r.distance, d.z / r.distance};

    // 3B33EC: on failure 3E7410 leaves sp+5A0..5A8 = direction, so f12 = direction.z.
    r.triangle = leg_triangle(in.thigh, in.shank, r.distance);
    r.hip_angle = r.triangle.formed ? r.triangle.angle[2] : r.direction.z;

    // 3B33FC..3B34C0: axis = normalized(direction x w), w = (+0, +0, -1), written out
    // as separate mul.s / sub.s (not the VU0 cross of posture::cross).
    const V3 w{kZero, kZero, kMinusOne};
    const V3& u = r.direction;
    const V3 c{(u.y * w.z) - (u.z * w.y), (u.z * w.x) - (u.x * w.z), (u.x * w.y) - (u.y * w.x)};
    r.axis = normalized(c);                                 // rsqrt.s(1, (cx^2 + cy^2) + cz^2)

    // 3B34BC..3B35B4: knee = rotate(axis_angle(axis, hip_angle), direction) * thigh + hip.
    r.turn = axis_angle(r.axis, r.hip_angle);               // 4514F0
    r.thigh_direction = rotate(r.turn, u);                  // 450CB8(a0 = q, a1 = out, a2 = v)
    r.knee = r.thigh_direction * in.thigh + r.hip;

    // 3B35B8..3B362C: horizontal hip-to-knee length.
    const F ex = r.hip.x - r.knee.x, ez = r.hip.z - r.knee.z;
    r.reach = ee::sqrt((ex * ex) + (ez * ez));

    // 3B3618..3B366C.
    r.peg_angle = bounded_acos(r.hip.x, r.reach, in.peg.x - kMinusFive);
    r.knee_angle = bounded_acos(r.hip.x, r.reach, r.knee.x);
    r.opening = ee::min(ee::max(r.peg_angle - r.knee_angle, kZero), kHalfPiBits) / kHalfPiBits;
    return r;
}
} // namespace tt::fall
