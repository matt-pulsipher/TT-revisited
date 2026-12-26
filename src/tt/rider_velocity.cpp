#include "tt/rider_velocity.h"

#include "base/ee_math.h"

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
constexpr F kZero{};
constexpr F kOne = F::raw(0x3f800000);
constexpr F kMinusOne = F::raw(0xbf800000);
constexpr F kHalfPi = F::raw(0x3fc90fda);   // 453968
constexpr F kRate = F::raw(0x42700000);     // frame+104 = 60 (3D746C), held in f30 from 3B1844
constexpr F kRaise = F::raw(0x3d4ccccc);    // 0.05: 3B2A78, 3B2B80 and inside 340630
constexpr F kPillion = F::raw(0x3eb33333);  // 0.35: inside 340660
} // namespace

Quat quat_product(Quat a, Quat b) {
    // 4509C0 copies a to the stack and overwrites it word by word.
    const F x = (((b.w * a.x) + (a.w * b.x)) - (b.y * a.z)) + (a.y * b.z);
    const F y = (((b.w * a.y) + (a.w * b.y)) + (b.x * a.z)) - (a.x * b.z);
    const F z = (((a.x * b.y) - (b.x * a.y)) + (b.w * a.z)) + (a.w * b.z);
    const F w = (((a.w * b.w) - (a.x * b.x)) - (a.y * b.y)) - (a.z * b.z);
    return {x, y, z, w};
}

void axis_angle_of(Quat q, V3& axis, F& angle) {
    // max.s with -1 then min.s with 1; asinf is 4EE530 -> 4EFB20, sinf is 4A5D18.
    const F c = ee::min(ee::max(q.w, kMinusOne), kOne);
    const F half = kHalfPi - asin(c);
    const F s = ee::sin(half);
    angle = half + half;
    if (s == kZero) {
        axis = {kZero, kZero, kZero};
        return;
    }
    const F inv = kOne / s;
    axis = {q.x * inv, q.y * inv, q.z * inv};
}

V3 seat_base(bool seat_zero, F x, F y, F z, F fit) {
    if (seat_zero) return {x, y + kRaise, z + fit};        // 3B2A4C..3B2AC4
    return {x, (y + kRaise) + kRaise, z + kPillion};       // 3B2B50..3B2BB8
}

bool seated_runs(bool reset, std::int32_t mode, F detach_timer) {
    if (reset) return true;                                 // 3B2C50 -> 3B2C78, s0 is 0
    if (mode == 3) return false;                            // 3B2C64 -> 3BB0B4
    return !(kZero < detach_timer);                         // s0 from 3B2688..3B26A0
}

void remember(SeatedMotion& s) {
    s.previous_origin = s.origin;
    s.previous_angles = s.angles;
    s.previous_velocity = s.velocity;
}

void seated_motion(SeatedMotion& s, const SeatedInput& in) {
    // 3B2DB8: the record's previous orientation, conjugated in place.
    const Quat old_q = from_euler(s.angles.x, s.angles.y, s.angles.z);
    const Quat old_conj{-old_q.x, -old_q.y, -old_q.z, old_q.w};
    // 3B2DF4 copies frame+10, which 3D7318 built with 44EE18 (same words as 452918).
    const Quat bike_q = from_euler(in.bike_angles.x, in.bike_angles.y, in.bike_angles.z);

    // 3B2E28 / 3B2E9C / 3B2EB4..3B2F40.
    V3 axis;
    F angle;
    axis_angle_of(quat_product(bike_q, old_conj), axis, angle);
    const F rate = angle * kRate;
    s.spin = {axis.x * rate, axis.y * rate, axis.z * rate};

    // 3B2F44..3B2F94.
    s.origin = in.bike_origin;
    s.angles = in.bike_angles;

    // 3B2FAC..3B302C: seat point in world space (450CB8 is rotate).
    const V3 local{in.seat_shift.x + in.seat_base.x, in.seat_shift.y + in.seat_base.y,
                   in.seat_shift.z + in.seat_base.z};
    const V3 turned = rotate(bike_q, local);
    const V3 point{s.origin.x + turned.x, s.origin.y + turned.y, s.origin.z + turned.z};

    // 3B3030..3B30DC.
    if (in.reset) {
        s.point_velocity = {kZero, kZero, kZero};
    } else {
        s.point_velocity = {(point.x - s.point.x) * kRate, (point.y - s.point.y) * kRate,
                            (point.z - s.point.z) * kRate};
    }
    s.point = point;

    // 3B30E0..3B31D0.
    s.velocity = s.point_velocity;
    s.acceleration = {(s.velocity.x - s.previous_velocity.x) * kRate,
                      (s.velocity.y - s.previous_velocity.y) * kRate,
                      (s.velocity.z - s.previous_velocity.z) * kRate};
}
} // namespace tt::fall
