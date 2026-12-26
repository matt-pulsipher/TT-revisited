#pragma once

// Seated rider motion record: the per-tick producer of J+6C/70/74 (velocity)
// and J+78/7C/80 (spin) that the launch block 3B1AF4 reads when the rider
// separates. It is the block 3B2D90..3B31D0 of 3B0F80, not 3D14B8 (which only
// reads J+6C). See docs/specs/rider-velocity.md.
//
// Offsets use J = B+A10 for the seat and R = J+310. Every field is a word
// the original reads or writes; nothing is inferred.

#include "gt4r/race/posture_math.h"

#include <cstdint>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words of J and R that the block reads back on the next tick. Value-initialized
// is all zeros; placement (3AF120) seeds them and sets J+10 = 1.
struct SeatedMotion {
    posture::V3 origin{};            // R+14/18/1C, written from B+8F4.. (3B2F44)
    posture::V3 angles{};            // R+20/24/28, written from (B+68C, B+694, -B+690) (3B2F6C)
    posture::V3 point{};             // J+54/58/5C: the seat point of the last run (3B30A4)
    posture::V3 point_velocity{};    // J+60/64/68 (3B3040 / 3B3070)
    posture::V3 velocity{};          // J+6C/70/74 = J+60.. (3B30E0)
    posture::V3 spin{};              // J+78/7C/80 (3B2F20)
    posture::V3 acceleration{};      // J+84/88/8C (3B3198)
    // Copies made at 3B29B0..3B2A3C on every call that reaches the shared
    // tail, before the gate: J+190 = R+14, J+19C = R+20, J+1A8 = J+6C.
    posture::V3 previous_origin{};   // J+190/194/198
    posture::V3 previous_angles{};   // J+19C/1A0/1A4
    posture::V3 previous_velocity{}; // J+1A8/1AC/1B0
};

// Values 3B0F80 holds when it reaches 3B2D90 on this tick.
struct SeatedInput {
    posture::V3 bike_angles{};  // (B+68C, B+694, -B+690): the Euler input of frame+10 (3D7318 -> 44EE18)
    posture::V3 bike_origin{};  // B+8F4/8F8/8FC
    posture::V3 seat_shift{};   // R+CC/D0/D4 as left by the previous tick's 3B4D14.. (RidingRecord 0xCC)
    posture::V3 seat_base{};    // sp+470/474/478, see seat_base()
    bool reset{};          // J+10 != 0 (3ACC80 at 3B3028)
};

// sp+470..478 (3B2A40..3B2C3C). x, y and z are the returns of the bike
// geometry accessors 3404F8, 340558 and 3405B8 on 340408(sp+140, B); the
// other seat reaches the same three through 340618/340630/340660. fit is
// 382418(sp+410), read on seat zero only.
posture::V3 seat_base(bool seat_zero, posture::F x, posture::F y, posture::F z, posture::F fit);

// 3B2C40..3B2C80: whether the block runs. detach_timer is J+28C after the
// launch block (3AD628), mode is J+1D68 after 3B2760..3B27B8.
bool seated_runs(bool reset, std::int32_t mode, posture::F detach_timer);

// 3B29B0..3B2A3C: runs on every call that reaches 3B25A8, before the gate
// and after the launch write-back to J+6C/J+78.
void remember(SeatedMotion& s);

// 3B2D90..3B31D0. Writes, in this order: J+78 spin, R+14 origin, R+20 angles,
// J+60 point velocity, J+54 point, J+6C velocity, J+84 acceleration.
void seated_motion(SeatedMotion& s, const SeatedInput& in);

// Exposed for tests. 4509C0: a = a * b in place (Hamilton, w last).
posture::Quat quat_product(posture::Quat a, posture::Quat b);
// 453928: unit axis and full angle of q; the axis is zero when sin(angle/2) == 0.
void axis_angle_of(posture::Quat q, posture::V3& axis, posture::F& angle);
} // namespace tt::fall
