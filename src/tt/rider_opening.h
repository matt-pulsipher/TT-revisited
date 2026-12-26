#pragma once

// Fitted knee opening of the primary riding producer 3B0F80 (TT US 1.00): the
// reset-only block 3B31D4..3B36B4. It runs when J+10 != 0 (3ACC80 at 3B31CC, skip
// at 3B31D8 to 3B36B4). It fits a two-bone left leg from the hip to the left peg,
// measures how far the knee sits from the peg's lateral line in the horizontal
// plane, and stores that as J+1E4. It then copies J+1E4 into R+98 and R+9C
// (snap_knees in rider_knee.h). See docs/specs/rider-opening.md.
//
// Offsets use J = B+A10 (producer a0), R = J+310 and S = producer a2, the previous
// fitted skeleton (posture::Skeleton in node order, 3E4648). Arithmetic is EE single
// precision in program order. Every multiply keeps the instruction's fs*ft order.

#include "gt4r/race/posture_math.h"
#include "gt4r/race/posture_solver.h"

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// The values the block reads. None of them is written inside 3B31D4..3B36B4.
struct OpeningInput {
    posture::V3 hip_joint{};   // S+50..58 (lq at 3B3234): pelvis plate's left joint, Skeleton[kPelvis].left
    posture::F thigh{};        // vf5 (3D9358 = lwc1 +40) of S+70 at 3B31F8: Skeleton[kLThigh].len
    posture::F shank{};        // vf5 of S+110 at 3B321C: Skeleton[kLShank].len
    posture::V3 seat{};        // sp+470..478 from 3B2A40..3B2C3C (rider_velocity seat_base())
    posture::V3 peg{};         // sp+480..488 from 3B2AC0..3B2B10 / 3B2BB4..3B2C04, see peg_point()
};

// Reads hip_joint, thigh and shank from the previous fitted skeleton. Only the
// left leg is read; the right one does not enter the block.
OpeningInput opening_input(const posture::Skeleton& previous, posture::V3 seat, posture::V3 peg);

// sp+480..488 for leg 0 (3B2AC0..3B2B10 on seat zero, 3B2BB4..3B2C04 otherwise).
// geometry is the BikeGeometry D+D8/DC/E0 = BikeRig::pegs[0], read through 340690 /
// 3406D0 / 340768. option is whether 4172F0() returned a record. 3406D0 then adds
// 4171B8(record) to y, and 4171B8 always returns +0. Seat zero adds 0.03 to y.
// Other seats add 0.14 (3407C0) and then 0.03 to y, and 0.24 (3407F0) to z.
posture::V3 peg_point(posture::V3 geometry, bool seat_zero, bool option);

// 3E7410(out, a, b, c): angles of the triangle with sides a, b and c.
struct LegTriangle {
    bool formed{};       // v0 = 1. False when a side is negative or a triangle inequality fails; out is not written.
    bool undefined{};    // a*b <= 0. The first 3E73A0 call left 3E7410's sp+0 unwritten, so angle[0..2] were
                         // stack garbage in the program; the native uses +0 for that word.
    posture::F angle[3]{}; // out[0]: between a and b; out[1]: between b and c; out[2] = (pi - out[0]) - out[1]
};
LegTriangle leg_triangle(posture::F a, posture::F b, posture::F c);

// 3AD8E0(a = f12, b = f13, c = f14): acos((c - a) / b), giving +0 above 1 and pi below -1.
posture::F bounded_acos(posture::F a, posture::F b, posture::F c);

// What the block computes, in order. Only `opening` survives the block.
struct OpeningResult {
    posture::V3 hip{};           // sp+580..588 = (-hip_joint) + seat (3B3240..3B3300)
    posture::F distance{};       // f14 = sqrt.s of |peg - hip|^2 (3B3374)
    posture::V3 direction{};     // sp+590..598: (peg - hip) / distance, three div.s (3B3390..3B33BC)
    LegTriangle triangle{};      // 3E7410(sp+5A0, thigh, shank, distance) at 3B33EC
    posture::F hip_angle{};      // f12 = sp+5A8 at 3B33F4: triangle.angle[2], or direction.z when not formed
    posture::V3 axis{};          // sp+5C0..5C8: normalized(direction x (0, 0, -1)) by rsqrt.s (3B33FC..3B34C0)
    posture::Quat turn{};        // sp+5D0..5DC = 4514F0(axis, hip_angle)
    posture::V3 thigh_direction{}; // sp+5E0..5E8 = 450CB8(turn, direction)
    posture::V3 knee{};          // sp+5E0..5E8 = thigh_direction * thigh + hip (3B34E8..3B35B4)
    posture::F reach{};          // f21 = sqrt.s((hip.x - knee.x)^2 + (hip.z - knee.z)^2) (3B35B8..3B362C)
    posture::F peg_angle{};      // f20 = 3AD8E0(hip.x, reach, peg.x - (-0.05)) (3B3630)
    posture::F knee_angle{};     // f0 = 3AD8E0(hip.x, reach, knee.x) (3B3644)
    posture::F opening{};        // J+1E4 = min(max(peg_angle - knee_angle, 0), pi/2) / (pi/2) (3B3658..3B3680)
};

// 3B31DC..3B3680. The caller runs it only when J+10 != 0, stores result.opening into
// J+1E4 (3AD408 on J+40), and then calls snap_knees(spread, result.opening) for
// 3B3684..3B36B0, which copies J+1E4 into R+98 and R+9C.
OpeningResult knee_opening(const OpeningInput& in);
} // namespace tt::fall
