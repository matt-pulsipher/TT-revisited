#pragma once

// The handlebar grips and grip axes of the seated rider, US TT 3B0CB0 with
// BikeGeometry 3409A0. The riding producer 3B0F80 calls it once per update
// at 3B2988, before it adjusts any spring. Nothing here keeps state.
// See docs/specs/rider-grips.md.

#include "gt4r/base/types.h"
#include "gt4r/race/posture_math.h"

#include <array>

namespace tt::grips {

namespace posture = gt4r::race::posture;
using F = posture::F;
using posture::V3;

// The raw rig words that 3B0CB0 and 3409A0 read, bit for bit. D is the block
// returned by BikeRig::block (CAR4 info+0x60). Index 0 is the getter argument
// 0 of 340820..340960: the negative-X grip at D+B4 and axis at D+C0. Index 1
// is the positive-X pair at D+9C and D+A8. BikeRig keeps the same order.
struct Geometry {
    V3 head;                       // D+04/08/0C: bar-frame translation
    F lower_y, lower_z;            // D+14/18: lower steering-axis point
    F steer_min, steer_max;        // D+2C/30: travel limits in radians
    std::array<V3, 2> grip, axis;  // [0] D+B4/C0, [1] D+9C/A8

    // Requires at least 0xCC bytes. Throws FormatError otherwise.
    static Geometry parse(gt4r::ByteSpan block);
};

// The VU0 matrix stack registers vf28..vf31: rows are the turned X, Y and Z
// axes and the translation. A point p maps to p.x row0 + p.y row1 + p.z row2
// + row3.
struct Matrix {
    std::array<std::array<F, 4>, 4> row;
};

// 4750F8 with micro program 0x10..0x50: sine and cosine of an angle in
// degrees, as the rotation programs 0x78 / 0xB8 see them in vf1.x / vf1.y.
struct SinCos {
    F sin, cos;
};
SinCos sin_cos_degrees(F degrees);

// 3409A0. The rake in degrees is atanf((D18−D0C)/(D14−D08)) × 57.29578.
// The steering angle is clamped to [D+2C, D+30] and converted to degrees.
// Order: identity, translate to the head, turn about X by the rake, then
// about Y by the steering. Each turn acts in the frame left by the previous.
F rake_degrees(const Geometry& rig);
Matrix bar_matrix(const Geometry& rig, F steering);

// 3B0CB0 output in the order of its pointer arguments: a0, a1 (grips) and
// a2, a3 (axes), each index as in Geometry. The caller passes sp+4A0, 4B0,
// 4C0 and 4D0. Axes also carry a fourth word that 453E30 writes. It is zero
// for these inputs and the producer reads only the first three.
struct Targets {
    std::array<V3, 2> grip, axis;
};

// steering is F+680, the filtered angle that 2EE658 writes (3B0CB0 reads it
// as B+784). primary is the caller's J+1D60 == 0. A false value replaces
// both axes with the fixed (±0.707, −0.707, 0) pair. J-5 uses both paths.
Targets targets(const Geometry& rig, F steering, bool primary = true);

} // namespace tt::grips
