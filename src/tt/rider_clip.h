#pragma once

// The get-up clip's bone matrices, as TT writes them to its 20-slot table at
// 769010 (docs/specs/rider-clip.md). 3BB590 calls 3F01B8 for name 0 of the
// loaded motion. That name selects a sequence, so 3F0278 takes the 3F1AF0 /
// 3F39E8 path into the scene interpreter 3F2AE0. A StoreMatrixCallBack runs
// the program on the VU0 matrix stack, starting from the identity. Each node
// op stores the current matrix in the slot 3BB128 gives for its name.
// Every operation runs in EE/VU0 arithmetic and in the program's order.

#include "gt4r/menu/model_motion.h"
#include "tt/rider_targets.h"

#include <array>

namespace tt::fall {

namespace clip {
// A matrix as VU0 holds it in vf28..vf31: rows are the turned x, y and z
// axes, then the translation. m[4 * r + c] is row r, lane c (x, y, z, w).
struct Mat4 {
    posture::F m[16];
};
using Matrices = std::array<Mat4, posture::kNodes>;

// A point in a sequence (3F1AF0 then the entry lookup of 3F39E8). `wrapped`
// is the time after 3F1AF0 reduces it modulo the sequence length. `time` is
// the time within `clip`.
struct Place {
    int entry = 0;
    int clip = 0;
    posture::F wrapped{};
    posture::F time{};
};
Place place(const gt4r::menu::SkeletonMotion& motion, int sequence, posture::F time);

// A channel's value at t: 3F5150 -> 561648 (key search) -> 5616F0 (cubic
// Bezier in Horner form; u is not clamped). The search assumes a key cache
// that has not moved past t, which holds for a fresh motion and for times
// that never decrease. See the spec for the tie case.
posture::F channel(const gt4r::menu::SkeletonMotion::Channel& c, posture::F t);

// 452318: the turn about x, then y, then z, as a quaternion (x, y, z, w).
posture::Quat euler(posture::F x, posture::F y, posture::F z);

// The full 4x4 table at 769010 after one run of 3F01B8 for `sequence` at
// `time`. A node that the program never reaches keeps the identity here.
// TT would leave that slot's previous contents in place.
Matrices matrices(const gt4r::menu::SkeletonMotion& motion, posture::F time, int sequence = 0);
} // namespace clip

// The rotation part of matrices(clip, time, 0), indexed like
// posture::kNodeNames. `.m[0..2]` is the first row's xyz, `.m[3..5]` the
// second's and `.m[6..8]` the third's. These are bone-to-clip turns. The
// clip starts from the identity, and the caller supplies the orientation.
std::array<posture::Mat3, posture::kNodes> clip_rotations(const gt4r::menu::SkeletonMotion& clip, posture::F time);

} // namespace tt::fall
