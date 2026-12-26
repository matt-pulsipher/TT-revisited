#pragma once

// The detached rider's body-to-skeleton stage, US TT 332208 and 3E56D8,
// GT4 Online Beta 262F48 and 3305A0. 335FC8 calls them at 336AB0/336AB8
// after the substep loop. 332208 equals the Beta word for word apart from
// call targets and the relocated −0 constant (5F3748, used twice). Every
// helper below also equals its Beta counterpart apart from call targets.
// See docs/specs/rider-writeback.md.
//
// 332208 turns the 11 segments into the 20 display bones. Segment
// orientations seed the corresponding bones, segment origins are aim
// targets for their parent bones, and joint limits are applied as Euler
// clamps. The other bones follow the relative pose recorded before the
// substeps. 3E56D8 then normalizes every rotation and rebuilds every
// position from the pelvis along the skeleton's joint vectors.
//
// Not covered: 32FCA8(D, skeleton, 0), which 335FC8 calls at 336AC8 to
// re-import the bodies from this skeleton, and everything after it.

#include "tt/rider_constraints.h"

#include <array>

namespace tt::fall {

// A position and rotation, as the 0x20-byte records of 335FC8 sp+0..27F
// (position at +0, rotation XYZW at +10).
struct Transform {
    V3 pos{};
    Quat q = posture::identity();
};

// Indexed by posture::Node. Entry kPelvis is in world space; every other
// entry is relative to its parent bone (writeback::parent).
using RelativePose = std::array<Transform, posture::kNodes>;

// 336140..336178 then 330FE8: snapshot the linked skeleton (D+10D0) and
// make every entry except the pelvis relative to its parent. 335FC8 does
// this once per frame, before the substeps; pass the result to
// write_skeleton unchanged.
RelativePose relative_pose(const posture::Skeleton& skeleton);

// 332208(D, D[10D0], sp, f12, f13) as called at 336AA0..336AB0. Updates
// rotations and, for the bones it visits, positions. Lengths, joint vectors
// and the left/right plate vectors are read, never written.
//
//   body          D+180·i: position +80, velocity +90, rotation +C0,
//                 offset +160. Read only, after this frame's substeps.
//   previous      335FC8 sp+0..27F from relative_pose (330FE8 at 336178).
//   clock.time    D+10E0 after this frame's substeps (+= h per substep).
//   clock.first_contact  D+10EC. Zero or more enables the head turn.
//   clock.style   D+10D4. 1 fixes the head's travel direction to (0,−1,0).
//   max_spin      335FC8 settings +4 (f25), 9.42478 rad/s recorded. Only a
//                 squared-magnitude test against a rotation vector uses it.
//   step          335FC8 f12, the frame interval (not the substep). 335FC8
//                 passes 1/step (3360C8) and 332208 takes 1/(1/step)
//                 (3322F0); both reciprocals are reproduced here.
//
// Call write_skeleton for the complete 336AA0..336ABC sequence.
void pose_from_bodies(posture::Skeleton& skeleton, const std::array<Body, nodes.size()>& body,
                      const RelativePose& previous, const LimbClock& clock, F max_spin, F step);

// 3E56D8: normalize all 20 rotations, then 3E47D8 from the pelvis position.
void settle_skeleton(posture::Skeleton& skeleton);

// 336AA0..336ABC: pose_from_bodies then settle_skeleton.
void write_skeleton(posture::Skeleton& skeleton, const std::array<Body, nodes.size()>& body,
                    const RelativePose& previous, const LimbClock& clock, F max_spin, F step);

namespace writeback {
// Parent of each node in 330FE8 and 3E47D8, −1 for the pelvis.
extern const std::array<int, posture::kNodes> parent;

// 3E1720: parent ∘ local. pos = rotate(p.q, l.pos) + p.pos, q = p.q·l.q.
Transform compose(const Transform& parent, const Transform& local);
// 3E19B0: q* and rotate(q*, −pos).
Transform inverse(const Transform& t);

// 3C4910: the bone frame of a segment, position − rotate(rotation, offset).
Transform bone_frame(const Body& body);
// 332208's aim target for the parent bone: rotate(rotation, −offset) + position.
V3 bone_origin(const Body& body);

// 3C77C0 with 3E6678: rotation vector, angle 2·acos(clamp(w)) with acos as
// π/2 − asin and the axis from sinf; axis (1,0,0) when the sine is zero.
V3 rotation_vector(Quat q);
// 3C76E8: axis_angle(v/|v|, |v|) when 0.0001 < |v|, else identity.
Quat from_rotation_vector(V3 v);

// 3E69D8: q after a turn about its own y, the y counterpart of
// posture::post_x (3E68A8), including the (2|q|²−1) factor.
Quat post_y(Quat q, F angle);

// 32FE80: turn the bone so that its direction moves `gain` of the way to
// the target point. Skipped when the target or the cross product has a
// squared length of at most 0.0001. Returns the applied rotation vector, or
// zero.
V3 aim(posture::Bone& bone, V3 target, F gain);

// Euler angles in the order 330908/330C78 store them (sp+50/54/58).
struct Euler {
    F x{}, y{}, z{};
};
// 3305C8, used by 330908 (spine and legs): e.z = atan2(Y.x, Y.y), then
// e.x = −atan2 about x and e.y = −atan2 about y. Its inverse is
// conjugate(posture::from_euler(e)) (330818 → 44EE18).
Euler spine_angles(Quat q);
// 3306F8, used by 330C78 (upper arms): e.y = atan2(X.z, X.x), e.z = −atan2
// about z, e.x = −atan2 about x. Its inverse is conjugate(arm_rotation(e))
// (330890 → 44ED08).
Euler arm_angles(Quat q);
// 44ED08, the Euler conversion with the second ordering.
Quat arm_rotation(F x, F y, F z);

// The six bounds of 330908/330C78 in register order f12..f17:
// x low/high, y low/high, z low/high.
using Limits = std::array<F, 6>;
enum class Joint { spine, arm }; // 330908 / 330C78

// 330908 / 330C78. Clamps the bone's rotation relative to `parent` with
// compares (lows first), recomposes, rate-tests and normalizes; writes the
// bone's rotation and returns the clamped angles.
Euler limit(posture::Bone& bone, const posture::Bone& parent, const Limits& limits, F max_spin,
            Joint joint);

// The common tail of 330908/330C78 and the elbows: when max_spin² <
// |log(before*·desired)|², before·exp(unit rotation vector), else desired;
// then normalized.
Quat settle(Quat before, Quat desired, F max_spin);

// Quaternion normalization by rsqrt of ((x²+y²)+z²)+w².
Quat normalized(Quat q);

// 3E47D8: rebuild every position from `pelvis` along the joint vectors.
void place_skeleton(posture::Skeleton& skeleton, V3 pelvis);
} // namespace writeback
} // namespace tt::fall
