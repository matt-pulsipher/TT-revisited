#pragma once

// The detached rider's joint pass, US TT 3375D8 (GT4 Online 268318). It
// is called once per substep by 335FC8 after the contact passes and before
// the second resolve and integration. It writes only the eleven bodies'
// angular accelerations (+E0) and the doll-level fields named below. It
// adds no linear force, and it does not call the radial helper 3C6110
// (Body::apply_joint). See docs/specs/rider-joints.md.

#include "tt/rider_fall.h"

#include <array>

namespace tt::fall {

// The two corner flag sets of each segment, +110 and +130 (eight words
// each, in Body::corner order). Words are tested for non-zero only.
// 333E88 sets `touching` for every flagged corner against the selected
// plane and `deepest` for the deepest one. The pass reads `touching` of
// segments 5 and 6 and clears both sets of segments 0 to 2 when the
// roll-over kick fires. 335FC8 clears both sets of every segment after
// integration (3C5AB0, 3C5A40). Use clear() for those calls.
struct CornerFlags {
    std::array<bool, 8> deepest{};  // +110
    std::array<bool, 8> touching{}; // +130
    void clear() { deepest = {}; touching = {}; }
};

// Persistent per-doll joint data. Construct or call reset() when the doll
// is constructed (3B21D0 → 32FBB8 zero the flags and both fields).
struct JointState {
    std::array<CornerFlags, nodes.size()> corners{};
    F roll_time{};            // D+10E8: time the pelvis has faced its ground plane
    bool spine_twist = false; // D+10FC: non-zero enables the constant spine twist
    void reset() { *this = {}; }
};

// One call of 3375D8. pelvis_plane_normal is the normal of segment 0's
// ground plane record (the first entry of 335FC8's per-segment plane
// array at sp+370). step is the substep interval h = dt / D[10DC]
// (Rate::step divided by the substep count).
void constrain_joints(std::array<Body, nodes.size()>& body, JointState& state,
                      V3 pelvis_plane_normal, F step);

namespace joints {
// 3303E8: equal and opposite angular accelerations k·unit(Q_a v × Q_b v)
// on a and b, skipped when the squared cross length is not above 0.001.
void push_apart(Body& a, Body& b, V3 local, F k);
} // namespace joints
} // namespace tt::fall
