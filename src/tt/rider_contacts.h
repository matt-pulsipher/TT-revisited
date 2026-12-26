#pragma once

// The detached rider's plane contact passes, US TT 333E88 / 334158
// (detection) and 3343D8 / 3347E8 (response), GT4 Online 264BC8 / 264E98
// / 265118 / 265528. The four bodies equal Online's instruction for
// instruction apart from relocated call targets. 335FC8 calls them once
// per substep after gravity and the first resolve, and before 3375D8
// (constrain_joints). See docs/specs/rider-contacts.md.
//
// The caller owns the planes (detector queries and the 1.5 m fallback test
// in 335FC8), the head record's offset (32FD80) and radius, and clearing:
// corner flags after integration (3C5A40, 3C5AB0 → CornerFlags::clear) and
// the head flags after integration (336820/336824 → Head::clear).

#include "tt/rider_joints.h"

#include <array>

namespace tt::fall {

// A plane record as 335FC8 stores them, 0x20 bytes apart: the unit normal
// at +0 and the offset at +10. Signed distance is dot(normal,p)+d,
// negative inside.
struct Plane {
    V3 normal{};
    F d{};
};

// One friction and restitution pair. 335FC8 passes its settings +10/+14
// to the ground passes and +18/+1C to the wall passes (both 0.2 / 0.012
// in the recorded settings).
struct Surface {
    F friction{}, restitution{};
};

namespace contacts {
// 333E88. Tests the eight corners of a segment against a plane. A corner
// qualifies when its signed distance is at most zero, its world
// acceleration along the normal is negative and its `touching` flag is
// still clear. A qualifying corner whose absolute normal speed is below 1
// sets `touching`. The qualifying corner with the smallest signed distance
// (lowest index on ties) is marked `deepest`, whatever its speed. Returns
// whether any flag was set.
// The fourth argument of the original (1 ground, 2 wall) is not read.
bool detect_corners(const Body& body, CornerFlags& flags, const Plane& plane);

// 334158. Tests the head sphere's lowest point (center − normal·radius)
// against a plane. Within 0.001 it stores the point in head.contact; with
// absolute normal speed below 0.1 it sets head.resting, otherwise with a
// negative normal speed head.impact. Returns whether a flag was set.
bool detect_head(const Body& shoulder, Head& head, const Plane& plane);

// 3343D8 for segment `index`, which owns `flags`. Each `deepest` corner
// receives an impact (3C6828). When index is not 0 and the segment's
// squared speed exceeds 3D9E0650 ((1/3.6)², 1 km/h), the same world point
// also gives the pelvis (segment 0) an impact in its own frame. Each
// `touching` corner then receives a support force (3C62C0) with load
// mass/count of touching corners and moment factor 1.
void respond_corners(std::array<Body, nodes.size()>& body, unsigned index,
                     const CornerFlags& flags, const Plane& plane, Surface surface);

// 3347E8. head.resting applies a support force to segment 2 at the
// contact with load equal to its mass. head.impact applies an impact to
// segment 2 and then one to the pelvis at the same world point.
void respond_head(std::array<Body, nodes.size()>& body, const Head& head,
                  const Plane& plane, Surface surface);
} // namespace contacts

// Return values of the detection calls, as 335FC8 keeps them at sp+4D0:
// one per segment and the head last. The loop uses entries 0 to 2 in the
// settling check and any entry to restart the time at D+10EC.
using ContactHits = std::array<bool, nodes.size() + 1>;

// 3364A0..336540, the ground passes of one substep: detect_corners for
// segments 0..10 with planes[i], detect_head with planes[2], then
// respond_corners for 0..10 and respond_head. Flags are not cleared here
// because 3375D8 reads them afterwards.
ContactHits ground_contacts(std::array<Body, nodes.size()>& body,
                            std::array<CornerFlags, nodes.size()>& flags, Head& head,
                            const std::array<Plane, nodes.size()>& planes, Surface surface);

// 336950..336A18, the wall passes after integration and 334BD8/331240.
// For each enabled segment in order: detect_corners, respond_corners and
// clear its flags. Then, if entry 11 is enabled, detect_head and
// respond_head with plane 11 and clear the head flags. Entries of `hits`
// that are not enabled keep their values, as in the original. Building
// the wall planes (338D78) and the closing call 338D18 stay with the caller.
void wall_contacts(std::array<Body, nodes.size()>& body,
                   std::array<CornerFlags, nodes.size()>& flags, Head& head,
                   const std::array<Plane, nodes.size() + 1>& planes,
                   const std::array<bool, nodes.size() + 1>& enabled, Surface surface,
                   ContactHits& hits);
} // namespace tt::fall
