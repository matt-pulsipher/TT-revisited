#pragma once

// The detached rider's wall detector, GTWallDetector (RTTI
// DynamDoll::WallDetector, vtable 5D6FD8), US TT 338D18 / 338D48 / 338D78,
// the virtual 3ADB98, the edge callback 3ADB50, 3ADBC8 and the edge test
// 3ADCA8 with its line intersection 3AD950. GT4 Online 269A58 / 269AB8 /
// 24A7C8 / 24A780 / 24A7F8 / 24A8D8 / 24A580 are the same instruction for
// instruction apart from relocated call targets. See
// docs/specs/rider-walls.md.
//
// The detector sweeps up to twelve circles across the ground plane (x, z),
// each from `from[i]` to `to[i]` with its own radius, against the course's
// wall edges. For each probe it keeps the earliest hit: a time along the
// sweep and a vertical plane through the wall (rider_contacts.h::Plane),
// which 335FC8 hands to wall_contacts with the hit flags as `enabled`.
//
// The course query 34B6B8 → 385138 (the walls listed at a road triangle,
// clipped to a box) is not part of this file's arithmetic. The detector
// takes it as a callable that appends edges in the program's order.
// runway_edges adapts GT4R's gt4r::sim::collide::Walls::each (GT4 retail
// 0x395A38 / 0x3E6A58), the retail counterpart of 34B6B8 / 385138.

#include "tt/rider_contacts.h"

#include <array>
#include <cstdint>
#include <functional>
#include <span>
#include <vector>

namespace gt4r::sim::collide {
class Walls;
}

namespace tt::fall::walls {

constexpr unsigned kProbes = 12;

// A point on the ground plane. Detector points are 0x10-byte records; only
// x (+0) and z (+4) are read by these routines.
struct Point {
    F x{}, z{};
};

// A wall edge as 3ADB50 passes it to 3ADBC8: a wall vertex `a` (x at +0,
// z at +8) and the next vertex of its chain `b` (+10, or +10 + 16·link
// for a chain's last vertex, whose +C link is negative). Wall edges are
// one-sided: 3ADCA8 skips an edge by the sign of a cross product of its
// direction with the sweep, see test_edge.
struct Edge {
    Point a, b;
};

// The box 338D78 gives the virtual 3ADB98: the bounds of every from and to
// point of the active probes, grown by their largest radius (at least 0).
struct Box {
    F x0{}, z0{}, x1{}, z1{};
};

// The ordered candidate edges for a box: 34B6B8(course, 3ADB50, detector,
// hint, box). `hint` is the detector's +3B4 word, (cluster << 16) |
// triangle, or negative to look up the road under the box's middle. The
// callable appends to `out` in the order the course visits them. The
// original visits all walls listed at the road triangle whose segment is
// not wholly beyond one side of the box (385138). Another order changes
// only which of two exactly equal times (and planes) is kept; another set
// of edges changes the hits.
using EdgeQuery = std::function<void(const Box& box, std::int32_t hint, std::vector<Edge>& out)>;

// The detector record (+3B4 is its last known word). The course pointer (+3B0) and the
// vtable words (+3A0) belong to the caller's query.
struct Detector {
    std::array<Point, kProbes> from{};   // +0, 0x10 apart
    std::array<Point, kProbes> to{};     // +C0, 0x10 apart
    std::array<F, kProbes> radius{};     // +180
    unsigned count = 0;                  // +1B0: the probes in use, written by detect
    std::array<F, kProbes> time{};       // +1B4: sweep fraction of the kept hit
    std::array<bool, kProbes> hit{};     // +1E4: wall_contacts' `enabled`
    // +220, 0x20 apart: normal (nx, +0, nz) and d. The original's +C word
    // of each normal is a stale stack word and is not represented.
    std::array<Plane, kProbes> plane{};
    std::int32_t hint = -1;              // +3B4, passed to the query unchanged

    // 338D18: clears time and hit of all twelve probes. Points, radii,
    // count and planes are kept. 55F3D8 (the constructor) and 3B1F74 call
    // it before use, and 335FC8 calls it after its wall passes.
    void clear();
    // 338D48: from[k] = to[k] for all twelve probes (whole quadwords in the
    // original). No call site in TT was found; it is a direct transcription.
    void advance();
    // The box part of 338D78 for the first n probes. It starts from
    // from[0] whatever n is, as the original does.
    Box box(unsigned n) const;
    // 3ADBC8: runs test_edge for probes 0..count−1 against one edge.
    void edge(const Edge& e);
    // 338D78 with the edges already gathered for box(n): stores count = n
    // and runs edge() for each candidate in order. Hits accumulate with
    // earlier ones until clear().
    void detect(unsigned n, std::span<const Edge> candidates);
    // 338D78 → 3ADB98 → 34B6B8: asks `query` for box(n) and `hint`.
    void detect(unsigned n, const EdgeQuery& query);
};

// 3AD950: where the line p→q meets the line a→b, as fractions t along p→q
// and u along a→b. False, with t and u untouched, when the cross product
// of the two directions is zero.
bool intersect(Point p, Point q, Point a, Point b, F& t, F& u);

// The squared distance from `point` to the segment from→to, as 3ADCA8
// computes it (the projection fraction clamps to the nearer end).
F distance2(Point point, Point from, Point to);

// 3ADCA8 for probe i, sweeping a circle of radius r from s to e, against
// edge a→b. Returns whether the probe's record was written.
//  1. Skip when ((b−a).z·(e−s).x) − ((b−a).x·(e−s).z) > 0 or when the lines
//     are parallel (intersect fails).
//  2. A hit needs the segments to cross (0 ≤ t ≤ 1 and 0 ≤ u ≤ 1),
//     otherwise a, b within r of s→e, otherwise s, e within r of a→b
//     (squared distances ≤ r·r).
//  3. n is the unit normal (−(b−a).z, (b−a).x)/|b−a|, negated when it
//     points along the sweep (0 < dot). The edge moved by n·r is
//     intersected with s→e. A parallel result skips.
//  4. The fraction is stored when the probe has no hit yet or when it is
//     strictly earlier than the kept one. The plane is (n.x, 0, n.z) with
//     d = −((a.x·n.x + 0·0) + a.z·n.z).
// The fraction is not clamped to [0, 1].
bool test_edge(Detector& detector, unsigned i, Point s, Point e, Point a, Point b, F r);

// 34B6B8 → 385138 on a GT4R road: Walls::each with the box and hint, each
// listed wall vertex i paired with points()[next(i)].
EdgeQuery runway_edges(const gt4r::sim::collide::Walls& walls);

} // namespace tt::fall::walls
