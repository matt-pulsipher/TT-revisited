#include "tt/rider_walls.h"

#include "gt4r/sim/collide.h"

#include <cassert>

namespace tt::fall::walls {
namespace ee = gt3r::ee;

namespace {
const F kZero{};
const F kOne = F::raw(0x3f800000);
} // namespace

void Detector::clear() {
    // 338D18: words +1B4 and +1E4 of all twelve probes.
    time = {};
    hit = {};
}

void Detector::advance() { from = to; } // 338D48

Box Detector::box(unsigned n) const {
    assert(n <= kProbes);
    // 338D90..338E6C: min/max seeded from from[0]; a value below the
    // minimum is not compared with the maximum.
    auto take = [](F v, F& lo, F& hi) {
        if (v < lo) lo = v;
        else if (hi < v) hi = v;
    };
    F x0 = from[0].x, z0 = from[0].z, x1 = x0, z1 = z0;
    for (unsigned k = 1; k < n; ++k) take(from[k].x, x0, x1), take(from[k].z, z0, z1);
    for (unsigned k = 0; k < n; ++k) take(to[k].x, x0, x1), take(to[k].z, z0, z1);
    F grow = kZero; // 338E70..338EA4
    for (unsigned k = 0; k < n; ++k)
        if (grow < radius[k]) grow = radius[k];
    // 338EB0..338EC0 in the original's order (f15, f12, f13, f14).
    Box b;
    b.z1 = z1 + grow;
    b.x0 = x0 - grow;
    b.z0 = z0 - grow;
    b.x1 = x1 + grow;
    return b;
}

void Detector::edge(const Edge& e) {
    // 3ADBC8 rereads +1B0 each round; nothing in the loop writes it.
    for (unsigned i = 0; i < count; ++i) test_edge(*this, i, from[i], to[i], e.a, e.b, radius[i]);
}

void Detector::detect(unsigned n, std::span<const Edge> candidates) {
    assert(n <= kProbes);
    count = n; // 338D8C
    for (const Edge& e : candidates) edge(e);
}

void Detector::detect(unsigned n, const EdgeQuery& query) {
    assert(n <= kProbes);
    const Box b = box(n);
    std::vector<Edge> candidates;
    if (query) query(b, hint, candidates);
    detect(n, candidates);
}

bool intersect(Point p, Point q, Point a, Point b, F& t, F& u) {
    // 3AD950: w = p − a, e = b − a, d = q − p.
    const F wx = p.x - a.x, wz = p.z - a.z;
    const F ex = b.x - a.x, ez = b.z - a.z;
    const F dx = q.x - p.x, dz = q.z - p.z;
    const F den = (ez * dx) - (ex * dz);
    if (den == kZero) return false;
    u = ((wz * dx) - (wx * dz)) / den; // out+4
    t = ((wz * ex) - (wx * ez)) / den; // out+0
    return true;
}

F distance2(Point point, Point from, Point to) {
    // 3ADE68..3AE15C and its three repetitions. Every sum has two terms, so
    // the operand order within it does not change the result.
    const F dx = to.x - from.x, dz = to.z - from.z;
    const F along = ((dx * (point.x - from.x)) + (dz * (point.z - from.z))) / ((dx * dx) + (dz * dz));
    F rx, rz;
    if (along < kZero) {
        rx = point.x - from.x, rz = point.z - from.z;
    } else if (kOne < along) {
        rx = point.x - to.x, rz = point.z - to.z;
    } else {
        rx = point.x - (from.x + (dx * along));
        rz = point.z - (from.z + (dz * along));
    }
    return (rx * rx) + (rz * rz);
}

bool test_edge(Detector& det, unsigned i, Point s, Point e, Point a, Point b, F r) {
    assert(i < kProbes);
    const F ex = b.x - a.x, ez = b.z - a.z;
    const F dx = e.x - s.x, dz = e.z - s.z;
    if (kZero < ((ez * dx) - (ex * dz))) return false; // 3ADD94
    F t, u;
    if (!intersect(s, e, a, b, t, u)) return false; // 3ADDB4
    const F r2 = r * r;
    // 3ADDC8..3ADE08: the segments cross.
    bool hit = kZero <= t && t <= kOne && kZero <= u && u <= kOne;
    if (!hit) {
        // 3ADE68..3AE440: the wall's ends near the sweep. Both distances are
        // computed before either is compared.
        const F da = distance2(a, s, e), db = distance2(b, s, e);
        hit = da <= r2 || db <= r2;
    }
    if (!hit) {
        // 3AE450..3AE9B0: the sweep's ends near the wall.
        const F ds = distance2(s, a, b), de = distance2(e, a, b);
        hit = ds <= r2 || de <= r2;
    }
    if (!hit) return false;

    // 3AE9DC..3AEB00: the unit normal, turned against the sweep.
    const F k = ee::rsqrt(kOne, (ex * ex) + (ez * ez));
    F nz = ex * k, nx = -(ez * k);
    if (kZero < ((dx * nx) + (dz * nz))) nx = -nx, nz = -nz;
    // 3AEB40..3AEBC8: the edge moved toward the sweep by r.
    const F ox = nx * r, oz = nz * r;
    const Point a2{a.x + ox, a.z + oz}, b2{b.x + ox, b.z + oz};
    F when, along;
    if (!intersect(s, e, a2, b2, when, along)) return false;
    // 3AEBDC..3AEC2C: the earliest hit is kept; equal times keep the first.
    if (det.hit[i] && !(when < det.time[i])) return false;
    det.hit[i] = true;
    det.time[i] = when;
    // 3AEC3C..3AECA4: the plane through a (y = 0).
    det.plane[i].normal = {nx, kZero, nz};
    det.plane[i].d = -(((a.x * nx) + (kZero * kZero)) + (a.z * nz));
    return true;
}

EdgeQuery runway_edges(const gt4r::sim::collide::Walls& walls) {
    return [&walls](const Box& box, std::int32_t hint, std::vector<Edge>& out) {
        std::vector<int> listed;
        walls.each(hint, box.x0, box.z0, box.x1, box.z1, listed);
        const auto* points = walls.points();
        for (const int i : listed) {
            const auto& p = points[i];
            const auto& q = points[walls.next(i)];
            out.push_back({{p.x, p.z}, {q.x, q.z}});
        }
    };
}

} // namespace tt::fall::walls
