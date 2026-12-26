#include "tt/rider_grips.h"

#include "base/ee_math.h"

namespace tt::grips {
namespace {
using gt3r::ee::madd;
using gt3r::ee::msub;
using gt3r::s32;
using gt3r::u32;
using Row = std::array<F, 4>;

F word(gt4r::ByteSpan d, size_t at) { return F::raw(gt4r::rd32(d, at)); }
V3 triple(gt4r::ByteSpan d, size_t at) { return {word(d, at), word(d, at + 4), word(d, at + 8)}; }

const F kZero = F::raw(0), kOne = F::raw(0x3F800000);

// 4751FC: vf28 = (1,0,0,0), vf29 = (0,1,0,0), vf30 = vf0 rotated, vf31 = vf0.
Matrix identity() {
    Matrix m;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) m.row[i][j] = i == j ? kOne : kZero;
    return m;
}

// 4755EC: row3 = row0·x + row1·y + row2·z + row3·1 on the accumulator.
void translate(Matrix& m, V3 t) {
    for (int l = 0; l < 4; ++l) {
        F acc = m.row[0][l] * t.x;
        acc = madd(acc, m.row[1][l], t.y);
        acc = madd(acc, m.row[2][l], t.z);
        m.row[3][l] = madd(acc, m.row[3][l], kOne);
    }
}

// Micro program 0x10..0x50 on one lane. I takes effect in the pair after the
// one that loads it, so the coefficients pair with x³, x⁵, x⁷ and x⁹.
F sine(F x) {
    const F x2 = x * x, x4 = x2 * x2, x3 = x2 * x, x5 = x4 * x, x7 = x4 * x3, x9 = x4 * x5;
    F acc = x3 * F::raw(0xBE2AAAA4);
    acc = madd(acc, x5, F::raw(0x3C08873E));
    acc = madd(acc, x7, F::raw(0xB94FB21F));
    acc = madd(acc, x, kOne);
    return madd(acc, x9, F::raw(0x362E9C14));
}

// One lane of 4750F8. Fold the angle into [−90°, 90°] around a cosine.
// k = trunc(a/180) and the sign of a choose the shift and the sign.
F reduce(F a) {
    const F ninety = F::raw(0x42B40000), pi = F::raw(0x40490FDB);
    const s32 k = gt3r::ee::to_int(a * F::raw(0x3BB60B61));
    const s32 negative = s32(a.bits) >> 31;
    F r = (ninety - a) * F::raw(0x3C8EFA35);
    r = r - F::raw(u32(negative) & pi.bits);
    r = r + gt3r::ee::int_to_f(k) * pi;
    return r * F::raw((u32(k + negative) & 1) << 31 | kOne.bits);
}

// 453C20 (w = 1, implied) and 453D20 (w read). Products are matrix × vector
// and the sums run left to right.
V3 point(const Matrix& m, V3 p) {
    V3 out;
    F* lane[3] = {&out.x, &out.y, &out.z};
    for (int l = 0; l < 3; ++l)
        *lane[l] = ((m.row[0][l] * p.x + m.row[1][l] * p.y) + m.row[2][l] * p.z) + m.row[3][l];
    return out;
}
V3 direction(const Matrix& m, V3 v) {
    V3 out;
    F* lane[3] = {&out.x, &out.y, &out.z};
    for (int l = 0; l < 3; ++l)
        *lane[l] = ((m.row[0][l] * v.x + m.row[1][l] * v.y) + m.row[2][l] * v.z) + m.row[3][l] * kZero;
    return out;
}
} // namespace

Geometry Geometry::parse(gt4r::ByteSpan d) {
    if (d.size() < 0xCC) throw gt4r::FormatError("Truncated bike rig for grips");
    Geometry g;
    g.head = triple(d, 0x04);
    g.lower_y = word(d, 0x14);
    g.lower_z = word(d, 0x18);
    g.steer_min = word(d, 0x2C);
    g.steer_max = word(d, 0x30);
    for (size_t i = 0; i < 2; ++i) {
        // 340820..340960 index the pair at 0x9C + 0x18 × (side xor 1).
        g.grip[i] = triple(d, 0x9C + 0x18 * (i ^ 1));
        g.axis[i] = triple(d, 0xA8 + 0x18 * (i ^ 1));
    }
    return g;
}

SinCos sin_cos_degrees(F degrees) {
    // vf1.x from a − 90 (cos(a − 90°) = sin a), vf1.y from a.
    return {sine(reduce(degrees - F::raw(0x42B40000))), sine(reduce(degrees))};
}

F rake_degrees(const Geometry& rig) {
    const F dy = rig.lower_y - rig.head.y;
    const F dz = rig.lower_z - rig.head.z;
    return gt3r::ee::atan(dz / dy) * F::raw(0x42652EE1);
}

Matrix bar_matrix(const Geometry& rig, F steering) {
    Matrix m = identity();
    translate(m, rig.head);

    // Program 0x78: row1 = row1·c + row2·s, row2 = row2·c − row1·s.
    const auto x = sin_cos_degrees(rake_degrees(rig));
    const Row y_axis = m.row[1];
    for (int l = 0; l < 4; ++l) {
        m.row[1][l] = madd(m.row[1][l] * x.cos, m.row[2][l], x.sin);
        m.row[2][l] = msub(m.row[2][l] * x.cos, y_axis[l], x.sin);
    }

    // 3409A0 checks the lower limit first, then the upper one.
    if (steering < rig.steer_min) steering = rig.steer_min;
    else if (rig.steer_max < steering) steering = rig.steer_max;

    // Program 0xB8: row2 = row0·s + row2·c, row0 = row0·c − row2·s.
    const auto y = sin_cos_degrees(steering * F::raw(0x43340000) / F::raw(0x40490FDA));
    const Row z_axis = m.row[2];
    for (int l = 0; l < 4; ++l) {
        m.row[2][l] = madd(m.row[0][l] * y.sin, m.row[2][l], y.cos);
        m.row[0][l] = msub(m.row[0][l] * y.cos, z_axis[l], y.sin);
    }
    return m;
}

Targets targets(const Geometry& rig, F steering, bool primary) {
    const Matrix m = bar_matrix(rig, steering);
    Targets out;
    const F h = F::raw(0x3F34FDF3), minus_h = F::raw(0xBF34FDF3);
    const V3 fixed[2] = {{h, minus_h, kZero}, {minus_h, minus_h, kZero}};
    for (size_t i = 0; i < 2; ++i) {
        out.grip[i] = point(m, rig.grip[i]);
        out.axis[i] = direction(m, primary ? rig.axis[i] : fixed[i]);
    }
    return out;
}

} // namespace tt::grips
