#include "tt/rider_targets.h"

namespace tt {
using namespace gt4r;
using namespace posture;
namespace ee = gt3r::ee;

RidingRecord RidingRecord::read(ByteSpan data) {
    if (data.size() != 0x140) throw FormatError("Expected a TT riding record");
    RidingRecord r;
    for (u32 i = 0; i < r.values.size(); ++i) r.values[i] = F::raw(rd32(data, i*4));
    return r;
}

RiderTargets rider_targets(const RidingRecord& record, const Skeleton& s) {
    const auto v = [&](u32 off) { return record.at(off); };
    const auto vec = [&](u32 off) { return V3{v(off), v(off+4), v(off+8)}; };
    const auto flip = [](V3 x) { return V3{-x.x, x.y, -x.z}; };
    const auto unit = [](F x) { return clamp(x, f(0), f(1)); };
    constexpr auto quarter_pi = F::raw(0x3f490fda), half_pi = F::raw(0x3fc90fda);
    constexpr auto twist_limit = F::raw(0x3f714637);

    RiderTargets out{};
    auto& c = out.controls;
    auto& t = out.target;

    // 380BE0. The record has already taken the turn of the handlebars.
    const V3 origin = vec(0x14);
    const Quat rotation = from_euler(v(0x20), v(0x24), v(0x28));
    t.turn = mul(rotation, {f(0), f(1), f(0), f(0)});
    const auto world = [&](V3 x) { return rotate(t.turn, x) + origin; };
    const V3 seat = flip(vec(0x2c));
    V3 grips[2];
    for (u32 side = 0; side < 2; ++side) {
        const u32 k = 4*side;
        const V3 g = vec(0x38 + 12*side);
        grips[side] = {-g.x, g.y + F::raw(0x3c75c28f), -(g.z - F::raw(0x3ca3d70a))};
        t.hand[side] = world(grips[side]);
        t.palm[side] = rotate(t.turn, flip(vec(0x68 + 12*side)));
        t.foot[side] = world(flip(vec(0x50 + 12*side)));
        c.elbow[side] = unit(v(0x80+k));
        c.shank_in[side] = unit(v(0x88+k));
        c.heel_tilt[side] = clamp(v(0x90+k), -quarter_pi, quarter_pi);
        c.knee[side] = unit(v(0x98+k));
        c.hand_turn[side] = unit(v(0xf0+k));
    }
    c.grip_side[1] = unit(v(0)*f(0.5f) + f(0.5f));
    c.keep_hands = 1;
    c.head_pitch = v(0xa0);
    out.head_turn = v(0xb8);
    c.lean = clamp(v(0xa4), -quarter_pi, quarter_pi);
    c.twist = clamp(v(0xac), -twist_limit, twist_limit);
    c.pelvis_twist = clamp(v(0xb0), -twist_limit, twist_limit);
    c.pelvis_roll = clamp(v(0xb4), -twist_limit, twist_limit);
    c.head_up_part = c.head_yaw_range = f(0.75f);
    F sn, cs;
    ee::sincos(-v(0xbc), sn, cs);
    c.head_up = rotate(rotation, rotate(about_x((-quarter_pi - v(0x20)) + v(0xa8)), {sn, cs, f(0)}));
    out.look = world(flip(vec(0xc0)));

    // 3D8018. Sagittal reach uses the average hand height and the
    // farther-forward hand in the solver's frame.
    const F y = (grips[0].y + grips[1].y) * f(0.5f) - seat.y;
    const F z = ee::max(grips[0].z, grips[1].z) - seat.z;
    const F d = ee::sqrt(y*y + z*z);
    const F body = ((s[kPelvis].len + s[kLowerSpine].len) + s[kMiddleSpine].len) + s[kScapula].len;
    const F arm = (s[kLUpperArm].len + s[kLForearm].len) + s[kLHand].len;
    if (!(d > F{}) || !(body > F{}) || !(arm > F{})) throw FormatError("Invalid TT pose geometry");
    const F a = (((d*d + body*body) - arm*arm) * f(0.5f)) / (d*body);
    const F b = ee::sqrt(f(1) - a*a);
    const F angle = posture::asin((ee::abs(z) / d) * a - (ee::abs(y) / d) * b);
    out.minimum_pitch = half_pi - (half_pi - angle);
    out.maximum_pitch = posture::atan2(z, y) - f(kPi) * F::raw(0x3de38e38);
    out.pitch = ee::min(out.minimum_pitch + v(0xa8), out.maximum_pitch);

    // 3D85B0. Offsets to the pelvis and chest are in the rider frame,
    // except for the separate world Y adjustment. Bound the spine last.
    const F sine = ee::sin(out.pitch), cosine = ee::cos(out.pitch);
    const auto axis = V3{f(0), -sine, cosine};
    const V3 direction = rotate(axis_angle(axis, c.lean), {f(0), cosine, sine});
    t.chest_forward = rotate(t.turn, -axis);
    const V3 pelvis = seat + vec(0xcc);
    t.pelvis = world(pelvis);
    t.chest = world(((direction * body) * v(0x100) + vec(0xd8)) + pelvis) + V3{f(0), v(0xe4), f(0)};
    const V3 delta = t.chest - t.pelvis;
    const F d2 = dot(delta, delta), max_part = v(0x104);
    if (((body*body)*max_part)*max_part < d2) {
        const V3 axis_to_chest = delta * ee::rsqrt(f(1), d2);
        t.chest = t.pelvis + (axis_to_chest * body) * max_part;
    }
    return out;
}

// 381488. Apply the inverse first. The two translations cannot be
// combined without changing the rounding of positions in world space.
void carry_rider(Skeleton& s,const RiderFrame& previous,const RiderFrame& current) {
    const auto rotation = [](const RiderFrame& p) {
        return from_euler(p.angles.x,p.angles.y,p.angles.z);
    };
    const auto inverse=conjugate(rotation(previous));
    const auto shift=rotate(inverse,-previous.origin);
    const auto now=rotation(current);
    for (auto& bone:s.bone) {
        const auto local=rotate(inverse,bone.pos)+shift;
        bone.pos=rotate(now,local)+current.origin;
        bone.q=mul(now,mul(inverse,bone.q));
    }
}

} // namespace tt
