#include "tt/rider_clearance.h"

namespace tt::fall::clearance {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
constexpr F kZero{};
constexpr F kOne = F::raw(0x3f800000);      // 3B3808
constexpr F kHalf = F::raw(0x3f000000);     // 3B36D0, 3B3728 (f28)
constexpr F kPi = F::raw(0x40490fda);       // 3B3730 (f26)
constexpr F kHalfPi = F::raw(0x3fc90fda);   // 3B3860
constexpr F kNinth = F::raw(0x3de38e38);    // 3B3894: 1/9
constexpr F kSeatLift = F::raw(0x3d4ccccc); // 3BB9A4: 0.05, chopped

void finish(Clearance& r, const ClearanceInput& in) {
    r.hit = r.detector.hit[0];                               // lw v0,234(sp) at 3BBC2C
    r.velocity = in.velocity;
    if (!r.hit) return;                                      // beql at 3BBC30 -> 3BBD78
    r.fall = true;                                           // jal 2E5740(B) at 3BBC64
    const V3& n = r.detector.plane[0].normal;                // sp+270..278
    const V3& v = in.velocity;                               // J+6C/70/74 -> sp+470..478
    r.dot = ((v.x * n.x) + (v.y * n.y)) + (v.z * n.z);       // 3BBC9C..3BBCB0
    if (r.dot < kZero) {                                     // c.lt f2,f20 (f20 = +0) at 3BBCB4
        const V3 s{n.x * r.dot, n.y * r.dot, n.z * r.dot};   // sp+4E0 -> sp+4D0 (3BBCD8..3BBD00)
        r.velocity = {v.x - s.x, v.y - s.y, v.z - s.z};      // 3BBD0C..3BBD38
        r.clipped = true;                                    // stored to J+6C/70/74 at 3BBD4C..3BBD64
    }
    r.flag = true;                                           // J+1D34 = 1 at 3BBD70
}

Clearance prepare(const ClearanceInput& in) {
    Clearance r;
    if (in.mode != 0 || in.seat != 0) return r;              // 3BB854..3BB864
    r.ran = true;

    // 3BB948..3BB9F4: seat point in the bike frame. Note the signs: x and z
    // subtract the seat shift, y adds it (3B0F80's seat point adds all three).
    r.seat_local.x = in.gx - in.seat_shift.x;                // 3404F8 − R+CC
    r.seat_local.y = (in.seat_shift.y + in.gy) + kSeatLift;  // (R+D0 + 340558) + 0.05
    r.seat_local.z = (in.gz - in.seat_shift.z) + in.fit;     // (3405B8 − R+D4) + 382418

    // 3BB9E4..3BBA4C: the peg of the leg chosen by the sign of −B+690.
    r.leg = leg(in.bike_angles.z);
    r.peg_local = {in.peg_x[r.leg], in.peg_y[r.leg], r.seat_local.z};

    // 3BBA50..3BBA8C: f20 = J+230 + J+1E8; the smaller of it and J+1EC.
    const F sum = in.pitch_alt + in.pitch;
    r.angle = in.limit < sum ? in.limit : sum;

    // 3BBA90..3BBAF0: turn (+0, J+1F0, +0) by 44EE18(−angle, +0, −J+24C).
    r.torso_turn = from_euler(-r.angle, kZero, -in.lean_alt);
    r.top_local = rotate(r.torso_turn, V3{kZero, in.torso, kZero});

    // 3BBAEC..3BBB50: 44EE18(B+68C, B+694, −B+690), then turn the three points.
    r.bike_turn = from_euler(in.bike_angles.x, in.bike_angles.y, in.bike_angles.z);
    const V3 top = rotate(r.bike_turn, r.top_local);         // sp+420
    const V3 seat = rotate(r.bike_turn, r.seat_local);       // sp+430
    const V3 peg = rotate(r.bike_turn, r.peg_local);         // sp+440

    // 3BBB74..3BBC08, in this order: seat, peg, then top + seat.
    const V3& o = in.bike_origin;                            // sp+410..418 = B+8F4..8FC
    r.seat_world = {seat.x + o.x, seat.y + o.y, seat.z + o.z};
    r.peg_world = {peg.x + o.x, peg.y + o.y, peg.z + o.z};
    r.head_world = {top.x + r.seat_world.x, top.y + r.seat_world.y, top.z + r.seat_world.z};

    // 3BB8E4..3BB944 / 3BBBE4..3BBC28: detector on the stack at sp+50.
    r.detector.clear();                                      // 338D18 at 3BB8F8
    r.detector.hint = in.hint;                               // sp+404 = J+C4C
    r.detector.radius[0] = kRadius;                          // sp+1D0
    r.detector.from[0] = {r.peg_world.x, r.peg_world.z};     // sp+50/54
    r.detector.to[0] = {r.head_world.x, r.head_world.z};     // sp+110/114
    return r;
}
} // namespace

ReachInput reach_input(const Skeleton& previous, V3 grip0, V3 grip1, V3 seat) {
    ReachInput in;
    in.grip0 = grip0;
    in.grip1 = grip1;
    in.seat = seat;
    in.pelvis = previous[kPelvis].len;
    in.lower_spine = previous[kLowerSpine].len;
    in.middle_spine = previous[kMiddleSpine].len;
    in.scapula = previous[kScapula].len;
    in.upper_arm = previous[kLUpperArm].len;
    in.forearm = previous[kLForearm].len;
    in.hand = previous[kLHand].len;
    return in;
}

Reach reach(const ReachInput& in) {
    Reach r;
    // 3B36C8..3B370C: grip midpoint in x and y, the larger z (g1.z on a tie).
    r.target.x = (in.grip0.x + in.grip1.x) * kHalf;
    r.target.y = (in.grip0.y + in.grip1.y) * kHalf;
    r.target.z = in.grip1.z < in.grip0.z ? in.grip0.z : in.grip1.z;

    // 3B3710..3B3770.
    r.offset = {r.target.x - in.seat.x, r.target.y - in.seat.y, r.target.z - in.seat.z};
    const F dy = r.offset.y, dz = r.offset.z;
    r.distance = ee::sqrt((dy * dy) + (dz * dz));            // sqrt.s f22 at 3B3778
    r.along_z = ee::abs(dz) / r.distance;                    // 3B3784
    r.along_y = ee::abs(dy) / r.distance;                    // 3B37AC

    // 3B3774..3B3810: bone lengths in call order.
    r.torso = ((in.pelvis + in.lower_spine) + in.middle_spine) + in.scapula;
    r.arm = (in.upper_arm + in.forearm) + in.hand;

    // 3B3800..3B3834: cosine rule for the angle at the seat between the
    // torso and the seat -> target line.
    const F rr = r.distance * r.distance;
    const F tt = r.torso * r.torso;
    const F rt = r.distance * r.torso;
    const F aa = r.arm * r.arm;
    r.cosine = (((rr + tt) - aa) * kHalf) / rt;

    // 3B3838..3B3854.
    const F cc = r.cosine * r.cosine;
    const F zc = r.along_z * r.cosine;
    r.sine = ee::sqrt(kOne - cc);                            // sqrt.s f2 at 3B3844
    const F ys = r.along_y * r.sine;
    r.sine_of = zc - ys;

    // 3B3858..3B387C: J+1E8.
    const F quarter_turn = kPi * kHalf;                      // f27 at 3B3744
    r.pitch = quarter_turn - (kHalfPi - posture::asin(r.sine_of));

    // 3B3880..3B38B0: J+1EC = 4A5B78(f12 = −dz, f13 = dy) − π·(1/9).
    const F turn = posture::atan2(-dz, dy);
    r.limit = turn - (kPi * kNinth);
    return r;
}

unsigned leg(F negated_roll) { return negated_roll < kZero ? 0u : 1u; }

Clearance clearance(const ClearanceInput& in, const walls::EdgeQuery& query) {
    Clearance r = prepare(in);
    if (!r.ran) return r;
    r.detector.detect(1, query);                             // 338D78(sp+50, 1) at 3BBC24
    finish(r, in);
    return r;
}

Clearance clearance(const ClearanceInput& in, std::span<const walls::Edge> candidates) {
    Clearance r = prepare(in);
    if (!r.ran) return r;
    r.detector.detect(1, candidates);
    finish(r, in);
    return r;
}

bool start_fall(bool enabled, std::int8_t kind, std::uint8_t& flags, std::int16_t& timer, std::int16_t start) {
    if (!enabled) return false;                              // 2E72E0 at 2E574C
    if (flags & 0x04) return false;                          // 2E5764
    if (kind == 2) return false;                             // lb F+486 at 2E5770
    flags = std::uint8_t(flags | 0x04);                      // sb at 2E5784
    timer = start;                                           // lhu 58333C, sh F+69E at 2E5790
    return true;
}

} // namespace tt::fall::clearance
