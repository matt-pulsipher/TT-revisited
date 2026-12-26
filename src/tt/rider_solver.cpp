// Seated motorcycle inverse kinematics. Refer to the common Riderman
// mathematics in gt4r/race/posture_solver.cpp for the corresponding car
// solver. TT gets its targets from a riding record, bypasses the steering
// wheel and gear gesture, and uses different arm and head conventions.
#include "tt/rider_targets.h"

namespace tt {
namespace {
using namespace posture;
namespace ee = gt3r::ee;
constexpr auto half = F::raw(0x3f000000);
const F pi = f(kPi), right_angle = f(kHalfPi), one = f(1);

F unit(F x) { return clamp(x, F{}, one); }
F arc(F x) { return right_angle - posture::asin(clamp(x, -one, one)); }
F square(F x) { return x*x; }
F length(V3 v) { return ee::sqrt(dot(v, v)); }

void twist(Bone& bone, F angle) {
    bone.q = turned(bone.q, bone_direction(bone), angle);
}

// 3E2810. Flex the reach a little before a hand reaches full extension.
// The axes describe the neutral limb and the plane in which it bends.
void joint(Bone& first, Bone& second, V3 root, V3 goal, V3 bend,
           V3 neutral, V3 across, F extension = {}, F softness = {}) {
    const F a = first.len, b = second.len + extension, span = a+b;
    V3 ray = goal - root;
    F d = ee::max(f(1e-5f), length(ray));
    if (d < span + softness) {
        const F gap = ee::abs(a-b);
        if (d < gap || d > span-softness) {
            const F reach = d < gap ? gap : (span-softness) + ((d-span) + softness)*half;
            ray = (ray*reach) * (one/d);
            d = reach;
        }
    }
    const F base = arc((square(d) + square(a) - square(b)) / ((d+d)*a));
    const F angle = arc((square(a) + square(b) - square(d)) / ((a+a)*b));
    const V3 along = ray * (one/d), normal = normalized(cross(along, bend));
    const V3 tangent = rotate(axis_angle(normal, right_angle), along);
    first.pos = root;
    // 44F488 -> 44F0C8 uses the shared plane alignment even if the
    // squared cross product underflows at 44F198. Retain EE rsqrt there.
    first.q = turned(align(neutral, across, along, tangent), normal, base);
    second.pos = bone_end(first);
    const V3 axis = normalized(cross(second.pos-root, along));
    second.q = turned(first.q, axis, pi - ee::max(radians(f(5)), angle));
}

// The two joints of the three-link spine take equal angles. Use the
// smaller admissible root, and the folded configuration if no root exists.
struct Bend { F base, angle; };
Bend spine_angles(F a, F b, F c, F distance) {
    const F sum = a+c, linear = sum*f(-2);
    const F constant = square(a)+square(b)+square(c)-square(distance)-(a+a)*c;
    const F det = (square(b)*linear)*linear - ((a*f(16))*c)*constant;
    if (det < F{}) {
        if (b >= sum) return {pi, F{}};
        const F angle = arc(b/sum);
        return {right_angle-angle, angle};
    }
    const F denominator = (a*f(8))*c, m = -b*linear, root = ee::sqrt(det);
    const F lo = (m-root)/denominator, hi = (m+root)/denominator;
    const auto valid = [](F x) { return x >= -one && x <= one; };
    const F x = valid(lo) ? lo : valid(hi) ? hi : -one;
    const F angle = ee::abs(arc(x)), sn = ee::sin(angle);
    const F u = b-sum*x, v = (a-c)*sn;
    const F scale = ee::rsqrt(one, square(u)+square(v));
    return {ee::abs(arc((u*scale)*(-x) + (v*scale)*sn)), angle};
}

// 3DA5C8. The pelvis follows the seat. The upper two segments share
// the heading change as the rider looks into a bend.
void spine(Skeleton& s, const RiderTargets& r) {
    auto& base = s[kPelvis];
    auto& low = s[kLowerSpine];
    auto& mid = s[kMiddleSpine];
    auto& top = s[kScapula];
    const auto& c = r.controls;
    base.pos = r.target.pelvis;
    base.q = turned(r.target.turn, z_axis(r.target.turn), -c.pelvis_roll);
    low.pos = bone_end(base);
    const V3 delta = r.target.chest - low.pos;
    const F d = length(delta);
    const auto bend = spine_angles(low.len, mid.len, top.len, d);
    const V3 ray = delta*(one/d);
    const V3 n = normalized(cross(ray, r.target.chest_forward));
    const V3 side = rotate(axis_angle(n, right_angle), ray);
    low.q = turned(align(axis_y(), -axis_z(), ray, side), n, bend.base);
    mid.pos = bone_end(low);
    const V3 axis = normalized(cross(normalized(mid.pos-low.pos), ray));
    mid.q = turned(low.q, axis, pi-bend.angle);
    top.pos = bone_end(mid);
    top.q = turned(mid.q, axis, pi-bend.angle);

    const F change = (c.twist-c.pelvis_twist)/(base.len+low.len);
    twist(base, c.pelvis_twist);
    twist(low, c.pelvis_twist + change*base.len);
    twist(mid, c.twist - change*low.len);
    twist(top, c.twist);
    V3 to = r.look-top.pos;
    to.y = F{};
    if (dot(to,to) > f(1e-4f)) {
        const V3 up = bone_direction(top);
        F a = signed_angle_about(rotate(top.q, axis_z()), normalized(to), up)*f(0.25f);
        if (up.y < F::raw(0x3e4ccccc)) a = a * unit(f(5)*up.y);
        const F limit = f(0.34906581f);
        a = clamp(a, -limit, limit) * c.gaze_twist;
        twist(top, a);
        twist(mid, a*half);
    }
    const auto q = top.q;
    const F scale = ee::rsqrt(one, square(q.x)+square(q.y)+square(q.z)+square(q.w));
    top.q = {q.x*scale, q.y*scale, q.z*scale, q.w*scale};
}

// 3DA1A0. Compute the fold direction in the clavicle's frame.
V3 elbow_side(Quat clavicle, V3 axis, V3 reach, F elbow, F palm) {
    const Mat3 local = matrix(conjugate(clavicle));
    const V3 d = normalized(transform(local, reach));
    V3 fold = d.z > F{} ? V3{F{},-d.z,d.y} : V3{-d.z,F{},d.y};
    if (dot(fold,fold) > F{}) fold = normalized(fold);
    F part = elbow * unit(d.z + half);
    if (palm > F{}) part = unit(ee::max(part, (palm*f(0.75f))/right_angle));
    fold = turned_towards(fold, axis, nullptr, part);
    fold = turned_towards(fold, -axis_y(), &axis, dot(d,axis));
    if (ee::abs(dot(fold,d)) > f(0.98999995f)) fold = d;
    if (dot(fold,fold) > F{}) fold = normalized(fold);
    return transform(transposed(local), fold);
}

// 3DABE8. Both of TT's hand solves start from the end of an extended
// forearm. The neutral arm's second axis is 45 degrees down and back.
void arm(Skeleton& s, const RiderTargets& r, int side) {
    auto& collar = s[side ? kRClavicle : kLClavicle];
    auto& upper = s[side ? kRUpperArm : kLUpperArm];
    auto& fore = s[side ? kRForearm : kLForearm];
    auto& hand = s[side ? kRHand : kLHand];
    const auto& back = s[kScapula];
    const auto& c = r.controls;
    const V3 axis = side ? -axis_x() : axis_x();
    const V3 socket = side ? back.right : back.left;
    const V3 grip = r.target.hand[side], palm = r.target.palm[side];
    const F bias = c.grip_side[side]-half;
    const Mat3 chest = matrix(back.q);
    collar.pos = transform(chest, socket)+back.pos;
    // Use the signed length directly. Even multiplication by a unit
    // axis can cost a low bit on the EE and move the wrist target.
    const V3 span{side ? -collar.len : collar.len, F{}, F{}};
    const V3 neutral = transform(chest, socket + span)+back.pos;
    const V3 offset = grip-neutral;
    const F ratio = unit(dot(offset,offset)/square(upper.len+fore.len+hand.len));
    const F reach = ee::max(ratio-half,F{});
    const F tilt = ((reach+reach) + (c.elbow[side]-half)*F::raw(0x3e999999)) + bias*F::raw(0x3d4ccccc);
    const F limit = F::raw(0x3ea0d97a);
    const F angle = clamp(tilt*limit, F{}, limit);
    collar.q = mul(back.q, about_y_z(side ? angle : -angle, F{}));
    const V3 shoulder = bone_end(collar);
    const V3 up = rotate(r.target.turn, c.head_up);
    const F slope = right_angle-angle_between(up,palm);
    const V3 bend = elbow_side(collar.q, axis, grip-shoulder, c.elbow[side], slope);
    const auto down = F::raw(0xbf3504f6);
    const V3 across{F{},down,down};
    joint(upper,fore,shoulder,grip,bend,axis,across,hand.len);
    hand.pos = bone_end(fore);
    hand.q = fore.q;
    auto reach_hand = [&](V3 wrist) {
        joint(upper,fore,shoulder,wrist,bend,axis,across,F{},f(0.02f));
        hand.pos = bone_end(fore);
    };
    if (c.hand_turn[side] > F{}) {
        const V3 tip = bone_end(hand);
        const Quat face = mul(between(-z_axis(hand.q), palm), fore.q);
        hand.q = slerp(fore.q, face, c.hand_turn[side]);
        hand.q = turned(hand.q, -z_axis(hand.q), (side ? bias : -bias)*right_angle);
        reach_hand(hand.pos + (tip-bone_end(hand)));
    }
    // 3DBA14. The editor clears +C0. Preserve the fingertips while
    // aligning the hand to the forearm, then fit the elbow again.
    if (c.keep_hands != 1) {
        const V3 tip = bone_end(hand);
        hand.q = mul(between(bone_direction(hand),bone_direction(fore)),hand.q);
        hand.q = turned(hand.q,z_axis(hand.q),(side ? -bias : bias)*right_angle);
        reach_hand((tip-bone_end(hand)) + hand.pos);
    }
    F turn = signed_angle_about(y_axis(fore.q), y_axis(hand.q), bone_direction(fore));
    if (!side && turn > right_angle) turn = turn-f(kTwoPi);
    if (side && turn < -right_angle) turn = turn+f(kTwoPi);
    twist(fore, turn*F::raw(side ? 0x3f2a7ef9 : 0x3f333333));
    twist(upper, turn*F::raw(side ? 0x3eaa7ef9 : 0x3e800000));
}

// 3DC290. The two foot targets may be different during a shift or
// when a foot is off the peg. Solve each leg from its own hip.
void leg(Skeleton& s, const RiderTargets& r, int side) {
    auto& thigh = s[side ? kRThigh : kLThigh];
    auto& shank = s[side ? kRShank : kLShank];
    auto& boot = s[side ? kRFoot : kLFoot];
    const auto& base = s[kPelvis];
    const auto& c = r.controls;
    const V3 socket = side ? base.right : base.left;
    const V3 goal = r.target.foot[side];
    const Mat3 m = matrix(base.q);
    const V3 hip = transform(m, socket) + base.pos;
    const V3 dir = normalized(transform(transposed(m), goal-hip));
    const F angle = (c.knee[side]*(side ? -half : half))*pi;
    const Quat q = mul(between(-axis_y(), dir), about_y(angle));
    const V3 bend = transform(m, z_axis(q));
    joint(thigh,shank,hip,goal,bend,-axis_y(),axis_z());
    const V3 outward = side ? -x_axis(base.q) : x_axis(base.q);
    const F lean = clamp(right_angle-arc(dot(z_axis(shank.q),outward)), F{}, right_angle);
    const F amount = lean*(c.shank_in[side]*half);
    const Quat roll = axis_angle(bone_direction(shank), side ? -amount : amount);
    shank.q = mul(roll, shank.q);
    boot.pos = bone_end(shank);
    boot.q = mul(roll,shank.q);
    twist(boot, (c.heel_roll[side]-half) * f(side ? -1.25663686f : 1.25663686f));
    const V3 toe_axis = x_axis(boot.q);
    boot.q = turned(boot.q, side ? -toe_axis : toe_axis, side ? -c.heel_tilt[side] : c.heel_tilt[side]);
}

// 44EF28 uses a different order from the Euler conversion for the bike.
Quat head_angles(F pitch, F yaw, F bank) {
    F sx,cx,sy,cy,sz,cz;
    ee::sincos(-pitch*half,sx,cx);
    ee::sincos(yaw*half,sy,cy);
    ee::sincos(bank*half,sz,cz);
    return {(sx*cy)*cz+(cx*sy)*sz, (cx*sy)*cz-(sx*cy)*sz,
            (sx*sy)*cz+(cx*cy)*sz, (cx*cy)*cz-(sx*sy)*sz};
}

// 3E2190. Fade the roll compensation near the inverted direction.
F level_head(V3 up, V3 forward, F pitch, F yaw, F part) {
    const V3 projected = without(up, forward);
    if (dot(projected,projected) == F{}) return F{};
    const V3 y = y_axis(head_angles(pitch, yaw, F{}));
    const F a = signed_angle_about(y, normalized(projected), forward);
    const F limit = F::raw(0x3ef14637), taper = F::raw(0x4016cbe3);
    F roll = clamp(a,-limit,limit);
    if (ee::abs(a) > taper) {
        const F fade = unit(F::raw(0x40bfffff) - F::raw(0x4007cfee)*ee::abs(a));
        roll = fade * (a < F{} ? -limit : limit);
    }
    const F amount = unit(dot(up,forward)*F::raw(0x411ffffd) + F::raw(0x4117fffd));
    return roll*(amount*part);
}

// 3DCD08 and 3E1E60. Normalize in world space before the local turn.
void head(Skeleton& s, const RiderTargets& r) {
    const auto& top = s[kScapula];
    auto& neck = s[kNeck];
    auto& skull = s[kCranium];
    const auto& c = r.controls;
    neck.pos = bone_end(top);
    neck.q = top.q;
    const V3 aim = r.look-bone_end(neck);
    F nod = c.nod;
    // 3DCE7C. The EE multiplier can distinguish which input is
    // second. Rounding the nod differently also rotates the cranium.
    if (dot(aim,aim) != F{}) nod = unit(dot(normalized(aim),bone_direction(neck))*half+half);
    neck.q = turned(neck.q, -x_axis(top.q), ((nod-half)*f(0.25f))*pi);
    skull.pos = bone_end(neck);
    const V3 ray = r.look-skull.pos;
    F pitch, yaw, bank;
    const F yaw_cap = F::raw(0x3fb4f4aa), pitch_cap = F::raw(0x3f714637);
    const auto pitch_limit = [&](F a) { return clamp(wrap(a,-pi),-pitch_cap,pitch_cap); };
    if (dot(ray,ray) != F{}) {
        const Quat inv = conjugate(neck.q);
        V3 forward = rotate(inv,normalized(ray));
        if (forward.z < ee::cos(yaw_cap)) {
            const V3 axis = cross(forward,axis_z());
            if (dot(axis,axis) > F::raw(0x3a83126e)) {
                const auto adjust = axis_angle(normalized(axis),arc(forward.z)-yaw_cap);
                forward = rotate(adjust,forward);
            } else {
                forward = {F{},ee::sin(yaw_cap),ee::cos(yaw_cap)};
            }
        }
        const F horizontal = square(forward.x)+square(forward.z);
        if (horizontal > F::raw(0x3c23d70a)) {
            F scale = c.head_yaw_range;
            if (horizontal <= F::raw(0x3d4ccccc))
                scale = scale * unit(F::raw(0x41c80001)*horizontal-f(0.25f));
            const F limit = scale*yaw_cap;
            yaw = clamp(wrap(posture::atan2(forward.x, forward.z), -pi), -limit, limit);
        }
        pitch = pitch_limit(posture::asin(clamp(forward.y,-one,one)));
        bank = level_head(rotate(inv,c.head_up),forward,pitch,yaw,c.head_up_part);
    }
    pitch = pitch_limit(pitch-c.head_pitch);
    skull.q = mul(neck.q,head_angles(pitch,yaw,bank));
    twist(neck,wrap(yaw,-right_angle));
    if (r.head_turn != F{}) skull.q = turned(skull.q,bone_direction(neck),r.head_turn);
}
} // namespace

void solve_rider(posture::Skeleton& skeleton, const RiderTargets& targets) {
    spine(skeleton,targets);
    for (int i = 0; i < 2; ++i) arm(skeleton,targets,i);
    for (int i = 0; i < 2; ++i) leg(skeleton,targets,i);
    head(skeleton,targets);
}
} // namespace tt
