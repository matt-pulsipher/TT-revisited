#include "tt/rider_writeback.h"

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
// Raw constants of 332208 and its helpers.
const F k0001 = F::raw(0x38d1b717);  // 0.0001
const F k001 = F::raw(0x3c23d70a);   // 0.01
const F k095 = F::raw(0x3f733333);   // aim gain
const F negative_zero = F::raw(0x80000000); // 5F3748
const F d01 = F::raw(0x3ae4c386);    // 0.1°
const F d5 = F::raw(0x3db2b8c1), d8 = F::raw(0x3e0efa34), d10 = F::raw(0x3e32b8c1);
const F d20 = F::raw(0x3eb2b8c1), d25 = F::raw(0x3edf66f1), d35 = F::raw(0x3f1c61a8);
const F d45 = F::raw(0x3f490fda), d75 = F::raw(0x3fa78d35), d80 = F::raw(0x3fb2b8c1);
const F d125 = F::raw(0x400ba057);
const F pi = F::raw(0x40490fda);

using Bodies = std::array<Body, nodes.size()>;

void set(Bone& bone, const Transform& t) {
    bone.pos = t.pos;
    bone.q = t.q;
}
Transform frame(const Bone& bone) { return {bone.pos, bone.q}; }

// The child follows its parent with the recorded relative transform.
void follow(Skeleton& s, int node, const RelativePose& previous) {
    set(s[node], writeback::compose(frame(s[writeback::parent[size_t(node)]]), previous[size_t(node)]));
}

// A clamp written as two compares, as in 330908/330C78.
F bound(F v, F lo, F hi) {
    if (v < lo) return lo;
    if (hi < v) return hi;
    return v;
}

// 332F28..332F94 and 3334D8..333544: approach the target at π rad/s.
F approach(F current, F target, F interval) {
    if (current < target) {
        const F step = interval * pi;
        return target < current + step ? target - current : step;
    }
    if (target < current) {
        const F step = interval * (-pi);
        return current + step < target ? target - current : step;
    }
    return f(0);
}

// Seg 2's, then seg 0's local travel direction in its XY plane.
bool heading(const Body& body, V3& out) {
    V3 local = rotate(conjugate(body.rotation), body.velocity);
    local.z = f(0);
    const F sq = ((local.x * local.x) + (local.y * local.y)) + f(0);
    if (!(k001 < sq)) return false;
    out = local * ee::rsqrt(f(1), sq);
    return true;
}

// 3327B4..332C5C: after the first contact the neck and cranium turn toward
// the travel direction, at 8/s of the remaining rotation vector.
void turn_head(Skeleton& s, const Bodies& body, const LimbClock& clock, F interval) {
    V3 d{f(0), f(-1), f(0)};
    if (clock.style != 1 && !heading(body[2], d) && !heading(body[0], d)) d = {f(0), f(-1), f(0)};
    const Bone& scapula = s[kScapula];
    Quat neck_goal = post_x(scapula.q, d10 - (d.y * d5));
    neck_goal = writeback::post_y(neck_goal, d.x * d20);
    Quat head_goal = post_x(neck_goal, d10 - (d.y * d5));
    head_goal = writeback::post_y(head_goal, d.x * d25);
    const F rate = interval * f(8);
    auto& neck = s[kNeck];
    neck.q = mul(writeback::from_rotation_vector(
                     writeback::rotation_vector(mul(neck_goal, conjugate(neck.q))) * rate),
                 neck.q);
    auto& cranium = s[kCranium];
    cranium.pos = bone_end(neck);
    cranium.q = mul(writeback::from_rotation_vector(
                        writeback::rotation_vector(mul(head_goal, conjugate(cranium.q))) * rate),
                    cranium.q);
}

struct ArmSide {
    int clavicle, upper, fore;
    unsigned upper_body, fore_body;
    writeback::Limits shoulder;
    bool right;
};

// 332D24..3332BC (left) and 3332C0..3337F0 (right).
void pose_arm(Skeleton& s, const Bodies& body, const ArmSide& side, F moving, F interval,
              F max_spin) {
    auto& clavicle = s[side.clavicle];
    auto& upper = s[side.upper];
    auto& fore = s[side.fore];
    set(upper, writeback::bone_frame(body[side.upper_body]));
    upper.pos = bone_end(clavicle);
    writeback::aim(upper, writeback::bone_origin(body[side.fore_body]), k095);
    const auto angles = writeback::limit(upper, clavicle, side.shoulder, max_spin, writeback::Joint::arm);

    // The clavicle follows the shoulder's third angle.
    const V3 across = side.right ? -x_axis(s[kScapula].q) : x_axis(s[kScapula].q);
    const V3 axis = z_axis(clavicle.q);
    const V3 along = bone_direction(clavicle);
    F target = (-angles.z) * F::raw(0x3f400000); // 0.75
    target = side.right ? ee::min(ee::max(target, -d20), d5) : ee::min(ee::max(target, -d5), d20);
    const F current = signed_angle(across, along, axis);
    clavicle.q = turned(clavicle.q, axis, approach(current, target, interval));
    upper.pos = bone_end(clavicle);

    // The elbow hinge, about the upper arm's (0, r, −r).
    set(fore, writeback::bone_frame(body[side.fore_body]));
    fore.pos = bone_end(upper);
    const F r = F::raw(0x3f3504f3);
    const V3 hinge = rotate(upper.q, {f(0), r, -r});
    const F bend = signed_angle_about(bone_direction(upper), bone_direction(fore), hinge);
    const F rest = f(1) - moving;
    F elbow;
    if (side.right) {
        elbow = ee::max(bend, (moving * d8) + (rest * d5));
        elbow = ee::min(elbow, d80);
    } else {
        elbow = ee::max(bend, -d80);
        elbow = ee::min(elbow, -((moving * d8) + (rest * d5)));
    }
    fore.q = writeback::settle(fore.q, mul(axis_angle(hinge, elbow), upper.q), max_spin);
}
} // namespace

namespace writeback {
const std::array<int, kNodes> parent{
    -1,           kPelvis,      kLThigh,  kLShank,     kPelvis,     kRThigh,   kRShank,
    kPelvis,      kLowerSpine,  kMiddleSpine, kLClavicle, kLUpperArm, kRClavicle, kRUpperArm,
    kNeck,        kScapula,     kScapula, kLForearm,   kRForearm,   kScapula};

Transform compose(const Transform& p, const Transform& l) { return {rotate(p.q, l.pos) + p.pos, mul(p.q, l.q)}; }

Transform inverse(const Transform& t) {
    const Quat q = conjugate(t.q);
    return {rotate(q, -t.pos), q};
}

Transform bone_frame(const Body& b) { return {b.position - rotate(b.rotation, b.offset), b.rotation}; }

V3 bone_origin(const Body& b) { return rotate(b.rotation, -b.offset) + b.position; }

V3 rotation_vector(Quat q) {
    const F w = ee::min(ee::max(q.w, f(-1)), f(1));
    const F half = posture::acos(w);
    const F s = ee::sin(half);
    const F angle = half + half;
    V3 axis{f(1), f(0), f(0)};
    if (!(s == f(0))) {
        const F inv = f(1) / s;
        axis = {q.x * inv, q.y * inv, q.z * inv};
    }
    return axis * angle;
}

Quat from_rotation_vector(V3 v) {
    const F angle = ee::sqrt(dot(v, v));
    if (!(k0001 < ee::abs(angle))) return identity();
    return axis_angle(v * (f(1) / angle), angle);
}

Quat post_y(Quat q, F angle) {
    if (angle == f(0)) return q;
    F s, c;
    ee::sincos(angle * f(0.5f), s, c);
    const F n = (((q.x * q.x) + (q.y * q.y)) + (q.z * q.z)) + (q.w * q.w);
    const F k = (n + n) - f(1);
    const Quat t{((-q.z) * k) * s, q.w * s, (q.x * k) * s, (-q.y) * s};
    return {(q.x * c) + t.x, (q.y * c) + t.y, (q.z * c) + t.z, (q.w * c) + t.w};
}

V3 aim(Bone& bone, V3 target, F gain) {
    const V3 d = target - bone.pos;
    const F sq = dot(d, d);
    if (!(k0001 < sq)) return {};
    const V3 along = bone_direction(bone);
    const V3 to = d * ee::rsqrt(f(1), sq);
    const V3 c = cross(along, to);
    const F cs = dot(c, c);
    if (!(k0001 < cs)) return {};
    const V3 axis = c * ee::rsqrt(f(1), cs);
    const F angle = signed_angle(along, to, axis) * gain;
    bone.q = mul(axis_angle(axis, angle), bone.q);
    return axis * angle;
}

Euler spine_angles(Quat q) {
    Euler e;
    const V3 y = y_axis(q), z = z_axis(q);
    e.z = posture::atan2(y.x, y.y);
    const Quat about_z_turn = about_z(e.z);
    const V3 y1 = rotate(about_z_turn, y), z1 = rotate(about_z_turn, z);
    e.x = -posture::atan2(y1.z, y1.y);
    const V3 z2 = rotate(about_x(e.x), z1);
    e.y = -posture::atan2(z2.x, z2.z);
    return e;
}

Euler arm_angles(Quat q) {
    Euler e;
    const V3 x = x_axis(q), y = y_axis(q);
    e.y = posture::atan2(x.z, x.x);
    const Quat about_y_turn = about_y(e.y);
    const V3 x1 = rotate(about_y_turn, x), y1 = rotate(about_y_turn, y);
    e.z = -posture::atan2(x1.y, x1.x);
    const V3 y2 = rotate(about_z(e.z), y1);
    e.x = -posture::atan2(y2.z, y2.y);
    return e;
}

Quat arm_rotation(F x, F y, F z) {
    F sx, cx, sy, cy, sz, cz;
    ee::sincos(x * f(0.5f), sx, cx);
    ee::sincos(y * f(0.5f), sy, cy);
    ee::sincos(z * f(0.5f), sz, cz);
    const F a = sx * cy, b = cx * cy, c = sx * sy, d = cx * sy;
    return {(a * cz) - (d * sz), (d * cz) - (a * sz), (c * cz) + (b * sz), (b * cz) + (c * sz)};
}

Quat normalized(Quat q) {
    const F r = ee::rsqrt(f(1), (((q.x * q.x) + (q.y * q.y)) + (q.z * q.z)) + (q.w * q.w));
    return {q.x * r, q.y * r, q.z * r, q.w * r};
}

Quat settle(Quat before, Quat desired, F max_spin) {
    const V3 turn = rotation_vector(mul(conjugate(before), desired));
    const F sq = dot(turn, turn);
    Quat q = desired;
    if (max_spin * max_spin < sq) q = mul(before, from_rotation_vector(turn * ee::rsqrt(f(1), sq)));
    return normalized(q);
}

Euler limit(Bone& bone, const Bone& parent_bone, const Limits& lim, F max_spin, Joint joint) {
    const Quat before = bone.q;
    const Quat local = mul(conjugate(parent_bone.q), bone.q);
    Euler e = joint == Joint::spine ? spine_angles(local) : arm_angles(local);
    e.x = bound(e.x, lim[0], lim[1]);
    e.y = bound(e.y, lim[2], lim[3]);
    e.z = bound(e.z, lim[4], lim[5]);
    const Quat clamped =
        conjugate(joint == Joint::spine ? from_euler(e.x, e.y, e.z) : arm_rotation(e.x, e.y, e.z));
    bone.q = settle(before, mul(parent_bone.q, clamped), max_spin);
    return e;
}

void place_skeleton(Skeleton& s, V3 pelvis) {
    s[kPelvis].pos = pelvis;
    s[kLThigh].pos = rotate(s[kPelvis].q, s[kPelvis].left) + s[kPelvis].pos;
    s[kRThigh].pos = rotate(s[kPelvis].q, s[kPelvis].right) + s[kPelvis].pos;
    s[kLShank].pos = bone_end(s[kLThigh]);
    s[kRShank].pos = bone_end(s[kRThigh]);
    s[kLFoot].pos = bone_end(s[kLShank]);
    s[kRFoot].pos = bone_end(s[kRShank]);
    s[kLowerSpine].pos = bone_end(s[kPelvis]);
    s[kMiddleSpine].pos = bone_end(s[kLowerSpine]);
    s[kScapula].pos = bone_end(s[kMiddleSpine]);
    s[kLClavicle].pos = rotate(s[kScapula].q, s[kScapula].left) + s[kScapula].pos;
    s[kRClavicle].pos = rotate(s[kScapula].q, s[kScapula].right) + s[kScapula].pos;
    s[kLUpperArm].pos = bone_end(s[kLClavicle]);
    s[kRUpperArm].pos = bone_end(s[kRClavicle]);
    s[kLForearm].pos = bone_end(s[kLUpperArm]);
    s[kRForearm].pos = bone_end(s[kRUpperArm]);
    s[kNeck].pos = bone_end(s[kScapula]);
    s[kLHand].pos = bone_end(s[kLForearm]);
    s[kRHand].pos = bone_end(s[kRForearm]);
    s[kCranium].pos = bone_end(s[kNeck]);
}
} // namespace writeback

RelativePose relative_pose(const Skeleton& skeleton) {
    RelativePose world{};
    for (int i = 0; i < kNodes; ++i) world[size_t(i)] = frame(skeleton[i]);
    RelativePose out = world;
    for (int i = 1; i < kNodes; ++i)
        out[size_t(i)] = writeback::compose(writeback::inverse(world[size_t(writeback::parent[size_t(i)])]),
                                            world[size_t(i)]);
    return out;
}

void pose_from_bodies(Skeleton& s, const Bodies& body, const RelativePose& previous,
                      const LimbClock& clock, F max_spin, F step) {
    const F interval = f(1) / (f(1) / step); // 3360C8, then 3322F0
    const V3 v0 = body[0].velocity;
    const F speed = ee::sqrt(((v0.x * v0.x) + (v0.y * v0.y)) + (v0.z * v0.z));
    // 1.2·|v0| − 5/3: full at 2.22 m/s. 1 − 10·t: gone 0.1 s after the start.
    const F moving = clamp((F::raw(0x3f99999a) * speed) + F::raw(0xbfd55555), f(0), f(1));
    const F early = clamp((F::raw(0xc1200000) * clock.time) + F::raw(0x3f7fffff), f(0), f(1));
    const F rest = f(1) - moving;
    const F forward = (early * d10) + ((f(1) - early) * f(0));
    const F twist = (moving * d20) + (rest * d10);
    const F side = (moving * d20) + (rest * d5);
    const writeback::Limits spine{F::raw(0xbf1c61a8), -forward, -side, side, -twist, twist};

    // 332394..332670: the spine.
    set(s[kPelvis], writeback::bone_frame(body[0]));
    follow(s, kLowerSpine, previous);
    writeback::aim(s[kLowerSpine], writeback::bone_origin(body[1]), k095);
    writeback::limit(s[kLowerSpine], s[kPelvis], spine, max_spin, writeback::Joint::spine);
    set(s[kMiddleSpine], writeback::bone_frame(body[1]));
    s[kMiddleSpine].pos = bone_end(s[kLowerSpine]);
    writeback::aim(s[kMiddleSpine], writeback::bone_origin(body[2]), k095);
    writeback::limit(s[kMiddleSpine], s[kLowerSpine], spine, max_spin, writeback::Joint::spine);
    set(s[kScapula], writeback::bone_frame(body[2]));
    s[kScapula].pos = bone_end(s[kMiddleSpine]);
    writeback::limit(s[kScapula], s[kMiddleSpine], spine, max_spin, writeback::Joint::spine);

    // 332700..332C5C: the neck and cranium.
    follow(s, kNeck, previous);
    follow(s, kCranium, previous);
    if (f(0) <= clock.first_contact) turn_head(s, body, clock, interval);

    // 332C60..3337F0: clavicles and arms.
    follow(s, kLClavicle, previous);
    follow(s, kRClavicle, previous);
    const F shrug = (moving * d20) + (rest * d5);
    pose_arm(s, body,
             {kLClavicle, kLUpperArm, kLForearm, 3, 5,
              {-shrug, shrug, negative_zero, d80, F::raw(0xbf060a90), d75}, false},
             moving, interval, max_spin);
    pose_arm(s, body,
             {kRClavicle, kRUpperArm, kRForearm, 4, 6, {-shrug, shrug, -d80, f(0), -d75, F::raw(0x3f060a90)}, true},
             moving, interval, max_spin);
    follow(s, kLHand, previous);
    follow(s, kRHand, previous);

    // 333804..333E38: the legs.
    const F spread = (moving * d35) + (rest * d5);
    const F knee = (moving * d20) + (rest * d5);
    const F slack = rest * d01;
    const F knee_twist = (moving * d10) + slack;
    const F knee_roll = (moving * d20) + slack;
    const Bone& pelvis = s[kPelvis];
    auto& lt = s[kLThigh];
    set(lt, writeback::bone_frame(body[7]));
    lt.pos = rotate(pelvis.q, pelvis.left) + pelvis.pos;
    writeback::aim(lt, writeback::bone_origin(body[9]), k095);
    writeback::limit(lt, pelvis, {negative_zero, d75, -spread, f(0), -d45, -d10}, max_spin,
                     writeback::Joint::spine);
    auto& ls = s[kLShank];
    set(ls, writeback::bone_frame(body[9]));
    ls.pos = bone_end(lt);
    writeback::limit(ls, lt, {-d125, -knee, -knee_roll, f(0), -knee_twist, knee_twist}, max_spin,
                     writeback::Joint::spine);
    follow(s, kLFoot, previous);

    auto& rt = s[kRThigh];
    set(rt, writeback::bone_frame(body[8]));
    rt.pos = rotate(pelvis.q, pelvis.right) + pelvis.pos;
    writeback::aim(rt, writeback::bone_origin(body[10]), k095);
    writeback::limit(rt, pelvis, {negative_zero, d75, negative_zero, spread, d10, d45}, max_spin,
                     writeback::Joint::spine);
    auto& rs = s[kRShank];
    set(rs, writeback::bone_frame(body[10]));
    rs.pos = bone_end(rt);
    writeback::limit(rs, rt, {-d125, -knee, negative_zero, knee_roll, -knee_twist, knee_twist}, max_spin,
                     writeback::Joint::spine);
    follow(s, kRFoot, previous);
}

void settle_skeleton(Skeleton& s) {
    for (auto& bone : s.bone) bone.q = writeback::normalized(bone.q);
    writeback::place_skeleton(s, s[kPelvis].pos);
}

void write_skeleton(Skeleton& s, const std::array<Body, nodes.size()>& body, const RelativePose& previous,
                    const LimbClock& clock, F max_spin, F step) {
    pose_from_bodies(s, body, previous, clock, max_spin, step);
    settle_skeleton(s);
}
} // namespace tt::fall
