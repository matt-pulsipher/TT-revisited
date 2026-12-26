// Synthetic checks for the detached rider's body-to-skeleton stage, 332208
// and 3E56D8. Expectations are geometric identities (inverses, round trips,
// clamps and chain consistency) on hand-made poses; nothing is fitted to
// recorded motion and no game data is read.
#include "tt/rider_writeback.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace tt::posture;
using tt::fall::Body;
using tt::fall::LimbClock;
using tt::fall::RelativePose;
using tt::fall::Transform;
namespace wb = tt::fall::writeback;
using Bodies = std::array<Body, tt::fall::nodes.size()>;

void check(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}
float h(F v) { return v.host(); }
bool near(F a, float b, float tolerance = 1e-4f) { return std::abs(h(a) - b) <= tolerance; }
bool near(V3 a, V3 b, float tolerance = 1e-4f) {
    return near(a.x, h(b.x), tolerance) && near(a.y, h(b.y), tolerance) && near(a.z, h(b.z), tolerance);
}
// Equal as rotations (q and −q).
bool same_turn(Quat a, Quat b, float tolerance = 1e-4f) {
    const float d = h(a.x) * h(b.x) + h(a.y) * h(b.y) + h(a.z) * h(b.z) + h(a.w) * h(b.w);
    return std::abs(std::abs(d) - 1.f) <= tolerance;
}
float length(Quat q) { return std::sqrt(h(q.x) * h(q.x) + h(q.y) * h(q.y) + h(q.z) * h(q.z) + h(q.w) * h(q.w)); }
F inverse_length(V3 d) { return f(1 / std::sqrt(h(dot(d, d)))); }
bool finite(V3 v) { return std::isfinite(h(v.x)) && std::isfinite(h(v.y)) && std::isfinite(h(v.z)); }

Quat turn(float x, float y, float z, float angle) {
    const float n = std::sqrt(x * x + y * y + z * z);
    return axis_angle({f(x / n), f(y / n), f(z / n)}, f(angle));
}

Skeleton figure() {
    std::array<F, 15> sizes{};
    const float values[15] = {.30f, .42f, .44f, .20f, .10f, .12f, .14f, .16f, .06f, .10f, .10f, 1.0f, .28f, .26f, .08f};
    for (int i = 0; i < 15; ++i) sizes[size_t(i)] = f(values[i]);
    Skeleton s = build_skeleton(sizes);
    // Turn some bones so that relative transforms are not trivial.
    const Quat turns[kNodes] = {
        turn(0, 1, 0, .3f),  turn(1, 0, 0, .4f),   turn(1, 0, 0, -.6f), turn(0, 0, 1, .2f),  turn(1, 0, 0, .5f),
        turn(1, 0, 0, -.7f), turn(0, 1, 0, .1f),   turn(1, 0, 0, .15f), turn(1, 0, 0, .1f),  turn(0, 1, 0, .05f),
        turn(0, 0, 1, -.9f), turn(0, 1, 1, .5f),   turn(0, 0, 1, .9f),  turn(0, 1, -1, .5f), turn(1, 0, 0, -.2f),
        turn(0, 0, 1, .1f),  turn(0, 0, 1, -.1f),  turn(1, 1, 0, .3f),  turn(1, -1, 0, .3f), turn(1, 0, 0, .1f)};
    for (int i = 0; i < kNodes; ++i) s[i].q = turns[i];
    wb::place_skeleton(s, {f(1), f(.9f), f(-2)});
    return s;
}

Bodies bodies_from(const Skeleton& s, V3 velocity) {
    Bodies body{};
    for (unsigned i = 0; i < body.size(); ++i) {
        body[i] = Body::segment(i);
        body[i].place(s[tt::fall::nodes[i]].pos, s[tt::fall::nodes[i]].q);
        body[i].velocity = velocity;
    }
    return body;
}

void transforms() {
    const Transform a{{f(1), f(2), f(3)}, turn(1, 2, 3, .7f)}, b{{f(-.5f), f(.25f), f(2)}, turn(-1, 0, 2, 1.1f)};
    const Transform ab = wb::compose(a, b);
    const Transform back = wb::compose(wb::inverse(a), ab);
    check(near(back.pos, b.pos) && same_turn(back.q, b.q), "inverse(a)∘(a∘b) = b");
    const Transform id = wb::compose(a, wb::inverse(a));
    check(near(id.pos, {f(0), f(0), f(0)}) && same_turn(id.q, identity()), "a∘a⁻¹ = identity");

    const Skeleton s = figure();
    const RelativePose rel = tt::fall::relative_pose(s);
    check(rel[kPelvis].pos.x == s[kPelvis].pos.x && rel[kPelvis].q.w == s[kPelvis].q.w,
          "relative_pose keeps the pelvis in world space");
    for (int i = 1; i < kNodes; ++i) {
        const Bone& p = s[wb::parent[size_t(i)]];
        const Transform w = wb::compose({p.pos, p.q}, rel[size_t(i)]);
        check(near(w.pos, s[i].pos) && same_turn(w.q, s[i].q), "parent∘relative = world for node " + std::to_string(i));
    }
    // 3C4910 and the aim target are the same point for a placed body.
    Body body = Body::segment(3);
    body.place(s[kLUpperArm].pos, s[kLUpperArm].q);
    check(near(wb::bone_frame(body).pos, s[kLUpperArm].pos) && near(wb::bone_origin(body), s[kLUpperArm].pos),
          "bone_frame and bone_origin recover the bone");
}

void rotations() {
    for (float angle : {.0f, .3f, 1.f, 2.5f, -1.2f}) {
        const Quat q = turn(.2f, -1, .4f, angle);
        const V3 v = wb::rotation_vector(q);
        check(std::abs(std::sqrt(h(dot(v, v))) - std::abs(angle)) < 1e-4f, "rotation vector length is the angle");
        check(same_turn(wb::from_rotation_vector(v), q), "exp(log(q)) = q");
    }
    const V3 zero = wb::rotation_vector(identity());
    check(near(zero, {f(0), f(0), f(0)}, 0), "identity has a zero rotation vector");
    check(wb::from_rotation_vector({f(0), f(5e-5f), f(0)}).w == f(1), "tiny rotation vectors give identity");

    const Quat q = turn(1, 2, -1, .8f);
    check(same_turn(wb::post_y(q, f(.6f)), mul(q, about_y(f(.6f)))), "post_y turns about the local y");
    check(same_turn(post_x(q, f(.6f)), mul(q, about_x(f(.6f)))), "post_x turns about the local x");
    check(wb::post_y(q, f(0)).x == q.x, "post_y with zero angle keeps q");

    for (const auto& e : {std::array<float, 3>{.3f, -.2f, .5f}, {-.6f, .4f, -.1f}, {1.f, .0f, -.9f}}) {
        const Quat spine = conjugate(from_euler(f(e[0]), f(e[1]), f(e[2])));
        const auto a = wb::spine_angles(spine);
        check(near(a.x, e[0]) && near(a.y, e[1]) && near(a.z, e[2]), "3305C8 inverts conjugate(44EE18)");
        const Quat arm = conjugate(wb::arm_rotation(f(e[0]), f(e[1]), f(e[2])));
        const auto b = wb::arm_angles(arm);
        check(near(b.x, e[0]) && near(b.y, e[1]) && near(b.z, e[2]), "3306F8 inverts conjugate(44ED08)");
    }
    const Quat n = wb::normalized({f(2), f(0), f(0), f(2)});
    check(near(n.x, .70710678f) && near(n.w, .70710678f), "normalized");
}

void aiming_and_limits() {
    Skeleton s = figure();
    Bone bone = s[kLThigh];
    const V3 target = bone.pos + V3{f(.3f), f(-.2f), f(.4f)};
    Bone full = bone;
    const V3 applied = wb::aim(full, target, f(1));
    const V3 d = target - bone.pos;
    check(near(bone_direction(full), d * inverse_length(d)), "gain 1 aims the bone at the target");
    const float a1 = std::sqrt(h(dot(applied, applied)));
    Bone part = bone;
    const V3 partial = wb::aim(part, target, F::raw(0x3f733333));
    check(std::abs(std::sqrt(h(dot(partial, partial))) - .95f * a1) < 1e-4f, "aim returns gain·angle·axis");
    Bone still = bone;
    check(near(wb::aim(still, bone.pos, f(1)), {f(0), f(0), f(0)}, 0) && still.q.x == bone.q.x,
          "a target at the bone leaves it");
    Bone along = bone;
    check(near(wb::aim(along, bone_end(bone), f(1)), {f(0), f(0), f(0)}, 0), "a target along the bone leaves it");

    // Wide limits keep the rotation; narrow ones clamp each angle.
    const Bone& parent = s[kPelvis];
    const wb::Limits wide{f(-3), f(3), f(-3), f(3), f(-3), f(3)};
    Bone free = bone;
    wb::limit(free, parent, wide, f(9.42478f), wb::Joint::spine);
    check(same_turn(free.q, bone.q), "wide spine limits keep the rotation");
    Bone arm = s[kLUpperArm];
    const Quat arm_before = arm.q;
    wb::limit(arm, s[kLClavicle], wide, f(9.42478f), wb::Joint::arm);
    check(same_turn(arm.q, arm_before), "wide arm limits keep the rotation");

    Bone tight = s[kLowerSpine];
    tight.q = mul(s[kPelvis].q, conjugate(from_euler(f(.5f), f(.4f), f(-.3f))));
    const wb::Limits box{f(-.1f), f(.1f), f(-.2f), f(.2f), f(-.25f), f(.25f)};
    const auto out = wb::limit(tight, s[kPelvis], box, f(9.42478f), wb::Joint::spine);
    check(near(out.x, .1f) && near(out.y, .2f) && near(out.z, -.25f), "limit returns the clamped angles");
    const auto local = wb::spine_angles(mul(conjugate(s[kPelvis].q), tight.q));
    check(near(local.x, .1f) && near(local.y, .2f) && near(local.z, -.25f), "limit writes the clamped rotation");
    check(std::abs(length(tight.q) - 1) < 1e-5f, "limit normalizes");

    // The rotation-vector test: with a tiny spin bound the bone turns by one radian.
    const Quat before = identity(), desired = turn(0, 0, 1, .5f);
    check(same_turn(wb::settle(before, desired, f(9.42478f)), desired), "settle keeps a permitted rotation");
    const Quat capped = wb::settle(before, desired, f(.1f));
    check(same_turn(capped, turn(0, 0, 1, 1)), "settle turns by exp(unit) past the bound");
}

void whole_skeleton() {
    const Skeleton seated = figure();
    const RelativePose rel = tt::fall::relative_pose(seated);
    const Bodies body = bodies_from(seated, {f(3), f(-1), f(.5f)});
    LimbClock clock;
    clock.time = f(.5f);
    const F spin = f(9.42478f), step = f(1.f / 60);

    Skeleton s = seated;
    tt::fall::write_skeleton(s, body, rel, clock, spin, step);
    for (int i = 0; i < kNodes; ++i) {
        check(std::abs(length(s[i].q) - 1) < 1e-5f, "unit rotation for node " + std::to_string(i));
        check(finite(s[i].pos), "finite position for node " + std::to_string(i));
        // Lengths and joint vectors are untouched.
        check(s[i].len == seated[i].len && s[i].vec.x == seated[i].vec.x, "dimensions kept");
    }
    check(near(s[kPelvis].pos, seated[kPelvis].pos) && same_turn(s[kPelvis].q, body[0].rotation),
          "pelvis from segment 0");
    // 3E47D8 chain: every child starts at its parent's end or joint.
    Skeleton chain = s;
    wb::place_skeleton(chain, s[kPelvis].pos);
    for (int i = 0; i < kNodes; ++i) check(near(chain[i].pos, s[i].pos, 0), "settled positions are the chain");
    check(near(s[kLShank].pos, bone_end(s[kLThigh])) && near(s[kCranium].pos, bone_end(s[kNeck])),
          "chain spot checks");
    // Without the head turn the neck, cranium, hands and feet keep their relative pose.
    for (int node : {kNeck, kCranium, kLHand, kRHand, kLFoot, kRFoot}) {
        const Bone& p = s[wb::parent[size_t(node)]];
        check(same_turn(wb::compose({p.pos, p.q}, rel[size_t(node)]).q, s[node].q),
              "relative follower " + std::to_string(node));
    }
    // The spine's first angle is at most −b·10° (b = 1 − 10·t, here 0).
    check(h(wb::spine_angles(mul(conjugate(s[kPelvis].q), s[kLowerSpine].q)).x) <= 1e-6f, "spine bend limit");
    Skeleton fresh = seated;
    LimbClock start;
    tt::fall::write_skeleton(fresh, body, rel, start, spin, step);
    check(h(wb::spine_angles(mul(conjugate(fresh[kPelvis].q), fresh[kLowerSpine].q)).x) <= -.1745f + 1e-4f,
          "at time 0 the spine bends at least 10°");
    // Elbows are within their hinge ranges after the write.
    const auto elbow = [](const Skeleton& k, int upper, int fore) {
        const F r = F::raw(0x3f3504f3);
        return h(signed_angle_about(bone_direction(k[upper]), bone_direction(k[fore]),
                                    rotate(k[upper].q, {f(0), r, -r})));
    };
    check(elbow(s, kLUpperArm, kLForearm) <= -.0872f + 1e-3f && elbow(s, kLUpperArm, kLForearm) >= -1.3963f - 1e-3f,
          "left elbow range");
    check(elbow(s, kRUpperArm, kRForearm) >= .0872f - 1e-3f && elbow(s, kRUpperArm, kRForearm) <= 1.3963f + 1e-3f,
          "right elbow range");

    // After the first contact the head turns; the turn is deterministic.
    LimbClock contact = clock;
    contact.first_contact = f(.1f);
    Skeleton looking = seated, again = seated;
    tt::fall::write_skeleton(looking, body, rel, contact, spin, step);
    tt::fall::write_skeleton(again, body, rel, contact, spin, step);
    check(!same_turn(looking[kNeck].q, s[kNeck].q, 1e-7f), "the head turns after the first contact");
    for (int i = 0; i < kNodes; ++i)
        check(looking[i].q.x.bits == again[i].q.x.bits && looking[i].pos.y.bits == again[i].pos.y.bits,
              "deterministic");
    // Style 1 fixes the direction; with no travel the other styles fall back to it.
    const Bodies still = bodies_from(seated, {f(0), f(0), f(0)});
    LimbClock fixed = contact, free = contact;
    fixed.style = 1;
    free.style = 3;
    Skeleton a = seated, b = seated;
    tt::fall::write_skeleton(a, still, rel, fixed, spin, step);
    tt::fall::write_skeleton(b, still, rel, free, spin, step);
    for (int i = 0; i < kNodes; ++i) check(a[i].q.y.bits == b[i].q.y.bits, "style 1 equals the fallback direction");
}
} // namespace

int main() {
    try {
        transforms();
        rotations();
        aiming_and_limits();
        whole_skeleton();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "rider writeback: ok\n";
    return 0;
}
