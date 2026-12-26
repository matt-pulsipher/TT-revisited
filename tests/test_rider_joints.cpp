// Synthetic checks for the detached rider's joint pass (3375D8). The
// expected values are hand-derived from the listing's terms on simple poses;
// nothing here is fitted to recorded motion.
#include "tt/rider_joints.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
using tt::fall::Body;
using tt::fall::JointState;
using Bodies = std::array<Body, tt::fall::nodes.size()>;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
bool near(F a, float b, float tolerance = 1e-4f) { return std::abs(a.host() - b) <= tolerance; }
bool near(V3 a, float x, float y, float z, float tolerance = 1e-4f) {
    return near(a.x, x, tolerance) && near(a.y, y, tolerance) && near(a.z, z, tolerance);
}
bool zero(V3 a) { return a.x.host() == 0.f && a.y.host() == 0.f && a.z.host() == 0.f; }

Bodies rest() {
    Bodies body;
    for (unsigned i = 0; i < body.size(); ++i) body[i] = Body::segment(i);
    return body;
}
const V3 up{f(0), f(1), f(0)};
const F h = f(1.f / 120);

// In EE arithmetic π/2 − asinf(1) is 2^-23, not zero, so aligned segments
// still receive 100·2^-23 (elbows, knees) and 144·2^-23 (spine) terms.
void at_rest_changes_nothing() {
    auto body = rest();
    JointState state;
    state.roll_time = f(.5f);
    tt::fall::constrain_joints(body, state, up, h);
    for (const auto& b : body)
        check(near(b.angular_acceleration, 0, 0, 0, 2e-5f), "Aligned resting segments only see the 2^-23 residual");
    check(body[5].angular_acceleration.x.host() == -100 * std::ldexp(1.f, -23) &&
              zero(body[0].angular_acceleration) && zero(body[3].angular_acceleration),
          "The resting residual is the listing's 100·angle term");
    check(state.roll_time.host() == 0.f, "The roll-over timer resets when the pelvis does not face the plane");
}

void damping_terms() {
    auto body = rest();
    JointState state;
    body[5].spin = {f(1), f(2), f(3)};
    body[10].spin = {f(-1), f(0), f(.5f)};
    body[1].spin = {f(1), f(2), f(3)};
    tt::fall::constrain_joints(body, state, up, h);
    // Elbows and knees damp the lower segment's whole spin by 20.
    check(near(body[5].angular_acceleration, -20, -40, -60), "Forearm spin is damped by 20");
    check(near(body[10].angular_acceleration, 20, 0, -10), "Shank spin is damped by 20");
    check(zero(body[3].angular_acceleration), "The upper segment receives no hinge reaction");
    // The middle spine damps its local Y component by 24 and X by 20 only.
    check(near(body[1].angular_acceleration, -20, -48, 0), "Spine damping acts along its own X and Y");
}

void elbow_twist_sign() {
    // Forearm turned about the shared long axis (X): 3375D8 adds
    // +100·angle·axis with no negation, so the term follows the twist.
    auto body = rest();
    JointState state;
    const float theta = .2f;
    body[5].rotation = about_x(f(theta));
    tt::fall::constrain_joints(body, state, up, h);
    // axis = −x of the half turn; the angle from z3 to z5 about −x is −θ.
    check(near(body[5].angular_acceleration, 100 * theta, 0, 0, 1e-3f),
          "Elbow spring adds 100·angle along the turned −X axis");
    check(zero(body[3].angular_acceleration), "Elbow spring has no reaction on the upper arm");

    auto knee = rest();
    knee[9].rotation = about_y(f(theta));
    tt::fall::constrain_joints(knee, state, up, h);
    check(near(knee[9].angular_acceleration, 0, 100 * theta, 0, 1e-3f),
          "Knee spring adds 100·angle about the half turn's Y");
}

void spine_bend_terms() {
    // The angles are whole angles between Z axes, not projections, so a
    // turn of the middle spine about Y registers on both axis terms.
    auto body = rest();
    JointState state;
    const float theta = .1f, c = std::cos(theta), s = std::sin(theta);
    body[1].rotation = about_y(f(theta));
    tt::fall::constrain_joints(body, state, up, h);
    // z0→z1 is +θ about y0 and +θ about x0 (dot(z1, x0 × z0) = 0 is not
    // negative). Both act on the middle spine along −y1 (144) and −x1 (100).
    check(near(body[1].angular_acceleration, -100 * theta * c, -144 * theta, 100 * theta * s, 1e-3f),
          "Middle spine terms use 144 along −y1 and 100 along −x1");
    // z1→z2 is −θ about y1 and +θ about x1, acting along −y2 and −x2.
    check(near(body[2].angular_acceleration, -100 * theta, 144 * theta, 0, 1e-3f),
          "Shoulder terms use the middle spine's axes for the angle");
    check(near(body[0].angular_acceleration, 0, 0, 0), "The pelvis receives no bend term");
}

void contact_pushes_elbow() {
    auto body = rest();
    JointState state;
    // Bend the forearm 90° about Z so the long axes are perpendicular.
    body[5].rotation = about_z(f(kHalfPi));
    auto base = body;
    JointState quiet;
    tt::fall::constrain_joints(base, quiet, up, h);

    state.corners[5].deepest[4] = true; // the other set is ignored
    auto ignored = body;
    tt::fall::constrain_joints(ignored, state, up, h);
    check(near(ignored[3].angular_acceleration, base[3].angular_acceleration.x.host(),
               base[3].angular_acceleration.y.host(), base[3].angular_acceleration.z.host(), 0),
          "Only the +130 corner set gates the push");

    state.corners[5].touching[6] = true;
    tt::fall::constrain_joints(body, state, up, h);
    // rotate(q3,−x) × rotate(q5,−x) = (−1,0,0) × (0,−1,0) = (0,0,1).
    const auto k = F::raw(0x429d1462).host();
    check(near(body[3].angular_acceleration - base[3].angular_acceleration, 0, 0, k, 1e-3f),
          "The upper arm is pushed by +78.54 about the bend normal");
    check(near(body[5].angular_acceleration - base[5].angular_acceleration, 0, 0, -k, 1e-3f),
          "The forearm receives the opposite push");
    check(near(body[4].angular_acceleration - base[4].angular_acceleration, 0, 0, 0, 0) &&
              near(body[6].angular_acceleration - base[6].angular_acceleration, 0, 0, 0, 0),
          "The other arm is not affected");

    auto parallel = rest();
    tt::fall::joints::push_apart(parallel[3], parallel[5], {f(-1), f(0), f(0)}, F::raw(0x429d1462));
    check(zero(parallel[3].angular_acceleration), "A straight arm has no push direction");
}

void spine_twist_flag() {
    auto body = rest();
    JointState state;
    state.spine_twist = true;
    tt::fall::constrain_joints(body, state, up, h);
    // EE multiplication makes rotate(identity, (2π,0,0)) one unit low.
    for (unsigned i = 0; i < 3; ++i)
        check(near(body[i].angular_acceleration, 6.2831850f, 0, 0), "The flag adds 2π about each spine segment's X");

    auto backwards = rest();
    backwards[0].spin = {f(-1), f(0), f(0)};
    tt::fall::constrain_joints(backwards, state, up, h);
    check(near(backwards[1].angular_acceleration, 0, 0, 0), "Backward pelvis spin suppresses the twist");
}

void roll_over_kick() {
    auto body = rest();
    JointState state;
    const V3 facing{f(0), f(0), f(-1)}; // pelvis +Z points into this plane
    for (unsigned i = 0; i < 4; ++i) state.corners[i].touching[0] = state.corners[i].deepest[1] = true;

    tt::fall::constrain_joints(body, state, facing, f(.1f));
    check(near(state.roll_time, .1f) && zero(body[0].angular_acceleration), "The kick waits for 0.125 s");
    tt::fall::constrain_joints(body, state, facing, f(.1f));
    check(near(state.roll_time, .2f), "The timer keeps accumulating");
    check(near(body[0].angular_acceleration.y, -62.831852f) && near(body[1].angular_acceleration.y, -31.415926f) &&
              near(body[2].angular_acceleration.y, -15.707963f),
          "Without positive Y spin the kick is −20π, −10π, −5π");
    for (unsigned i = 0; i < 3; ++i)
        check(!state.corners[i].touching[0] && !state.corners[i].deepest[1], "The kick clears spine corner flags");
    check(state.corners[3].touching[0] && state.corners[3].deepest[1], "Limb flags are kept");

    auto turning = rest();
    turning[0].spin = {f(0), f(1), f(0)};
    tt::fall::constrain_joints(turning, state, facing, f(.1f));
    check(near(turning[0].angular_acceleration.y, 62.831852f), "Positive Y spin selects +20π");

    tt::fall::constrain_joints(turning, state, up, f(.1f));
    check(state.roll_time.host() == 0.f, "Lifting the face resets the timer");
}
} // namespace

int main() {
    at_rest_changes_nothing();
    damping_terms();
    elbow_twist_sign();
    spine_bend_terms();
    contact_pushes_elbow();
    spine_twist_flag();
    roll_over_kick();
    std::cout << "TT detached rider joints passed\n";
}
