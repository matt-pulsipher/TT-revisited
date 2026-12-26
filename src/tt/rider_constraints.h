#pragma once

// The detached rider's two correction calls after integration, US TT
// 334BD8 (limb limits) and 331240 (segment joint pulls), GT4 Online Beta
// 265918 / 261F80. Apart from call targets every word equals the Beta's.
// 335FC8 runs them once per substep, after the integration and flag
// clearing and before the wall contact group. See
// docs/specs/rider-constraints.md.
//
// limit_limbs turns limb orientations directly and changes limb velocities
// and spins. pull_joints only adds to the force and torque accumulators
// (through Body::apply_joint, 3C6110). Those accumulators are resolved by
// the next substep's first resolve (3C5B68), so after the last substep they
// carry into the next frame.

#include "tt/rider_contacts.h"

#include <array>
#include <cstdint>

namespace tt::fall {

// Doll-level words read by 334BD8 and by its call site. The caller keeps
// them with the doll and passes the same record every substep.
struct LimbClock {
    F time{};                // D+10E0: 0 at construction, += h after each substep's wall group
    F first_contact = posture::f(-1); // D+10EC: −1 at construction (32FBB8), then the time of the first hit
    F delay{};               // D+10F0: 0.5 + 0.25·u, drawn at construction
    std::int32_t style{};    // D+10D4: 1 disables 334BD8; 2 picks the left leg in the mixed case

    // 6A38..6A48. 335FC8 also adds h to D+10E4 here; that clock is not read
    // by these calls and stays with the caller.
    void tick(F step) { time = time + step; }
};

// The construction draws at 3B21D8..3B2320 from the producer's generator
// word (a local of 3B0F80 at its sp+400, caller-owned). Each draw advances
// seed = seed·0x0900D309 + 1 (mod 2³²) and returns the word as an unsigned
// value times 2⁻³² (2F800000) with the EE's chopped int conversion.
F unit_draw(std::uint32_t& seed);
// A zero descriptor draws the style: below 3E999999 (0.3) gives 2, below
// 3F199999 (0.6) gives 3, otherwise 4. A non-zero descriptor is kept and
// takes no draw. The delay always takes one draw: (0.25·u) + 0.5.
// first_contact is −1 and time is 0, as 32FBB8 leaves them.
LimbClock start_limb_clock(std::int32_t descriptor, std::uint32_t& seed);

// Which limbs 334BD8 turned. A limb counts when its upper or its lower
// segment was turned, and only those limbs get the velocity blend.
struct LimbCorrections {
    bool left_arm = false, right_arm = false; // segments 3, 5 and 4, 6
    bool left_leg = false, right_leg = false; // segments 7, 9 and 8, 10
};

// 334BD8(D, h). Returns without changes if first_contact < 0,
// time − first_contact < delay, style == 1 or the pelvis's horizontal
// squared speed vx² + vz² < 41F6E9DF ((20/3.6)², 20 km/h). The pelvis's
// diagonal axes rotate(q0, (r, ±r, 0)), r = 3F3504F3, against its
// velocity select at most two limbs. Each selected limb's upper segment is
// turned back towards its limit at a capped rate, then its lower segment,
// and corrected limbs get spin zero and velocity 0.9·v0 + 0.1·v. `step` is
// h = dt / D[10DC]. Quaternions are not renormalized.
LimbCorrections limit_limbs(std::array<Body, nodes.size()>& body, const LimbClock& clock, F step);

// 331240(D). Spring pulls between the spine segments (0–1, 1–2, gain 0.5)
// and across the elbows (3–5, 4–6, gain 5): eight Body::apply_joint calls
// in the listing's order. Reads only positions, orientations, half sizes
// and offsets; writes only force and torque.
void pull_joints(std::array<Body, nodes.size()>& body);

namespace constraints {
// 336828..336868: while first_contact is negative, any of this substep's
// twelve ground detection results (ContactHits, sp+4D0) sets it to time.
void note_first_contact(LimbClock& clock, const ContactHits& hits);
// 33686C..3368C0: 334BD8 runs only when 3F000000 (0.5) < dot(z_axis(q0), n0),
// n0 being the normal of segment 0's ground plane (sp+370).
bool limbs_due(const Body& pelvis, V3 pelvis_plane_normal);
} // namespace constraints

// 336828..3368D4 in order: note_first_contact, limit_limbs when limbs_due,
// then pull_joints unconditionally. Call it after the integration loop,
// the corner flag clears and the head flag clears of a substep, and before
// wall_contacts. Then tick the clock after wall_contacts and 338D18.
LimbCorrections correct_after_integration(std::array<Body, nodes.size()>& body,
                                          LimbClock& clock, const ContactHits& hits,
                                          V3 pelvis_plane_normal, F step);
} // namespace tt::fall
