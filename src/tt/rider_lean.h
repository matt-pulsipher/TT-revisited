#pragma once

// Torso angle block of the primary riding producer: 3B0F80, 3B953C..3B9B50 (TT US 1.00).
// It finishes the lean and twist springs, runs the head-level spring (R+BC), the
// forward-pitch springs and the pitch and roll transients, and writes the record
// angles R+A4 (lean), R+A8 (pitch), R+AC (twist) and R+BC (head level).
// See docs/specs/rider-lean.md.
//
// Offsets use J = B+A10 for the seat and R = J+310. Every field is a word the
// original reads or writes; arithmetic is EE single precision in program order.
// 3B9534 and 3B9538 belong to the head-pitch spring before this block (R+A0, J+1F4);
// 3B953C is where its J+10 reset path rejoins, so it is the first instruction here.

#include "gt4r/race/posture_math.h"

#include <cstdint>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words this block carries from one tick to the next. Value-initialized is all
// zeros. Placement (3B0440..3B094C) also zeroes them, except pitch and pitch_alt,
// which it sets to 382538(profile) (3B087C / 3B08D4).
struct TorsoLean {
    posture::F lean{};                     // J+23C: R+A4 before the roll transient
    posture::F lean_velocity{};            // J+240
    posture::F lean_alt{};                 // J+24C: same goal as lean (read at 3BBAAC)
    posture::F lean_alt_velocity{};        // J+250
    posture::F twist{};                    // R+AC: the position is the record word
    posture::F twist_velocity{};           // J+1FC
    posture::F head_level{};               // R+BC: the position is the record word
    posture::F head_level_velocity{};      // J+18C
    posture::F pitch{};                    // J+218: R+A8 before the pitch transient
    posture::F pitch_velocity{};           // J+21C
    posture::F pitch_transient{};          // J+224
    posture::F pitch_transient_velocity{}; // J+228
    posture::F roll_transient{};           // J+244
    posture::F roll_transient_velocity{};  // J+248
    posture::F pitch_alt{};                // J+230: follows J+238 (read at 3BBA48)
    posture::F pitch_alt_velocity{};       // J+234
};

// Values 3B0F80 holds when it reaches 3B953C. None of them is written inside
// 3B953C..3B9B50.
struct TorsoLeanInput {
    // Stiffness terms 3B7668..3B76D0 left in the accumulators: 0 + (goal - x) * 400.
    // See drive_400(). The positions are not written between there and 3B953C.
    posture::F lean_drive{};        // sp+700: goal sp+8C4, x = J+23C
    posture::F lean_alt_drive{};    // sp+720: goal sp+8C4, x = J+24C
    posture::F twist_drive{};       // sp+780: goal f4 (3B7604..3B7664), x = R+AC
    posture::F head_level_scale{};  // 382448(sp+410): profile 04, exponent 17, x 0.01
    posture::F pitch_angle{};       // R+20 through sp+190: this tick's bike pitch (3B2F6C)
    posture::F roll_angle{};        // R+28 through sp+198: this tick's bike roll
    posture::F previous_pitch{};    // J+19C = R+20 before 3B2F6C (3B29E0)
    posture::F previous_roll{};     // J+1A4 = R+28 before 3B2F6C (3B2A00)
    posture::F pitch_goal{};        // J+220, stored by 3B7718..3B79FC
    posture::F pitch_alt_goal{};    // J+238, stored by 3B7718..3B79FC
    posture::F stiffness = posture::F::raw(0x41c80000); // sp+A28: 25 (3B3DAC), 400 at 3B79CC
    posture::F damping = posture::F::raw(0x41200000);   // sp+A2C: 10 (3B3DD8), 20 at 3B79D0
    bool near_bank_limit{};         // sp+9D4 = 2E57A8(B) < 10 deg (3B2604 / 3B2668)
    std::int32_t mode{};            // J+1D68, reread at 3B9AA8
    posture::F step = posture::F::raw(0x3c888888); // f29 = frame+100 = 1/60 (3B186C)
};

struct TorsoLeanResult {
    posture::F lean{};             // R+A4 = J+23C + J+244 (3B9B3C..3B9B50)
    posture::F pitch{};            // R+A8 (3B9AE0..3B9AF8, or 5 deg at 3B9B14)
    posture::F twist{};            // R+AC (same word as TorsoLean::twist)
    posture::F head_level{};       // R+BC (same word as TorsoLean::head_level)
    posture::F head_level_goal{};  // sp+8C4 at 3B9640, before the +-30 deg limit
    posture::F roll_limit{};       // f5 at 3B9984: the bound on J+244
};

// 3B953C..3B9B50. Updates the histories in the order the program does and returns
// the record words. The caller stores the result into R.
TorsoLeanResult torso_lean(TorsoLean& s, const TorsoLeanInput& in);

// The pieces, exposed for tests and for callers that assemble the inputs.

// 3B7668..3B76D0, outside this block: the 400 term the three springs start with.
posture::F drive_400(posture::F goal, posture::F x);
// 3B9620..3B9640: -R+28 times the profile scale.
posture::F head_level_goal(posture::F roll_angle, posture::F scale);
// 3B9950..3B9984: min(max(1/3 |roll| - 5 deg, 0), 5 deg), with the program's constants.
posture::F roll_limit(posture::F roll_angle);
// 3B9728..3B9754 and 3B9A04..3B9A30: a goal held within [0, 50 deg].
posture::F pitch_goal_limit(posture::F goal);
} // namespace tt::fall
