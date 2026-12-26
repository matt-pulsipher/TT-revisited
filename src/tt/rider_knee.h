#pragma once

// Knee spread of the primary riding producer 3B0F80 (TT US 1.00): the knee block
// 3B6970..3B6D5C inside the per-leg loop 3B61B0..3B6DB8, and its spring step
// 3B91E0..3B92BC. It writes the record words R+98 / R+9C (knee spread of leg 0 / 1,
// limited to [0, 1]) and the velocities J+1DC / J+1E0. See docs/specs/rider-knee.md.
//
// Offsets use J = B+A10 (producer a0), R = J+310 and S = producer a2, the previous
// fitted skeleton. Every field is a word the original reads or writes; arithmetic is
// EE single precision in program order. The foot, heel (R+90/94) and arm words the
// same loop touches are inputs here or are left out.

#include "gt4r/race/posture_math.h"

#include <cstdint>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words carried from one tick to the next. Value-initialized is placement
// (3AF120): R+98 = R+9C = 0.5 at 3B0028 / 3B0048 and J+1DC = J+1E0 = 0 at
// 3B005C / 3B006C. On the reset tick (J+10 set) 3B3670..3B36B0 then copies J+1E4
// into both spreads before the knee block runs; see snap_knees().
struct KneeSpread {
    posture::F spread[2] = {posture::F::raw(0x3f000000), posture::F::raw(0x3f000000)}; // R+98 / R+9C
    posture::F velocity[2]{};        // J+1DC / J+1E0 (3AD3E8 / 3AD3F8 on J+40)
};

// Values for one pass of the loop, as they stand when it reaches 3B6970.
struct KneeLegInput {
    posture::V3 knee{};              // S+110 (leg 0) / S+160 (leg 1), copied to sp+8A0 by 3AECE8 at 3B69D4 / 3B69F4
    posture::F peg_x{};              // 340690(sp+140, leg, 0): geometry D+D8 (leg 0) / D+CC (leg 1), BikeRig::pegs[leg].x
    bool foot_free{};                // *fp = sp+890 / 894 when read at 3B6B40 (3B5DC8 / 3B5DE0, 3B62D8)
    bool other_foot_free{};          // sp+890 + 4*(leg^1) when read at 3B6B60 / 3B6B98 (leg 1 sees leg 0's pass)
    bool lean_hold{};                // *s2 = sp+860 / 864, see road_holds()
    bool turn_hold{};                // *s3 = sp+868 / 86C, see road_holds()
};

struct KneeInput {
    KneeLegInput leg[2];
    bool seated{true};               // sp+9DC = !detaching && !standing (3B26D0..3B26E4)
    bool standing{};                 // sp+9D8 = seat_zero && !detaching && B+7A1 bit 01 (3B26A8..3B26C8)
    bool spread{};                   // sp+9CC = 3AD848(3404D8(sp+140)) (3B2634); rider_stride's `spread`
    posture::V3 ground_normal{};     // J+C2C / C30 / C34: road plane refreshed at 32EA24 before 3B0F80
    posture::F ground_offset{};      // J+C38
    posture::V3 origin{};            // *sp+1C0/1C4/1C8 = J+190..198 = previous tick's R+14 (3B29B0)
    posture::V3 angles{};            // *sp+190/194/198 = previous tick's R+20/24/28, read at 3B2DB0
    posture::F reach{};              // 3823B8(sp+410): profile byte +01 (signed), exponent +14; see knee_reach()
    posture::F opening{};            // J+1E4 (3AD408), written only on the reset tick at 3B3670
    posture::F held_stiffness = posture::F::raw(0x40800000); // sp+A4C: 4 at 3B4388; Dirt: 100 at 3B5150
    posture::F held_damping = posture::F::raw(0x40800000);   // sp+A50: = A4C at 3B43C4; Dirt: 20 at 3B5170
    posture::F rate = posture::F::raw(0x42700000);           // f30 = sp+114 = frame+104 = 60 (3B1844)
    posture::F step = posture::F::raw(0x3c888888);           // f29 = frame+100 = 1/60 (3B186C)
};

// The arm 3B6970..3B6D5C took for one leg.
enum class KneeArm : std::uint8_t {
    ground,   // seated, knee within 0.08 of the road: 3B6B04..3B6B28 -> 3B6D14
    lean,     // seated, lean_hold: 3B6C1C..3B6C44 -> 3B6D50
    turn,     // seated, turn_hold: 3B6C54..3B6CA0 -> 3B6D54
    push,     // seated, inboard > 0.055: 3B6CE8..3B6D1C
    hold,     // seated, 0.03 < inboard <= 0.055: 3B6CD8..3B6CE4
    relax,    // seated, inboard <= 0.03: 3B6D20..3B6D58
    standing, // sp+9D8: 3B6B3C..3B6BC0 -> 3B6D50
    release,  // neither flag: 3B6BCC -> 3B6D3C
};

struct KneeLegControl {
    KneeArm arm{};
    posture::V3 local{};             // sp+8A0..8A8 after 3B6AB4..3B6AD0: knee in the previous rider frame
    posture::F height{};             // f20 at 3B6A80: knee distance above the road plane
    posture::F inboard{};            // f21 after 3B6AE8: (leg ? 1 : -1) * (peg_x - local.x)
    posture::F goal{};               // the spring goal of lean / turn / relax / standing / release (else 0)
    posture::F acceleration{};       // sp+680 / 690 at 3B6D5C
    posture::F stiffness{};          // *s5 = sp+7B0 / 7B4 after the block (100 unless an arm wrote it)
    posture::F damping{};            // *A74 = sp+7C0 / 7C4 after the block (20 unless an arm wrote it)
};

struct KneeResult {
    KneeLegControl leg[2];
    posture::F spread[2]{};          // R+98 / R+9C after 3B92BC (same words as KneeSpread::spread)
};

// One leg of 3B6970..3B6D5C. Writes s.velocity[leg] in the ground and hold arms
// only; the spread itself moves in knee_step().
KneeLegControl knee_control(KneeSpread& s, int leg, const KneeInput& in);

// 3B91E0..3B92BC: both legs integrate (leg 0 then leg 1), then both are limited to
// [0, 1], stopping the velocity at a limit.
void knee_step(KneeSpread& s, const KneeLegControl (&control)[2], posture::F step);

// The loop's two knee passes followed by the spring step. The caller stores
// result.spread into R+98 / R+9C.
KneeResult knee_spread(KneeSpread& s, const KneeInput& in);

// The pieces, exposed for tests and for callers that assemble the inputs.

// 3B6A20..3B6A80: ((p.x*n.x + p.y*n.y) + p.z*n.z) + d.
posture::F knee_height(posture::V3 knee, posture::V3 normal, posture::F offset);
// 3B2DB0..3B2DF8 and 3AEDA8 at 3B6A90: rotate(conjugate(from_euler(angles)), knee - origin).
posture::V3 knee_local(posture::V3 knee, posture::V3 origin, posture::V3 angles);
// 3823B8: profile_length(int8 at +01, exponent at +14).
posture::F knee_reach(std::int8_t value, std::uint8_t exponent);
// 3B6B3C..3B6BAC: the standing goal.
posture::F standing_goal(bool spread, bool foot_free, bool other_foot_free);

// 3B3AF8..3B3B7C, the road producer of the hold flags. The Dirt block (profile
// byte +00 == 3, sp+9EC) zeroes all four at 3B517C..3B518C and may set sp+860
// (3B5250) or sp+864 (3B5820) again; pass those explicitly.
struct KneeHolds {
    bool lean[2]{};                  // sp+860 / 864
    bool turn[2]{};                  // sp+868 / 86C
};
// roll = this tick's R+28 (= -B+690), tuck = sp+9E0, side = sp+9B4 = 2FE590(B) = (int8)B+7CF.
KneeHolds road_holds(posture::F roll, bool tuck, std::int8_t side);

// 3B3670..3B36B0, reset tick only (3B31D8 skips it while J+10 == 0): R+98 = R+9C = J+1E4.
void snap_knees(KneeSpread& s, posture::F opening);
} // namespace tt::fall
