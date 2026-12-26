#pragma once

// Seated rider wall clearance, TT US 1.00. Two pieces:
//
//  - reach(): the reset-only block 3B36C8..3B38B4 of the riding producer
//    3B0F80 (gate 3B36B4..3B36C4: 3ACC80 = J+10 != 0). From the grip targets,
//    the seat point and seven bone lengths of the previous fitted skeleton it
//    stores the torso length J+1F0, the torso pitch J+1E8 that brings the
//    shoulders within arm's reach of the grips, and the pitch limit J+1EC.
//  - clearance(): 3BB810(J, B), tail-jumped from 32EF68 on seat zero after
//    32F0D0 -> 3B0F80. It sweeps one wall-detector circle (radius 0.2) from
//    the world peg point to the world top of the torso. On a hit it calls
//    2E5740(B) (TT starts the bike's fall: B+7A1 |= 04, F+69E = 58333C),
//    removes the into-wall part of the seated velocity J+6C..74 when it
//    points into the wall, and sets J+1D34 = 1.
//
// Offsets use J (3BB810 a0, B+A10), R = J+310 and B (a1). See
// docs/specs/rider-clearance.md. Arithmetic is EE single precision in the
// program's order; every product keeps the instruction's fs*ft order.

#include "tt/rider_walls.h"

#include "gt4r/race/posture_math.h"
#include "gt4r/race/posture_solver.h"

#include <array>
#include <cstdint>
#include <span>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall::clearance {

using posture::F;
using posture::V3;

// ---- 3B36C8..3B38B4 (reset only) ------------------------------------------

// Values the block reads. None of them is written inside the block.
struct ReachInput {
    V3 grip0{};     // sp+4A0..4A8: grips::targets index 0 (negative X grip)
    V3 grip1{};     // sp+4B0..4B8: grips::targets index 1 (positive X grip)
    V3 seat{};      // sp+470..478: rider_velocity seat_base()
    // vf5 (3D9358 = lwc1 +40) of the previous fitted skeleton S = sp+998.
    F pelvis{};        // S+000, node 0  (kPelvis)
    F lower_spine{};   // S+250, node 7  (kLowerSpine)
    F middle_spine{};  // S+2A0, node 8  (kMiddleSpine)
    F scapula{};       // S+2F0, node 9  (kScapula)
    F upper_arm{};     // S+360, node 10 (kLUpperArm)
    F forearm{};       // S+400, node 11 (kLForearm)
    F hand{};          // S+590, node 17 (kLHand)
};

// Reads the seven lengths from a posture::Skeleton (Bone::len). Only the left
// arm enters the block.
ReachInput reach_input(const posture::Skeleton& previous, V3 grip0, V3 grip1, V3 seat);

// What the block computes, in order. Only torso, pitch and limit survive it
// (J+1F0, J+1E8, J+1EC through 3AD438 / 3AD418 / 3AD428 on the J+40 handle).
struct Reach {
    V3 target{};     // ((g0.x + g1.x)·0.5, (g0.y + g1.y)·0.5, g1.z < g0.z ? g0.z : g1.z)
    V3 offset{};     // sp+580..588 = target − seat (x is stored and not read again)
    F distance{};    // f22 = sqrt.s((dy·dy) + (dz·dz)), the y-z distance seat → target
    F along_z{};     // f21 = |dz| / distance
    F along_y{};     // f23 = |dy| / distance (before the multiply at 3B384C)
    F torso{};       // f25 = ((S0 + S250) + S2A0) + S2F0             -> J+1F0
    F arm{};         // f20 = (S360 + S400) + S590 (before squaring)
    F cosine{};      // f1 = ((((r·r) + (t·t)) − (a·a))·0.5) / (r·t)
    F sine{};        // f2 = sqrt.s(1 − c·c)
    F sine_of{};     // f21 = (along_z·c) − (along_y·s), the asin argument
    F pitch{};       // f27 = (π·0.5) − (3FC90FDA − asin(sine_of))        -> J+1E8
    F limit{};       // atan2(−dz, dy) − π·(1/9)                           -> J+1EC
};

// 3B36C8..3B38B4. The caller runs it only when J+10 != 0 (the same reset tick
// as knee_opening, after it) and stores pitch, limit and torso.
Reach reach(const ReachInput& in);

// ---- 3BB810 ----------------------------------------------------------------

// The circle radius 3E4CCCCC (0.2, chopped) stored at the detector's +180.
inline constexpr F kRadius = F::raw(0x3e4ccccc);

// What 3BB810 reads.
struct ClearanceInput {
    std::int32_t mode{};      // J+1D68: returns unless 0
    std::int32_t seat{};      // J+1D60: returns unless 0
    V3 bike_angles{};         // (B+68C, B+694, −B+690), as rider_velocity SeatedInput
    V3 bike_origin{};         // B+8F4/8F8/8FC
    V3 seat_shift{};          // R+CC/D0/D4 (3ACB40/50/60 on the R handle)
    // Bike geometry view 340408(sp+10, B). Each accessor already includes
    // the option record term when 4172F0() is non-null.
    F gx{}, gy{}, gz{};       // 3404F8, 340558, 3405B8 (the f12 argument is unused)
    F fit{};                  // 382418(sp+20): 381890(...)·0.01
    // 340690(view, leg) and 3406D0(view, leg) for leg 0 and 1:
    // D+CC/D0 + 12·(leg ^ 1), 3406D0 adding +0 when the option record exists.
    std::array<F, 2> peg_x{}, peg_y{};
    F torso{};                // J+1F0 (3AD438)
    F pitch{};                // J+1E8 (3AD418)
    F limit{};                // J+1EC (3AD428)
    F pitch_alt{};            // J+230 (3AD538), rider_lean Lean::pitch_alt
    F lean_alt{};             // J+24C (3AD5A8), rider_lean Lean::lean_alt
    std::int32_t hint = -1;   // J+C4C, the detector's +3B4
    V3 velocity{};            // J+6C/70/74 (3ACE08/18/28 on the J+40 handle)
};

// The leg 3BB9E4 picks: 0 when (−B+690) < +0 (c.lt), otherwise 1.
unsigned leg(F negated_roll);

struct Clearance {
    bool ran{};               // false: J+1D68 or J+1D60 was nonzero, nothing below was computed
    unsigned leg{};
    F angle{};                // min(J+1EC, J+230 + J+1E8); the sum wins a tie
    posture::Quat torso_turn{}; // 44EE18(−angle, +0, −J+24C)
    V3 seat_local{};          // sp+430 before turning: (gx − R+CC, (R+D0 + gy) + 0.05, (gz − R+D4) + fit)
    V3 peg_local{};           // sp+440 before turning: (peg_x[leg], peg_y[leg], seat_local.z)
    V3 top_local{};           // sp+420 after 3E6350(torso_turn, (+0, J+1F0, +0))
    posture::Quat bike_turn{}; // 44EE18(bike_angles)
    V3 seat_world{};          // rotate(bike_turn, seat_local) + B+8F4
    V3 peg_world{};           // rotate(bike_turn, peg_local) + B+8F4
    V3 head_world{};          // rotate(bike_turn, top_local) + seat_world
    walls::Detector detector{}; // as left by 338D78: probe 0 from peg_world to head_world
    bool hit{};               // detector.hit[0] (sp+234)
    // On a hit only:
    F dot{};                  // ((v.x·n.x) + (v.y·n.y)) + (v.z·n.z), n = detector.plane[0].normal
    bool clipped{};           // dot < +0: J+6C..74 rewritten
    V3 velocity{};            // J+6C..74 after the call (the input when not clipped)
    bool flag{};              // J+1D34 = 1 written (3BBD70); equal to hit
    bool fall{};              // 2E5740(B) called (3BBC64); equal to hit
};

// 3BB810 with the course query supplied by the caller (34B6B8 -> 385138, see
// rider_walls.h::runway_edges). Pure: the caller applies the outputs:
//   if (r.hit) { start_fall(B) /* 2E5740, see the spec */; J+6C..74 = r.velocity; J+1D34 = 1; }
Clearance clearance(const ClearanceInput& in, const walls::EdgeQuery& query);

// The same with the candidate edges already gathered for detector.box(1).
Clearance clearance(const ClearanceInput& in, std::span<const walls::Edge> candidates);

// 2E5740(B) as TT runs it on a hit. Mutates only the two bike words and
// returns v0 (ignored by 3BB810). enabled = 2E72E0() = word 582D1C
// (bike_body Input::tuning.word(0x2d1c)); kind = signed byte F+486 = B+58A;
// flags = byte F+69D = B+7A1; timer = halfword F+69E = B+7A2; start = 58333C.
// GT4 Online's counterpart 204E78 is `return 1` and changes nothing.
bool start_fall(bool enabled, std::int8_t kind, std::uint8_t& flags, std::int16_t& timer, std::int16_t start);

} // namespace tt::fall::clearance
