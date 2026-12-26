#pragma once

// Seat shift and chest block of the primary riding producer: 3B0F80, 3B4228..3B5008
// (TT US 1.00). It writes the record words R+CC/D0/D4 (pelvis offset in the solver
// frame), R+D8 (chest lateral) and R+DC/E0 (chest Y/Z), and keeps the histories below.
// See docs/specs/rider-shift.md.
//
// Offsets use J = B+A10 for the seat, R = J+310 and F = B+104. Every field is a word
// the original reads or writes; arithmetic is EE single precision in program order.

#include "gt4r/race/posture_math.h"

#include <cstdint>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words this block carries from one tick to the next. Value-initialized is all
// zeros, which is exactly what placement (3AF120, 3B0604..3B07B8) writes before it
// sets J+10 = 1.
struct SeatImpact {
    posture::V3 previous{},direction{}; // J+1B4 and J+29C, in world axes
    posture::F remaining{};             // J+298
    posture::V3 advance(posture::V3 velocity,bool reset);
};

struct SeatShift {
    posture::F weight{};             // J+278: fore/aft weight offset (3B43C8..3B4494)
    posture::F weight_velocity{};    // J+27C
    posture::F lateral{};            // J+148: lateral seat offset (3B44B8..3B45B0)
    posture::F lateral_velocity{};   // J+154
    posture::F vertical{};           // J+14C: rewritten every tick (3B45DC)
    posture::F fore_aft{};           // J+150: rewritten every tick (3B4640)
    posture::V3 bounce{};            // J+160/164/168: impact bounce, world axes (3B46B0..3B4C3C)
    posture::V3 bounce_velocity{};   // J+16C/170/174
    posture::F follow{};             // J+270: delayed copy of R+CC (3B4D80..3B4E9C)
    posture::F follow_velocity{};    // J+274
    posture::F chest_y{};            // R+DC: spring position kept in the record (3B4F24..3B4F9C)
    posture::F chest_z{};            // R+E0 (3B4FA0..3B5008)
    posture::F chest_y_velocity{};   // J+17C
    posture::F chest_z_velocity{};   // J+180
};

// Values 3B0F80 holds when it reaches 3B4228 on this tick. None of them is written
// inside 3B4228..3B5008.
struct SeatShiftInput {
    posture::F shift_source{};       // F[808] = B+90C, written by 2E55F0 in this tick's physics
    bool mode_at_least_two{};        // sp+9C8 = (32F518 result sp+9A0 >= 2), set at 3B2624
    bool seat_zero{true};            // sp+9B8 = (J+1D60 == 0), set at 3B1A18
    int weight_request{};            // 2FE558(B), see weight_request(); called only when seat_zero
    posture::F hang_limit{};         // 3825F8(sp+410): profile 10, exponent 1E, see profile_length()
    posture::F vertical_scale{};     // 382580(sp+410): profile 0C, exponent 1C
    posture::F seat_z{};             // sp+478: seat base Z incl. profile 03 fit (3B2AC4; rider_velocity seat_base().z)
    posture::F grip_z[2]{};          // sp+4A8 / sp+4B8: Z of the two grips from 3B0CB0 at 3B2988
    bool reset{};                    // J+10 != 0 (3ACC80 at 3B463C)
    posture::V3 acceleration{};      // sp+3F0/3F4/3F8 as left by 3B18E0..3B1938 and 3B3A34..3B3A7C
    posture::F impact{};             // J+298 after this tick's 3B3974..3B3A20
    posture::Quat bike_rotation{};   // frame+10 = sp+20: 44EE18(B+68C, B+694, -B+690) (3D73E4)
    bool tuck_requested{};           // sp+9E0, set at 3B26DC..3B26FC
    bool steep_previous_pitch{};     // sp+9E8 = previous R+20 < -45 deg, set at 3B2720..3B2744
    posture::F step = posture::F::raw(0x3c888888); // frame+100 = 1/60 (f29 from 3B186C; sp+110 at 3B4450)
};

struct SeatShiftResult {
    posture::F shift{};              // f27 = u: read again by later blocks of 3B0F80 (e.g. 3BAC34 -> J+280)
    posture::F abs_shift{};          // sp+A70 = |u| (3B4EF8 / 3B4F18)
    posture::V3 bounce_local{};      // sp+800..808 at 3B4D18: bounce in bike axes after the limits
    posture::V3 seat{};              // R+CC/D0/D4
    posture::F chest_x{};            // R+D8
    posture::F chest_y{};            // R+DC (same word as SeatShift::chest_y)
    posture::F chest_z{};            // R+E0
};

// 3B4228..3B5008. Updates the histories in the order the program does and returns
// the record words. The caller stores the result into R.
SeatShiftResult seat_shift(SeatShift& s, const SeatShiftInput& in);

// The pieces, exposed for tests and for callers that assemble the inputs.

// 3B4228..3B4248: u = (-F[808] + -F[808]) + 1, then * 0.05 in mode >= 2.
posture::F shift_from(posture::F shift_source, bool mode_at_least_two);
// 2FE558: B+7A1 bit 08 gives +1, else bit 10 gives -1, else 0.
int weight_request(std::uint8_t controls_7a1);
// 382580 / 3825F8 through 381890: signed value times 0.1 once per exponent step,
// then times 0.01.
posture::F profile_length(std::int16_t value, std::uint8_t exponent);
// 3B44B8..3B44F4: remove a 0.05 dead band from u, keeping the sign.
posture::F dead_band(posture::F u);
// 3B46B0..3B47B8: the impact push from the acceleration, before it enters the
// bounce spring. x/z lose a radius of 5.5555553 together, y loses 19.6 alone.
posture::V3 bounce_push(posture::V3 acceleration);

// 3B424C..3B42D0, inside the same range but not part of the seat arithmetic. The
// flags sit at sp+A3C / sp+A40 and are read by the peg block (3B5E58..3B60E4).
// stage is J+2C, gesture is J+C, record_0c is R+0C, all from the previous tick.
struct StanceFlags {
    bool a3c{};  // stage >= 2 and 0.9 < R+0C
    bool a40{};  // gesture == 4 or gesture == 14
};
StanceFlags stance_flags(std::int32_t stage, posture::F record_0c, std::int32_t gesture);
} // namespace tt::fall
