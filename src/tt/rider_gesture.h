#pragma once

// Gesture transitions of the primary riding producer 3B0F80, 3B9BD4..3BA27C (TT US 1.00).
// The block reads the gesture word J+0C, runs an approach timer for the nearest other
// bike, and then moves J+0C through a jump table at 5F8400. The gaze block that follows
// (3BA280, rider_gaze.h) reads the result. See docs/specs/rider-gesture.md.
//
// Offsets use J = B+A10 for the seat, R = J+310 and F = B+104. Every field is a word the
// original reads or writes; arithmetic is EE single precision in program order.

#include "gt4r/race/posture_math.h"

#include <cstdint>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words of the option record 769600 (4172F0()) that the block reads. The defaults are
// the values found in every supplied in-race capture.
struct GestureOptions {
    posture::F reverse_speed = posture::F::raw(0xbed55555);  // O+128 (417CB8, f22 at 3B9B60): -0.41666666
    posture::F approach_rate = posture::F::raw(0x3d4ccccc);  // O+130 (417CD8, f21 at 3B9B74): 0.05
    posture::F glance_rate = posture::F::raw(0x3fc00000);    // O+138 (417CF8): 1.5, gestures 4 and 5
    posture::F bike_rate = posture::F::raw(0x3f000000);      // O+13C (417D08): 0.5, gestures 6 and 7
    posture::F lateral_g = posture::F::raw(0x3e800000);      // O+1DC (417E18): 0.25, times 9.8
    posture::F braking_g = posture::F::raw(0x3e800000);      // O+1E0 (417E28): 0.25, times 9.8
    posture::F roll_margin = posture::F::raw(0x3e32b8c2);    // O+1E4 (417E38): 10 deg, plus 2.5 deg
};

// Words the block reads and writes that persist past the call.
struct RiderGesture {
    std::int32_t gesture{};    // J+0C (3ACC70): the switch word, read again by 3BA290
    std::int32_t target_id{};  // J+14 (3ACC90): set to -1 when gesture 6 ends (3BA148..3BA154)
    std::int32_t side{};       // J+18 (3ACCA0): set to 0 by the entries into gestures 3, 4 and 14
    posture::F approach{};     // J+2F4 (3AD828 on the J+40 handle): nearest-bike timer, gestures 4 and 5
    posture::F bike_glance{};  // J+2F8 (3AD838 on the J+40 handle): gestures 6 and 7
};

// Values 3B0F80 holds when it reaches 3B9BD4. None of them is written inside the block.
struct RiderGestureInput {
    bool seat_zero{};            // sp+9B8 = (J+1D60 == 0) (3B1A18)
    bool countdown{};            // sp+120 = frame+110 = (signed word (*C)+BC > 0), C = B+4 word (3D76AC, 2E4C98 -> 2F0508(C, -1))
    bool near_bank_limit{};      // sp+9D4: 1 at 3B2604, cleared at 3B2668 unless 2E57A8(B) < 10 deg
    bool riding{};               // sp+9DC (3B26E4): !(J+10 == 0 && 0 < J+28C) && !sp+9D8
    bool solo{};                 // sp+9C4 = (byte B+58A == 0) (2FE3E8 at 3B2600); 3BDD78 also refuses to search then
    bool flag_40{};              // s4 = (B+7A1 & 40) != 0 (2FE580 at 3B9BF8)
    posture::F roll{};           // *sp+198 = R+28 (3AC8B0, stored at 3B1170)
    posture::F longitudinal{};   // sp+A10 = F+570 = B+674 (2E6870 at 3B38B8)
    posture::F lateral{};        // sp+A14 = F+574 = B+678 (2E6868 at 3B38CC)
    posture::F record_4{};       // R+4 (3AC820 on the sp+0 handle, read at 3B9CB0)
    posture::F record_8{};       // R+8 (3AC830, read at 3B9CC8)
    posture::F line_azimuth{};   // sp+9FC: racing-line azimuth, 0 without a point (3B2D20/3B2D8C)
    posture::F speed{};          // sp+9A4 = frame+10C (3B1868), B+6E4 signed by the travel direction
    posture::F local_z{};        // sp+F8 = frame+E8: Z of the velocity in bike axes (3D7664)
    bool nearest_found{};        // s0 = 3BDD78(sp+900, B, C) != 0 (3B9BEC)
    posture::V3 nearest{};       // sp+900/904/908: the nearest other bike in bike axes (3BDBF8)
    GestureOptions options{};
    posture::F step = posture::F::raw(0x3c888888); // f29 = frame+100 = 1/60 (3B186C)
};

struct RiderGestureResult {
    RiderGesture state{};    // every persistent word after 3BA27C
    std::int32_t seen{};     // s7 = J+0C as loaded at 3B9BF0, before any change; rider_gaze's gesture_seen
    bool strained{};         // s2: not seat zero, or |R+28| >= 30 deg (3B9C00..3B9C34)
    bool calm{};             // s5 (3B9C3C..3B9D18)
    bool approach_counted{}; // 3B9D84..3B9EF0 ran: J+2F4 was updated by distance
};

// 3B9BD4..3BA27C. Returns the new state and the registers the gaze block reads.
RiderGestureResult rider_gesture(const RiderGesture& state, const RiderGestureInput& in);

// The pieces, exposed for tests and for callers that assemble the inputs.

// 3B9C00..3B9C34: s2.
bool gesture_strained(const RiderGestureInput& in);
// 3B9C38..3B9D18: s5, which is 0 whenever s2 is set.
bool gesture_calm(bool strained, const RiderGestureInput& in);
// 3B9D1C..3B9EF0: the nearest-bike timer J+2F4 and the entry into gesture 4. Returns
// true when the distance arms ran. It reads state.gesture, which is still s7 here.
bool approach_timer(RiderGesture& state, bool calm, const RiderGestureInput& in);
} // namespace tt::fall
