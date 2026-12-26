#pragma once

// Seated rider gaze point of the primary riding producer: 3B0F80, 3BA280..3BAAE0
// (TT US 1.00). A switch on the gesture word J+0C chooses a look azimuth, which is
// scaled by the pitch, turned into a point 10 m away and 2 m down, rotated by the
// roll and -10 deg, stored at J+13C..144 and followed by R+C0..C8 at 400/40.
// See docs/specs/rider-gaze.md.
//
// Offsets use J = B+A10 for the seat, R = J+310 and F = B+104. Every field is a word
// the original reads or writes; arithmetic is EE single precision in program order.

#include "gt4r/race/posture_math.h"

#include <cstdint>
#include <span>

namespace tt {
namespace posture = gt4r::race::posture;
}

namespace tt::fall {

// Words of the option record 769600 (4172F0()) that the block reads. The defaults
// are the values found in the supplied captures.
struct GazeOptions {
    std::int32_t steer_only{};                                  // O+324 (4186E0): 1 always uses the steering look
    posture::F line_threshold = posture::F::raw(0x3db2b8c2);    // O+140 (417D18): 5 deg
    posture::F steer_threshold = posture::F::raw(0x3d32b8c2);   // O+144 (417D28): 2.5 deg
    posture::F line_delay = posture::F::raw(0x40000000);        // O+148 (417D38): 2 s
};

// One bike slot B_i = C+6920+4540*i, i < C+23968 (2F04D8), as gesture 6 reads it.
struct GazeBike {
    std::uint8_t id{};       // B_i+564 (lbu)
    posture::V3 point{};     // B_i+8F4/8F8/8FC, world axes
};

// Words the block reads and writes that persist past the call.
struct RiderGaze {
    std::int32_t gesture{};  // J+0C: read by the switch, set to 1 for gestures 2, 10 and 11 (3BA810)
    posture::F settle{};     // J+260: time the steering has stayed small (3BA314..3BA338, cleared 3BA3C4/528/5A8)
    posture::F last_line{};  // J+264: racing-line azimuth of the last tick that had one (3BA40C)
    posture::V3 target{};    // J+13C/140/144: the gaze point in bike axes (3BA970..3BA990)
    posture::V3 velocity{};  // J+254/258/25C: follower velocities (sp+8D4/8E4/8F4)
    posture::V3 point{};     // R+C0/C4/C8: the followed gaze point (sp+8D8/8E8/8F8)
};

// Values 3B0F80 holds when it reaches 3BA280. None of them is written inside the block.
struct RiderGazeInput {
    std::int32_t gesture_seen{};       // s7 = J+0C as loaded at 3B9BF0, before the gesture switch at 3B9F00
    std::int32_t target_id{};          // J+14 (3ACC90), compared with B_i+564 for gesture 6
    std::int32_t side{};               // J+18 (3ACCA0): 0 or 1 picks the sign for gestures 3/4/12/13/14
    posture::F steer{};                // sp+85C = F+680 (3B29A4)
    bool line_found{};                 // sp+A00 != 0: 2F54E8 found the racing-line point (3B2D18)
    posture::F line_azimuth{};         // sp+9FC: atan2(x, -z) of the point in bike axes, 0 without one (3B2D20/3B2D8C)
    posture::V3 line_point{};          // sp+530/534/538: the point in bike axes (3B2D24..3B2D78)
    posture::F pitch{};                // *sp+190 = R+20 (3AC890 at 3B1138)
    posture::F roll{};                 // *sp+198 = R+28 (3AC8B0 at 3B1158)
    posture::V3 position{};            // sp+B0/B4/B8 = frame+A0, the bike position subtracted for gesture 6
    posture::Quat to_bike{};           // sp+30 = frame+20, conjugate of the bike rotation (3D7400..3D7458)
    std::span<const GazeBike> bikes{}; // gesture 6 only, in slot order
    GazeOptions options{};
    posture::F step = posture::F::raw(0x3c888888); // f29 = frame+100 = 1/60 (3B186C)
};

// How the azimuth sp+8C4 was chosen. Only for tests and comparisons.
enum class GazeSource : std::uint8_t {
    None,      // stays 0 from 3BA280 (gestures 2, 8..11, >= 15, sides other than 0/1, no bike)
    Steer,     // clamp(F+680, +-25 deg), times 0.1 for gesture 0 (3BA4D4..3BA510)
    Line,      // atan2 of the racing-line point after the front cone (3BA458..3BA4BC)
    Fixed,     // +-60 deg or +-90 deg (3BA528..3BA620)
    Bike,      // signed angle to another bike, clamped to +-25 deg (3BA628..3BA7E4)
    BikeNear,  // the matching bike is within 0.1 m: 0 (3BA734)
};

struct RiderGazeResult {
    RiderGaze state{};       // every persistent word after 3BAAE0
    posture::F azimuth{};    // sp+8C4 and f9 after the pitch scale (3BA8B8)
    posture::V3 look{};      // sp+950/954/958: (-10 sin a, -2, -10 cos a) before the turn
    posture::Quat turn{};    // sp+960..96C: turned_x(about_z(-R+28), -10 deg)
    bool reset{};            // J+0C differed from gesture_seen: velocities and accumulators cleared
    GazeSource source{};
};

// 3BA280..3BAAE0. Returns the new state and the stack values the block leaves.
RiderGazeResult rider_gaze(const RiderGaze& state, const RiderGazeInput& in);

// The pieces, exposed for tests and for callers that assemble the inputs.

// 3AEEB8: keep a horizontal direction within 60 deg of -Z. Directions within 60 deg
// of -Z are copied; directions within 45 deg of +Z (or with no horizontal part) are
// refused and `out` is left alone; the rest are turned about Y onto the 60 deg edge.
bool front_cone(posture::V3 in, posture::V3& out);

// 3BA2C0..3BA40C for gestures 0, 1, 5 and 7: updates J+260/J+264 and returns s1,
// the look mode (1: steering, 0: racing line). settle and last_line are in/out.
int look_mode(std::int32_t gesture, posture::F& settle, posture::F& last_line, const RiderGazeInput& in);

// 3BA420..3BA51C: the loop over the look mode. Mode 0 falls back to mode 1 when
// there is no usable racing-line point. Mode 2 (limit 0) and other values cannot
// be reached from look_mode; they are kept as the program has them.
posture::F look_azimuth(int mode, std::int32_t gesture, const RiderGazeInput& in, GazeSource* source = nullptr);

// 3BA870..3BA8B8: times 0.1 when R+20 < -50 deg, otherwise times 0.6.
posture::F pitch_scaled(posture::F azimuth, posture::F pitch);
// 3BA8BC..3BA8F8: (-10 sin a, -2, -10 cos a) with 4A5D18 / 4A5C50.
posture::V3 look_vector(posture::F azimuth);
// 3BA8FC..3BA920: 451AD8 (about_z) of -R+28, then 4518E0 (turned_x) by -10 deg.
posture::Quat look_turn(posture::F roll);
} // namespace tt::fall
