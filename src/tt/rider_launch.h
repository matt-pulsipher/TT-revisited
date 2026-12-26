#pragma once

// Detached-rider launch: everything the original program does to the
// 11-body doll and its head sphere between the fall decision in 3B0F80
// and the call to 335FC8. See docs/specs/rider-launch.md.

#include "tt/rider_fall.h"

#include <cstdint>
#include <functional>

namespace tt::fall {

// Doll-level and per-segment words that Body does not carry.
struct LaunchState {
    std::int32_t descriptor{};                     // D+10D4: 1 after wall contact, 0 draws 2, 3 or 4
    std::int32_t state = -1;                       // D+10D8
    unsigned substeps = 2;                         // D+10DC
    F time{}, state_time{};                        // D+10E0/10E4
    std::uint32_t word_10e8{};                     // D+10E8
    F word_10ec = F::raw(0xbf800000);              // D+10EC: -1.0
    F settle{};                                    // D+10F0: 0.5 + 0.25 u
    std::uint32_t word_10fc{};                     // D+10FC
    // Segment +170 (signed tag) and +174. The 16 contact flags at
    // segment +110..+14C are also cleared by the reset.
    std::array<std::int32_t, nodes.size()> segment_tag{};
    std::array<std::uint32_t, nodes.size()> segment_flag{};
};

// Values the producer 3B0F80 holds when the rider separates. Every field
// is read by the original; none is inferred. Offsets use J = B+A10 for the
// seat, R = J+310, and the 3D7318 bike frame built at 3B1054 (sp+10).
struct LaunchInput {
    V3 velocity{};        // J+6C/70/74: J+40 record +2C..+34 (3ACE08/18/28)
    V3 spin{};            // J+78/7C/80: J+40 record +38..+40 (3ACE38/48/58)
    V3 origin{};          // R+14/18/1C (3AC860/870/880); only x and z are read
    V3 angles{};          // R+20/24/28 (3AC890/8A0/8B0), from_euler order
    V3 bike_angles{};     // (B+68C, B+694, -B+690): Euler input of frame+10 (3D7318)
    F speed{};            // frame+10C (sp+9A4): B+6E4, negated when dot(frame+30, frame+B0) < 0
    F gain{};             // 417EA8(4172F0()): option word +200
    bool seat_zero{};     // sp+9B8: J+1D60 == 0
    std::int32_t field_count{};   // sp+99C: *(*(B+4) + 23968)
    bool base_seat_flag{};        // word +3B28 of 32ECA0(J,B)
    std::int32_t descriptor{};    // D+10D4 as retained; 3C4A80 does not write it
    std::uint32_t seed{};         // sp+400 at 3B21E0 (J+1C, advanced at 3B1A1C on seat zero)
};

// The ground/wall query at 3B1F5C..3B1FEC. The caller runs its
// GTWallDetector (338D18/338D78) and returns whether word +1E4 is nonzero.
struct WallProbe {
    F from_x, from_z;     // detector +0/+4: R+14, R+1C
    F to_x, to_z;         // detector +C0/+C4: from + rotate(q_R, (0,8,0)).xz
};
using WallQuery = std::function<bool(const WallProbe&)>;

// 3B1AF4..3B2140 and the planar boost of 3B2324..3B256C. Pure.
struct LaunchMotion {
    V3 velocity{}, spin{};                 // common values given to 32FBB8
    V3 record_velocity{}, record_spin{};   // written back to J+6C.., J+78..
    bool boost{};                          // 3C5478 runs
    V3 boost_legs{}, boost_spine{}, boost_upper{}; // its three increments
    bool probed{}, wall_hit{};
};
LaunchMotion launch_motion(const LaunchInput& in, const WallQuery& wall = {});

struct LaunchResult {
    LaunchMotion motion;
    LaunchState state;
    std::uint32_t seed{};                  // sp+400 after the draws
};

// 3C4A80: segment parameters and head constants.
void construct(std::array<Body, nodes.size()>& body, Head& head);
// 32FBB8: common velocity and spin, cleared accumulators and flags.
LaunchState reset(std::array<Body, nodes.size()>& body, Head& head, V3 velocity, V3 spin);
// 3C5478: legs and pelvis, middle spine, then shoulders and arms.
void add_launch(std::array<Body, nodes.size()>& body, V3 legs, V3 spine, V3 upper);
// 32FCA8 (11 x 32FD20 -> 3C4858, then 32FD80). 3BBE08 runs this through
// 3C7818 -> 32F830 on every detached frame immediately before 335FC8.
void import_pose(std::array<Body, nodes.size()>& body, Head& head,
                 const posture::Skeleton& skeleton, bool with_head = true);

// The complete sequence up to the input of 335FC8 on the launch frame:
// 3C4A80, 32FBB8, the 10D4/10F0 draws, 3C5478, 10DC and the import.
LaunchResult launch(std::array<Body, nodes.size()>& body, Head& head,
                    const posture::Skeleton& seated, const LaunchInput& in,
                    const WallQuery& wall = {});
} // namespace tt::fall
