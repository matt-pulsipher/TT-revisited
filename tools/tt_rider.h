#pragma once

#include "tt_race.h"
#include "tt/rider_targets.h"
#include "tt/rider_shift.h"
#include "tt/riding_form.h"

#include <array>
#include <optional>

namespace tt {
// Geometry calls used by TT's rider update. Execute the original VU program
// from the supplied EE image, including its sine polynomial.
void enable_rider_rotations(gt3r::diff::Ee& ee);
void enable_camera_angles(gt3r::diff::Ee& ee);

fall::SeatShift seated_shift(gt3r::diff::Ee& ee,gt3r::u32 seat);

struct CapturedPose {
    using u32 = gt3r::u32;
    static constexpr std::array<u32, 20> offsets{
        0, 0x70, 0x110, 0x1b0, 0xc0, 0x160, 0x200, 0x250, 0x2a0, 0x2f0,
        0x360, 0x400, 0x3b0, 0x450, 0x4a0, 0x4f0, 0x540, 0x590, 0x5e0, 0x630};
    struct Bone {
        std::array<float, 3> position;
        std::array<float, 4> rotation;
    };
    u32 buffer = 0, mode = 0;
    std::array<Bone, offsets.size()> bones;
    static CapturedPose read(gt3r::ByteSpan ram, const Race& race, u32 slot);
    struct Error {
        double position = 0, angle = 0;
        unsigned exact = 0;
    };
    Error compare(const CapturedPose& observed) const;
};
// Check the native targets at the boundary between TT's riding record
// and the limb solver. Check pose errors separately.
struct RiderCheck {
    using u32 = gt3r::u32;
    struct Result {
        unsigned solved = 0, compared = 0, mismatches = 0, falling = 0;
        unsigned bone_words = 0, bone_mismatches = 0;
        unsigned reduced_words = 0, reduced_mismatches = 0;
        unsigned grip_words = 0, grip_mismatches = 0;
        unsigned shift_words = 0, shift_mismatches = 0;
        unsigned fall_setups = 0, supports = 0, impacts = 0;
        unsigned fall_words = 0, fall_mismatches = 0, substeps = 0, penetrations = 0;
        gt3r::u32 first_mismatch = 0;
    };
    std::array<Result, 6> results{};
    void attach(gt3r::diff::Ee& ee, const Race& race);
private:
    void attach_seat(gt3r::diff::Ee& ee, const Race& race);
    void attach_doll(gt3r::diff::Ee& ee, const Race& race);
    std::optional<RiderTargets> predicted;
    posture::Skeleton skeleton;
    gt3r::u32 reduced_slot = 0, reduced_body = 0;
    posture::Skeleton transported;
    u32 slot = 0, record = 0, pitch = 0, body = 0;
};
} // namespace tt
