#pragma once

#include "gt4r/base/types.h"
#include "tt/rider_grips.h"
#include "gt4r/race/driver_posture.h"
#include "render/math3d.h"

#include <array>

namespace tt {

using gt3r::render::Vec3;
namespace posture = gt4r::race::posture;

// Measured in metres in the bike frame. Front is -Z. Pairs are left, right
// in the order expected by the GT4 posture solver. See docs/RIDER_FIT.md.
struct BikeRig {
    Vec3 head, steering_axis, front_axle, rear_axle;
    float front_radius, rear_radius;
    float steer_min, steer_max;
    // The slider moves along the raked fork. Limits are signed
    // displacements at the front and angles at the rear.
    float fork_offset, fork_length, fork_min, fork_max, arm_min, arm_max;
    std::array<Vec3, 3> seats;
    std::array<Vec3, 2> local_grips, local_axes, pegs;
    // 3409A0 computes the rake from both original endpoints. A normalized
    // steering axis cannot recover their exact difference.
    grips::Geometry bars;
    gt3r::u8 category{}; // 41E670, info+2
    bool wide_stance()const{return category==0x46 || category==0x47;}

    // CAR4 info + 0x60 is an absolute file offset. Only the observed fields through
    // the second foot target are needed. Throws FormatError on invalid input.
    static gt4r::ByteSpan block(gt4r::ByteSpan car);
    static BikeRig parse(gt4r::ByteSpan block);
    static BikeRig from_car(gt4r::ByteSpan car);
    static bool matches_chassis(gt4r::ByteSpan block, gt4r::ByteSpan chassis);

    // A static placement hypothesis. Steering rotates the grips around the
    // inclined fork axis. Rider inputs are supplied by the experiment.
    posture::Cockpit cockpit(size_t seat, float steering_radians) const;
};

} // namespace tt
