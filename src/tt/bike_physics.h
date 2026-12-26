#pragma once

#include "tt/bike_rig.h"

namespace tt {

// Static hypotheses for a reference run, independent of the game's time step.
// Unit road normal and plane offset in the bike frame. Positive roll lowers -X.
struct RoadPlane {
    double x, y, z, offset;
    double clearance(Vec3 p) const { return x * p.x + y * p.y + z * p.z + offset; }
};

// Both tires touch a level road with steering centered and suspension held fixed.
// Each contact profile is a circle swept around the axle. Zero thickness gives
// a thin disk. All distances in metres, roll in radians.
RoadPlane support_plane(const BikeRig& rig, double roll, double front_section, double rear_section);

// Clearance of the lower foot target at the supplied lean.
double peg_clearance(const BikeRig& rig, const RoadPlane& plane);

// Constant gear, locked clutch, no tire slip or drivetrain losses.
struct RollingGear {
    double reduction;
    double radius_m;
    double speed_kmh(double rpm) const;
    double thrust_n(double torque_nm) const;
};

} // namespace tt
