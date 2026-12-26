#include "tt/bike_physics.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace tt {

RoadPlane support_plane(const BikeRig& rig, double roll, double front_section, double rear_section) {
    const auto f = rig.front_axle, r = rig.rear_axle;
    const double c = std::cos(roll);
    if (!(std::abs(roll) < std::numbers::pi / 2 && c > 0 && r.z > f.z &&
          front_section >= 0 && front_section < rig.front_radius &&
          rear_section >= 0 && rear_section < rig.rear_radius))
        throw gt4r::FormatError("Invalid lean or tire profile");

    // Project the wheel centerline circle onto the normal, then add the section radius.
    const double front = (rig.front_radius - front_section) * c + front_section;
    const double rear = (rig.rear_radius - rear_section) * c + rear_section;
    const double dx = double(r.x) - f.x, dy = double(r.y) - f.y, dz = double(r.z) - f.z;
    // Solve n dot (rear_axle - front_axle) = rear - front on the upright branch.
    const double slope = (rear - front - dx * std::sin(roll)) / (c * std::hypot(dy, dz));
    if (!(std::abs(slope) <= 1)) throw gt4r::FormatError("Incompatible wheel contacts");
    const double pitch = std::asin(slope) - std::atan2(dy, dz);
    RoadPlane plane{std::sin(roll), c * std::cos(pitch), c * std::sin(pitch), 0};
    plane.offset = front - plane.clearance(f);
    if (!(plane.y > 0 && std::isfinite(plane.offset))) throw gt4r::FormatError("Invalid road plane");
    return plane;
}

double peg_clearance(const BikeRig& rig, const RoadPlane& plane) {
    return std::min(plane.clearance(rig.pegs[0]), plane.clearance(rig.pegs[1]));
}

double RollingGear::speed_kmh(double rpm) const {
    return rpm * 2 * std::numbers::pi * radius_m * 0.06 / reduction;
}

double RollingGear::thrust_n(double torque_nm) const {
    return torque_nm * reduction / radius_m;
}

} // namespace tt
