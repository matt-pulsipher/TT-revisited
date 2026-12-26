#pragma once

#include "tt/bike_motion.h"
#include "tt/bike_rig.h"
#include "sim/exact/sparks.h"

namespace tt::motion {
// RaceCarParamSponsor -> CarModel. Wheel angles are in degrees like
// the callback inputs. The slider transform is local to the bars.
struct BikeJoints {
    using Matrix=gt3r::sim::exact::Vu0Matrix;
    using Point=gt3r::sim::exact::Vec3;
    struct Wheel { Point position,angles; };
    std::array<Wheel,2> wheels;
    Matrix body,bars,slider,arm;
    F fork_travel,arm_travel;

    // Local frames after the nested MDLS callback matrices, before
    // the tyre section/radius scaling already baked into the meshes.
    struct Parts {Matrix bars,slider,arm,front,rear;};
    Parts parts(const BikeRig& rig) const;
};
gt3r::render::Mat4 render_matrix(const BikeJoints::Matrix& matrix);
BikeJoints bike_joints(const BikeRig& rig,const Input& bike,F offset={});
BikeJoints showroom_joints(const BikeRig& rig,F steer);
} // namespace tt::motion

