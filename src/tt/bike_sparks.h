#pragma once

#include "tt/bike_motion.h"
#include "gt4r/sim/ground.h"
#include "sim/exact/sparks.h"

#include <array>
#include <span>
#include <vector>

namespace tt::motion {
using ContactDepths=std::array<F,3>;
struct SparkPoint {
    gt3r::sim::exact::Vec3 local;
    gt3r::s32 kind;
};
std::vector<SparkPoint> spark_points(gt3r::ByteSpan car);
gt3r::sim::exact::SparkRules spark_rules();

struct SparkBurst {
    gt3r::sim::exact::Vec3 position,velocity,normal;
    F plane;
    int count;
};
// RaceCarModel::vf42. Clear and accumulate a rider's depths, appending
// bursts to the field list. The caller supplies last step's depths when
// the model update is skipped. A new or reset model starts with zeroes.
ContactDepths scrape(const Input& bike,std::span<const SparkPoint> points,
                     const gt4r::sim::RoadGround& road,ContactDepths previous,
                     std::vector<SparkBurst>& bursts,bool shown=true);
} // namespace tt::motion

