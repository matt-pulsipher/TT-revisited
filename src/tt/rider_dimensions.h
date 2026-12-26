#pragma once
#include "gt4r/race/posture_solver.h"
#include "render/math3d.h"

namespace tt {
namespace posture = gt4r::race::posture;

// 3CC950. A zero height uses the suit extension unchanged. All other
// heights select the TT option curves in centimetres.
class RiderDimensions {
    posture::F fraction{};
    bool enabled;
public:
    explicit RiderDimensions(int height);
    bool fitted() const {return enabled;}
    posture::Skeleton skeleton(gt3r::ByteSpan suit={}) const;
    posture::V3 scale(int node) const;
    void fit(int node,gt3r::render::Mat4& inverse_bind) const;
};
} // namespace tt
