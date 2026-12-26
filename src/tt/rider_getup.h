#pragma once

#include "tt/rider_doll.h"
#include "gt4r/menu/model_motion.h"

namespace tt::fall {

using RecoveryClip=gt4r::menu::SkeletonMotion;
using Rotations=std::array<Mat3,posture::kNodes>;

RecoveryClip recovery_clip(gt3r::ByteSpan file);

// 3BB158 and 3BBE08. J+2D8 and J+2E8 retain the first resting
// pelvis frame. The ground under its feet can still change.
struct GetUp {
    Quat orientation=posture::identity();
    V3 origin{};
    F time{};
    void reset(const posture::Skeleton& current);
    Quat alignment(const posture::Skeleton& current,const Scene& scene) const;
    void pose(posture::Skeleton& current,Quat alignment,const Rotations& rotations) const;
    static void blend(posture::Skeleton& current,const posture::Skeleton& target,F weight);
};
// One detached seat. Playback can copy this record along with a
// checkpoint. No callback or course pointer survives an advance.
struct Detached {
    Doll doll{};
    GetUp rising{};
    posture::Skeleton skeleton{};
    V3 origin{};
    bool active=false,visible=true;
    LaunchResult launch(const posture::Skeleton& seated,const LaunchInput& input,const Scene& scene);
    void advance(const Scene& scene,V3 motorcycle,const std::function<Rotations(F)>& sample,F hold_at={});
};
} // namespace tt::fall
