#pragma once

#include "tt/bike_motion.h"
#include "scene/model.h"
#include <array>

namespace tt {
// Wheel meshes are drawn in units of the motorcycle's rim radius.
// The tire, alone, is reshaped at load time for every detail level.
struct BikeWheel {
    gt3r::Bytes tire;
    float rim_radius;
    static BikeWheel fit(gt3r::ByteSpan model,gt3r::ByteSpan rig,unsigned axle);
};

// 2D4670, 2D46B0 and 2D4750. The Battle and secondary passes
// can turn the effect off even when the lens follows this motorcycle.
struct WheelTurn {
    using F=gt3r::ee::F;
    enum class Mode {Still,Prepared,Blur=16};
    bool tread=false,face=false;
    F radians{}; // nonzero for a dynamically generated face
    static Mode mode(bool enabled,bool followed);
    static F degrees(motion::Record,unsigned axle,F duration);
    static F falloff(F dx,F dy);
    static WheelTurn select(Mode,F degrees,F attenuation=F(1.f));
};

// Textures and geometry shared by the three drawing modes. Split only
// the faces selected by a rim callback from the band and fixed hardware.
struct WheelPictures {
    gt3r::scene::Model tread,face,turning;
    std::array<gt3r::u32,3> width{};
    static WheelPictures split(gt3r::ByteSpan painted,unsigned axle,const gt3r::scene::Model& tire,
                               gt3r::scene::Model& rim,bool frame_alpha);
};
} // namespace tt

