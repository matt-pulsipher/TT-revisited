#pragma once
#include "tt/bike_motion.h"
#include "sim/exact/tick.h"
#include <array>

namespace tt::motion {
// 2E1428 initializes the VU register with TT's 0.1 literal.
constexpr F particle_seed=F::raw(0x3dcccccc);
using TyreRequest=gt3r::sim::exact::TyreEffect;

// 30EBB8 produces front, rear, in that order. The velocity is a
// separate parameter of the leaf emitter, expressed in course space.
struct WheelEffects {
    std::array<TyreRequest,2> wheels;
    gt3r::sim::exact::Vec3 velocity;
};
WheelEffects wheel_effects(Record state);

struct SmokeRules {
    struct Class {
        std::array<F,3> color;
        F opacity,size,growth,rise,spin,fade,gravity,weight;
        F duration;
    };
    std::array<Class,6> kinds{};
    F shade{},split_scale{1.f};
    static SmokeRules read(ByteSpan env);
};

// R+3290. The free and active chains use signed 13-bit links in the
// original 64-byte records. Keep them as indices so a replay checkpoint
// owns all its data and can move freely.
struct Smoke {
    struct Puff {
        int next=-1;
        u8 rider{},shape{},kind{};
        u32 color{};
        F size{},strength{},weight{},angle{},vy{};
        gt3r::u16 decay{};
        u8 growth{},phase{};
        gt3r::sim::exact::Vec3 position{},normal{};
        F ground{},plane{};
    };
    std::array<Puff,256> pool{};
    int head=-1,free=0,count=0;

    Smoke();
    bool emit(const SmokeRules& rules,const TyreRequest& wheel,u8 rider,bool halves,gt3r::Vu0Random& rng);
    void update(const SmokeRules& rules,F dt);
};
} // namespace tt::motion
