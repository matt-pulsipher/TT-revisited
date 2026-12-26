#pragma once

#include "game/visual.h"
#include "tt/race_session.h"
#include "tt/bike_particles.h"
#include "race/tyre_smoke.h"
#include "race/volumetric_spray.h"
#include "gt4r/race/race_particles.h"
#include "gt4r/race/replay_effects.h"

namespace tt::game {
// One simulation per field. Split screens have separate smoke buffers.
// Full-screen replays can also draw the shared spark and leaf pool.
class RaceEffects {
public:
    struct Snapshot {
        gt3r::sim::exact::Sparks pool;
        motion::Smoke smoke;
        gt4r::race::ReplayEffects post;
        size_t post_bytes=0;
        gt3r::Vu0Random random;
        std::array<motion::ContactDepths,tt::race::kMaxField> current{},heard{};
    };
    void load(render::GpuContext&,const CourseScene&,bool split);
    void reset(bool split) {halves=split;reset();}
    void reset();
    void step(const tt::race::Session&,std::span<const std::unique_ptr<BikeVisual>>);
    void optics(render::DrawOptions&,const ViewPose&,const render::Mat4&,gt4r::race::EffectView,
                const gt4r::race::ReplayEffectSettings&,float far_plane);
    const motion::ContactDepths& heard(size_t i)const {return state.heard.at(i);}
    const Snapshot& capture()const {return state;}
    void restore(const Snapshot&);
    void add(Items&,int view,const ViewPose&,float aspect,const CourseScene&,bool still,
             bool smaller,render::DrawOptions&);
private:
    Snapshot state;
    const CourseScene* course=nullptr;
    gt4r::race::ReplayEffects picture;
    std::vector<motion::SparkBurst> bursts;
    std::unique_ptr<gt4r::race::RaceParticles> output;
    using SmokeDraw=gt3r::race::TyreSmoke;
    std::array<std::unique_ptr<SmokeDraw>,2> clouds;
    motion::SmokeRules rules;
    gt3r::race::VolumetricSpray spray;
    render::CinemaFluidFrame fluid;
    bool spraying=false;
    void feed_spray(size_t,const motion::Machine&,const BikeVisual&,const motion::WheelEffects&);
    void spray_frame(render::DrawOptions&,const ViewPose&);
    bool halves=false,fog=false;
};
} // namespace tt::game

