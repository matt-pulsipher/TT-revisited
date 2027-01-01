#include "game/race_effects.h"
#include "tt/bike_tire.h"
#include <cmath>
#include "gt4r/formats/course/course_file.h"
#include "base/log.h"
#include <cstdlib>

namespace tt::game {
namespace {
bool trace_effects() {
    static const bool on=std::getenv("TTR_TRACE_EFFECTS")!=nullptr;
    return on;
}
}
void RaceEffects::load(render::GpuContext& gpu,const CourseScene& scene,bool split) {
    course=&scene;
    const auto data=scene.section(gt4r::course::kSlotParticles);
    output.reset();
    if(!data.empty()) {
        const std::optional<gt3r::Bytes> pictures(std::in_place,data.begin(),data.end());
        output=std::make_unique<gt4r::race::RaceParticles>();
        output->load(gpu,pictures);
    }
    const auto env=scene.section(gt4r::course::kSlotEnv);
    const auto smoke=scene.section(gt4r::course::kSlotSmoke);
    rules=motion::SmokeRules::read(env);
    spray.load(env);
    spraying=false;
    fog=env.size()>=0x14 && (gt3r::rd32(env,0x10)&0x40000);
    clouds={};
    for(int i=0;i<(split?2:1);++i) {
        auto draw=std::make_unique<SmokeDraw>();
        if(draw->load(gpu,env,smoke,{gt4r::course::smoke_blend(env)})) {
            draw->exhaust_opacity(motion::SmokeRules::exhaust.opacity.host());
            clouds[i]=std::move(draw);
        }
    }
}
void RaceEffects::reset() {
    state={};
    spray.clear();
    // RacePS2Base::vf38 seeds the field independently of smoke and sparks.
    if(course) {
        const auto& env=course->env();
        state.post.setup(env);
        using Haze=gt3r::race::HeatHaze;
        using Batch=render::ScreenBatch;
        if(env.haze)state.post_bytes=std::min(env.haze_count,Haze::kMaxLenses)*sizeof(Haze::Particle);
        if(env.has_env && env.vignette)
            state.post_bytes+=64*sizeof(Batch::Vertex)+186*sizeof(gt3r::u32)+sizeof(Batch::Draw);
    }
    state.pool.set_rules(motion::spark_rules());
    state.pool.set_leaves(gt3r::sim::release_behaviour(gt3r::sim::Program::ConceptGenevaAsia));
    state.random.init(motion::particle_seed.host());
    if(output)output->clear();
}
void RaceEffects::restore(const Snapshot& saved) {
    state=saved;
    // The GPU owns the optional grid. Never continue a wake from a
    // later position after a rewind. Native smoke is fully restored.
    spray.clear();
    if(output)output->clear();
    if(trace_effects())LOG_INFO("TT effects restored frame=%u",state.pool.frames());
}
// GT4R's fluid grid takes a box per machine and four possible emitters.
// The two TT contacts sit on the centre line. Keep the front/rear flag
// and discard both left/right terms when submitting the frame.
void RaceEffects::feed_spray(size_t slot,const motion::Machine& bike,const BikeVisual& visual,
                             const motion::WheelEffects& e) {
    const auto input=bike.input();
    const auto p=input.params;
    const render::Vec3 velocity{e.velocity.x.host(),e.velocity.y.host(),e.velocity.z.host()};
    const auto body=BikeVisual::body_of(bike);
    const auto axis=[&](int i) {return render::Vec3{body.at(0,i),body.at(1,i),body.at(2,i)};};
    const auto lo=visual.box_min,hi=visual.box_max;
    float ground=0;
    for(unsigned i=0;i<2;++i) {
        const auto& q=e.wheels[i];
        const auto w=motion::wheel(input,i);
        ground+=q.h.host()*.5f;
        const float sn=std::sin(q.yaw.host()),cs=std::cos(q.yaw.host());
        spray.set_wheel(slot,int(i)*2,{q.x.host(),q.h.host(),q.z.host()},velocity,{-sn,0,-cs},{cs,0,-sn},
            p(0x2d0+4*i).host(),std::abs(q.rim_speed.host()),q.rim_speed.host()-q.hub_vx.host(),
            w(0x34).host(),p(0x324+0x74*i).host()-w(0x94).host(),q.surface,q.smoke_emit.host(),q.attr_a.host());
    }
    spray.set_car(slot,body.transform_point((lo+hi)*.5f),velocity,axis(0),axis(1),axis(2)*-1.f,(hi-lo)*.5f,ground);
}
void RaceEffects::spray_frame(render::DrawOptions& options,const ViewPose& pose) {
    auto& c=options.cinema;
    const bool active=!halves && c.tier4 && c.volumetric_spray && spray.loaded();
    if(active!=spraying)spray.clear();
    spraying=active;
    if(!active)return;
    spray.build_frame(c.has_focus_pos?c.focus_pos:pose.eye,true,fluid);
    for(int i=0;i<fluid.car_count;++i)fluid.cars[i].load_bias=0;
    for(int i=0;i<fluid.wheel_count;++i)fluid.wheels[i].side_sign=0;
    c.fluid=&fluid;
    if(trace_effects() && (fluid.reset || fluid.wheel_count))
        LOG_INFO("TT spray reset=%d bikes=%d wheels=%d",fluid.reset,fluid.car_count,fluid.wheel_count);
}
void RaceEffects::step(const tt::race::Session& session,std::span<const std::unique_ptr<BikeVisual>> riders) {
    // 2CEE58 -> 4645D8 drifts the lenses once per tick even off camera.
    state.post.step();
    // The conductor calls 30EBB8 before the model pass. A leaf's
    // random choices come immediately after that wheel's smoke.
    if(spraying)spray.begin_step();
    for(size_t i=0;i<session.field.bikes.size();++i) {
        const auto& bike=session.field.bikes[i];
        const auto s=bike.state.read();
        const auto effects=motion::wheel_effects(s);
        if(spraying)feed_spray(i,bike,*riders[i],effects);
        for(const auto& q:effects.wheels) {
            state.smoke.emit(rules,q,s.byte(0x460),halves,state.random);
            if(q.ground_flags&0x20)state.pool.leaf(q,effects.velocity,state.random);
        }
    }
    constexpr auto dt=gt3r::ee::F::raw(0x3c888888);
    for(size_t i=0;i<riders.size();++i) {
        const auto& ports=riders[i]->exhaust_ports;
        if(ports.empty())continue;
        const auto& frame=session.pose(i).exhaust;
        if(frame)state.smoke.exhaust(rules,session.field.bikes[i].input(),ports,frame->ground,
                                     frame->seed,halves,state.random,dt);
    }
    // RacePS2Base::vf75 plays each entry (2CF2BC) immediately before
    // updating its contact depths (2CF2E8). Keep that one-step delay
    // through a silent preview, seek and replay keyframe restore.
    bursts.clear();
    for(size_t i=0;i<riders.size();++i) {
        auto& depths=state.current.at(i);
        if(session.entries[i].relocated)depths={};
        state.heard[i]=depths;
        const auto& visual=*riders[i];
        depths=motion::scrape(session.field.bikes[i].input(),visual.spark_points,
            session.field.ground,depths,bursts,visual.lit);
    }
    for(const auto& b:bursts)
        state.pool.burst(b.position,b.velocity,b.normal,b.plane,b.count,state.random);
    // vf74 resumes at 2CEE90 after vf75.
    if(spraying)spray.end_step(dt.host());
    state.smoke.update(rules,dt);
    state.pool.update(dt,state.random);
    if(trace_effects()) {
        gt3r::u32 signature=state.random.r;
        const auto word=[&](gt3r::u32 v){signature=(signature^v)*16777619u;};
        state.pool.mix(word);
        unsigned touching=0;
        for(const auto& row:state.current)for(auto v:row) {
            word(v.bits);
            touching+=v>motion::F{};
        }
        for(const auto& row:state.heard)for(auto v:row)word(v.bits);
        // The two-view renderer changes packed colors. Fingerprint
        // motion independently so we can also compare a one-view replay.
        for(int k=state.smoke.head;k>=0;k=state.smoke.pool[k].next) {
            const auto& p=state.smoke.pool[k];
            word(k);word(p.kind);word(p.shape);
            for(auto f:{p.size,p.strength,p.angle,p.vy,p.position.x,p.position.y,p.position.z})word(f.bits);
        }
        LOG_INFO("TT effects tick=%u contact=%u bursts=%zu active=%d state=%08x smoke=%d",session.field.steps,
                 touching,bursts.size(),state.pool.active(),signature,state.smoke.count);
    }
}
void RaceEffects::optics(render::DrawOptions& options,const ViewPose& pose,const render::Mat4& proj,
                         gt4r::race::EffectView view,const gt4r::race::ReplayEffectSettings& settings,
                         float far_plane) {
    if(view.several)return;
    // Keep projected batches alive through the draw and out of seek snapshots.
    picture=state.post;
    picture.apply(options,pose,proj,view,settings,far_plane);
}
void RaceEffects::add(Items& items,int view,const ViewPose& pose,float aspect,const CourseScene& scene,
                      bool still,bool smaller,render::DrawOptions& options) {
    // GT4R's smoke pass is opt-in per course. A circuit requesting a
    // full-size picture keeps it, including on a reduced detail profile.
    options.offscreen_particles=0;
    options.offscreen_far=-1;
    // 2D1E6C calls 3936E0. The split renderer (2D2AA0) skips
    // the manager but keeps the smoke pass at 2D304C/70.
    if(!halves && output && (state.pool.first()>=0 || output->particles().first()>=0)) {
        // Send the first empty frame as well, to invalidate the old camera.
        output->particles()=state.pool;
        const auto first=items.size();
        output->add_items(items,pose.view,1.f,still,scene.env(),scene.color_scale());
        if(trace_effects())LOG_INFO("TT effects drawn view=%d items=%zu",view,items.size()-first);
    }
    if(!still)spray_frame(options,pose);
    auto& draw=clouds.at(view);
    if(!draw || !state.smoke.count)return;
    auto& particles=draw->particles();
    for(auto& p:particles)p.live=false;
    unsigned exhaust=0;
    for(int i=state.smoke.head;i>=0;i=state.smoke.pool[i].next) {
        const auto& in=state.smoke.pool[i];
        // Keep the original random draws and pool even on a dirt
        // surface. Only replace the non-road puffs at display time.
        if(options.cinema.fluid && in.kind!=0)continue;
        auto& p=particles.at(i);
        p.live=true;
        p.k=in.shape&7;
        exhaust+=in.exhaust();
        p.cls=in.exhaust()?SmokeDraw::exhaust_class:in.kind;
        p.right=in.shape&32;
        p.strength=in.strength.host();
        p.weight=in.weight.host();
        p.size=in.size.host();
        p.rot=in.angle.host();
        for(int j=0;j<3;++j)p.rgb[j]=float((in.color>>(8*j))&255)/128.f;
        p.pos={in.position.x.host(),in.position.y.host(),in.position.z.host()};
        p.ground={p.pos.x,in.ground.host(),p.pos.z};
    }
    const auto axis=[&](int i) {return render::Vec3{pose.view.at(i,0),pose.view.at(i,1),pose.view.at(i,2)};};
    SmokeDraw::View lens;
    lens.forward=axis(2)*-1.f;
    lens.proj_x=1.f/(std::tan(pose.fovy(aspect)*.5f)*std::max(aspect,.001f));
    lens.near_m=.01f;
    lens.far_m=scene.far_clip();
    if(fog && scene.env().has_env) {
        lens.fog_a=scene.env().fog_a;
        lens.fog_b=scene.env().fog_b;
    }
    const auto first=items.size();
    draw->add_items(items,pose.eye,axis(0),axis(1),lens);
    for(auto k=first;k<items.size();++k)items[k].cinema_class=4;
    if(!still && smaller && scene.smoke_division()>1 && items.size()>first) {
        options.offscreen_particles=4;
        options.offscreen_far=draw->farthest(pose.eye);
    }
    if(trace_effects())LOG_INFO("TT smoke drawn view=%d items=%zu offscreen=%d exhaust=%u",
                               view,items.size()-first,options.offscreen_particles,exhaust);
}
} // namespace tt::game
