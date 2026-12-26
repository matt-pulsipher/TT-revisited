#include "tt/bike_sparks.h"

#include "tt/bike_cues.h"
#include "tt/bike_sample.h"
#include "gt4r/formats/model/car_model.h"

#include <algorithm>
#include <bit>

namespace tt::motion {
namespace {
using gt3r::sim::exact::Vec3;
using gt3r::sim::exact::Vu0Matrix;

bool paved(unsigned material) {
    // 345150, jump table at 5F3E30. These are raw triangle materials.
    return material==0 || material==1 || material==7 || (material>=9 && material<=12);
}

// 41EB10, 41EBA8 via the entry's 37B4D0 and 37B640. Each uses
// Y-X-Z rotations in degrees, with the opposite sign on roll.
Vu0Matrix frame(BikeSample sample,bool ground) {
    const auto angle=[&](u32 axis) {
        const auto radians=sample.interpolate((ground && axis!=8?0x594:0x588)+axis,
                                               (ground && axis!=8?0x830:0x824)+axis,F{});
        return radians*F::raw(0x42652ee0);
    };
    auto m=Vu0Matrix::identity();
    if(!ground)m.translate(sample.position(0,F{}),sample.position(4,F{}),sample.position(8,F{}));
    m.rotate_y(angle(8));
    m.rotate_x(angle(0));
    m.rotate_z(-angle(4));
    return m;
}
} // namespace

std::vector<SparkPoint> spark_points(gt3r::ByteSpan car) {
    using namespace gt3r;
    if(!gt4r::car::CarFile::is_car(car))throw FormatError("Expected CAR4 for spark points");
    const size_t info=rd32(car,0x10),end=rd32(car,0x14);
    if(info<0x40 || end>car.size() || info>end || end-info<0x38)throw FormatError("Invalid CAR4 spark header");
    const size_t n=rd32(car,info+0x30),start=rd32(car,info+0x34);
    if(!n)return {};
    if(start<info || start>end || n>(end-start)/16)throw FormatError("Invalid CAR4 spark list");
    std::vector<SparkPoint> out;
    out.reserve(n);
    for(size_t i=0;i<n;++i) {
        const size_t p=start+16*i;
        out.push_back({{F::raw(rd32(car,p)),F::raw(rd32(car,p+4)),F::raw(rd32(car,p+8))},
                       std::bit_cast<s32>(rd32(car,p+12))});
    }
    return out;
}

gt3r::sim::exact::SparkRules spark_rules() {
    // 376FE8 fills 5845D0. Use the shared particle integrator with
    // TT's narrower sparks, faster decay, later kick and smaller bursts.
    constexpr auto folded=gt3r::sim::release_behaviour(gt3r::sim::Program::ConceptGenevaAsia);
    auto r=gt3r::sim::exact::spark_rules(folded);
    r.size_min=F::raw(0x3ba3cea6);
    r.size_max=F::raw(0x3c23d2d8);
    r.density=F(300.f);
    r.life_min=F::raw(0x3d75c272);
    r.life_max=F::raw(0x3e4cccb7);
    r.kick_from=F::raw(0x3de147ae);
    r.kick_to=F::raw(0x3e06249a);
    r.kick_chance=F::raw(0x3e999978);
    r.kick=F::raw(0x3a83126e);
    r.min_count=2;
    r.max_count=10;
    return r;
}

ContactDepths scrape(const Input& bike,std::span<const SparkPoint> points,
                     const gt4r::sim::RoadGround& road,ContactDepths previous,
                     std::vector<SparkBurst>& bursts,bool shown) {
    CueContext context{};
    context.display=shown;
    if(!shown || points.empty() || draw_mode(bike,context)<2)return previous;
    const auto s=bike.state;
    const BikeSample sample{s};
    const auto body=frame(sample,false);
    const Vec3 anchor=body.c[3];
    const F above[]{anchor.x,anchor.y+F(1.f),anchor.z};
    gt4r::sim::GroundHit under;
    if(!road.query(above,under) || !paved(under.material))return {};

    static const auto rules=spark_rules();
    const Vec3 speed{s(0x564),s(0x56c),-s(0x568)};
    const bool fast=rules.min_speed*rules.min_speed*F::raw(0x3d9e0652) <
                    speed.x*speed.x+speed.y*speed.y+speed.z*speed.z;
    // Penetration uses the mesh plane. Ejection uses the lagged bike
    // support plane (3446D8), including over crests and banked turns.
    const auto n=frame(sample,true).c[1];
    const auto origin=[&](u32 axis){return sample.interpolate(0x7fc+axis,0x818+axis,F{});};
    const F d=-(n.x*origin(0)+n.y*origin(4)+n.z*origin(8));
    const auto a=under.normal;
    ContactDepths depths{};
    for(const auto& point:points) {
        const auto& v=point.local;
        auto p=body.point(v.x,v.y,v.z);
        const F height=-(F(a.x)*p.x+F(a.z)*p.z+F(under.plane_d))/F(a.y);
        if(!(p.y<height))continue;
        const F depth=height-p.y;
        if(fast && point.kind<3) {
            const int count=std::clamp(gt3r::ee::to_int(depth*rules.per_metre),rules.min_count,rules.max_count);
            p.y=-(n.x*p.x+n.z*p.z+d)/n.y+F::raw(0x3d4ccccc);
            bursts.push_back({p,speed,n,d,count});
        }
        if(point.kind>=1 && point.kind<=3)depths[point.kind-1]=depths[point.kind-1]+depth;
    }
    return depths;
}
} // namespace tt::motion

