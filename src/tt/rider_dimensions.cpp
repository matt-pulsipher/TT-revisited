#include "tt/rider_dimensions.h"
#include "gt4r/race/driver_figure.h"
#include <algorithm>

namespace tt {
using namespace posture;

RiderDimensions::RiderDimensions(int height):enabled(height!=0) {
    fraction=(f(std::clamp(height,160,190))-f(160))/f(30);
}

Skeleton RiderDimensions::skeleton(gt3r::ByteSpan suit) const {
    if(!enabled)return gt4r::race::driver_skeleton(suit);
    // 418408 -> 3E3D10. US 1.00 option endpoints in metres. Preserve
    // the authored single-precision lengths and operation order, including
    // the shorter neck on the taller rider.
    static constexpr float low[]={
        .18655999f,.39519995f,.46679997f,.22f,.01584f,.12143999f,.2024f,.176f,
        .03872f,.1256f,.088f,.28320006f,.22696f,.23055999f,.088f};
    static constexpr float high[]={
        .22259998f,.43574998f,.50925f,.2625f,.018899998f,.1449f,.24149999f,.21f,
        .046199996f,.115999974f,.105f,.33950004f,.30659997f,.2751f,.105f};
    std::array<F,15> sizes;
    for(size_t i=0;i<sizes.size();++i)
        sizes[i]=F(low[i])*(f(1)-fraction)+F(high[i])*fraction;
    auto result=build_skeleton(sizes);
    // The GT4R model helper takes 15 lengths. 3E3DAC also reads
    // the 16th value, the hip joints' vertical offset. Reconstruct
    // both segments from the displaced joints before taking lengths.
    const F hip=F::raw(0x3cfc5048)*(f(1)-fraction)+F::raw(0x3d16872b)*fraction;
    const F knee=hip-sizes[1],ankle=knee-sizes[2];
    const auto leg=[&](int node,F y) {
        auto& bone=result[node];
        bone.vec.y=y;
        bone.len=gt3r::ee::sqrt(y*y);
        bone.inv=f(1)/bone.len;
    };
    result[kPelvis].left.y=result[kPelvis].right.y=hip;
    for(int node:{kLThigh,kRThigh})leg(node,knee-hip);
    for(int node:{kLShank,kRShank})leg(node,ankle-knee);
    return result;
}

V3 RiderDimensions::scale(int node) const {
    const auto one=f(1);
    if(!enabled)return {one,one,one};
    // 3E59B0 maps left and right to the same scale group. 4185A0
    // interpolates its width. 3CC0B0 leaves the long axis alone.
    static constexpr std::array<int,kNodes> groups{
        0,6,7,8,6,7,8,1,2,3,10,11,10,11,5,9,9,12,12,4};
    const int group=groups.at(node);
    const F small=F::raw(group==4 || group==5 || group==8 || group==12?0x3f7d70a4:0x3f68f5c4);
    const F width=small*(one-fraction)+F::raw(0x3f8147ae)*fraction;
    if(group>=9)return {one,width,width};
    if(group==8)return {width,width,one};
    return {width,one,width};
}

void RiderDimensions::fit(int node,gt3r::render::Mat4& inverse_bind) const {
    if(!enabled)return;
    // 3CC188 -> 4504A0. Left-multiply the inverse bind matrix once,
    // including its translation. The world pose has no scale.
    const auto s=scale(node);
    for(int column=0;column<4;++column) {
        auto apply=[&](int row,F x) {
            auto& v=inverse_bind.at(row,column);
            v=(x*F(v)).host();
        };
        apply(0,s.x);apply(1,s.y);apply(2,s.z);
    }
}
} // namespace tt
