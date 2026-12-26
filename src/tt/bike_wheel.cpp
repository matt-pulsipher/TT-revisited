#include "tt/bike_wheel.h"
#include "base/ee_math.h"
#include "tt/bike_sample.h"
#include "tt/bike_tire.h"
#include "formats/ps2/vif.h"
#include "gt4r/formats/model/mdls.h"

#include <array>
#include <cmath>
#include <vector>

namespace tt {
namespace {
using namespace gt3r;
using ee::F;
using Point=std::array<F,3>;

struct Bounds {
    Point low{},high{};

    // 4204E0. Both tire nodes use the same box, in rim units.
    void publish(Bytes& data,size_t node) const {
        const size_t box=read_le<u32>(data,node+4);
        if(data.at(node+1)!=8 || !box)return;
        if(box>data.size() || data.size()-box<8*12)throw FormatError("Invalid motorcycle tire bounds");
        F squared;
        for(unsigned i=0;i<3;++i) {
            for(unsigned corner=0;corner<8;++corner)
                write_le(data,box+corner*12+i*4,(corner&(4u>>i)?low:high)[i].bits);
            const F mid=(low[i]+high[i])*F(.5f);
            write_le(data,node+12+i*4,mid.bits);
            const F d=high[i]-mid;
            squared+=d*d;
        }
        write_le(data,node+8,ee::sqrt(squared).bits);
    }
};

struct Strip {size_t first,count;};
// TT 425588 / 4256F8 visit the positions of every shape, before the
// draw program selects a model or detail level. All US tire positions
// are V3-32 at address 0. Keep the shared MDLS and VIF decoders.
std::vector<Strip> strips(ByteSpan data,const gt4r::mdls::Header& h) {
    std::vector<Strip> out;
    const auto check=[&](size_t pos,size_t n) {
        if(pos>data.size() || data.size()-pos<n)throw FormatError("Truncated motorcycle tire");
    };
    for(unsigned i=0;i<h.shapes;++i) {
        const size_t shape=read_le<u32>(data,h.shape_table+i*4);
        check(shape,16);
        const auto packets=read_le<u16>(data,shape+10);
        check(shape+16,8*size_t(packets));
        for(unsigned j=0;j<packets;++j) {
            const size_t descriptor=shape+16+j*8;
            const size_t start=shape+read_le<u32>(data,descriptor);
            const size_t bytes=16*size_t(read_le<u16>(data,descriptor+4));
            check(start,bytes);
            for(const auto& cmd:ps2::parse_vif(data.subspan(start,bytes))) {
                if(!cmd.is_unpack())continue;
                const auto u=cmd.unpack();
                if(u.addr)continue;
                if(u.vn!=2 || u.vl!=0)throw FormatError("Invalid motorcycle tire position format");
                out.push_back({size_t(u.data.data()-data.data()),u.count});
            }
        }
    }
    return out;
}
} // namespace

BikeWheel BikeWheel::fit(ByteSpan model,ByteSpan rig,unsigned axle) {
    // Online 2F5540 / TT 41E1E8. A bike supplies its own dimensions
    // for indices 0 and 2 in place of the car's TIRESIZE arguments.
    if(axle>1 || rig.size()<0x60)throw FormatError("Missing motorcycle wheel dimensions");
    const auto dimension=[&](size_t at) {
        const float v=read_le<float>(rig,at+12*axle);
        if(!std::isfinite(v) || v<=0)throw FormatError("Invalid motorcycle wheel dimension");
        return F(v);
    };
    const F rim=dimension(0x48),radius=dimension(0x4c),section=dimension(0x50);
    if(radius<=rim)throw FormatError("Invalid motorcycle rim radius");
    const auto h=gt4r::mdls::read_header(model);
    model=model.first(h.size);
    const auto packets=strips(model,h);
    auto read=[&](size_t addr){return F::raw(read_le<u32>(model,addr));};
    F inner2(100.f),outer2,half;
    for(auto [p,n]:packets)for(size_t j=0;j<n;++j,p+=12) {
        const F y=read(p+4),z=read(p+8),r2=y*y+z*z;
        inner2=ee::min(inner2,r2);
        outer2=ee::max(outer2,r2);
        half=ee::max(half,ee::abs(read(p)));
    }
    const F inner=ee::sqrt(inner2),span=ee::sqrt(outer2)-inner;
    if(half<=F{} || inner<=F{} || span<=F{})throw FormatError("Degenerate motorcycle tire");
    // 42575C..4257C8 deliberately recomputes the rim and subtracts
    // the normalized sidewall from the normalized outer radius.
    const F wall=radius-rim,inv=F(1.f)/(radius-wall);
    const F radial=wall*inv/span,base=radius*inv-wall*inv,axial=section*inv/half;
    BikeWheel wheel{Bytes(model.begin(),model.end()),rim.host()};
    Bounds bounds;
    for(auto [p,n]:packets)for(size_t j=0;j<n;++j,p+=12) {
        const F y=read(p+4),z=read(p+8),d=ee::sqrt(y*y+z*z);
        const F k=((d-inner)*radial+base)/d;
        const Point point{read(p)*axial,y*k,z*k};
        for(unsigned a=0;a<3;++a) {
            write_le(wheel.tire,p+a*4,point[a].bits);
            if(point[a]<bounds.low[a])bounds.low[a]=point[a];
            if(point[a]>bounds.high[a])bounds.high[a]=point[a];
        }
    }
    if(h.models>=2) {
        bounds.publish(wheel.tire,h.model_table);
        bounds.publish(wheel.tire,h.model_table+0x28);
    }
    return wheel;
}

// RaceCarParamSponsor 37B930 (Online 28B6D8). The two samples both
// use the same fractional clock, even when the view itself is offset.
WheelTurn::Mode WheelTurn::mode(bool enabled,bool followed) {
    if(!enabled)return Mode::Still;
    return followed?Mode::Blur:Mode::Prepared;
}
WheelTurn::F WheelTurn::degrees(motion::Record state,unsigned axle,F duration) {
    const motion::BikeSample sample{state};
    const auto angle=[&](F t){return sample.interpolate(motion::wheel_offset(axle)+0x24,0x878+4*axle,t);};
    return (angle(F{})-angle(F(1.f)))*duration*F::raw(0x42652ee0);
}
WheelTurn::F WheelTurn::falloff(F dx,F dy) {
    // 41C284 calls 4A5EE8, the later polynomial with folded constants.
    return gt3r::ee::exp_later(gt3r::ee::sqrt(dx*dx+dy*dy)*F(-20.f),true);
}
WheelTurn WheelTurn::select(Mode mode,F speed,F attenuation) {
    if(mode==Mode::Still)return {};
    if(mode==Mode::Blur)speed*=attenuation; // 41BAAC..41BAC4
    // 41CFB0 tests degrees against the float below five. 419E88
    // converts back to radians and tests a separate rounded constant.
    F rad=speed*F::raw(0x40490fda)/F(180.f);
    if(rad<F{})rad=-rad; // 419F18 preserves negative zero
    return {gt3r::ee::abs(speed)>F::raw(0x409fffff),
            mode==Mode::Prepared && rad>F::raw(0x3db2b8c1),mode==Mode::Blur?rad:F{}};
}
} // namespace tt

