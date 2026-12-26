// Exercise TT's three instrument controllers with stock parameters.
// Replace the graphics calls only. Observe the texture layer, mask
// rotation, and start/end coordinates before drawing any triangles.
#include "tt_boundary.h"
#include "tt/bike_meter.h"
#include "tt/bike_parameters.h"
#include "gt4r/menu/image_pack.h"
#include "formats/tex1.h"
#include <array>
#include <cstring>
#include <set>

namespace ttcheck {
using gt3r::diff::Arg;
using gt3r::ee::F;
using gt4r::FormatError;

int instrument_checks(Boundary& check,gt3r::Volume& volume,gt4r::db::SpecDb& db) {
    auto& ref=check.ref;
    const auto assets=tt::require(volume,"race_display/tt/US/display.gpb");
    const auto pack=gt4r::menu::ImagePack::parse(assets);
    const auto image=[&](const char* path) {
        const auto* item=pack.find(path);
        if(!item)throw FormatError(string("Missing meter image ")+path);
        const auto bytes=pack.read(*item);
        const auto tex=gt3r::Tex1::parse(bytes);
        if(tex.textures.empty())throw FormatError(string("Empty meter image ")+path);
        // The PS2 display reads MAXU and MAXV directly from GS CLAMP.
        return std::pair{tex.textures.size(),gt3r::rd64(bytes,gt3r::rd32(bytes,0x18)+0x20)};
    };
    const auto [layers,round]=image("image/tt_meter_mask.png");
    const auto center=image("image/TT_meterC_mask.png").second;
    const auto strip=image("image/TT_meterM_base.png").second;
    check.difference("mask layers",0,0,layers,2);

    constexpr u32 panel=0x80000,dial=panel+0x538,bar_panel=0x81800,frame=0x81000,texture=0x81200;
    std::memset(ref.host_ptr(panel,0x2000),0,0x2000);
    // 39E8C8 installs the road-view face list. The combination meter
    // has its own list at 5F5B08. Exercise both selectors in the program.
    ref.w32(dial+0x5c,0x5f7fe0);
    ref.w32(dial+0x60,3);
    for(unsigned offset:{0x110,0x114})ref.w32(panel+offset,frame);
    for(unsigned offset:{0x10,0x10c})ref.w32(bar_panel+offset,frame);
    ref.w32(frame+0x18,texture);
    ref.hle(0x357310,[](Ee& e){e.set_v0(frame);},"Image by name");
    for(u32 fn:{0x38e3c0,0x38e390,0x391980,0x391a30,0x4702d8,0x38f4a8,0x38f508,0x38f548,
                0x38f5f8,0x477dc0,0x38e628,0x467728,0x1048c8,0x104868,0x46ac48,
                0x363ba8,0x363ca8,0x363d48,0x363da0})
        ref.hle(fn,[](Ee& e){e.set_v0(0);e.fpr[0]=0;},"Other instruments and graphics");
    std::array<u32,3> angles{};
    unsigned masks=0,intervals=0;
    ref.hle(0x364918,[&](Ee& e) {
        check.difference("mask index",masks,0,masks==1,e.g32(8));
        angles.at(masks++)=e.fpr[16];
    },"Round meter mask");
    std::array<std::array<u32,2>,3> spans{};
    ref.hle(0x365288,[&](Ee& e) {
        spans.at(intervals++)={e.fpr[16],e.fpr[17]};
    },"Bar meter spans");
    const std::vector<Arg> args{Arg::ptr(panel),Arg::ptr(0x82000)};
    unsigned bars=0,draws=0,bikes=0;
    const auto& bikeset=db.cars();
    std::set<int> faces;
    for(const auto& bike:bikeset) {
        const auto spec=tt::bike_spec(db,tt::stock_bike(db,bike.label));
        const auto params=tt::bike_parameters(spec,tt::require(volume,"car/open/"+bike.model));
        const int red=params.bytes[0x10c0]*100,limit=params.bytes[0x10c1]*1000;
        const auto upper=tt::motion::dial_sweep(0,red,limit).face*1000;
        faces.insert(upper);
        ref.call(0x3643f0,{Arg::ptr(panel),Arg::flt(0),Arg::flt(float(limit))});
        ref.call(0x364db8,{Arg::ptr(panel),Arg::flt(0),Arg::flt(float(limit))});
        check.difference("combination face",bikes,0x108,F(float(upper)).bits,ref.r32(panel+0x108));
        check.difference("road face",bikes,0x20,F(float(upper)).bits,ref.r32(dial+0x20));
        for(u32 fn:{0x3644d8,0x364e10})ref.call(fn,{Arg::ptr(panel),Arg::integer(red)});
        ref.call(0x3657e8,{Arg::ptr(bar_panel),Arg::integer(red)});
        // Sweep each tick on both sides of the truncation and include
        // the exact redline and the overspeed end of the cockpit bar.
        std::set<int> samples{0,red-1,red,red+1,red*4/3,red*4/3+1};
        for(int i=1;i<=40;++i)for(int d:{-1,0,1})samples.insert(upper*i/40+d);
        for(int rpm:samples) {
            const auto sweep=tt::motion::dial_sweep(rpm,red,limit);
            const auto bar=tt::motion::bar_sweep(rpm,red);
            masks=intervals=0;
            for(u32 fn:{0x3644e8,0x364db0})ref.call(fn,{Arg::ptr(panel),Arg::flt(float(rpm))});
            ref.call(0x3657e0,{Arg::ptr(bar_panel),Arg::flt(float(rpm))});
            // The leading edge adds half the incoming f26 at 3647A4.
            // Hold that caller input at zero for this drawing comparison.
            ref.fpr[26]=0;
            ref.w64(texture+0x20,round);
            ref.call(0x364570,args);
            ref.w64(texture+0x20,center);
            ref.call(0x364e68,args);
            check.difference("mask count",bikes,0,masks,3);
            check.difference("lit angle",bikes,rpm,sweep.ticks.bits,angles[0]);
            check.difference("limit angle",bikes,rpm,sweep.limiter.bits,angles[1]);
            check.difference("center angle",bikes,rpm,sweep.center.bits,angles[2]);
            ref.w64(texture+0x20,strip);
            ref.call(0x3653f8,{Arg::ptr(bar_panel),Arg::ptr(0x82000)});
            const F lo=F(25.f)/F(176.f),hi=F(169.f)/F(176.f);
            const F edge=lo+(hi-lo)*bar.lit,threshold=lo+(hi-lo)*bar.limiter;
            const unsigned count=bar.lit>bar.limiter?3:2;
            check.difference("span count",bikes,rpm,count,intervals);
            std::array<F,6> points{lo,edge,threshold,hi,threshold,edge};
            for(unsigned i=0;i<2*count;++i)
                check.difference("bar span",bikes,i,points[i].bits,spans[i/2][i%2]);
            draws+=masks;
            bars+=intervals;
            ++check.step;
        }
        ++bikes;
    }
    std::cout<<"bikes="<<bikes<<" faces="<<faces.size()<<" layers="<<layers
             <<" samples="<<check.step<<" masks="<<draws<<" spans="<<bars
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}
} // namespace ttcheck

