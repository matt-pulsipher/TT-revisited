#include "tt_boundary.h"
#include "tt/bike_meter.h"
#include "tt/bike_forces.h"
#include "gt4r/race/race_display.h"

#include <cmath>
#include <vector>

namespace ttcheck {
using gt3r::diff::Arg;
using gt3r::u8;
using gt3r::FormatError;

// Stage tire damage on the two-player grid before the wear builder.
// Compare both sides of each tread breakpoint, including the actual
// grip calculation and resulting peak force, then consume and display it.
int battle_wear(Boundary& check,tt::race::Session& session) {
    using tt::motion::F;
    auto& ref=check.ref;
    const auto c=check.race.conductor,m=ref.r32(c);
    if(check.race.count!=2 || check.race.table!=0x5d5ff0)
        throw FormatError("Expected Battle grid for tire damage");
    constexpr u32 rgb=Ee::kStackTop-0x1000;
    unsigned wheels=0,advances=0,capped=0,colors=0,displays=0;
    // The display's eligibility test precedes the wear option. In
    // replay it follows the selected bike, including a CPU opponent.
    for(unsigned i=0;i<2;++i) {
        auto& s=session.field.bikes[i].state;
        const u32 b=check.race.bike(i),f=b+0x104;
        const auto saved=s;
        for(unsigned flags=0;flags<256;++flags)for(unsigned kind=0;kind<256;++kind) {
            s.byte(0x461,flags);
            s.byte(0x486,kind);
            ref.w8(f+0x461,flags);
            ref.w8(f+0x486,kind);
            const bool active=ref.call(0x2e68a8,{Arg::ptr(b)}).v0_s32();
            for(bool on:{false,true}) {
                check.difference("tire display",i,(flags<<8)|kind,
                    tt::motion::tire_display(s.read(),on),on && active);
                ++displays;
            }
        }
        s=saved;
        ref.w8(f+0x461,s.bytes[0x461]);
        ref.w8(f+0x486,s.bytes[0x486]);
    }
    for(int damage:{0,1,2}) {
        auto rules=session.rules;
        rules.battle(0,1,damage);
        ref.w32(m+0x14,damage);
        ref.call(0x2f0d98,{Arg::ptr(c),Arg::integer(0)},5000000);
        check.difference("wear display",0,0x68,rules.show_wear(),ref.call(0x30feb8,{Arg::ptr(c+4)}).v0_s32());
        // Exercise disabled mode with the same nonzero inputs as level 2.
        const float unit=damage==1?80000.f:40000.f;
        std::vector<float> tread{-unit,0.f,1.f,unit/2};
        for(float knot:{unit,unit*1.5f,unit*2}) {
            tread.push_back(std::nextafter(knot,0.f));
            tread.push_back(knot);
            tread.push_back(std::nextafter(knot,3*unit));
            tread.push_back(knot+unit/4);
        }
        for(unsigned i=0;i<2;++i) {
            const u32 b=check.race.bike(i),f=b+0x104;
            auto& bike=session.field.bikes[i];
            auto event=bike.conditions();
            event.wear=rules.wear.read();
            for(u32 n=0;n<3;++n)event.driver[n]=bike.profile(0xa8+n*4);
            auto& s=bike.state;
            auto byte=[&](u32 pos,u8 v){s.byte(pos,v);ref.w8(f+pos,v);};
            auto value=[&](u32 pos,auto v){s.put(pos,F(v));ref.w32(f+pos,F(v).bits);};
            for(int kind=0;kind<4;++kind)for(int road=0;road<5;++road)for(size_t j=0;j<tread.size();++j) {
                ++check.step;
                byte(0x486,kind==3?0:kind);
                byte(0x487,kind==3);
                byte(0x4d1,road==4?0x10:0);
                value(0x468,F::raw(0x3c888888));
                for(u32 w=0;w<2;++w) {
                    const u32 wheel=0x60+w*0xf4;
                    const float v=tread[w?tread.size()-1-j:j];
                    byte(wheel+0x89,road==1?1:0);
                    value(wheel+0x48,road==2?0.f:w?1510.f:950.f);
                    value(wheel+0x50,.875f);
                    value(wheel+0xac,v);
                    byte(wheel+0xb0,195);
                    byte(wheel+0xb1,w?2:145);
                    value(wheel+0xb4,road==3?4.f:w?.015625f:.125f);
                    value(0x450+4*w,w?-62.f:104.f);
                }
                const auto prepared=tt::motion::prepare(bike.input(),event);
                ref.call(0x2fb178,{Arg::ptr(b)});
                for(u32 w=0;w<2;++w) {
                    const u32 wheel=0x60+w*0xf4;
                    const auto& t=prepared.tires[w];
                    s.put(wheel+0xac,t.tread);
                    s.put(wheel+0x50,t.grip);
                    s.put(wheel+0x4c,t.peak);
                    s.byte(wheel+0xb1,t.level);
                    for(u32 field:{0xac,0x50,0x4c})
                        check.difference("wear force",i,wheel+field,s(wheel+field).bits,ref.r32(f+wheel+field));
                    check.difference("tread level",i,wheel+0xb1,u8(t.level),ref.r8(f+wheel+0xb1));
                    capped+=t.level==127;
                }
                const auto used=tt::motion::wear(bike.input(),event);
                ref.call(0x2f7c20,{Arg::ptr(b)});
                for(u32 w=0;w<2;++w) {
                    const u32 wheel=0x60+w*0xf4;
                    const auto& t=used[w];
                    check.difference("consumption",i,wheel+0xac,t.tread.bits,ref.r32(f+wheel+0xac));
                    check.difference("secondary",i,wheel+0xa8,t.secondary.bits,ref.r32(f+wheel+0xa8));
                    check.difference("instantaneous wear",i,wheel+0xb0,u8(t.hud),ref.r8(f+wheel+0xb0));
                    advances+=t.tread!=prepared.tires[w].tread;
                    ++wheels;
                    if(!rules.show_wear())continue;
                    ref.w32(rgb,0);
                    ref.call(0x2e5d80,{Arg::ptr(b),Arg::integer(w),Arg::ptr(rgb),Arg::ptr(rgb+1),Arg::ptr(rgb+2)});
                    const auto level=tt::motion::tire_level(s.read(),w);
                    check.difference("tread color",i,w,gt4r::race::tire_color(level),ref.r32(rgb));
                    ++colors;
                }
            }
        }
    }
    std::cout<<"cases="<<check.step<<" wheels="<<wheels<<" capped="<<capped<<" advances="<<advances
             <<" colors="<<colors<<" displays="<<displays<<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty() && capped && advances?0:1;
}
} // namespace ttcheck
