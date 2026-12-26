// Compare the two model-view solves, independent of a running race.
// Only the US program and rotation data come from the snapshot.
#include "tt_editor.h"
#include "tt_ee.h"
#include "tt_rider.h"
#include "tt/rider_editor.h"
#include "tt/rider_feet.h"
#include "tt/bike_session.h"
#include "tt/rider_dimensions.h"
#include <cstring>
#include <iostream>

namespace tt {
// Input to both initializers. Do not copy an assembled pose or any
// values from the running character. Hold height and bike fixed.
Form stage_form(gt3r::Bytes& ram,gt3r::u32 entry,std::string_view name) {
    using gt3r::diff::Arg;
    const int type=name=="IN"?0:name=="WITH" || name=="ELBOW" || name=="LEAN"?1:
                   name=="OUT"?2:name=="DIRT"?3:-1;
    if(type<0)throw gt3r::FormatError("Use IN, WITH, OUT, DIRT, ELBOW or LEAN");
    gt3r::diff::Ee e;
    load_snapshot(e,ram);
    const auto profile=entry+0x11d0;
    auto style=riding::preset(type,e.r8(profile+0x20));
    e.call(0x3826e0,{Arg::ptr(profile),Arg::integer(type)});
    if(name=="ELBOW")e.w8(profile+2,style.values[1]=80);
    if(name=="LEAN")e.w16(profile+8,style.values[6]=19);
    e.read_bytes(profile,ram.data()+profile,0x20);
    return riding::form(style);
}


// Run the race-only branches with inputs at and on either side of
// their thresholds. No recording can put a foot on every boundary.
static unsigned check_dirt_feet(gt3r::diff::Ee& e,unsigned& errors) {
    using gt3r::u32;
    using gt3r::diff::Ee;
    using posture::F;
    constexpr u32 stack=0x84000,seat=0x86000;
    unsigned cases=0;
    u32 exit=0;
    const auto begin=[&](Ee& cpu) {
        exit=cpu.g32(31);
        cpu.set32(29,stack);
    };
    const auto stop=[&](Ee& cpu){cpu.set32(31,exit);};
    e.probe(0x3b66ac,begin);
    e.hle(0x3b6970,stop,"Stop before knee follow");
    e.w32(stack+0x9ec,1);
    e.w32(stack+0x190,seat+0x330);
    e.w32(stack+0x198,seat+0x338);
    e.w32(stack+0xc,seat+0x40);
    // 3AD748 returns J+2D4. Start at a quarter second, just
    // below it, above it, or near the ten-second saturation point.
    for(u32 i=0;i<2;++i)for(u32 phase:{0u,4u,5u})
    for(u32 flags=0;flags<16;++flags)for(u32 side=0;side<3;++side)
    for(u32 angle:{0x3f1c61a7u,0x3f1c61a8u,0x3f32b8c1u,0x3f32b8c2u,0x3f860a90u,0x3f860a91u})
    for(u32 pitch:{0u,0xbf060a90u,0xbf060a91u,0x3f060a90u,0x3f060a91u})
    for(F elapsed:{F(.24f),F(.25f),F(.26f),F(10.f)}) {
        const auto roll=side?F(i==side-1?1.f:-1.f):F{};
        const auto slope=F::raw(angle|(i<<31));
        DirtFeet dirt;
        dirt.duration=elapsed;
        FootReturn foot{phase,elapsed};
        e.set32(17,seat+0x20+4*i);
        e.set32(18,seat+0x2b8+4*i);
        e.set32(20,i);
        e.set32(22,(flags>>2)&1);
        e.set32(23,stack+0xc);
        e.fpr[21]=F(i?1.f:-1.f).bits;
        e.fpr[22]=0;
        e.fpr[28]=slope.bits;
        e.fpr[29]=0x3c888888;
        e.w32(seat+0x330,pitch);
        e.w32(seat+0x338,roll.bits);
        e.w32(stack+0x9e0,flags&1);
        e.w32(stack+0x9d4,flags&2);
        e.w32(stack+0xa78,4*i);
        e.w32(stack+0x7e0+4*i,flags&8);
        e.w32(seat+0x20+4*i,phase);
        e.w32(seat+0x2b8+4*i,elapsed.bits);
        e.w32(seat+0x2d4,elapsed.bits);
        e.call(0x3b66ac,{});
        dirt.advance(i,foot,{F::raw(pitch),F{},roll},slope,flags&1,flags&2,flags&4,flags&8);
        ++cases;
        if(foot.phase!=e.r32(seat+0x20+4*i) || foot.time.bits!=e.r32(seat+0x2b8+4*i)
                || dirt.duration.bits!=e.r32(seat+0x2d4)) {
            if(++errors<=5)std::cerr<<"dirt side="<<i<<" phase="<<phase<<" flags="<<flags
                <<" roll="<<roll.host()<<" slope="<<slope.host()<<" pitch="<<F::raw(pitch).host()
                <<" time="<<elapsed.host()<<" phase="<<foot.phase<<"/"<<e.r32(seat+0x20+4*i)
                <<" duration="<<dirt.duration.host()<<"/"<<F::raw(e.r32(seat+0x2d4)).host()<<'\n';
        }
    }
    e.probe(0x3b89ac,begin);
    e.hle(0x3b8b78,stop,"Stop at heel force");
    e.w32(stack+0x990,seat);
    e.w32(seat+0xc2c,0);e.w32(seat+0xc30,F(1.f).bits);
    e.w32(seat+0xc34,0);e.w32(seat+0xc38,0);
    constexpr u32 heights[]={0u,0x3c23d709u,0x3c23d70au,0x3c23d70bu,0x3d4ccccbu,0x3d4cccccu,0x3d4ccccdu};
    for(auto left:heights)for(auto right:heights) {
        DirtFeet dirt;
        for(u32 i=0;i<2;++i) {
            const auto h=i?right:left;
            dirt.leg[i].tip.y=F::raw(h);
            e.w32(stack+0x8d4+16*i,h);
            e.w32(stack+0x760+16*i,F(1.f).bits);
            e.w32(stack+0x764+16*i,seat+0x1d4+4*i);
            e.w32(seat+0x1d4+4*i,F(1.f).bits);
        }
        e.call(0x3b89ac,{});
        for(u32 i=0;i<2;++i) {
            F angle{},velocity=F(1.f);
            const bool held=dirt.heel(i,posture::axis_y(),F{},angle,velocity);
            const bool stopped=e.r32(seat+0x1d4+4*i)==0;
            const auto dt=F::raw(0x3c888888);
            const auto impulse=F::raw(e.r32(stack+0x760+16*i))*dt;
            if(held!=stopped || (held && (velocity.bits!=impulse.bits || angle.bits!=(impulse*dt).bits)))
                if(++errors<=5)std::cerr<<"dirt heel "<<i<<" at "<<left<<","<<right<<'\n';
            ++cases;
        }
    }
    return cases;
}

// Compare the complete range of the three settings consumed by
// 30B284..30B40C. Keep the original profile precision, trig calls,
// branch points and blend arithmetic. No physical state seeds the port.
int check_form_balance(gt3r::ByteSpan ram) {
    using gt3r::u32;
    using gt3r::diff::Ee;
    using gt3r::diff::Arg;
    Ee e;
    load_snapshot(e,ram);
    constexpr u32 entry=0x80000,profile=entry+0x11d0,state=0x82000;
    u32 exit=0;
    e.probe(0x30b270,[&](Ee& cpu) {
        exit=cpu.g32(31);
        cpu.fpr[21]=0x3f490fd9;
        cpu.set32(17,state);
        cpu.w32(cpu.g32(29)+0x6c,entry);
    });
    e.hle(0x30a328,[&](Ee& cpu){cpu.set32(31,exit);},"Stop after both feedback gains");
    unsigned cases=0,errors=0;
    const auto& tuning=motion::default_rules().tuning;
    for(int type=0;type<4;++type) {
        e.call(0x382b80,{Arg::ptr(profile)});
        e.call(0x3826e0,{Arg::ptr(profile),Arg::integer(type)});
        auto style=riding::preset(type);
        const auto swing=riding::limits(6,type),vertical=riding::limits(8,type),slide=riding::limits(10,type);
        for(int a=swing.min;a<=swing.max;++a)for(int b=vertical.min;b<=vertical.max;++b)
            for(int x=slide.min;x<=slide.max;++x) {
                e.w16(profile+8,a);
                e.w16(profile+12,b);
                e.w16(profile+16,x);
                style.values[6]=a;
                style.values[8]=b;
                style.values[10]=x;
                e.call(0x30b270,{});
                const auto gains=motion::form_balance(riding::form(style),tuning);
                ++cases;
                if(gains.error.bits!=e.r32(state+0x6c0) || gains.rate.bits!=e.r32(state+0x6c4)) {
                    if(++errors<=5)std::cerr<<"form="<<type<<" swing="<<a<<" down="<<b<<" slide="<<x
                        <<" native="<<std::hex<<gains.error.bits<<","<<gains.rate.bits
                        <<" original="<<e.r32(state+0x6c0)<<","<<e.r32(state+0x6c4)<<std::dec<<'\n';
                }
            }
    }
    const auto feet=check_dirt_feet(e,errors);
    std::cout<<"form-balance="<<cases<<" gains="<<2*cases<<" dirt="<<feet<<" differences="<<errors<<'\n';
    return errors?1:0;
}

int check_rider_editor(gt3r::ByteSpan ram,const gt3r::Volume& volume,gt4r::db::SpecDb& db) {
    using namespace gt4r;
    using namespace posture;
    using gt3r::diff::Ee;
    using gt3r::diff::Arg;
    Ee e;
    load_snapshot(e,ram);
    enable_rider_rotations(e);
    constexpr u32 sk=0x1e10000,buffer=sk+0x4000,obj=sk+0x5000,info=obj+0x140,skin=0x80000;
    std::memset(e.host_ptr(skin,0x10000),0,0x10000);
    e.w32(skin+0x988,1);
    unsigned cases=0,passes=0,words=0,errors=0,bikes=0;
    std::string label;
    auto compare=[&](u32 address,F value) {
        ++words;
        const auto original=e.r32(address);
        if(original==value.bits || ++errors>10)return;
        std::cerr<<label<<" pass "<<passes<<" at "<<std::hex<<address<<" got "<<value.bits
                 <<" expected "<<original<<std::dec<<"\n";
    };
    auto vec=[&](u32 address,V3 v) {
        compare(address,v.x);
        compare(address+4,v.y);
        compare(address+8,v.z);
    };
    auto pose=[&](const Skeleton& s) {
        for(size_t i=0;i<CapturedPose::offsets.size();++i) {
            const u32 at=sk+CapturedPose::offsets[i];
            vec(at,s[i].pos);
            compare(at+16,s[i].q.x);
            compare(at+20,s[i].q.y);
            compare(at+24,s[i].q.z);
            compare(at+28,s[i].q.w);
        }
        ++passes;
    };
    Skeleton first;
    RiderTargets result;
    e.add_probe(0x383dcc,[&](Ee&){pose(first);});
    e.add_probe(0x3d9e98,[&](Ee& ref){
        const u32 control=ref.a(0),target=ref.a(2);
        const auto& c=result.controls;
        const auto& t=result.target;
        for(unsigned i=0;i<2;++i) {
            compare(control+4*i,passes%2?c.elbow[i]:F{});
            compare(control+8+4*i,passes%2?c.knee[i]:F{});
            compare(control+16+4*i,c.shank_in[i]);
            vec(target+0x20+16*i,t.foot[i]);
            vec(target+0x50+16*i,t.hand[i]);
            vec(target+0x70+16*i,t.palm[i]);
        }
        vec(control+0x90,c.head_up);
        vec(target+0x10,t.pelvis);
        vec(target+0x40,t.chest);
        vec(ref.a(3),result.look);
    });
    for(const auto& bike:db.cars()) {
        const auto file=require(volume,"car/menu/"+bike.model);
        const auto block=BikeRig::block(file);
        const auto rig=BikeRig::parse(block);
        const u32 begin=rd32(file,0x10);
        const u32 size=rd32(file,0x14)-begin;
        if(size>0x10000)throw FormatError("Large model info");
        std::memcpy(e.host_ptr(info,size),file.data()+begin,size);
        e.w32(info+0x60,info+(block.data()-file.data())-begin);
        e.call(0x3404c0,{Arg::ptr(obj),Arg::ptr(info)});
        // Feed the two wheel slots through the showroom sponsor,
        // including its own wheel layout and CAR4 axle accessors.
        constexpr u32 sponsor=0x1e30000,access=sponsor+0x100,unit=sponsor+0x200;
        const riding::EditorMount mount(block);
        e.w32(sponsor,0x5d9c30);
        e.w32(access,unit);
        e.w8(unit+0x630,1);
        for(unsigned i=0;i<2;++i) {
            const F radius=F(gt3r::read_le<float>(block,0x4c+12*i))-f(20)*F::raw(0x38d1b715);
            e.w32(unit+0x8d0+4*i,radius.bits);
            e.w32(unit+0x8e0+4*i,rd32(block,0x50+12*i));
        }
        e.call(0x424578,{Arg::ptr(sponsor),Arg::ptr(access),Arg::ptr(info)});
        label=bike.model+" placement";
        for(int roll=-35;roll<=35;roll+=5) {
            e.call(0x424ca8,{Arg::ptr(sponsor),Arg::flt(-float(roll))});
            e.call(0x424e98,{Arg::ptr(access+16),Arg::ptr(sponsor),Arg::flt(0)});
            e.call(0x424e78,{Arg::ptr(access+32),Arg::ptr(sponsor),Arg::flt(0)});
            const auto placed=mount.place(f(roll));
            vec(access+16,placed.origin);
            for(int i=0;i<3;++i) {
                const F radians=F::raw(e.r32(access+32+4*i))*F::raw(0x3c8efa35);
                e.w32(access+32+4*i,radians.bits);
            }
            vec(access+32,placed.angles);
        }
        ++bikes;
        for(int type=0;type<4;++type)for(int n=0;n<3;++n) {
            const int height=n==0?175:n==1?160:190;
            label=bike.model+" form "+std::to_string(type)+" height "+std::to_string(height);
            auto profile=riding::preset(type,height);
            e.call(0x382b80,{Arg::ptr(buffer)});
            e.call(0x3826e0,{Arg::ptr(buffer),Arg::integer(type)});
            e.w8(buffer+0x20,height);
            if(n)for(unsigned i=0;i<profile.values.size();++i) {
                const auto range=riding::limits(i,type);
                const int value=profile.values[i]=n==1?range.min:range.max;
                if(i<5)e.w8(buffer+i+1,value);
                else e.w16(buffer+6+2*(i-5),value);
            }
            e.call(0x36f6c8,{Arg::ptr(sk)});
            e.w32(sk+0xd40,0);
            e.call(0x3cc950,{Arg::ptr(skin),Arg::ptr(sk),Arg::integer(0),Arg::integer(height)},5000000);
            const float side=n==0?0.f:n==1?-1.f:1.f;
            const RiderFrame frame{{f(.04f*side),f(-.15f),f(.13f)},
                                   {f(.01f*side),f(-.15f*side),f(.43f*side)}};
            auto place=[&](u32 pc,V3 v) {
                e.call(pc,{Arg::ptr(buffer),Arg::flt(v.x.host()),Arg::flt(v.y.host()),Arg::flt(v.z.host())});
            };
            place(0x382c90,frame.origin);
            place(0x382ca0,frame.angles);
            e.call(0x382cf8,{Arg::ptr(buffer),Arg::flt(.1f*side)});
            riding::EditorMotion motion;
            for(int tick=0;tick<1+16*n;++tick) {
                e.call(0x382d00,{Arg::ptr(buffer),Arg::flt(F::raw(0x3c888888).host())});
                motion.step(frame.angles.z);
            }
            compare(buffer+0x60,motion.bank);
            compare(buffer+0x64,motion.velocity);
            first=RiderDimensions(height).skeleton();
            auto final=first;
            result=motion.pose(final,rig,riding::form(profile),frame,f(.1f*side));
            auto initial=result;
            for(int i=0;i<2;++i)initial.controls.elbow[i]=initial.controls.knee[i]=F{};
            solve_rider(first,initial);
            e.call(0x382e98,{Arg::ptr(sk),Arg::ptr(obj),Arg::ptr(buffer)},5000000);
            pose(final);
            ++cases;
        }
    }
    std::cout<<"rider-editor bikes="<<bikes<<" cases="<<cases<<" passes="<<passes
             <<" words="<<words<<" mismatches="<<errors<<"\n";
    return errors || !bikes || cases*2!=passes;
}
} // namespace tt
