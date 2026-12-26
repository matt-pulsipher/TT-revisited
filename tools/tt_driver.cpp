// Run TT's decision procedure and the motorcycle driver on the same
// starting conditions. Imported ADLN is already on the circuit here.
#include "tt_driver.h"
#include "tt_collision.h"
#include "tt_motion.h"
#include "tt/bike_driver.h"

#include <cmath>
#include <iostream>
#include <memory>
#include <set>

namespace tt {
namespace {
using namespace gt3r;
using diff::Ee;
using ee::F;
namespace ai=gt4r::sim::ai;

struct Circuit {
    gt4r::course::Runway road;
    std::unique_ptr<gt4r::sim::RoadGround> ground;
    ai::CourseLines lines;
    u32 base=0;

    void load(Ee& e,u32 c,u32 k) {
        if (base && base==k) return;
        u32 unused;
        road=read_road(e,c,unused);
        ground=std::make_unique<gt4r::sim::RoadGround>(road);
        ai::Tables tables{};
        tables.online_test=true;
        lines=ai::CourseLines({},*ground,tables);
        if (!k || e.r32(k+4)!=8) throw FormatError("Bad TT line directory");
        const u32 dir=e.r32(k+8);
        for (u32 i=0;i<8;++i) {
            const auto ptr=e.r32(dir+4*i);
            if (!ptr) continue;
            const auto n=e.r32(ptr);
            if (n>255 || ptr>=Ee::kRamSize || (n+1)*64>Ee::kRamSize-ptr) throw FormatError("Bad TT prepared line");
            // This instance is non-const. The engine exposes the points
            // through a read-only reference. Populate only our own test
            // fixture so the query sees the original rounded input data.
            auto& line=const_cast<std::vector<ai::LinePoint>&>(lines.line(int(i)));
            for (u32 j=0;j<n;++j) {
                u32 a=ptr+0x40*(j+1);
                line.push_back({e.r8(a),s8(e.r8(a+1)),s8(e.r8(a+2)),e.rf(a+4),e.rf(a+8),e.rf(a+12),
                      e.r8(a+0x12),bool(e.r8(a+0x13)&1),e.rf(a+0x14),e.rf(a+0x18),e.rf(a+0x1c),
                      e.rf(a+0x20),e.rf(a+0x24),e.rf(a+0x2c),e.rf(a+0x30),e.rf(a+0x34),e.r8(a+0x28)==1});
            }
        }
        base=k;
    }
    motion::Decision decide(Ee& e,u32 b) {
        const auto in=motion_input(e,b);
        const auto s=in.state,h=in.hit;
        const auto c=e.r32(b+4);
        load(e,c,h.word(0xec));
        const auto index=s.byte(0x460);
        const u32 d=e.r32(c+0x240fc+index*4);
        if (!d || d>=Ee::kRamSize-0xe0) throw FormatError("Bad TT driver profile");
        const u32 table=e.r32(c+Race::table_offset),mode=e.r32(table+0x34);
        const u32 hit=c+0x218d0+0x4f4*index+12;
        const auto follow=h.byte(0x51);
        F speed{},contact{};
        if (follow<6) {
            const auto leader=c+0x6920+follow*0x4540;
            speed=F::raw(e.r32(leader+0x660));
            contact=F::raw(e.r32(leader+0x58));
        }
        motion::RaceDriver r{in,{ByteSpan(e.host_ptr(d,0xe0),0xe0)},lines,int(e.r32(c+0x23964)/3),
            s16(e.r16(c+0x23940+index*2)),mode!=0x2fc090 && mode!=0x3a4838,
            e.r8(c+0x6c)!=0 || e.r8(c+0x6d)!=0,e.r32(hit+0x438)!=0,e.r32(hit+0x43c)!=0,
            e.r8(c+0x23922+(s.byte(0x486)==2)),speed,contact};
        return motion::decide(r);
    }
};

constexpr std::array<u32,4> stages{0x4313b8,0x4367f8,0x42feb0,0x4311f8};
const char* stage_name(u32 entry) {
    if (entry==stages[0]) return "decision";
    if (entry==stages[1]) return "suggest";
    if (entry==stages[2]) return "launch";
    return "apply";
}
motion::Decision predict(Circuit& race,Ee& cpu,u32 b,u32 entry,int countdown) {
    if (entry==stages[0]) return race.decide(cpu,b);
    const auto in=motion_input(cpu,b);
    const auto h=in.hit,s=in.state;
    motion::Decision z{};
    z.driver.assign(h.data.begin(),h.data.end());
    z.state.assign(s.data.begin(),s.data.end());
    if (entry==stages[1]) {
        const auto r=motion::suggestion(in);
        z.driver[0x40]=r.gear;
        z.driver[0x41]=r.braking;
    } else if (entry==stages[2]) {
        const auto r=motion::launch_throttle(in,countdown);
        z.driver[0x3f]=r.rising;
        wr32(z.driver,0x34,r.throttle.bits);
        wr32(z.state,0x534,0);
    } else {
        const auto r=motion::apply_driver(in);
        wr32(z.driver,0x14,r.rate.bits);
        wr32(z.state,0x4a8,r.throttle.bits);
        wr32(z.state,0x4b4,r.throttle.bits);
        wr32(z.state,0x488,r.steer.bits);
        for (u32 off:{0x4ac,0xc4,0x1b8}) wr32(z.state,off,r.brake.bits);
        wr32(z.state,0x6ac,0);
        z.state[0x482]=r.reverse;
        z.state[0x69d]=r.flags;
        z.state[0x546]=r.lock;
    }
    return z;
}

struct Probe {
    Circuit race;
    std::set<u32> returns;
    u32 bike=0,caller=0,entry=0;
    motion::Decision prediction{};
};
} // namespace

void NativeMotion::attach_driver(Ee& e) {
    auto circuit=std::make_shared<Circuit>();
    for (auto stage:stages) e.hle(stage,[this,circuit,stage](Ee& cpu) {
        const u32 b=cpu.a(0)-0x14;
        const auto z=predict(*circuit,cpu,b,stage,s32(cpu.a(1)));
        ++calls[stage==stages[0]?"driver":stage_name(stage)];
        cpu.write_bytes(b+0x14,z.driver);
        cpu.write_bytes(b+0x104,z.state);
    },stage_name(stage));
}

void DriverCheck::attach(Ee& e,Race race) {
    auto active=std::make_shared<Probe>();
    for (auto stage:stages) e.add_probe(stage,[this,race,active,stage](Ee& cpu){
        auto& a=*active;
        if (a.bike) throw FormatError("Nested driver decision");
        a.bike=cpu.a(0)-0x14;
        if (cpu.r32(a.bike+4)!=race.conductor) throw FormatError("Unexpected TT driver");
        const auto b=a.bike;
        a.caller=cpu.g32(31);
        a.entry=stage;
        a.prediction=predict(a.race,cpu,b,stage,s32(cpu.a(1)));
        const auto& z=a.prediction;
        ++counts[stage_name(stage)];
        if (stage==stages[0]) {
        ++counts["calls"];
        counts["advance"]+=z.advanced;
        counts["corner"]+=z.corner;
        counts["braking"]+=z.braking;
        counts["bank"]+=z.banked;
        counts["shadow"]+=z.shadow;
        counts["finish"]+=z.state[0x487]==5;
        counts["follow"]+=z.driver[0x51]!=255;
        }
        if (!a.returns.insert(a.caller).second) return;
        cpu.add_probe(a.caller,[this,active](Ee& ret) {
            auto& p=*active;
            if (!p.bike || ret.pc!=p.caller) return;
            auto check=[&](u32 base,const Bytes& bytes,const char* name){
                for (u32 i=0;i<bytes.size();i+=4) {
                    ++counts[p.entry==stages[0]?"compared":"relay_words"];
                    const auto wanted=rd32(bytes,i),got=ret.r32(base+i);
                    if (wanted==got) continue;
                    if (++counts["mismatches"]<=16) {
                        const auto& z=p.prediction;
                        std::cerr<<"AI "<<stage_name(p.entry)<<' '<<counts[stage_name(p.entry)]<<" bike "<<unsigned(ret.r8(p.bike+0x564))<<" "
                                 <<name<<"+"<<std::hex<<i<<" program "<<got<<" native "<<wanted<<std::dec
                                 <<" ("<<F::raw(got).host()<<" vs "<<F::raw(wanted).host()<<")"
                                 <<" look "<<z.look.host()<<" yaw "<<z.yaw.host()<<" ratio "<<z.ratio.host()
                                 <<" brake "<<z.brake_distance.host()<<"/"<<z.brake_to.host()<<'\n';
                    }
                }
            };
            check(p.bike+0x14,p.prediction.driver,"H");
            check(p.bike+0x104,p.prediction.state,"F");
            p.bike=0;
        });
    });
    counts["mismatches"]=counts["relay_words"]=counts["apply"]=counts["launch"]=counts["suggest"]=0;
}
bool DriverCheck::report(std::ostream& out) const {
    for (auto& [key,n]:counts) out<<"driver."<<key<<'='<<n<<'\n';
    return counts.at("mismatches")==0 && counts.at("relay_words")==
        (counts.at("suggest")+counts.at("apply")+counts.at("launch"))*(0x9fc/4) &&
        (!counts.contains("calls") ||
        (counts.contains("compared") && counts.at("compared")==counts.at("calls")*(0x9fc/4)));
}
int driver_cases(const char* path) {
    const auto ram=read_snapshot(path);
    auto race=find_race(ram);
    if (race.count<2) throw FormatError("Two active bikes required");
    Ee e;
    load_snapshot(e,ram);
    e.hle(0x504a80,[](Ee& m){m.set_v0(0);},"hardware timer");
    const auto c=race.conductor,b=race.bike(),f=b+0x104,h=b+0x14,p=race.params();
    const auto contact=c+0x218d0+12;
    Circuit course;
    course.load(e,c,e.r32(h+0xec));
    if (!course.lines.has(6)) throw FormatError("Need main racing line");
    u32 anchor=6;
    for (u32 k:{1,2,7}) if (course.lines.has(k)) {anchor=k;break;}
    std::map<std::string,u64> stats;
    stats["mismatches"]=0;
    for (u32 i=0;i<4096;++i) {
        e.write_bytes(b,ByteSpan(ram).subspan(b,0xa10));
        auto put=[&](u32 a,float x){e.wf(a,x);};
        const u32 kind=std::array<u8,16>{0,0,0,0,0,0,0,0,2,3,4,5,5,6,7,0}[(i/7)%16];
        u32 line=6;
        if (i%9==0) line=anchor;
        if (i%13==2 && course.lines.has(3)) line=3;
        if (i%13==7 && course.lines.has(4)) line=4;
        const auto& pts=course.lines.line(line);
        const u32 at=(i*13+i/7)%pts.size();
        const auto& q=pts[at];
        const float angle=q.heading+std::array<float,8>{0,.1f,-.7f,1.5f,.9f,-2.f,-.15f,.05f}[(i/5)%8];
        const float v=std::array<float,16>{-11,-.4f,-.1f,0,.1f,.35f,1,4,8,12,17,24,28,32,55,78}[i%16];
        put(f,q.x+.05f);put(f+4,q.y-.15f);put(f+8,q.height);
        put(f+0x4c4,q.dist+(i&16?-2.f:.02f));
        put(f+0x590,angle);
        put(f+0x55c,v);
        put(f+0x564,-std::sin(angle)*v);put(f+0x568,std::cos(angle)*v);
        put(f+0x56c,0);
        put(f+0x59c,i%3==0?0.f:i%3==1?1.25f:-.5f);
        if (i%19==6) put(f+0xa8,0),put(f+0x19c,0);
        e.w8(f+0x486,i%23==0?0:2);
        e.w8(f+0x487,kind);
        e.w8(f+0x69d,i%37==0?4:0);
        e.w16(f+0x4da,i%31==2?1:0);
        e.w8(f+0x4dc,i%31==4);
        e.w8(f+0x540,i%4);
        e.w8(f+0x542,(i/3)%4);
        e.w16(f+0x51a,u16((i*397)%18000));
        e.w8(f+0x4d1,i%11==8?16:0);
        e.w8(f+0x5de,i%17==5);
        put(f+0x490,i%8==7?.6f:0);
        e.w32(contact+0x438,i%7==2);
        e.w32(contact+0x43c,i%11==3);
        e.w8(h+0x1a,(i/4)&1);
        e.w8(h+0x1b,(i/11)%5<3?(i/11)%5:0);
        e.w8(h+0x6b,i%9==5?12:0);
        e.w8(h+0x1c,line);
        e.w8(h+0x1d,at);
        e.w8(h+0x1e,(i/17)%5);
        e.w8(h+0x1f,(i/13)%3);
        e.w8(h+0x20,(i/8)&1);
        e.w8(h+0x21,line==6?anchor:6);
        put(h+0x24,11.f+float(i%41));put(h+0x28,6.f+float(i%19));
        put(h+0x2c,i%5==2?.48f:0.f);
        e.w8(h+0x52,(i*7)%128);
        e.w8(h+0x3f,i%2);
        e.w8(h+0x51,i%3==1?1:255);
        put(h+0x44,i%4==1?1.f:0.f);
        put(race.bike(1)+0x58,i%5==1?2.f:0.f);
        put(race.bike(1)+0x660,float(i%38));
        e.w16(h+0x18,i%4==1?0:i%4==2?145:12);
        e.w16(h+0x22,u16(i%7==0?6000:17));
        e.w8(c+0x6c,i%5==0);
        e.w32(c+0x23964,(i*47)%40000);
        e.w16(c+0x23940,i%4);
        e.w8(c+0x23922,u8(i%111));e.w8(c+0x23923,u8((i*13)%111));
        e.w8(0x5863a8,i%7==0);
        e.w8(0x5863b2,i%13==5);
        e.w8(0x5863b3,i%11==3);
        e.w8(0x583977,i%3==1);
        e.w32(0x583278,i%7==3);
        put(0x583298,i%5==1?.0375f:0.f);
        e.w8(p+0x32,i%17==6?4:0);
        const int count=i%90;
        for (u32 stage:stages) {
            const auto expected=predict(course,e,b,stage,count);
            e.call(stage,{diff::Arg::ptr(h),diff::Arg::integer(count)});
            ++stats[stage_name(stage)];
            if (stage==stages[0]) {
                stats["station"]+=expected.advanced;
                stats["following_input"]+=expected.driver[0x51]!=255;
                stats["follow_limit"]+=expected.following;
                stats["bank"]+=expected.banked;
                stats["stop"]+=kind==6 || kind==7;
                stats["reverse"]+=e.r8(h+0x3e)!=0;
                stats["avoid"]+=e.r8(h+0x6b)==180;
                stats["pit"]+=line==3 || line==4;
            }
            auto compare=[&](const Bytes& data,u32 base,const char* label) {
                for (u32 j=0;j<data.size();j+=4) {
                    ++stats["compared"];
                    auto actual=e.r32(base+j),wanted=rd32(data,j);
                    if (actual==wanted) continue;
                    if (++stats["mismatches"]<=18) {
                        std::cerr<<"case "<<i<<' '<<stage_name(stage)<<" kind "<<kind<<" line "<<line
                            <<" phase "<<unsigned(e.r8(h+0x1e))<<" state "<<unsigned(e.r8(h+0x1b))
                            <<" "<<label<<"+"<<std::hex<<j<<" program "<<actual<<" native "<<wanted<<std::dec
                            <<" "<<F::raw(actual).host()<<"/"<<F::raw(wanted).host()<<'\n';
                    }
                }
            };
            compare(expected.driver,h,"H");compare(expected.state,f,"F");
        }
    }
    for (auto& [key,n]:stats) std::cout<<"driver."<<key<<'='<<n<<'\n';
    return stats["mismatches"]?1:0;
}
} // namespace tt
