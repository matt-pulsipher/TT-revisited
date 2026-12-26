// Clock, gaps, rank and pace selection, independent of controller samples.
#include "tt_motion.h"
#include "tt_race.h"
#include "tt/race_timing.h"

#include <algorithm>
#include <iostream>

namespace tt {
namespace {
using namespace gt3r;
using diff::Ee;
using diff::Arg;
using timing::F;

motion::Record read(Ee& e,u32 a,u32 size) {
    return {ByteSpan(e.host_ptr(a,size),size)};
}

timing::Field field(Ee& e,u32 c) {
    const u32 n=e.r32(c+0x23968);
    if(!n || n>6) throw FormatError("Invalid TT timing grid");
    const u32 road=e.r32(e.r32(e.r32(c+0x20a20)+4)+0xdc);
    timing::Field grid{int(n),F::raw(e.r32(road+0x14)),e.r8(c+0x238e2)==2 || e.r8(c+0x20a26)==1,
        e.r8(c+0x20a24)==4,{},{}};
    u32 seen=0;
    for(u32 i=0;i<n;++i) {
        const u32 idx=e.r32(c+0x2396c+i*4);
        if(idx>=n || (seen & (1u<<idx))) throw FormatError("Invalid TT timing order");
        seen|=1u<<idx;
        grid.order[i]=int(idx);
        grid.riders[i]=timing::Rider::read(read(e,c+0x6a24+0x4540*i,0x90c));
    }
    return grid;
}

timing::Course markers(Ee& e,u32 c) {
    const u32 runway=e.r32(c+0x20a20),rnw=e.r32(e.r32(runway+4)+0xdc);
    const s32 part=s32(e.r32(runway+0xb8));
    const bool section=part>=0;
    const u32 base=section?e.r32(rnw+0x9c)+0x20*part:rnw+0x18;
    timing::Course road{F::raw(e.r32(rnw+0x14)),F::raw(e.r32(base)),F::raw(e.r32(base+4))};
    if(e.r16(section?base+8:rnw+0x38)) {
        const u32 group=e.r32(section?base+0x14:rnw+0x58);
        road.sectors=std::min(e.r32(group),15u);
        for(u32 i=0;i<road.sectors;++i) road.sector[i]=F::raw(e.r32(e.r32(group+4)+4*i));
    }
    return road;
}
void write_order(Ee& e,u32 c,timing::Field grid) {
    grid.rank();
    for(int i=0;i<grid.count;++i) {
        e.w32(c+0x2396c+4*i,grid.order[i]);
        e.w8(c+0x6a24+grid.order[i]*0x4540+0x4cf,u8(i+1));
    }
}

void write_gaps(Ee& e,u32 c,const timing::Field& grid) {
    for(int i=0;i<grid.count;++i) for(int j=0;j<grid.count;++j) if(i!=j) {
        auto g=grid.gap(j,i);
        e.w8(c+0x20b24+i*6+j,u8(std::clamp(g.laps,-127,127)));
        e.w32(c+0x20b48+(i*6+j)*4,g.metres.bits);
    }
}

void write_pace(Ee& e,u32 c,int mode) {
    const auto grid=field(e,c);
    auto scales=grid.pace(timing::Pace::read(read(e,c+0x7c,44)),mode);
    for(int i=0;i<grid.count;++i) e.w32(c+0x6a24+0x4540*i+0x464,scales.factor[i].bits);
}

// Feed the crossing dispatcher real R5900 calls with controlled course
// markers. Observe virtual event arguments before mode-specific callbacks.
void gates(Ee& e,Race race,std::map<std::string,u64>& stats) {
    using timing::Gate;
    const u32 c=race.conductor,f=race.bike()+0x104;
    timing::Course road{};
    road.length=markers(e,c).length;
    road.sectors=2;road.sector[0]=F(120.f);road.sector[1]=F(200.f);
    road.start=F(120.125f);road.goal=F(120.375f);
    auto hook=[&](u32 slot,auto fn){e.hle(e.r32(0x5c92a0+slot+4),fn,"timing fixture");};
    hook(0x158,[](Ee& m){m.set_v0(3);});
    hook(0x160,[&](Ee& m){m.fpr[0]=m.a(1)<2?road.sector[m.a(1)].bits:F(-1.f).bits;});
    hook(0x138,[&](Ee& m){m.fpr[0]=road.start.bits;});
    hook(0x140,[&](Ee& m){m.fpr[0]=road.goal.bits;});
    u32 bias=0;
    hook(0x80,[&](Ee& m){m.set_v0(bias);});
    std::vector<Gate> seen;
    hook(0x90,[](Ee&){});
    hook(0x98,[&](Ee& m){seen.push_back({Gate::Split,int(m.a(2)),int(m.a(3)),u32(m.a(4)),u32(m.a(5)),u32(m.a(6)),0,{}});});
    auto begin=[&](Ee& m,Gate::Kind kind) {
        seen.push_back({kind,0,0,0,u32(m.a(2)),0,u32(m.a(3)),F::raw(m.fpr[12])});
    };
    hook(0xa0,[&](Ee& m){begin(m,Gate::Start);});
    hook(0xb0,[&](Ee& m){begin(m,Gate::Section);});
    hook(0xa8,[&](Ee& m){
        seen.push_back({Gate::Lap,int(m.a(2)),0,u32(m.a(3)),u32(m.a(4)),u32(m.a(5)),u32(m.a(6)),F::raw(m.fpr[12])});
    });
    hook(0xb8,[&](Ee& m){
        seen.push_back({Gate::Goal,int(m.a(2)),0,u32(m.a(3)),u32(m.a(4)),u32(m.a(5)),0,{}});
        m.set_v0(0);
    });
    for(int i=0;i<8192;++i) {
        seen.clear();
        const float length=road.length.host(),shift=float(i%13)*.03125f;
        const float step=float((i/7)%21)*.078125f;
        float prev=119.875f,cur=120.f+shift;
        switch(i%12) {
        case 0:case 1:case 2:prev=length-.0625f-shift;cur=step;break;
        case 3:prev=step;cur=length-.25f-shift;break;
        case 4:prev=46+step;cur=46;break;
        case 5:prev=0;cur=length*.5f;break;
        case 6:prev=length*.5f;cur=0;break;
        case 7:prev=120;cur=120+step;break;
        case 8:prev=200-shift;cur=200+step;break;
        case 9:prev=0;cur=0;break;
        case 10:prev=119.9375f;cur=120+step;break;
        default:break;
        }
        const u32 clock=17364+u32(i*47);
        bias=(i*13)%3000;
        const u8 sector=i%12==8?1:(i/23)%3;
        const u8 mark=(i/11)%3;
        e.w32(c+0x23960,clock);
        e.wf(f+0x4c4,cur);
        e.wf(f+0x908,prev+.009f);
        e.w16(f+0x4cc,u16((i/19)%4));
        e.w8(f+0x4d0,i%7==1?250:i%5==2);
        e.w8(f+0x4d2,i%17==3);
        e.w8(f+0x4ce,sector);
        e.w8(f+0x677,mark);
        e.w32(f+0x630,i*3);
        e.w8(f+0x5dd,17);e.w8(f+0x4d4,1);
        const auto r=timing::Rider::read(read(e,f,0x90c));
        const auto z=timing::cross(road,r,F(prev),sector,mark,clock,bias);
        auto rc=e.call(0x2fc418,{Arg::ptr(c),Arg::integer(0),Arg::flt(prev)});
        auto check=[&](const char* label,u32 got,u32 wanted) {
            ++stats["compared"];++stats["course_fields"];
            if(got!=wanted && ++stats["mismatches"]<=15)
                std::cerr<<"crossing "<<i<<" "<<label<<" program "<<got<<" native "<<wanted<<'\n';
        };
        check("reverse",rc.v0_s32(),z.reverse);
        check("speed",e.r32(f+0x66c),z.speed.bits);
        check("history",e.r32(f+0x908),z.history.bits);
        check("back",e.r8(f+0x4d0),z.back);
        check("crossings",e.r16(f+0x4cc),z.crossings);
        check("sector",e.r8(f+0x4ce),z.sector);
        check("mark",e.r8(f+0x677),z.mark);
        check("clear",e.r8(f+0x5dd),z.wrapped?0:17);
        check("ghost",e.r8(f+0x4d4),!z.wrapped);
        check("gates",seen.size(),z.count);
        ++stats["cross"];
        stats["multiple"]+=z.count>1;
        for(u32 j=0;j<z.count && j<seen.size();++j) {
            const auto& a=seen[j];const auto& b=z.gates[j];
            ++stats[std::array<const char*,5>{"split","start","lap","section","goal"}[b.kind]];
            check("event",a.kind,b.kind);
            check("ms",a.ms,b.ms);
            if(b.kind!=Gate::Start && b.kind!=Gate::Section) {
                check("index",a.index,b.index);check("ticks",a.ticks,b.ticks);check("duration",a.duration,b.duration);
            }
            if(b.kind==Gate::Split) check("split",a.sector,b.sector);
            if(b.kind!=Gate::Split && b.kind!=Gate::Goal) {
                check("fraction",a.fraction.bits,b.fraction.bits);check("left",a.left,b.left);
            }
        }
    }
}

void update_split(Ee& e,u32 c,u32 slot,int lap,u32 sector,u32 ms) {
    if(slot>=6 || sector>=16) throw FormatError("Invalid checkpoint");
    auto off=c+0x21468+slot*4,idx=slot*16+sector;
    u32 time=c+0x20c48+24*sector,id=c+0x212e8+6*sector;
    timing::Split s{s16(e.r16(c+0x21248+sector*2)),e.r8(c+0x21268+sector),e.r8(c+0x212a8+sector)};
    u32 last=e.r32(off);
    timing::SectorTime result{e.r32(c+0x21480+4*idx),e.r32(c+0x21600+4*idx),s16(e.r16(c+0x21780+idx*2))};
    for(int i=0;i<6;++i) s.time[i]=e.r32(time+4*i),s.slot[i]=e.r8(id+i);
    s.record(slot,lap,ms,last,result);
    e.w32(off,last);
    e.w32(c+0x21480+4*idx,result.delta);
    e.w32(c+0x21600+4*idx,result.best);
    e.w16(c+0x21780+2*idx,u16(result.best_lap));
    e.w16(c+0x21248+sector*2,u16(s.lap));
    e.w8(c+0x21268+sector,u8(s.count));e.w8(c+0x212a8+sector,u8(s.frozen));
    for(int i=0;i<6;++i) e.w32(time+4*i,s.time[i]),e.w8(id+i,s.slot[i]);
}

void split_cases(Ee& e,Race race,std::map<std::string,u64>& counts) {
    const u32 c=race.conductor;
    int gap=0;
    e.hle(0x306178,[&](Ee& m){gap=int(m.a(2));},"observe gap announcement");
    for(int i=0;i<4096;++i) {
        const int rider=i%race.count,index=i%6,k=(i/11)%16;
        const u32 time=c+0x20c48+24*k,id=c+0x212e8+6*k,idx=rider*16+k;
        const int n=(i/5)%6;
        timing::Split s{index-(i%7==5)+(i%9==1),n,(i/7)%(n+1)};
        u32 last=i%101;
        timing::SectorTime result{0,2200,7};
        for(int j=0;j<6;++j) {
            e.w32(time+j*4,s.time[j]=2000+237*j);
            e.w8(id+j,s.slot[j]=u8(5-j));
        }
        e.w32(c+0x21468+4*rider,last);
        e.w32(c+0x21600+4*idx,result.best);
        e.w16(c+0x21780+2*idx,u16(result.best_lap));
        e.w16(c+0x21248+2*k,u16(s.lap));
        e.w8(c+0x21268+k,u8(s.count));
        e.w8(c+0x212a8+k,u8(s.frozen));
        const u32 stamp=i%3==1?2237:1800+(i*37)%1800;
        const int behind=s.record(rider,index,stamp,last,result);
        gap=0;
        e.call(0x2fb768,{Arg::ptr(c),Arg::integer(rider),Arg::integer(index),Arg::integer(k),Arg::integer(stamp)});
        auto check=[&](const char* label,u32 got,u32 want){
            ++counts["compared"];++counts["split_fields"];
            if(got!=want && ++counts["mismatches"]<=14)
                std::cerr<<"split "<<i<<' '<<label<<" program "<<got<<" native "<<want<<'\n';
        };
        check("behind",gap,behind);
        check("stamp",e.r32(c+0x21468+rider*4),last);
        check("duration",e.r32(c+0x21480+4*idx),result.delta);
        check("best",e.r32(c+0x21600+4*idx),result.best);
        check("best_lap",e.r16(c+0x21780+2*idx),u16(result.best_lap));
        check("lap",e.r16(c+0x21248+k*2),u16(s.lap));
        check("count",e.r8(c+0x21268+k),s.count);
        check("frozen",e.r8(c+0x212a8+k),s.frozen);
        for(int j=0;j<6;++j) {
            check("time",e.r32(time+j*4),s.time[j]);
            check("slot",e.r8(id+j),s.slot[j]);
        }
    }
}
void finish_cases(Ee& e,Race race,std::map<std::string,u64>& counts) {
    const auto c=race.conductor,b=race.bike(),f=b+0x104,r=e.r32(c);
    int finish_event=0;
    e.hle(0x3052f0,[&](Ee& m){
        if(m.a(1)==5 && m.a(2)==0 && m.a(3)==2) ++finish_event;
    },"record finish event");
    for(u32 k=0;k<4096;++k) {
        auto check=[&](const char* label,u32 got,u32 want) {
            ++counts["compared"];++counts["result_fields"];
            if(got!=want && ++counts["mismatches"]<=15)
                std::cerr<<"finish "<<k<<' '<<label<<" program "<<got<<" native "<<want<<'\n';
        };
        const int lap=(k/5)%7+1;
        const u32 stamp=60000u+((k/7)%9)-4,laps=k%5,minutes=(k/11)%3;
        const bool leading=k%2,done=k%11==2,open=k%7==3;
        const u32 elapsed=(k*241)%65537;
        finish_event=0;
        e.w32(c+0x2396c,leading?0:1);
        e.w32(c+0x23970,leading?1:0);
        e.w32(r,laps);
        e.w16(c+0x23918,u16(minutes));
        e.w8(c+0x20a26,open);
        e.w8(c+0x20a24,k%5==0?4:0);
        e.w16(c+0x20a44,0);
        const u8 flags=k%13==1?4:0;
        e.w8(f+0x461,0);e.w8(f+0x64e,1);
        e.w8(f+0x4d3,flags);e.w8(f+0x4d6,5);
        e.w8(f+0x4d2,0);e.w8(f+0x4d1,k%3==0?16:0);
        e.w8(f+0x4540+0x4d2,0);
        e.w8(f+(leading?0:0x4540)+0x4d2,done);
        e.w8(f+0x486,2);e.w8(f+0x487,(k/3)%9);
        e.w16(f+0x4cc,u16(lap+1));e.w16(f+0x698,3);
        e.w32(f+0x630,7);e.w32(f+0x634,32000);
        auto rider=timing::Rider::read(read(e,f,0x90c));
        auto z=timing::score(rider,stamp,elapsed,32000,3,flags,lap,laps,minutes,leading,done,open);
        e.call(0x2fba68,{Arg::ptr(c),Arg::integer(0),Arg::integer(lap),Arg::integer(stamp*3),
               Arg::integer(stamp),Arg::integer(elapsed),Arg::integer(20),Arg::flt(.6f)});
        check("event",finish_event,z.finish);
        check("finish",e.r8(f+0x4d2),rider.finished || z.finish);
        check("driver",e.r8(f+0x487),z.driver);
        check("base",e.r32(f+0x630),z.stamp);
        check("best",e.r32(f+0x634),z.best);
        check("best_lap",e.r16(f+0x698),z.number);
        check("flags",e.r8(f+0x4d3)|e.r8(f+0x4d6),0);
        check("wait",e.r16(c+0x20a44),z.finish && k%5==0?181:0);
        counts["finishes"]+=z.finish;
        const int mode=(k/11)%5;
        e.w8(f+0x4d2,k%3==1);e.w8(f+0x487,(k/2)%9);
        e.w8(f+0x486,k%4);
        rider=timing::Rider::read(read(e,f,0x90c));
        e.call(0x2e4ef0,{Arg::ptr(b),Arg::integer(mode)});
        check("end_kind",e.r8(f+0x487),timing::finish_driver(mode,rider,open));
        check("end_mark",e.r8(f+0x4d2),1);
    }
}

} // namespace

void NativeMotion::attach_timing(Ee& e) {
    e.hle(0x30def0,[this](Ee& m){
        ++calls["order"];
        write_order(m,m.a(0),field(m,m.a(0)));
    },"race order");
    e.hle(0x30e1d0,[this](Ee& m){
        ++calls["gaps"];
        write_gaps(m,m.a(0),field(m,m.a(0)));
    },"race gaps");
    e.hle(0x30d330,[this](Ee& m){
        ++calls["group_pace"];
        const u32 c=m.a(0);
        write_pace(m,c,m.r8(c+0x23902));
    },"group pace");
    e.hle(0x30d220,[this](Ee& m){
        ++calls["pair_pace"];
        const u32 c=m.a(0);
        const auto grid=field(m,c);
        const u32 i=(m.a(1)-c-0x6a24)/0x4540,j=(m.a(2)-c-0x6a24)/0x4540;
        if(i>=u32(grid.count) || j>=u32(grid.count)) throw FormatError("TT pace slot out of bounds");
        F scale{};
        auto carry=grid.pair(timing::Pace::read(read(m,c+0x7c,44)),i,j,F::raw(m.fpr[12]),scale);
        m.fpr[0]=carry.bits;
        m.w32(m.a(2)+0x464,scale.bits);
    },"pair pace");
    e.add_probe(0x2fb768,[this](Ee& m) {
        const u32 c=m.a(0),sector=m.a(3);
        if(sector>=16 || s16(m.r16(c+0x21248+sector*2))>s32(m.a(2))) {++calls["lapped_original"];return;}
        update_split(m,c,m.a(1),s32(m.a(2)),sector,m.a(4));
        ++calls["split"];
        m.pc=m.g32(31);
        m.npc=m.pc+4;
    });
    e.add_probe(0x2fc418,[this](Ee& m) {
        const u32 c=m.a(0),index=m.a(1),f=c+0x6a24+0x4540*index;
        const u32 table=m.r32(c+Race::table_offset);
        if(index>=6) throw FormatError("TT crossing slot out of bounds");
        auto rider=timing::Rider::read(read(m,f,0x90c));
        const auto off=m.r32(table+0x84)==0x3a2b18?m.r32(c+0x241d0+4*index):0u;
        const auto z=timing::cross(markers(m,c),rider,F::raw(m.fpr[12]),m.r8(f+0x4ce),m.r8(f+0x677),m.r32(c+0x23960),off);
        if(z.count || (m.r32(table+0x34)!=0x2fc090 && m.r32(m.r32(c)+0xe0))) {
            ++calls["crossing_callback_original"];
            return;
        }
        ++calls["station"];
        m.w32(f+0x66c,z.speed.bits);
        m.w32(f+0x908,z.history.bits);
        m.w8(f+0x4d0,z.back);
        m.set_v0(z.reverse);
        m.pc=m.g32(31);
        m.npc=m.pc+4;
    });
    e.add_probe(0x2fbcd8,[this](Ee& m) {
        const u32 c=m.a(0),steps=m.r32(m.r32(c)+0xbc);
        if(steps==1) {++calls["launch_clock_original"]; return;}
        ++calls["clock"];
        timing::Clock t{m.r32(c+0x23960),m.r32(c+0x23964)};
        t.advance(s32(steps)>0,m.r8(c+0x20a2b)!=0);
        m.w32(c+0x23960,t.race);
        m.w32(c+0x23964,t.elapsed);
        m.pc=m.g32(31);
        m.npc=m.pc+4;
    });
}

int timing_cases(const char* path) {
    const auto ram=read_snapshot(path);
    const auto race=find_race(ram);
    const u32 c=race.conductor,n=race.count,t=c+0x238e0;
    if(n<2) throw FormatError("Two or more bikes required for timing tests");
    Ee e;
    load_snapshot(e,ram);
    e.w32(c+Race::table_offset,0x5c92a0);
    auto f=[&](u32 i){return race.bike(i)+0x104;};
    std::map<std::string,u64> counts;
    counts["mismatches"]=0;
    for(u32 k=0;k<8192;++k) {
        auto compare=[&](const char* key,u32 got,u32 want,int slot=-1) {
            ++counts[key];++counts["compared"];
            if(got==want) return;
            if(++counts["mismatches"]<=12) {
                std::cerr<<"case "<<k<<" "<<key<<" slot "<<slot<<" program "<<std::hex<<got
                         <<" native "<<want<<std::dec<<" ("<<F::raw(got).host()<<" / "<<F::raw(want).host()<<")\n";
            }
        };
        const int mode=k%5;
        const bool enabled=k%23!=3;
        e.w8(t+0x20,k%11==5?0:80+k%55);
        e.w8(t+0x22,mode);
        e.w8(t+0x24,k%7<2?0:k%33);
        e.w8(t+0x25,10+k%68);
        e.w8(t+0x26,9+k%20);
        e.w8(t+0x28,k%8<2?0:k%39);
        e.w8(t+0x29,5+(k/4)%60);
        e.w8(t+0x2a,7+(k/5)%23);
        e.w8(t+0x70,k%10);
        e.w8(t+0x71,k%4);
        e.w8(t+0x72,5+k%20);
        e.w8(t+0x73,2+(k/17)%18);
        const auto p=timing::Pace::setup(read(e,t,0x74),enabled);
        e.call(0x30cea0,{Arg::ptr(c),Arg::integer(enabled)});
        int j=0;
        for(F a:p.values()) compare("setup",e.r32(c+0x7c+j*4),a.bits,j),++j;
        const bool launch=k%9==3;
        e.w8(c+0x20a24,launch?4:0);
        e.w8(c+0x20a26,k%17==0?1:0);
        e.w8(t+2,k%13==3?2:0);
        for(u32 i=0;i<n;++i) {
            const u32 v=f(i);
            e.w32(c+0x2396c+4*i,(i+k)%n);
            e.w8(v+0x461,(k+i*5)%29==1?1:(k+i*2)%17==3?2:0);
            e.w8(v+0x486,launch || k%23==0?2:(i==0 || (k%7==1 && i==1)?0:2));
            e.w8(v+0x487,(k+7*i)%16==2?5:0);
            e.w8(v+0x4d1,(k+i)%19==6?16:0);
            e.w8(v+0x4d2,(k+i)%9==2 || k%31==2);
            e.w32(v+0x630,(k*13+117*i)%931);
            e.w16(v+0x4cc,k%41==5?i*193:k%11==6?(i*3+k)%7:1);
            e.w8(v+0x4d0,(k+7*i)%27==0);
            e.wf(v+0x470,float((k+7*i)%32)/32);
            e.wf(v+0x4c4,k%29==5?90.f:float((k*37+i*(k%134+1))%267));
            e.wf(v+0x908,float((k*17+i*91)%180));
            e.wf(v+0x464,.97f);
        }
        auto grid=field(e,c);
        grid.rank();
        e.call(0x30def0,{Arg::ptr(c)});
        for(u32 i=0;i<n;++i) {
            compare("places",e.r32(c+0x2396c+i*4),grid.order[i],i);
            compare("rank",e.r8(f(grid.order[i])+0x4cf),i+1,i);
        }
        e.call(0x30e1d0,{Arg::ptr(c)});
        for(u32 i=0;i<n;++i) for(u32 r=0;r<n;++r) if(i!=r) {
            auto gap=grid.gap(r,i);
            compare("laps",e.r8(c+0x20b24+i*6+r),u8(std::clamp(gap.laps,-127,127)),i);
            compare("gap",e.r32(c+0x20b48+(i*6+r)*4),gap.metres.bits,i);
        }
        auto expected=grid.pace(p,mode);
        if(mode>=3) {
            e.call(0x30d330,{Arg::ptr(c)});
            counts["anchored"]+=expected.anchor>=0;
        } else {
            const int ref=expected.player;
            auto run_pair=[&](int a,int b,u32 chain) {
                return e.call(0x30d220,{Arg::ptr(c),Arg::ptr(f(a)),Arg::ptr(f(b)),Arg::fbits(chain)}).f0;
            };
            if(mode==1) {
                for(int i=0;i<int(n);++i) if(i!=ref) run_pair(ref,i,F(1.f).bits);
            } else {
                const int place=e.r8(f(ref)+0x4cf)-1;
                for(int d:{-1,1}) {
                    u32 chain=F(1.f).bits;
                    for(int q=place+d;q>=0 && q<int(n);q+=d)
                        chain=run_pair(grid.order[q-d],grid.order[q],mode==0?chain:F(1.f).bits);
                }
            }
        }
        for(u32 i=0;i<n;++i) compare(mode>=3?"group":"pair",e.r32(f(i)+0x464),expected.factor[i].bits,i);
        u32 ticks=k%27==0?0x405f7de0:k*53;
        const bool delay=k%5==1,waiting=k%4==3;
        e.w32(e.r32(c)+0xbc,delay?12:0);
        e.w8(c+0x20a2b,waiting);
        e.w32(c+0x23960,ticks);
        e.w32(c+0x23964,ticks+10);
        timing::Clock clock{ticks,ticks+10};
        clock.advance(delay,waiting);
        e.call(0x2fbcd8,{Arg::ptr(c)});
        compare("clock",e.r32(c+0x23960),clock.race);
        compare("clock",e.r32(c+0x23964),clock.elapsed);
    }
    split_cases(e,race,counts);
    finish_cases(e,race,counts);
    gates(e,race,counts);
    for(auto& [key,count]:counts) std::cout<<"timing."<<key<<'='<<count<<'\n';
    return counts["mismatches"]?1:0;
}
} // namespace tt
