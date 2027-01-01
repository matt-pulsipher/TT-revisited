// Compare the shared GT4 collision model to the corresponding phase
// of the original US TT program, before the fallen vehicle's 3D pass.
#include "tt_collision.h"
#include "tt_motion.h"
#include "tt/bike_traffic.h"

#include <iostream>

namespace tt {
using namespace gt3r;
using namespace gt4r::sim;
using gt4r::course::Runway;

// Only the tables consumed by the runway reader are needed. Rebase
// pointers in our own copy. Never touch the interpreter's road.
Runway read_road(diff::Ee& e,u32 c,u32& point_base) {
    const auto base=e.r32(e.r32(e.r32(c+0x20a20)+4)+0xdc);
    const auto size=e.r32(base+8);
    if (base>=diff::Ee::kRamSize || size<0xa0 || size>diff::Ee::kRamSize-base || e.r32(base+4)!=base)
        throw FormatError("Invalid relocated TT road");
    auto p=e.host_ptr(base,size);
    Bytes data(p,p+size);
    point_base=rd32(data,0x84);
    auto rebase=[&](u32 offset) {
        const u32 v=rd32(data,offset);
        if (v && (v<base || v>base+size)) throw FormatError("TT road pointer outside RNW4");
        if (v) wr32(data,offset,v-base);
    };
    for (u32 o:{0x5c,0x60,0x64,0x68,0x6c,0x74,0x78,0x7c,0x80,0x84,0x8c,0x90}) rebase(o);
    const auto clusters=rd32(data,0x7c);
    for (u32 i=0;i<rd16(data,0x4a);++i) rebase(clusters+16*i+8);
    auto r=Runway::parse(data);
    // GT4's wall iterator assumes a valid closed chain.
    const int count=int(r.wall_vertices.size());
    for (int i=0;i<count;++i) {
        const int link=s16(r.wall_vertices[size_t(i)].tag);
        const int prev=i-1+(link>0?link:0),next=i+1+(link<0?link:0);
        if (prev<0 || prev>=count || next<0 || next>=count) throw FormatError("Invalid TT wall chain");
    }
    return r;
}
void NativeMotion::attach_hull(diff::Ee& e) {
    struct Track {
        std::unique_ptr<Runway> runway;
        std::unique_ptr<RoadGround> ground;
    };
    e.hle(0x42a420,[this,t=std::make_shared<Track>()](diff::Ee& cpu) {
        const u32 prev=cpu.a(0),a=cpu.a(2),bike=cpu.r32(prev+4),model=cpu.r32(prev);
        if (!cpu.a(1) || !bike || !model) return;
        ++calls["hull"];
        if (!t->runway) {
            u32 unused=0;
            t->runway=std::make_unique<Runway>(read_road(cpu,cpu.r32(bike+4),unused));
            t->ground=std::make_unique<RoadGround>(*t->runway);
        }
        auto read=[&](u32 p,u32 size){return motion::Record{ByteSpan(cpu.host_ptr(p,size),size)};};
        const auto h=motion::hull_step(motion_input(cpu,bike),read(a,0x34),read(prev,0x60),
                                      read(model,4+24*cpu.r8(model)),*t->ground);
        const auto pos=h.position,v=h.velocity;
        const std::array values{pos.x,-pos.z,pos.y,v.x,-v.z,v.y};
        for (u32 k=0;k<6;++k) cpu.w32(a+4*k,values[k].bits);
        cpu.w32(a+0x24,h.rates.x.bits);
        cpu.w32(a+0x28,h.rates.y.bits);
        cpu.w32(a+0x2c,h.rates.z.bits);
        for (u32 k=0;k<0x40;k+=4) cpu.w32(0x585d60+k,cpu.r32(prev+0x10+k));
        cpu.w32(prev+0x10,pos.x.bits);
        cpu.w32(prev+0x14,pos.y.bits);
        cpu.w32(prev+0x18,pos.z.bits);
        for (u32 k=0;k<9;++k) cpu.w32(prev+0x20+k*4,h.orientation.m[k].bits);
        // The EE copies four full quadwords, including the spare words
        // of its local transform. Only needed for a bytewise RAM check.
        const u32 frame=cpu.g32(29)-0xa0;
        cpu.w32(prev+0x1c,cpu.r32(frame+0x3c));
        for (u32 k=0x24;k<0x30;k+=4) cpu.w32(prev+0x20+k,cpu.r32(frame+k));
        cpu.w32(prev+0x50,h.touching);
        cpu.w32(prev+0x54,1);
        cpu.w32(prev+0x58,1);
    },"motorcycle body contact");
}

void CollisionCheck::check(Ee& e,u32 a,u32 bits) {
    ++compared;
    if (bits==e.r32(a)) return;
    if (++mismatches<=5) std::cerr<<"TT contact body "<<bodies<<", C+"<<std::hex<<a-race.conductor
        <<", native "<<bits<<", original "<<e.r32(a)<<std::dec<<'\n';
}

void CollisionCheck::begin(Ee& e,bool solo) {
    if (e.a(0)!=race.conductor+0x218d0) throw FormatError("Wrong TT contact manager");
    if (hit_count!=hits.size()) throw FormatError("Unmatched TT contact callback");
    if (!road) {
        road=std::make_unique<gt4r::course::Runway>(read_road(e,race.conductor,point_base));
        ground=std::make_unique<RoadGround>(*road);
        boundary=std::make_unique<collide::Walls>(*road,*ground);
    }
    const u32 count=solo?1:e.r32(e.a(0)+4);
    first=solo?e.a(1):0;
    if (!count || count>race.count || first>race.count-count) throw FormatError("Wrong TT contact count");
    predicted.resize(count);
    std::vector<collide::CarIn> cars(count);
    hit_count=0;
    hits.clear();
    for (u32 j=0;j<count;++j) {
        const u32 i=first+j,a=e.a(0)+0x10+0x4f4*i;
        const auto input=motion_input(e,race.bike(i));
        const auto s=input.state,p=input.params;
        auto& z=predicted[j];
        collide::build(z,i,p(0),p(4),p(8),p(0x48),p(0x118));
        auto read=[&](u32 o){return F::raw(e.r32(a+o));};
        // Static geometry was initialized before the fixture was saved.
        // At a phase boundary consume it exactly, including its rounding.
        // attach() checks the constructor independently in a fresh machine.
        z.im=read(0); z.ii=read(4); z.radius=read(0x388);
        for (u32 k=0;k<8;++k) {
            const auto v=a+8+0x44*k,d=a+0x228+0x2c*k;
            auto& q=z.p[k];
            q.lx=read(v-a); q.ly=read(v-a+4);
            q.ux=read(v-a+8); q.uy=read(v-a+12);
            z.e[k].nx=read(d-a+0x10); z.e[k].ny=read(d-a+0x14); z.e[k].d=read(d-a+0x18);
            z.e[k].x1c=e.r32(d+0x1c);
            q.ex=F::raw(e.r32(v+0x18)); q.ey=F::raw(e.r32(v+0x1c));
            q.flags=e.r32(v+0x20);
            q.hit=e.r32(v+0x24);
            q.tx=F::raw(e.r32(v+0x30)); q.ty=F::raw(e.r32(v+0x34));
            if (q.flags&1) {
                const auto delta=e.r32(v+0x2c)-point_base;
                if ((delta&15) || delta/16>=road->wall_vertices.size()) throw FormatError("Invalid TT wall hold");
                q.wall=int(delta/16);
                ++holds;
            }
            if (q.flags&2) {
                q.other=int(e.r32(v+0x3c)); q.edge=int(e.r32(v+0x40));
                if (q.other<0 || u32(q.other)>=race.count || q.edge<0 || q.edge>=8)
                    throw FormatError("Invalid TT pair hold");
                ++holds;
            }
        }
        z.have_points=e.r32(a+0x3ec);
        z.enabled=e.r32(a+0x430);
        z.cx=read(0x454); z.cy=read(0x458); z.cz=read(0x45c);
        z.cvx=read(0x460); z.cvy=read(0x464); z.cvz=read(0x468);
        z.pitch=read(0x46c); z.roll=read(0x470); z.heading=read(0x474);
        z.pitch_rate=read(0x478); z.roll_rate=read(0x47c); z.yaw_rate=read(0x480);
        z.hint=s32(e.r32(a+0x484));
        z.rumble_steps=s32(e.r32(a+0x4e0)); z.rumble_level=read(0x4e4);
        z.sound_steps=s32(e.r32(a+0x4e8)); z.sound_level=read(0x4ec);
        rumble[i]=s(0x62c);
        cars[j]={.dt=s(0x468), .ghost=solo || motion::excluded(input),
                 .player=!s.byte(0x486) && !s.byte(0x487), .steer=s(0x47c), .rumble=&rumble[i]};
    }
    collide::pair_tables(predicted);
    collide::step_all(predicted,cars,*boundary,&hits);
}

void CollisionCheck::commit(Ee& e,u32 body) {
    const auto i=e.r32(body+0x450);
    auto& z=predicted.at(i-first);
    ++bodies;
    // TT's 426D08 also advances pitch and bank. 42A420 can change
    // the rates afterward, so compare at this particular boundary.
    if (e.r32(0x582d1c)) {
        z.roll+=z.roll_rate*z.dt;
        z.pitch+=z.pitch_rate*z.dt;
    }
    const u32 a=body+4;
    const std::array pose{z.cx,z.cy,z.cz,z.cvx,z.cvy,z.cvz,z.pitch,z.roll,z.heading,z.pitch_rate,z.roll_rate,z.yaw_rate};
    for (u32 k=0;k<pose.size();++k) check(e,a+0x454+4*k,pose[k].bits);
    check(e,a+0x430,z.enabled);
    check(e,a+0x43c,z.wall_hit);
    check(e,a+0x440,z.car_hit);
    check(e,a+0x444,z.sensor_hit);
    for (u32 k=0;k<8;++k) {
        const auto& q=z.p[k];
        const u32 v=a+8+0x44*k;
        check(e,v+0x18,q.ex.bits);
        check(e,v+0x1c,q.ey.bits);
        check(e,v+0x20,q.flags);
    }
}

void CollisionCheck::attach(Ee& e,Race active) {
    race=active;
    Ee setup;
    load_snapshot(setup,ByteSpan(e.host_ptr(0,Ee::kRamSize),Ee::kRamSize));
    const auto manager=race.conductor+0x218d0;
    std::vector<collide::Body> specs(race.count);
    for (u32 i=0;i<race.count;++i) {
        setup.call(0x425be0,{diff::Arg::ptr(manager),diff::Arg::integer(i)});
        const auto p=motion_input(e,race.bike(i)).params;
        collide::build(specs[i],i,p(0),p(4),p(8),p(0x48),p(0x118));
    }
    setup.call(0x425d60,{diff::Arg::ptr(manager)});
    collide::pair_tables(specs);
    for (u32 i=0;i<race.count;++i) {
        const auto& z=specs[i];
        const u32 a=manager+0x10+0x4f4*i;
        check(setup,a,z.im.bits);
        check(setup,a+4,z.ii.bits);
        check(setup,a+0x388,z.radius.bits);
        for (u32 j=0;j<race.count;++j) {
            check(setup,a+0x4ac+4*j,z.rsum[j].bits);
            check(setup,a+0x4c4+4*j,z.r2[j].bits);
        }
        for (u32 k=0;k<8;++k) {
            const auto v=a+8+0x44*k,d=a+0x228+0x2c*k;
            const auto& q=z.p[k];
            check(setup,v,q.lx.bits); check(setup,v+4,q.ly.bits);
            check(setup,v+8,q.ux.bits); check(setup,v+12,q.uy.bits);
            check(setup,d+0x10,z.e[k].nx.bits); check(setup,d+0x14,z.e[k].ny.bits);
            check(setup,d+0x18,z.e[k].d.bits);
        }
    }
    e.add_probe(0x42a420,[this](Ee& cpu) {
        previous=cpu.a(0);
        pose=cpu.a(2);
        if (!cpu.a(1) || !cpu.r32(previous+4) || !cpu.r32(previous)) {previous=0;return;}
        auto record=[&](u32 p,u32 size){return motion::Record{ByteSpan(cpu.host_ptr(p,size),size)};};
        const u32 model=cpu.r32(previous);
        const auto b=motion_input(cpu,cpu.r32(previous+4));
        hull=motion::hull_step(b,record(pose,0x34),record(previous,0x60),record(model,4+24*cpu.r8(model)),*ground);
        ++transforms;
        swept+=hull.sweeps;
        crossings+=hull.crossings;
        downward+=hull.downward;
        impulses+=hull.impulse>F{};
    });
    for (auto address:{0x426174,0x426318}) e.add_probe(address,[this](Ee& cpu){
        if (!previous) return;
        const auto& h=hull;
        const std::array c{h.position.x,-h.position.z,h.position.y,h.velocity.x,-h.velocity.z,h.velocity.y};
        for (u32 k=0;k<c.size();++k) check(cpu,pose+4*k,c[k].bits);
        check(cpu,pose+0x24,h.rates.x.bits);
        check(cpu,pose+0x28,h.rates.y.bits);
        check(cpu,pose+0x2c,h.rates.z.bits);
        check(cpu,previous+0x10,h.position.x.bits);
        check(cpu,previous+0x14,h.position.y.bits);
        check(cpu,previous+0x18,h.position.z.bits);
        for (u32 k=0;k<9;++k) check(cpu,previous+0x20+4*k,h.orientation.m[k].bits);
        check(cpu,previous+0x50,h.touching);
        check(cpu,previous+0x54,1);
        check(cpu,previous+0x58,1);
        previous=0;
    });
    e.add_probe(0x425de0,[this](Ee& cpu){begin(cpu,false);});
    e.add_probe(0x4261c0,[this](Ee& cpu){begin(cpu,true);});
    for (auto addr:{0x426108,0x4262ec})
        e.add_probe(addr,[this](Ee& cpu){commit(cpu,cpu.g32(16));});
    e.add_probe(0x2f4cf0,[this](Ee& cpu){
        if (cpu.a(1)>1) return;
        if (hit_count>=hits.size()) throw FormatError("Unexpected TT contact callback");
        const auto& h=hits.at(hit_count++);
        if (h.kind==0) ++walls;
        else ++pairs;
        compared+=4;
        if (cpu.a(0)!=race.bike(h.car) || cpu.a(1)!=u32(h.kind) || cpu.a(2)!=u32(h.part) || cpu.fpr[12]!=h.strength.bits) {
            if (++mismatches<=5) std::cerr<<"TT hit "<<bodies<<", predicted "<<h.car<<'/'<<h.kind<<'/'<<h.part
                <<'/'<<std::hex<<h.strength.bits<<" actual "<<cpu.a(0)<<'/'<<cpu.a(1)<<'/'<<cpu.a(2)<<'/'<<cpu.fpr[12]<<std::dec<<'\n';
        }
    });
    e.add_probe(0x426fb0,[this](Ee& cpu){effect_index=cpu.r32(cpu.a(0)+0x450);});
    for (auto addr:{0x426128,0x426330}) e.add_probe(addr,[this](Ee& cpu){
        const auto& z=predicted.at(effect_index-first);
        const auto a=race.conductor+0x218e0+0x4f4*effect_index;
        check(cpu,a+0x448,z.strength.bits);
        check(cpu,a+0x4e0,u32(z.rumble_steps));
        check(cpu,a+0x4e4,z.rumble_level.bits);
        check(cpu,a+0x4e8,u32(z.sound_steps));
        check(cpu,a+0x4ec,z.sound_level.bits);
        check(cpu,race.bike(effect_index)+0x730,rumble[effect_index].bits);
    });
}

bool CollisionCheck::report(std::ostream& out) const {
    out<<"collision.bodies="<<bodies<<"\ncollision.compared="<<compared
       <<"\ncollision.wall_hits="<<walls<<"\ncollision.pair_hits="<<pairs
       <<"\ncollision.holds="<<holds<<"\ncollision.mismatches="<<mismatches<<'\n';
    out<<"hull.transforms="<<transforms<<"\nhull.sweeps="<<swept<<"\nhull.crossings="<<crossings
       <<"\nhull.downward="<<downward<<"\nhull.impulses="<<impulses<<'\n';
    return !mismatches && hit_count==hits.size() && !previous;
}
} // namespace tt
