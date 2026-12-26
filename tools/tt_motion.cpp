#include "tt_motion.h"
#include "tt/bike_tire.h"
#include "tt/bike_contact.h"
#include "tt/bike_traffic.h"
#include "tt/bike_events.h"
#include "tt/bike_controls.h"
#include "tt/bike_cues.h"
#include "tt/bike_step.h"
#include "tt/bike_drive.h"
#include "tt/bike_forces.h"
#include "tt/bike_body.h"
#include "tt/bike_suspension.h"

#include <iostream>
#include <stdexcept>

namespace tt {
using namespace gt3r;
using diff::Ee;
using motion::F;

motion::Input motion_input(Ee& ee, u32 bike) {
    const auto read = [&](u32 a, u32 size) {
        if (a >= Ee::kRamSize || size > Ee::kRamSize-a) throw std::runtime_error("Invalid bike record");
        return motion::Record{ByteSpan(ee.host_ptr(a,size),size)};
    };
    return {read(bike+0x104,0x90c), read(ee.r32(bike+0x10),0x1168), read(bike+0x14,0xf0),
            read(0x580000,0x10000), read(0x767210,0x220),ee.r32(bike+0x10)};
}

static motion::Conditions conditions(Ee& e,u32 b) {
    const u32 c=e.r32(b+4);
    motion::Conditions result{{ByteSpan(e.host_ptr(c+4,0x6c),0x6c)},{}};
    result.handicap=gt3r::s8(e.r8(c+0x238f8+e.r8(e.r32(b+0x10)+0x31)));
    const u32 profile=e.r32(c+0x240fc+4*e.r8(b+0x564));
    if (profile)
        for (u32 i=0;i<3;++i) result.driver[i]=F::raw(e.r32(profile+0xa8+i*4));
    return result;
}

static u32 pad_address(Ee& e,u32 b) {
    return e.r32(b+4)+0x208a0+0x10*e.r8(b+0x564);
}
static u32 view_address(Ee& e,u32 b) {
    return e.r32(b+4)+0x20900+0x30*e.r8(b+0x564);
}
static motion::CueContext cues(Ee& e,u32 b) {
    const auto read=[&](u32 ptr,u32 size){return motion::Record{ByteSpan(e.host_ptr(ptr,size),size)};};
    const u32 c=e.r32(b+4),world=e.r32(b);
    const bool display=e.r32(world+0xe0) || e.r32(e.r32(world+0x84)+0xf1d4);
    return {read(view_address(e,b),0x30),read(pad_address(e,b),0x10),read(0x767188,0x20),
            e.r8(c+0x20a25),display,e.r8(c+0x20a2d)!=0};
}

static motion::Limits limits(Ee& e,u32 b) {
    const auto c=e.r32(b+4),i=u32(e.r8(b+0x564)),t=c+0x238e0;
    const auto track=e.r32(e.r32(e.r32(c+0x20a20)+4)+0xdc);
    return {e.r8(t+0x42),e.r8(t+0x43),e.r8(t+0x4b),e.r8(t+0x4c),
            e.r8(c+0x20a6a+i),e.r8(c+0x20a64+i),F::raw(e.r32(track+0x14))};
}

static motion::AssistContext assists(Ee& e,u32 b) {
    const u32 c=e.r32(b+4);
    const u32 driver=e.r32(c+0x240fc+4*e.r8(b+0x564));
    return {limits(e,b),{ByteSpan(e.host_ptr(driver+0x24,0x34),0x34)},
            {ByteSpan(e.host_ptr(c+0x2412c,0x20),0x20)}};
}

void MotionCheck::chain(Ee& e,u32 b) {
    const auto v=motion::control_to_force(motion_input(e,b),assists(e,b),conditions(e,b));
    auto [it,ok]=chains.emplace(b,Prediction{0,b+0x104,0,"control_to_force",{}});
    if (!ok) throw std::logic_error("Missing force pass for bike");
    auto& p=it->second;
    ++counts[p.name].calls;
    const auto addr=e.r32(b+4)+e.r8(b+0x564);
    p.values.push_back({addr+0x20a6a,u32(v.pace),1});
    p.values.push_back({addr+0x20a64,u32(v.speed),1});
    for (u32 i=0;i<v.state.size();i+=4) p.put(i,F::raw(rd32(v.state,i)));
}

// 2F0B18 and 438D08. Starting grid is course table 4.
static F grid_heading(Ee& e,u32 b) {
    const u32 grid=e.r32(b+4)+0x218ac;
    if (!e.r16(grid+0xc)) return {};
    const bool modern=e.r32(e.r32(e.r32(grid)+0xa4))==0x4e4c4441;
    const u32 table=e.r32(e.r32(grid+8)+16);
    const u32 i=e.r8(b+0x104+0x4d7);
    if (i>=e.r32(table)) throw std::runtime_error("TT grid index out of bounds");
    return F::raw(e.r32(table+(modern?0x40+0x40*i:4+0x28*i)+0x24));
}

static motion::ServiceContext service_context(Ee& e,u32 b) {
    const u32 c=e.r32(b+4),t=e.r32(c+Race::table_offset);
    const u32 answer=e.r32(t+0x198+4);
    const u32 laps=e.r32(t+0x130+4);
    const bool limit=laps==0x2fb6a8 || laps==0x3a1dc0 || laps==0x3a3688;
    F next{};
    const u32 grid=c+0x218ac;
    if (e.r16(grid+0xc) && e.rf(b+0x5f0)>0 && e.rf(b+0x5ec)>500) {
        const bool modern=e.r32(e.r32(e.r32(grid)+0xa4))==0x4e4c4441;
        const u32 table=e.r32(e.r32(grid+8)+16);
        next=F::raw(e.r32(table+(modern?0x80:0x2c)+0x14));
    }
    const u32 track=e.r32(e.r32(e.r32(c+0x20a20)+4)+0xdc);
    return {answer!=0x3a3f18,e.r32(c+0x23960),e.r16(c+0x23918),limit?s32(e.r32(e.r32(c))):0,
            F::raw(e.r32(track+0x14)),next,e.r8(c+0x6c)!=0,F::raw(e.r32(c+0x24))};
}

static motion::Recovery countdown(Ee& e,u32 b,const motion::Input& input) {
    const u32 c=e.r32(b+4);
    const u32 mode=e.r32(e.r32(c+Race::table_offset)+0x34);
    return motion::recovery(input,mode==0x2fc090 || mode==0x3a4838,e.r32(c+0x23968));
}

static motion::Record heat_constants(Ee& e) {
    return {ByteSpan(e.host_ptr(0x768e20,16),16)};
}

static void neighbors(Ee& e,u32 c,auto write) {
    const u32 n=e.r32(c+0x23968);
    motion::Pairs pairs{};
    std::array<motion::Input,motion::Pairs::kCars> bikes{};
    if (!n || n>bikes.size()) throw std::runtime_error("Invalid TT traffic field");
    for (u32 i=0;i<n;++i) {
        bikes[i]=motion_input(e,c+0x6920+i*0x4540);
        for (u32 j=0;j<n;++j) {
            pairs.slip[i][j]=F::raw(e.r32(c+0x20a70+4*(6*i+j)));
            pairs.code[i][j]=e.r8(c+0x20b00+6*i+j);
        }
    }
    const u32 track=e.r32(e.r32(e.r32(c+0x20a20)+4)+0xdc);
    const auto result=motion::traffic(std::span(bikes).first(n),pairs,F::raw(e.r32(track+0x14)),e.r8(c+0x238e2));
    for (u32 i=0;i<n;++i) {
        const auto& x=result.driver[i];
        const auto b=c+0x6920+0x4540*i;
        write(b+0x58,x.contact.bits,4);
        for (u32 k=0;k<8;++k) write(b+0x5c+k,x.zone[k],1);
        write(b+0x65,x.follow,1);
        write(b+0x67,x.threat,1);
        write(b+0x6c,x.gap_left.bits,4);
        write(b+0x70,x.gap_right.bits,4);
        write(b+0x74,x.threat_gap.bits,4);
        write(b+0x78,x.threat_rate.bits,4);
        write(b+0x7e,x.chain,1);
        write(b+0x6c0,result.draft[i].bits,4);
        for (u32 j=0;j<n;++j) {
            write(c+0x20a70+4*(6*i+j),result.pairs.slip[i][j].bits,4);
            write(c+0x20b00+6*i+j,result.pairs.code[i][j],1);
        }
    }
}

motion::Penalty score_hit(Ee& e,u32 b,bool immediate,int kind,int part,F strength) {
    const u32 c=e.r32(b+4);
    const motion::RaceLimits l{e.r8(c+0x23928),e.r8(c+0x23929),e.r8(c+0x2392a),
                               e.r8(c+0x23926),s16(e.r16(c+0x24114))};
    return motion::penalty(motion_input(e,b),l,immediate,kind,part,strength);
}

static motion::Impact hit_level(Ee& e,u32 b,const motion::Input& input) {
    const auto s=input.state;
    return motion::impact({s(0x624),s.byte(0x628),s.byte(0x629)},s32(e.a(1)),s32(e.a(2)),
                          F::raw(e.fpr[12]),e.r8(e.r32(b+4)+0x23926)!=0);
}

static void exchange_contact(Ee& e,bool receive,auto write) {
    const u32 c=e.a(0),n=e.r32(c+0x23968);
    if (!n || n>6) throw std::runtime_error("Invalid contact slots");
    for (u32 i=0;i<n;++i) {
        const u32 b=c+0x6920+i*0x4540,f=b+0x104;
        const u32 a=c+0x21d34+i*0x4f4,v=c+0x20900+i*0x30;
        const auto input=motion_input(e,b);
        if (!receive) {
            const auto z=motion::contact_pose(input);
            for (u32 k=0;k<z.size();++k) {
                const bool copy=e.a(1)>=n || e.a(1)==i;
                write(a+k*4,copy?z[k]:e.r32(a+k*4));
            }
            continue;
        }
        const auto z=motion::receive(input,{ByteSpan(e.host_ptr(a,0x34),0x34)},
                                    {ByteSpan(e.host_ptr(v,0x30),0x30)});
        for (u32 k=0;k<3;++k) {
            write(f+4*k,z.position[k].bits);
            write(f+0x564+4*k,z.velocity[k].bits);
        }
        write(f+0x590,z.yaw.bits);
        write(f+0x59c,z.yaw_rate.bits);
        write(f+0x5a0,z.pitch_rate.bits);
        write(f+0x5a4,z.roll_rate.bits);
        write(v+0x1c,z.kick_forward.bits);
        write(v+0x20,z.kick_side.bits);
        write(v+0x24,z.kicked);
    }
}

void MotionCheck::begin(Ee& e, const char* phase) {
    const bool conductor=e.cur_pc==0x3a17f8 || e.cur_pc==0x2e72f0 || e.cur_pc==0x2e7418;
    const u32 b=e.a(0)+(conductor?0x6920:0)-(e.cur_pc==0x2ea2d8?0x104:0), caller=e.g32(31);
    const auto input=motion_input(e,b);
    if (input.params.byte(0x30)!=1) throw std::runtime_error("Expected TT two-wheel layout");
    if (caller!=Ee::kReturnAddr && returns.insert(caller).second)
        e.add_probe(caller,[this](Ee& ee){finish(ee);});
    if (e.cur_pc==0x2efbd0 && caller==0x2f255c) chain(e,b);
    if (e.cur_pc==0x2f8158 && chains.contains(b)) {
        auto& z=pending.emplace_back(std::move(chains.at(b)));
        z.caller=caller;
        z.sp=e.g32(29);
        chains.erase(b);
    }
    auto& p = pending.emplace_back(Prediction{caller,b+0x104,e.g32(29),phase,{}});
    ++counts[phase].calls;
    const auto& s=input.state;
    switch (e.cur_pc) {
    case 0x2eafe8: {
        auto v=motion::steer(input,gt3r::s16(e.r16(e.g32(5)+4)));
        ++branches[input.flag(1)?"lock":"dynamic"];
        p.put(0x488,v.command);
        p.put(0x4a0,v.rate);
        p.put(0x4a4,v.direct_rate);
        p.put(0x6a4,v.request);
        p.put(0x4b8,v.low);
        p.put(0x4bc,v.high);
        break;
    }
    case 0x2efb40:
        if (e.g32(5)==0) {
            ++branches[s(0x488)*(s(0x58c)-s(0x598))>F{}?"same_sign":"counter"];
            p.result(s(0x488)*motion::projection(input));
        } else p.result(F{});
        break;
    case 0x2ee658: {
        const auto v=motion::bars(input);
        p.put(0x680,v.angle);
        p.put(0x684,v.rate);
        p.put(0x688,v.acceleration);
        break;
    }
    case 0x2fdf60: {
        const auto v=motion::balance(input);
        if (v.reduced) ++branches["reduced_balance"];
        if (input.flag(2)) ++branches["tuck"];
        if (input.flag(4)) ++branches["fallen"];
        if (input.alternate()) ++branches["alternate"];
        if (s.byte(0x648)) ++branches["special"];
        if (v.collision && !input.flag(4)) ++branches["hit_bias"];
        p.put(0x58c,v.angle);
        p.put(0x5a4,v.rate);
        p.put(0x678,v.follower);
        p.put(0x67c,v.velocity);
        p.byte(0x6cb,v.collision);
        break;
    }
    case 0x2e51d0: {
        const auto z=motion::pose(input);
        p.put(0x5a0,z.pitch_rate);
        p.put(0x808,z.weight);
        p.put(0x8f8,s(0x808));
        for (u32 i=0;i<2;++i) {
            p.put(motion::wheel_offset(i)+0x24,z.spin[i]);
            p.put(0x878+4*i,z.previous_spin[i]);
            p.put(0x6d8+4*i,z.feedback[i]);
        }
        for (u32 i=0;i<3;++i) {
            p.put(0x588+i*4,z.angle[i]);
            p.put(0x824+i*4,z.previous[i]);
            p.put(0x7f0+i*4,z.body[i]);
            p.put(0x7fc+i*4,z.road[i]);
            p.put(0x80c+i*4,s(0x7f0+i*4));
            p.put(0x818+i*4,s(0x7fc+i*4));
        }
        break;
    }
    case 0x2e79d8:
        for (u32 i=0;i<2;++i) {
            const auto h=motion::hub_offset(input,i);
            for (u32 k=0;k<3;++k) p.put(motion::wheel_offset(i)+0xc+4*k,h[k]);
        }
        break;
    case 0x2e57f0: {
        const auto z=motion::road_probe(input);
        p.byte(0x69d,z.flags);
        p.half(0x69e,z.timer);
        const u32 player=e.r32(b+4)+0x6920+0x104+0x4d3;
        p.values.push_back({player,u32(e.r8(player)|(z.notify_player?1:0)),1});
        if (z.notify_player) ++branches["notify_player"];
        if ((z.flags^s.byte(0x69d))&0x20) ++branches["change_probe"];
        for (u32 i=0;i<2;++i) {
            const u32 w=motion::wheel_offset(i);
            p.put(w+0x40,z.blend[i]);
            for (u32 k=0;k<3;++k) {
                p.put(w+0xc+4*k,z.hub[i][k]);
                p.put(0x720+0x34*i+4*k,z.point[i][k]);
            }
        }
        break;
    }
    case 0x2fb458:
    case 0x2f5f98:
    case 0x2f59c0:
    case 0x2f6070:
    case 0x2f62c0:
    case 0x2f6ef0:
        for (u32 i=0;i<2;++i) {
            const u32 w=motion::wheel_offset(i);
            if (e.cur_pc==0x2fb458) {
                const auto z=motion::drift(input,i);
                p.put(w+0x30,z.angle);
                p.put(w+0x60,z.fade);
            } else if (e.cur_pc==0x2f5f98) {
                const auto z=motion::slip(input,i);
                ++branches[input.params.byte(motion::tire_base(input,i)+0x1d8)?"speed_slip":"ratio_slip"];
                p.put(w+0x38,z.ratio);
                p.put(w+0x3c,z.multiplier);
                p.byte(w+0x44,z.branch);
                p.byte(w+0x45,z.direction);
            } else if (e.cur_pc==0x2f59c0) {
                const auto z=motion::brake(input,i);
                p.put(w+0x78,z.torque);
                p.byte(w+0x46,z.flags);
            } else if (e.cur_pc==0x2f6070) {
                const auto z=motion::grip(input,i);
                p.put(w+0x54,z.longitudinal);
                p.put(w+0x58,z.allowance);
            } else if (e.cur_pc==0x2f62c0) {
                const auto z=motion::longitudinal(input,i);
                p.put(w+0x70,z.drive);
                p.put(w+0x74,z.coast);
                p.put(w+0x7c,z.scaled_drive);
                p.put(w+0x80,z.scaled_coast);
            } else {
                const auto z=motion::lateral(input,i);
                const u32 surface=motion::tire_base(input,i);
                if (s(w+0x60)==F{}) ++branches["zero_fade"];
                else {
                    ++branches[input.params.byte(surface+0x1d9)?"velocity":"angle"];
                    ++branches[input.params.byte(surface+0x1da)==1?"scalar":"vector"];
                }
                p.put(w,s(w));
                p.put(w+0x34,z.angle);
                p.put(w+0x5c,z.coefficient);
                p.put(w+0x68,z.side);
                p.put(w+0x6c,z.secondary);
                p.put(0x450+4*i,z.camber);
                if (!i && input.tuning.byte(0x63aa)) p.put(0x48c,F{}+z.feedback);
            }
        }
        break;
    case 0x312918: {
        const auto z=motion::terrain(input);
        p.put(0x5d4,z.alignment);
        p.byte(0x4d5,z.stops);
        if (z.stops) ++branches["stop"];
        if (input.flag(0x20)) ++branches["no_terrain"];
        for (u32 i=0;i<2;++i) {
            p.put(0x430+i*4,z.travel[i]);
            p.put(motion::wheel_offset(i)+0xc8,z.cosine[i]);
        }
        break;
    }
    case 0x312c40:
        for (u32 i=0;i<2;++i) {
            const auto z=motion::suspension(input,i);
            const u32 w=motion::wheel_offset(i);
            if (z.free) ++branches["free"];
            if (z.clipped) ++branches["clipped"];
            if (z.bottomed) ++branches["bottomed"];
            if (z.transition==2) ++branches["landing"];
            if (z.transition==3) ++branches["lift"];
            p.put(w+0xe0,z.normal_speed);
            p.put(w+0x94,z.travel);
            p.put(w+0x98,z.speed);
            p.put(w+0x9c,z.spring);
            p.put(w+0xa0,z.damper);
            p.put(w+0x48,z.load);
            p.byte(w+0xe4,z.transition);
            p.put(w+8,F{});
            p.put(0x440+i*4,z.support);
        }
        break;
    case 0x3137c0: {
        const auto z=motion::attitude(input,s.half(0x4da)?grid_heading(e,b):F{});
        if (z.aligned) ++branches["grid_align"];
        if (z.returning) ++branches["pitch_return"];
        if (input.flag(0x20)) ++branches["free_roll"];
        if (z.load[0]==F{} && z.load[1]>F{}) ++branches["front_air"];
        if (z.load[1]==F{} && z.load[0]>F{}) ++branches["rear_air"];
        p.put(8,z.height);
        p.put(0x588,z.pitch);
        p.put(0x58c,z.roll);
        p.put(0x590,z.yaw);
        p.put(0x5a0,z.pitch_rate);
        p.put(0x5a4,z.roll_rate);
        p.put(0x6bc,z.moment);
        p.put(0x578,z.acceleration);
        for (u32 i=0;i<2;++i) p.put(motion::wheel_offset(i)+0x48,z.load[i]);
        for (u32 i=0;i<3;++i) {
            p.put(0x564+4*i,z.velocity[i]);
            for (u32 k=0;k<3;++k) p.put(0xc+12*i+4*k,z.basis[i][k]);
        }
        break;
    }
    case 0x302aa0: {
        const auto z=motion::ground(input,e.g32(5)!=0);
        if (e.g32(5)) ++branches["snap_bank"];
        p.put(0x594,z.pitch);
        p.put(0x598,z.bank);
        p.put(0x6a8,z.cosine);
        for (u32 i=0;i<3;++i) {
            p.put(0x30+4*i,z.position[i]);
            for (u32 k=0;k<3;++k) p.put(0x3c+12*i+4*k,z.basis[i][k]);
        }
        break;
    }
    case 0x303668: {
        const auto z=motion::speeds(input);
        if (z.forward<F{}) ++branches["reverse"];
        if (!s.byte(0x608)) ++branches["odometer"];
        p.put(0x55c,z.forward);
        p.put(0x560,z.side);
        p.put(0x5e0,z.absolute);
        p.put(0x5e4,z.peak);
        p.put(0x5e8,z.display);
        p.put(0x57c,z.filtered_rate);
        p.put(0x580,z.filtered);
        p.put(0x5ec,z.distance);
        p.put(0x5f0,z.fraction);
        p.put(0x5f4,F::raw(z.metres));
        p.put(0x68c,z.mode_distance);
        p.put(0x5f8,z.wear[0]);
        p.put(0x5fc,z.wear[1]);
        p.put(0x604,z.wear[2]);
        for (u32 i=0;i<2;++i) {
            const auto w=motion::wheel_offset(i);
            p.put(w+0x28,z.hub[i]);
            p.put(w+0x2c,z.lateral[i]);
            p.put(w+0x20,z.rim[i]);
            p.put(0x54c+4*i,z.angular[i]);
        }
        break;
    }
    case 0x2fb528: {
        const auto z=motion::prepare(input,conditions(e,b));
        p.put(0x468,z.dt);
        p.put(0x46c,z.frequency);
        p.put(0x4f4,z.mass);
        p.put(0x4f8,z.sprung);
        p.put(0x5c0,z.draft);
        p.put(0x5c4,z.drag);
        p.put(0x5c8,z.down_front);
        p.put(0x5cc,z.down_rear);
        p.put(0x508,z.torque);
        p.put(0x50c,z.friction);
        p.put(0x5d8,z.resistance);
        if (s(0x5bc)!=F{}) ++branches["draft"];
        if (!s.byte(0x608)) ++branches["condition"];
        for (u32 i=0;i<2;++i) {
            const auto w=motion::wheel_offset(i);
            const auto& t=z.tires[i];
            p.put(w+0xac,t.tread);
            p.put(w+0x50,t.grip);
            p.put(w+0x4c,t.peak);
            p.put(w+0xdc,t.slope);
            p.byte(w+0xb1,t.level);
            p.byte(w+0xe5,t.mode);
        }
        break;
    }
    case 0x2f7c20: {
        const auto z=motion::wear(input,conditions(e,b));
        for (u32 i=0;i<2;++i) {
            const auto w=motion::wheel_offset(i);
            if (z[i].tread!=s(w+0xac)) ++branches["tread"];
            if (z[i].secondary!=s(w+0xa8)) ++branches["secondary"];
            p.put(w+0xac,z[i].tread);
            p.put(w+0xa8,z[i].secondary);
            p.byte(w+0xb0,z[i].hud);
        }
        break;
    }
    case 0x2f6a50: {
        const auto z=motion::forward(input);
        if (!s.byte(0x540)) ++branches["no_gear"];
        p.put(0x584,z.drive);
        p.put(0x570,z.acceleration);
        p.put(0x55c,z.speed);
        break;
    }
    case 0x2f7428: {
        const auto z=motion::yaw(input,conditions(e,b),e.g32(5));
        if (e.g32(5)) ++branches["air"];
        p.put(0x5a8,z.acceleration);
        p.put(0x59c,z.rate);
        p.put(0x658,z.follow);
        p.put(0x65c,z.velocity);
        p.put(0x574,z.lateral);
        p.put(0x5ac,z.ratio);
        for (u32 i=0;i<2;++i) p.put(motion::wheel_offset(i)+0xd4,z.force[i]);
        break;
    }
    case 0x2f7870: {
        const auto z=motion::move(input,e.g32(5));
        if (z.stopped) ++branches["stopped"];
        if ((z.flags^s.byte(0x69d))&1) ++branches["low_latch"];
        p.put(0x55c,z.forward);
        p.put(0x560,z.side);
        p.put(0x59c,z.yaw_rate);
        p.put(0x584,z.drive);
        p.put(0x570,z.ax);
        p.put(0x574,z.ay);
        p.put(0x5ac,z.ratio);
        p.byte(0x69d,z.flags);
        for (u32 k=0;k<3;++k) p.put(0x564+4*k,z.velocity[k]);
        break;
    }
    case 0x315a70:
    case 0x315b38:
    case 0x316e18:
        for (u32 i=0;i<2;++i) {
            const auto w=motion::wheel_offset(i);
            if (e.cur_pc==0x316e18) p.put(w+0x20,motion::rim_speed(input,i));
            else p.put(w+0x84,e.cur_pc==0x315a70?motion::wheel_torque(input,i):s(w+0x84));
        }
        break;
    case 0x316058:
    case 0x2f6458: {
        motion::Engine a;
        if (e.cur_pc==0x316058) {
            const auto z=motion::axle_step(input);
            a=z.engine;
            ++branches["clutch_"+std::to_string(s.byte(0x542))];
            if (input.params.byte(0x252)==7) ++branches["scooter"];
            p.put(0x538,z.ratio);
            p.put(0x53c,z.coupling);
            p.put(0x554,z.front_drive);
            p.put(0x558,z.rear_drive);
            p.put(0x54c,z.front_speed);
            p.put(0x550,z.rear_speed);
            p.byte(0x19a,z.flags);
        } else {
            const auto z=motion::engine_speed(input);
            a=z.engine;
            if (z.clutch!=s.byte(0x542)) ++branches["clutch_change"];
            p.byte(0x542,z.clutch);
            p.byte(0x546,z.lockout);
            p.byte(0x6cc,z.shift);
            p.half(0x51a,z.rpm);
            for (u32 i=0;i<2;++i) {
                p.put(0x54c+4*i,z.axle[i]);
                p.put(motion::wheel_offset(i)+0x20,z.rim[i]);
            }
        }
        p.put(0x51c,a.omega);
        p.put(0x510,a.load);
        p.put(0x520,a.last_load);
        p.put(0x4e0,a.used);
        p.put(0x4e4,a.economy_used);
        p.put(0x4e8,a.economy_distance);
        p.put(0x4f0,a.remaining);
        p.put(0x4fc,a.extra);
        p.put(0x500,a.left);
        p.byte(0x541,a.limiter);
        p.byte(0x622,a.spool);
        p.byte(0x504,a.steps);
        p.byte(0x4dd,a.interval);
        p.half(0x4de,a.economy);
        break;
    }
    case 0x2f6948:
        p.byte(0x540,motion::scooter_gear(input));
        p.byte(0x542,s.byte(0x542));
        break;
    case 0x2f56d0: {
        const auto z=motion::tachometer(input);
        p.put(0x650,z.value);
        p.put(0x654,z.rate);
        break;
    }
    case 0x2f6860: {
        const auto z=motion::shift(input);
        if (z.gear>s.byte(0x540)) ++branches["upshift"];
        if (z.gear<s.byte(0x540)) ++branches["downshift"];
        p.byte(0x540,z.gear);
        p.byte(0x542,z.clutch);
        p.byte(0x546,z.lockout);
        p.byte(0x6cc,z.direction);
        break;
    }
    case 0x2f57b8: {
        const auto z=motion::engage(input);
        p.put(0x4b4,z.throttle);
        p.put(0x52c,z.engine);
        p.put(0x530,z.wheel);
        p.put(0x534,z.request);
        p.byte(0x542,z.clutch);
        if (z.clutch==2 && s.byte(0x542)==0) ++branches["engage"];
        break;
    }
    case 0x2f8040:
        p.put(0x584,F{});
        p.put(0x570,F{});
        p.put(0x5d0,motion::rolling(input));
        break;
    case 0x2f8158: {
        const auto event=conditions(e,b);
        const auto z=motion::force_step(input,event);
        if (event.handicap && input.alternate()) ++branches["handicap"];
        if (s(0x55c)>F(-.83f) && s(0x55c)<F(.83f))
            for (u32 i=0;i<2;++i) {
                const auto w=motion::wheel(input,i);
                if (w(0x20)>F(-.277f) && w(0x20)<F(.277f) && w(0xdc)!=F{} && w(0x4c)!=F{} &&
                    motion::brake(input,i).torque!=F{}) ++branches["hill_hold"];
            }
        for (u32 i=0;i<z.size();i+=4) p.put(i,F::raw(rd32(z,i)));
        break;
    }
    case 0x30e928: {
        const auto mode=motion::draw_mode(input,cues(e,b));
        p.values.push_back({0,u32(mode),5});
        ++branches["draw_"+std::to_string(mode)];
        break;
    }
    case 0x315548: {
        const auto z=motion::rumble(input,cues(e,b));
        if (z[1]) ++branches["rumble"];
        for (u32 i=0;i<2;++i) p.values.push_back({pad_address(e,b)+i,u32(z[i]),1});
        break;
    }
    case 0x30f2c0: {
        const auto z=motion::slide(input,cues(e,b));
        p.put(0x600,z.dirt);
        for (u32 i=0;i<2;++i) {
            const auto& t=z.tires[i];
            const auto w=motion::wheel_offset(i);
            p.byte(w+0xb3,t.countdown);
            p.put(w+0xb4,t.intensity);
            p.put(w+0xb8,t.pitch);
            p.put(w+0xbc,t.smoke);
            if (t.smoke>F{}) ++branches["smoke"];
        }
        break;
    }
    case 0x2f4808: {
        const auto z=motion::sound(input,cues(e,b));
        p.byte(0x620,z.engine);
        p.byte(0x621,z.load);
        p.byte(0x622,z.spool);
        p.put(0x524,z.blowoff);
        break;
    }
    case 0x2e7068: {
        const auto z=motion::follow(input,cues(e,b));
        const std::array values{z.yaw,z.rate,z.acceleration,z.pitch,z.pitch_rate};
        for (u32 i=0;i<values.size();++i) p.values.push_back({view_address(e,b)+i*4,values[i].bits,4});
        p.put(0x618,z.yaw_error);
        p.put(0x61c,z.pitch_error);
        ++branches["view_"+std::to_string(input.tuning.byte(0x4999))];
        break;
    }
    case 0x2eca48: {
        const auto z=motion::sway(input,cues(e,b));
        p.values.push_back({view_address(e,b)+0x28,z.rate.bits,4});
        p.values.push_back({view_address(e,b)+0x2c,z.angle.bits,4});
        break;
    }
    case 0x3141d8: {
        const auto z=motion::bump_step(input);
        if (s.byte(0x4d5) && !input.flag(0x20)) {
            ++branches["recheck"];
            if (z[0x4d5]&15) ++branches["nudge"];
        }
        for (u32 i:{0x8,0x56c,0x588,0x58c,0x430,0x434,0x74,0x168,0x128,0x21c})
            p.put(i,F::raw(rd32(z,i)));
        p.byte(0x4d5,z[0x4d5]);
        for (u32 i=0xc;i<0x30;i+=4) p.put(i,F::raw(rd32(z,i)));
        break;
    }
    case 0x2e5b50: {
        const auto z=motion::body_step(input,cues(e,b),s.half(0x4da)?grid_heading(e,b):F{});
        for (u32 i=0;i<z.state.size();i+=4) p.put(i,F::raw(rd32(z.state,i)));
        for (u32 i=0;i<2;++i) p.values.push_back({pad_address(e,b)+i,u32(z.pad[i]),1});
        const auto& v=z.view;
        const std::array values{v.yaw,v.rate,v.acceleration,v.pitch,v.pitch_rate};
        for (u32 i=0;i<values.size();++i) p.values.push_back({view_address(e,b)+i*4,values[i].bits,4});
        p.values.push_back({view_address(e,b)+0x28,z.roll.rate.bits,4});
        p.values.push_back({view_address(e,b)+0x2c,z.roll.angle.bits,4});
        break;
    }
    case 0x2efbd0: {
        const auto z=motion::wheel_steer(input);
        for (u32 i=0;i<2;++i) {
            const auto w=motion::wheel_offset(i);
            p.put(w,z[i].steer);
            p.put(w+0x18,z[i].rate);
            p.put(w+0x1c,z[i].offset);
            p.put(w+0xcc,z[i].compliance);
            p.put(w+0xd0,z[i].compliance_rate);
            if (z[i].compliance!=F{}) ++branches["compliance"];
        }
        break;
    }
    case 0x2eea58: {
        const auto z=motion::indicators(input);
        p.put(0x490,z.under);
        p.put(0x494,z.under_rate);
        p.put(0x498,z.over);
        p.put(0x49c,z.over_rate);
        break;
    }
    case 0x2ef5e0: {
        const auto z=motion::speed_cap(input,limits(e,b));
        p.put(0x4b4,z.throttle);
        p.put(0x4ac,z.main);
        p.put(0x6ac,z.rear);
        p.half(0x62a,z.countdown);
        const auto addr=e.r32(b+4)+s.byte(0x460);
        p.values.push_back({addr+0x20a6a,u32(z.pace),1});
        p.values.push_back({addr+0x20a64,u32(z.speed),1});
        for (u32 i=0;i<2;++i) p.put(motion::wheel_offset(i)+0x64,z.pressure[i]);
        if (z.limit) ++branches["speed_cap"];
        if (z.main>s(0x4ac)) ++branches["cap_brake"];
        if (z.throttle>s(0x4b4)) ++branches["corner_hold"];
        break;
    }
    case 0x304bc0: {
        const auto z=motion::traction(input,{ByteSpan(e.host_ptr(e.g32(5),0x30),0x30)});
        p.put(0x4b4,z.throttle);
        p.byte(0x615,z.status);
        p.byte(0x6ca,z.latch);
        if (z.latch!=s.byte(0x6ca)) ++branches["drive_latch"];
        if (z.throttle>s(0x4b4)) ++branches["drive_blip"];
        else if (z.throttle<s(0x4b4)) ++branches["drive_cut"];
        break;
    }
    case 0x303ea0: {
        const auto z=motion::brake_control(input,{ByteSpan(e.host_ptr(e.g32(5),0x34),0x34)},
            {ByteSpan(e.host_ptr(e.r32(b+4)+0x2412c,0x20),0x20)},e.g32(6)!=0);
        p.put(0x4b4,z.throttle);
        p.byte(0x614,z.status);
        p.byte(0x6c9,z.latch);
        for (u32 i=0;i<2;++i) p.put(motion::wheel_offset(i)+0x64,z.pressure[i]);
        for (u32 i=0;i<4;++i) p.byte(motion::wheel_offset(i)+0x88,z.mark[i]);
        if (z.latch!=s.byte(0x6c9)) ++branches["brake_latch"];
        if (z.action) ++branches[z.action==1?"brake_fast":"brake_slow"];
        if (z.status==2) ++branches["stability"];
        break;
    }
    case 0x2ec048: {
        const motion::Record frame{ByteSpan(e.host_ptr(e.g32(5),0x10),0x10)};
        const auto z=motion::pedals(input,frame);
        p.half(0x478,s.half(0x474));
        p.half(0x47a,s.half(0x476));
        p.byte(0x482,z.reverse);
        p.byte(0x483,z.shift);
        p.byte(0x484,z.mode);
        p.put(0x4a8,z.throttle);
        p.put(0x4ac,z.brake);
        p.put(0x6ac,z.rear);
        p.put(0x534,z.clutch);
        p.put(0x4b4,z.throttle);
        p.put(0xc4,z.brake);
        p.put(0x1b8,z.selected);
        if (z.selected!=z.brake) ++branches["rear_brake"];
        if (z.reverse) ++branches["back_axis"];
        if (z.mode!=s.byte(0x484)) ++branches["pedal_change"];
        if (z.clutch!=F{} && z.clutch!=F(1)) ++branches["analog_clutch"];
        break;
    }
    case 0x2ea2d8: {
        const motion::Record frame{ByteSpan(e.host_ptr(e.g32(5),0x10),0x10)};
        const auto z=motion::gauges(frame);
        p.byte(0x480,z.steer);
        p.byte(0x481,z.full?s.byte(0x481):0);
        break;
    }
    case 0x2eb678: {
        const int flags=motion::auto_tuck(input,e.g32(5),e.g32(6));
        if (flags!=s.byte(0x69d)) ++branches[(flags&2)?"tuck_set":"tuck_clear"];
        p.byte(0x69d,flags);
        break;
    }
    case 0x2e5058:
        for (const auto& v:motion::history(input)) p.put(v.offset,v.value);
        break;
    case 0x2e5670: {
        const auto z=countdown(e,b,input);
        if (z.relocate) ++branches["relocation"];
        p.half(0x69e,z.ticks);
        p.byte(0x69d,z.flags);
        break;
    }
    case 0x3a0958:
        for (u32 i=0;i<2;++i) {
            const auto x=motion::heat(input,i,heat_constants(e));
            if (x==F(1)) ++branches["max_heat"];
            p.put(motion::wheel_offset(i)+0xa4,x);
        }
        break;
    case 0x2f4a90:
        p.put(0x624,F::raw(motion::last_hit(input)));
        break;
    case 0x3001d0: {
        const auto z=motion::service(input,service_context(e,b));
        if (z.tire) ++branches["tire_alert"];
        if ((z.flags&4) && !(s.byte(0x4d1)&4)) ++branches["request_service"];
        p.byte(0x4d1,z.flags);
        p.byte(0x5de,z.tire);
        break;
    }
    case 0x2ffb48: {
        const auto z=motion::flaps(input,e.r32(0x773e60),{});
        for (u32 i=0;i<2;++i) {
            p.put(motion::wheel_offset(i)+0xc0,z.wheels[i].displacement);
            p.put(motion::wheel_offset(i)+0xc4,z.wheels[i].velocity);
        }
        p.values.push_back({0x773e60,z.seed,4});
        break;
    }
    case 0x3a17f8:
        neighbors(e,e.a(0),[&](u32 a,u32 bits,u32 width){
            p.values.push_back({a,bits,width});
        });
        break;
    case 0x39f9c0: {
        const auto z=motion::speed_part(input);
        p.byte(0x5b2,z.mode);
        p.byte(0x5b3,z.side);
        p.put(0x5b4,z.position);
        p.put(0x5b8,z.offset);
        break;
    }
    case 0x2e72f0:
    case 0x2e7418:
        exchange_contact(e,e.cur_pc==0x2e7418,[&](u32 a,u32 bits){ p.values.push_back({a,bits,4}); });
        break;
    case 0x2f4ab0: {
        const auto v=hit_level(e,b,input);
        if (v.level>s(0x624)) ++branches["impact_"+std::to_string(v.kind)];
        p.put(0x624,v.level);
        p.byte(0x628,v.kind);
        p.byte(0x629,v.other);
        break;
    }
    default: throw std::logic_error("Unknown motorcycle phase");
    }
}

void MotionCheck::finish(Ee& e) {
    while (!pending.empty() && pending.back().caller==e.pc && pending.back().sp==e.g32(29)) {
        const auto& p=pending.back();
        auto& stat=counts[p.name];
        for (auto [a,bits,width]:p.values) {
            const u32 v=width==5?e.g32(2):width==0?e.fpr[0]:width==1?e.r8(a):width==2?e.r16(a):e.r32(a);
            ++stat.compared;
            if (bits==v) continue;
            if (++stat.mismatches<=3)
                std::cerr<<"TT "<<p.name<<" call "<<stat.calls<<", at "<<std::hex<<p.frame
                         <<"+"<<(a?a-p.frame:0)<<", native "<<bits<<", original "<<v<<std::dec<<'\n';
        }
        pending.pop_back();
    }
}

void MotionCheck::attach(Ee& e) {
    const auto watch=[&](u32 pc,const char* name){
        e.add_probe(pc,[this,name](Ee& ee){begin(ee,name);});
    };
    watch(0x2eafe8,"steering");
    watch(0x2efb40,"projection");
    watch(0x2ee658,"bars");
    watch(0x2fdf60,"balance");
    watch(0x2e51d0,"pose");
    watch(0x2e79d8,"hubs");
    watch(0x2e57f0,"road_probe");
    watch(0x2fb458,"drift");
    watch(0x2f5f98,"slip");
    watch(0x2f59c0,"brake");
    watch(0x2f6070,"grip");
    watch(0x2f62c0,"longitudinal");
    watch(0x2f6ef0,"lateral");
    watch(0x2e72f0,"export_pose");
    watch(0x2e7418,"import_pose");
    watch(0x2f4ab0,"impact");
    watch(0x3a17f8,"traffic");
    watch(0x39f9c0,"moving_part");
    watch(0x2e5058,"history");
    watch(0x2e5670,"recovery");
    watch(0x3a0958,"heat");
    watch(0x2f4a90,"hit_clear");
    watch(0x3001d0,"service");
    watch(0x2ffb48,"flaps");
    watch(0x2ec048,"pedals");
    watch(0x2ea2d8,"gauges");
    watch(0x2eb678,"auto_tuck");
    watch(0x303ea0,"antilock");
    watch(0x304bc0,"traction");
    watch(0x2eea58,"indicators");
    watch(0x2ef5e0,"cap");
    watch(0x2efbd0,"wheel_steer");
    watch(0x3141d8,"bump");
    watch(0x2e5b50,"body_pass");
    watch(0x30e928,"draw");
    watch(0x315548,"pad");
    watch(0x30f2c0,"slide");
    watch(0x2f4808,"sound");
    watch(0x2e7068,"follow");
    watch(0x2eca48,"sway");
    watch(0x2f57b8,"engage");
    watch(0x2f8040,"rolling");
    watch(0x2f8158,"force_pass");
    watch(0x2f6860,"shift");
    watch(0x315a70,"torques");
    watch(0x315b38,"vectoring");
    watch(0x316058,"axle");
    watch(0x316e18,"rims");
    watch(0x2f6458,"engine");
    watch(0x2f6948,"scooter_gear");
    watch(0x2f56d0,"tach");
    watch(0x2f6a50,"forward");
    watch(0x2f7428,"yaw");
    watch(0x2f7870,"movement");
    watch(0x2fb528,"prepare");
    watch(0x2f7c20,"wear");
    watch(0x302aa0,"ground");
    watch(0x303668,"speeds");
    watch(0x3137c0,"attitude");
    watch(0x312918,"terrain");
    watch(0x312c40,"suspension");
}

bool MotionCheck::report(std::ostream& out) const {
    if (!pending.empty() || !chains.empty()) throw std::logic_error("Missing motorcycle phase return");
    bool ok=true;
    for (const auto& [name,c]:counts) {
        const std::string prefix="phase."+name+".";
        out<<prefix<<"calls="<<c.calls<<'\n'<<prefix<<"compared="<<c.compared<<'\n'<<prefix<<"mismatches="<<c.mismatches<<'\n';
        if (c.mismatches || !c.compared) ok=false;
    }
    for (const auto& [name,c]:branches) out<<"branch."<<name<<'='<<c<<'\n';
    return ok;
}

// Replace vehicle routines with their native equivalents in a second
// machine. Do not refresh this machine from the reference at any step.
void NativeMotion::attach(Ee& ee) {
    attach_hull(ee);
    attach_driver(ee);
    attach_timing(ee);
    auto replace=[&](u32 entry,const char* name,auto compute) {
        ee.hle(entry,[this,name,compute](Ee& e){
            ++calls[name];
            const u32 b=e.a(0);
            auto bytes=compute(e,b,motion_input(e,b));
            e.write_bytes(b+0x104,bytes);
        },name);
    };
    // Relocation includes a course query, an orientation reset and
    // notifications. Keep that path in the original scheduler for now.
    ee.add_probe(0x2e5670,[this](Ee& e){
        const auto b=e.a(0);
        const auto z=countdown(e,b,motion_input(e,b));
        if (z.relocate) { ++calls["relocate_original"]; return; }
        ++calls["recovery"];
        e.w16(b+0x104+0x69e,u16(z.ticks));
        e.pc=e.g32(31);
        e.npc=e.pc+4;
    });
    ee.hle(0x2e5058,[this](Ee& e) {
        ++calls["history"];
        const auto b=e.a(0);
        for (const auto& v:motion::history(motion_input(e,b)))
            e.w32(b+0x104+v.offset,v.value.bits);
    },"interpolation history");
    for (u32 pc:{0x2e72f0,0x2e7418}) {
        ee.hle(pc,[this,pc](Ee& e){
            ++calls[pc==0x2e7418?"import_pose":"export_pose"];
            exchange_contact(e,pc==0x2e7418,[&](u32 a,u32 bits){e.w32(a,bits);});
        },"collision poses");
    }
    for (const auto pc:{0x306838,0x306a10}) {
        ee.hle(pc,[this,pc](Ee& e){
            ++calls["penalty"];
            const u32 c=e.a(0),b=e.a(1);
            const auto z=score_hit(e,b,pc==0x306a10,s32(e.a(2)),s32(e.a(3)),F::raw(e.fpr[12]));
            e.w16(b+0x104+0x62a,u16(z.ticks));
            e.w8(b+0x104+0x64a,z.flagged);
            e.w8(b+0x104+0x4d3,z.invalid);
            e.w16(c+0x24114,u16(z.objects));
        },"contact penalties");
    }
    ee.hle(0x2f4ab0,[this](Ee& e){
        ++calls["impact"];
        const u32 b=e.a(0);
        const auto z=hit_level(e,b,motion_input(e,b));
        e.w32(b+0x104+0x624,z.level.bits);
        e.w8(b+0x104+0x628,z.kind);
        e.w8(b+0x104+0x629,z.other);
    },"impact audio");
    ee.hle(0x3a17f8,[this](Ee& e){
        ++calls["traffic"];
        neighbors(e,e.a(0),[&](u32 a,u32 bits,u32 width){
            if (width==4) e.w32(a,bits);
            else e.w8(a,u8(bits));
        });
    },"proximity and draft");
    ee.hle(0x39f9c0,[this](Ee& e){
        ++calls["moving_part"];
        const u32 b=e.a(0),f=b+0x104;
        const auto z=motion::speed_part(motion_input(e,b));
        e.w8(f+0x5b2,z.mode);
        e.w8(f+0x5b3,z.side);
        e.w32(f+0x5b4,z.position.bits);
        e.w32(f+0x5b8,z.offset.bits);
    },"speed-dependent part");
    ee.hle(0x3a0958,[this](Ee& e) {
        ++calls["heat"];
        const auto b=e.a(0);
        const auto input=motion_input(e,b);
        for (u32 i=0;i<2;++i)
            e.w32(b+0x104+motion::wheel_offset(i)+0xa4,motion::heat(input,i,heat_constants(e)).bits);
    },"brake heat");
    ee.hle(0x2f4a90,[this](Ee& e) {
        ++calls["hit_clear"];
        e.w32(e.a(0)+0x104+0x624,motion::last_hit(motion_input(e,e.a(0))));
    },"hit state");
    ee.hle(0x3001d0,[this](Ee& e) {
        ++calls["service"];
        const auto b=e.a(0);
        const auto z=motion::service(motion_input(e,b),service_context(e,b));
        e.w8(b+0x104+0x4d1,z.flags);
        e.w8(b+0x104+0x5de,z.tire);
    },"service flags");
    ee.hle(0x2ffb48,[this](Ee& e) {
        ++calls["flaps"];
        const auto b=e.a(0);
        const auto z=motion::flaps(motion_input(e,b),e.r32(0x773e60),{});
        e.w32(0x773e60,z.seed);
        for (u32 i=0;i<2;++i) {
            const auto w=b+0x104+motion::wheel_offset(i);
            e.w32(w+0xc0,z.wheels[i].displacement.bits);
            e.w32(w+0xc4,z.wheels[i].velocity.bits);
        }
    },"wheel flaps");
    ee.add_probe(0x2fb528,[this](Ee& e){
        const auto b=e.a(0);
        if (e.r16(b+0x104+0x4da)) {
            ++calls["held_original"];
            return;
        }
        ++calls["prepare"];
        e.write_bytes(b+0x104,motion::preparation_step(motion_input(e,b),conditions(e,b)));
        e.pc=e.g32(31);
        e.npc=e.pc+4;
    });
    ee.hle(0x2ea2d8,[this](Ee& e){
        ++calls["gauges"];
        const auto result=motion::gauges({ByteSpan(e.host_ptr(e.a(1),0x10),0x10)});
        e.w8(e.a(0)+0x480,result.steer);
        if (!result.full) e.w8(e.a(0)+0x481,0);
    },"gauge controls");
    ee.hle(0x2eb678,[this](Ee& e){
        ++calls["tuck"];
        e.w8(e.a(0)+0x104+0x69d,motion::auto_tuck(motion_input(e,e.a(0)),e.a(1),e.a(2)));
    },"automatic tuck");
    replace(0x2ec048,"controls",[](Ee& e,u32,const motion::Input& input){
        return motion::pad_step(input,{ByteSpan(e.host_ptr(e.a(1),0x10),0x10)});
    });
    replace(0x2efbd0,"steering",[](Ee&,u32,const motion::Input& input){return motion::steering_step(input);});
    replace(0x2f5f98,"slip",[](Ee&,u32,const motion::Input& input){return motion::slip_step(input);});
    replace(0x2ef510,"assists",[](Ee& e,u32 b,const motion::Input& input){
        auto z=motion::assist_step(input,assists(e,b));
        const auto addr=e.r32(b+4)+input.state.byte(0x460);
        e.w8(addr+0x20a6a,z.pace);
        e.w8(addr+0x20a64,z.speed);
        return std::move(z.state);
    });
    replace(0x2f8158,"force",[](Ee& e,u32 b,const motion::Input& input){
        return motion::force_step(input,conditions(e,b));
    });
    replace(0x2e5b50,"body",[](Ee& e,u32 b,const motion::Input& input){
        auto z=motion::body_step(input,cues(e,b),input.state.half(0x4da)?grid_heading(e,b):F{});
        for (u32 i=0;i<2;++i) e.w8(pad_address(e,b)+i,z.pad[i]);
        const auto& v=z.view;
        const std::array values{v.yaw,v.rate,v.acceleration,v.pitch,v.pitch_rate};
        const u32 view=view_address(e,b);
        for (u32 i=0;i<values.size();++i) e.w32(view+i*4,values[i].bits);
        e.w32(view+0x28,z.roll.rate.bits);
        e.w32(view+0x2c,z.roll.angle.bits);
        return std::move(z.state);
    });
    replace(0x2f7c20,"wear",[](Ee& e,u32 b,const motion::Input& input){
        return motion::wear_step(input,conditions(e,b));
    });
}

} // namespace tt
