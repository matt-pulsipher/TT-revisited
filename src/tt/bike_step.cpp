// The TT US two-wheel force pass. Each field here is a write to the
// private native record. The next calculation reads the updated record.
#include "tt/bike_step.h"

#include "tt/bike_body.h"
#include "tt/bike_suspension.h"
#include "gt4r/race/posture_math.h"
#include "tt/bike_drive.h"
#include "tt/bike_tire.h"

namespace tt::motion {
namespace ee=gt3r::ee;
namespace {
constexpr F zero{},one=F::raw(0x3f800000);

struct Step {
    gt3r::Bytes data;
    Input b;
    Record s;
    explicit Step(const Input& entry) : data(entry.state.data.begin(),entry.state.data.end()), b(entry),s{data} {
        if (data.size()!=0x90c || entry.params.byte(0x30)!=1) throw gt3r::FormatError("Expected a TT motorcycle");
        b.state=s;
    }
    Step(const Step&)=delete;
    Step& operator=(const Step&)=delete;
    void put(u32 a,F v) {gt3r::wr32(data,a,v.bits);}
    void half(u32 a,int v) {gt3r::write_le(data,a,gt3r::u16(v));}
    void byte(u32 a,int v) {data.at(a)=u8(v);}
    void vector(u32 a,const Triple& v) {for (u32 i=0;i<3;++i) put(a+4*i,v[i]);}
    void basis(u32 a,const Axes& v) {for (u32 i=0;i<3;++i) vector(a+12*i,v[i]);}

    void contact(F grid_heading) {
        const auto ground=terrain(b);
        put(0x5d4,ground.alignment);
        byte(0x4d5,ground.stops);
        for (u32 i=0;i<2;++i) {
            put(0x430+i*4,ground.travel[i]);
            put(wheel_offset(i)+0xc8,ground.cosine[i]);
        }
        for (u32 i=0;i<2;++i) {
            const auto z=suspension(b,i);
            const auto w=wheel_offset(i);
            put(w+0xe0,z.normal_speed);
            put(w+0x94,z.travel);
            put(w+0x98,z.speed);
            put(w+0x9c,z.spring);
            put(w+0xa0,z.damper);
            put(w+0x48,z.load);
            byte(w+0xe4,z.transition);
            put(w+8,zero);
            put(0x440+i*4,z.support);
        }
        const auto z=attitude(b,grid_heading);
        put(8,z.height);
        put(0x588,z.pitch);
        put(0x58c,z.roll);
        put(0x590,z.yaw);
        put(0x5a0,z.pitch_rate);
        put(0x5a4,z.roll_rate);
        put(0x6bc,z.moment);
        put(0x578,z.acceleration);
        for (u32 i=0;i<2;++i) put(wheel_offset(i)+0x48,z.load[i]);
        vector(0x564,z.velocity);
        basis(0xc,z.basis);
    }

    // 3141D8. A second evaluation after attitude, now at the new
    // vertical hub offsets. Only correct overlap that remains.
    void bump() {
        if (!s.byte(0x4d5) || b.flag(0x20)) return;
        for (u32 i=0;i<2;++i) put(wheel_offset(i)+0x14,hub_offset(b,i)[2]);
        const auto z=terrain(b,true);
        byte(0x4d5,(s.byte(0x4d5)<<4)|z.stops);
        std::array<F,2> lift;
        for (u32 i=0;i<2;++i) {
            put(0x430+i*4,z.travel[i]);
            lift[i]=ee::max(zero,b.params(0x318+0x74*i)-z.travel[i]);
        }
        if (z.stops) {
            if (lift[0]!=lift[1])
                put(0x588,s(0x588)+gt4r::race::posture::atan2(lift[0]-lift[1],b.params(0x18)));
            put(8,s(8)+(zero+ee::min(lift[0],lift[1])*F(.5f)));
        }
        basis(0xc,axes(s(0x588),s(0x58c),s(0x590)));
        F vx{},vy{};
        for (u32 i=0;i<12;i+=4) {
            vx+=s(0x3c+i)*s(0x564+i);
            vy+=s(0x48+i)*s(0x564+i);
        }
        put(0x56c,ee::max(s(0x56c),ee::min(zero,vx*s(0x44)+vy*s(0x50))));
    }

    void effects(const CueContext& x) {
        const auto tires=slide(b,x);
        const auto z=sound(b,x);
        const bool clear=draw_mode(b,x)<3;
        put(0x600,tires.dirt);
        for (u32 i=0;i<2;++i) {
            const auto w=wheel_offset(i);
            const auto& t=tires.tires[i];
            byte(w+0xb3,t.countdown);
            put(w+0xb4,clear?zero:t.intensity);
            put(w+0xb8,clear?one:t.pitch);
            put(w+0xbc,clear?zero:t.smoke);
        }
        byte(0x620,z.engine);
        byte(0x621,z.load);
        byte(0x622,z.spool);
        put(0x524,z.blowoff);
    }

    void derive() {
        for (u32 i=0;i<2;++i) vector(wheel_offset(i)+0xc,hub_offset(b,i));
        basis(0xc,axes(s(0x588),s(0x58c),s(0x590)));
        const auto g=ground(b,false);
        put(0x594,g.pitch);
        put(0x598,g.bank);
        put(0x6a8,g.cosine);
        vector(0x30,g.position);
        basis(0x3c,g.basis);
        const auto z=speeds(b);
        put(0x55c,z.forward);
        put(0x560,z.side);
        put(0x5e0,z.absolute);
        put(0x5e4,z.peak);
        put(0x5e8,z.display);
        put(0x57c,z.filtered_rate);
        put(0x580,z.filtered);
        put(0x5ec,z.distance);
        put(0x5f0,z.fraction);
        put(0x5f4,F::raw(z.metres));
        put(0x68c,z.mode_distance);
        put(0x5f8,z.wear[0]);
        put(0x5fc,z.wear[1]);
        put(0x604,z.wear[2]);
        for (u32 i=0;i<2;++i) {
            const auto w=wheel_offset(i);
            put(w+0x28,z.hub[i]);
            put(w+0x2c,z.lateral[i]);
            put(w+0x20,z.rim[i]);
            put(0x54c+4*i,z.angular[i]);
        }
    }
    void display() {
        const auto z=pose(b);
        put(0x5a0,z.pitch_rate);
        put(0x8f8,s(0x808));
        put(0x808,z.weight);
        for (u32 i=0;i<2;++i) {
            put(wheel_offset(i)+0x24,z.spin[i]);
            put(0x878+4*i,z.previous_spin[i]);
            put(0x6d8+4*i,z.feedback[i]);
        }
        for (u32 i=0;i<3;++i) {
            put(0x80c+i*4,s(0x7f0+i*4));
            put(0x818+i*4,s(0x7fc+i*4));
        }
        vector(0x588,z.angle);
        vector(0x824,z.previous);
        vector(0x7f0,z.body);
        vector(0x7fc,z.road);
    }

    void steering() {
        const auto z=wheel_steer(b);
        for (u32 i=0;i<2;++i) {
            const auto w=wheel_offset(i);
            put(w,z[i].steer);
            put(w+0x18,z[i].rate);
            put(w+0x1c,z[i].offset);
            put(w+0xcc,z[i].compliance);
            put(w+0xd0,z[i].compliance_rate);
        }
        const auto v=bars(b);
        put(0x680,v.angle);
        put(0x684,v.rate);
        put(0x688,v.acceleration);
    }

    void slips() {
        for (u32 i=0;i<2;++i) {
            const auto w=wheel_offset(i);
            const auto z=slip(b,i);
            put(w+0x38,z.ratio);
            put(w+0x3c,z.multiplier);
            byte(w+0x44,z.branch);
            byte(w+0x45,z.direction);
        }
    }

    Cap assist(const AssistContext& x) {
        const auto h=indicators(b);
        put(0x490,h.under);
        put(0x494,h.under_rate);
        put(0x498,h.over);
        put(0x49c,h.over_rate);
        byte(0x614,0);
        byte(0x615,0);
        const auto c=speed_cap(b,x.limits);
        put(0x4b4,c.throttle);
        put(0x4ac,c.main);
        put(0x6ac,c.rear);
        half(0x62a,c.countdown);
        for (u32 i=0;i<2;++i) put(wheel_offset(i)+0x64,c.pressure[i]);
        const int source=s.byte(0x486);
        if (source>2) return c;
        const bool owner=!source && (!s.byte(0x487) || s.half(0x4da));
        const Record own{b.params.data.subspan(0x10e4,0x34)};
        const Record aid=owner?own:x.driver;
        const auto tc=traction(b,aid);
        put(0x4b4,tc.throttle);
        byte(0x6ca,tc.latch);
        const auto z=brake_control(b,aid,x.settings,owner?s(0x4b0)<F::raw(0x3dcccccc):s.byte(0x542)!=2);
        for (u32 i=0;i<2;++i) put(wheel_offset(i)+0x64,z.pressure[i]);
        for (u32 i=0;i<4;++i) byte(wheel_offset(i)+0x88,z.mark[i]);
        byte(0x6c9,z.latch);
        put(0x4b4,z.throttle);
        if (owner) {
            byte(0x614,z.status);
            byte(0x615,tc.status);
        } else if (!source) {
            const auto g=b.tuning;
            byte(0x614,own.half(0x30) || (g.byte(0x34c3) && (own.byte(0x32) ||
                 (!g.byte(0x34c5) && own.byte(0x33)))));
            byte(0x615,own(0x20)!=zero);
        }
        return c;
    }

    void roll() {
        const auto z=balance(b);
        put(0x58c,z.angle);
        put(0x5a4,z.rate);
        put(0x678,z.follower);
        put(0x67c,z.velocity);
        byte(0x6cb,z.collision);
        basis(0xc,axes(s(0x588),z.angle,s(0x590)));
    }

    void brakes() {
        const auto z=engage(b);
        put(0x4b4,z.throttle);
        put(0x52c,z.engine);
        put(0x530,z.wheel);
        put(0x534,z.request);
        byte(0x542,z.clutch);
        for (unsigned i=0;i<2;++i) {
            const u32 w=wheel_offset(i);
            const auto a=brake(b,i);
            put(w+0x78,a.torque);
            byte(w+0x46,a.flags);
        }
        put(0x584,zero);
        put(0x570,zero);
        put(0x5d0,rolling(b));
    }

    void tires(const Conditions& event) {
        for (unsigned i=0;i<2;++i) {
            const u32 w=wheel_offset(i);
            const auto z=grip(b,i);
            put(w+0x54,z.longitudinal);
            put(w+0x58,z.allowance);
            if (b.alternate() && event.handicap) {
                const F k=ee::int_to_f(event.handicap)*F::raw(0x3c23d70a)+one;
                put(w+0x60,s(w+0x60)*k);
                put(w+0x58,s(w+0x58)*k);
            }
        }
        for (unsigned i=0;i<2;++i) {
            const u32 w=wheel_offset(i);
            const auto z=longitudinal(b,i);
            put(w+0x70,z.drive);
            put(w+0x74,z.coast);
            put(w+0x7c,z.scaled_drive);
            put(w+0x80,z.scaled_coast);
        }
        for (unsigned i=0;i<2;++i) {
            const u32 w=wheel_offset(i);
            const auto z=lateral(b,i);
            put(w+0x34,z.angle);
            put(w+0x5c,z.coefficient);
            put(w+0x68,z.side);
            put(w+0x6c,z.secondary);
            put(0x450+4*i,z.camber);
            if (!i && b.tuning.byte(0x63aa)) put(0x48c,zero+z.feedback);
        }
    }

    // 2F828C. Allocate the slope reaction only to braked, supported
    // contacts that are rotating at most 1 km/h at the circumference.
    void hill_hold() {
        if (ee::abs(s(0x55c))>=F::raw(0x3f555554)) return;
        F all{},blocked{};
        bool apply[2]{};
        for (unsigned i=0;i<2;++i) {
            const auto w=wheel(b,i);
            all+=w(0x4c);
            if (ee::abs(w(0x20))>F::raw(0x3e8e38e3) || w(0x78)==zero || w(0x4c)==zero) continue;
            apply[i]=true;
            blocked+=w(0x4c);
        }
        if (!apply[0] && !apply[1]) return;
        const F share=all/blocked;
        for (unsigned i=0;i<2;++i) if (apply[i]) {
            const u32 w=wheel_offset(i);
            const F z=(s(w+0xdc)*share)*s(w+0x4c);
            put(w+0x74,s(w+0x74)-z);
            put(w+0x80,s(w+0x80)-z);
        }
    }
    void engine(const Engine& e) {
        put(0x51c,e.omega);
        put(0x510,e.load);
        put(0x520,e.last_load);
        put(0x4e0,e.used);
        put(0x4e4,e.economy_used);
        put(0x4e8,e.economy_distance);
        put(0x4f0,e.remaining);
        put(0x4fc,e.extra);
        put(0x500,e.left);
        byte(0x541,e.limiter);
        byte(0x622,e.spool);
        byte(0x504,e.steps);
        byte(0x4dd,e.interval);
        half(0x4de,e.economy);
    }
    void drive() {
        const auto a=forward(b);
        put(0x584,a.drive);
        put(0x570,a.acceleration);
        put(0x55c,a.speed);
        for (unsigned i=0;i<2;++i) put(wheel_offset(i)+0x84,wheel_torque(b,i));
        const auto z=axle_step(b);
        engine(z.engine);
        put(0x538,z.ratio);
        put(0x53c,z.coupling);
        put(0x554,z.front_drive);
        put(0x558,z.rear_drive);
        put(0x54c,z.front_speed);
        put(0x550,z.rear_speed);
        byte(0x19a,z.flags);
        for (unsigned i=0;i<2;++i) put(wheel_offset(i)+0x20,rim_speed(b,i));
        const auto r=engine_speed(b);
        engine(r.engine);
        byte(0x542,r.clutch);
        byte(0x546,r.lockout);
        byte(0x6cc,r.shift);
        half(0x51a,r.rpm);
        for (u32 i=0;i<2;++i) {
            put(0x54c+4*i,r.axle[i]);
            put(wheel_offset(i)+0x20,r.rim[i]);
        }
        if (b.params.byte(0x252)==7 || b.params.byte(0x32)==2) byte(0x540,scooter_gear(b));
        else {
            const auto g=shift(b);
            byte(0x540,g.gear);
            byte(0x542,g.clutch);
            byte(0x546,g.lockout);
            byte(0x6cc,g.direction);
        }
        const auto t=tachometer(b);
        put(0x650,t.value);
        put(0x654,t.rate);
    }
    void turn(const Conditions& event) {
        const bool air=(wheel(b,0)(0x48)+wheel(b,1)(0x48))==zero;
        const auto a=yaw(b,event,air);
        put(0x5a8,a.acceleration);
        put(0x59c,a.rate);
        put(0x658,a.follow);
        put(0x65c,a.velocity);
        put(0x574,a.lateral);
        put(0x5ac,a.ratio);
        for (u32 i=0;i<2;++i) put(wheel_offset(i)+0xd4,a.force[i]);
        const auto z=move(b,air);
        put(0x55c,z.forward);
        put(0x560,z.side);
        put(0x59c,z.yaw_rate);
        put(0x584,z.drive);
        put(0x570,z.ax);
        put(0x574,z.ay);
        put(0x5ac,z.ratio);
        byte(0x69d,z.flags);
        vector(0x564,z.velocity);
    }
};
} // namespace

// 2F8040. Use the global eight-point curve and surface table.
F rolling(const Input& b) {
    F load{};
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        load+=w(0x48)*b.tuning(0x3514+4*w.byte(0x89));
    }
    const F v=b.state(0x55c);
    const F f=curve(b.tuning,0x34c8,v>zero?v:-v,0x580000);
    return (v>zero?-f:f)*load;
}

gt3r::Bytes display_step(const Input& b) {
    Step n(b);
    n.display();
    return std::move(n.data);
}

gt3r::Bytes bump_step(const Input& b) {
    Step n(b);
    n.bump();
    return std::move(n.data);
}

Late body_step(const Input& b,const CueContext& x,F grid_heading) {
    Step n(b);
    n.contact(grid_heading);
    n.bump();
    const auto pad=rumble(n.b,x);
    n.effects(x);
    const auto v=follow(n.b,x);
    n.put(0x618,v.yaw_error);
    n.put(0x61c,v.pitch_error);
    n.derive();
    n.display();
    const auto roll=sway(n.b,x);
    return {std::move(n.data),pad,v,roll};
}

// Start holds call into race management and can replace a tire set.
// Apply this phase after the host has processed any such hold.
gt3r::Bytes preparation_step(const Input& b,const Conditions& event) {
    Step n(b);
    const auto s=n.s;
    if (s.half(0x6a0)) n.half(0x6a0,s.half(0x6a0)-1);
    if (s.byte(0x617) && s.byte(0x617)!=255) n.byte(0x617,s.byte(0x617)-1);
    const auto z=prepare(n.b,event);
    n.put(0x468,z.dt);
    n.put(0x46c,z.frequency);
    n.put(0x4f4,z.mass);
    n.put(0x4f8,z.sprung);
    n.put(0x5c0,z.draft);
    n.put(0x5c4,z.drag);
    n.put(0x5c8,z.down_front);
    n.put(0x5cc,z.down_rear);
    n.put(0x508,z.torque);
    n.put(0x50c,z.friction);
    n.put(0x5d8,z.resistance);
    for (u32 i=0;i<2;++i) {
        const u32 w=wheel_offset(i);
        const auto& t=z.tires[i];
        n.put(w+0xac,t.tread);
        n.put(w+0x50,t.grip);
        n.put(w+0x4c,t.peak);
        n.put(w+0xdc,t.slope);
        n.byte(w+0xb1,t.level);
        n.byte(w+0xe5,t.mode);
        const auto d=drift(n.b,i);
        n.put(w+0x30,d.angle);
        n.put(w+0x60,d.fade);
    }
    return std::move(n.data);
}

gt3r::Bytes wear_step(const Input& b,const Conditions& event) {
    Step n(b);
    const auto z=wear(b,event);
    for (u32 i=0;i<2;++i) {
        const auto w=wheel_offset(i);
        n.put(w+0xac,z[i].tread);
        n.put(w+0xa8,z[i].secondary);
        n.byte(w+0xb0,z[i].hud);
    }
    return std::move(n.data);
}

gt3r::Bytes pad_step(const Input& b,Record frame) {
    Step n(b);
    n.half(0x478,b.state.half(0x474));
    n.half(0x47a,b.state.half(0x476));
    const auto steer1=steer(n.b,frame.half(4));
    n.put(0x488,steer1.command);
    n.put(0x4a0,steer1.rate);
    n.put(0x4a4,steer1.direct_rate);
    n.put(0x6a4,steer1.request);
    n.put(0x4b8,steer1.low);
    n.put(0x4bc,steer1.high);
    const auto z=pedals(n.b,frame);
    n.byte(0x482,z.reverse);
    n.byte(0x483,z.shift);
    n.byte(0x484,z.mode);
    n.put(0x4a8,z.throttle);
    n.put(0x4ac,z.brake);
    n.put(0x6ac,z.rear);
    n.put(0x534,z.clutch);
    n.put(0x4b4,z.throttle);
    n.put(0xc4,z.brake);
    n.put(0x1b8,z.selected);
    return std::move(n.data);
}

gt3r::Bytes steering_step(const Input& b) {
    Step n(b);
    n.steering();
    return std::move(n.data);
}
gt3r::Bytes slip_step(const Input& b) {
    Step n(b);
    n.slips();
    return std::move(n.data);
}
Assisted assist_step(const Input& b,const AssistContext& x) {
    Step n(b);
    const auto c=n.assist(x);
    return {std::move(n.data),c.pace,c.speed};
}
Assisted control_to_force(const Input& b,const AssistContext& x,const Conditions& event) {
    Step n(b);
    n.steering();
    n.slips();
    const auto c=n.assist(x);
    return {force_step(n.b,event),c.pace,c.speed};
}

gt3r::Bytes force_step(const Input& b,const Conditions& event) {
    Step n(b);
    n.roll();
    n.brakes();
    n.tires(event);
    n.hill_hold();
    n.drive();
    n.turn(event);
    return std::move(n.data);
}
} // namespace tt::motion
