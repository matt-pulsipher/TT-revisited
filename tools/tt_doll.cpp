// Detached rider comparisons. The original supplies the joint constraints,
// contact planes and force inputs. Each prediction survives only to the
// return of the operation under test.
#include "tt_rider.h"
#include "tt/rider_fall.h"
#include <iostream>
#include <memory>

namespace tt {
namespace {
using namespace gt3r;
using diff::Ee;
using namespace posture;
struct Prediction {
    struct Value { u32 address,bits; };
    std::array<Value,24> expected{};
    unsigned used=0;
    u32 pc=0,ret=0;
    RiderCheck::Result* result=nullptr;
    void scalar(u32 address,F value) {expected.at(used++)={address,value.bits};}
    void vector(u32 address,V3 v) {
        scalar(address,v.x);
        scalar(address+4,v.y);
        scalar(address+8,v.z);
    }
    void pose(u32 address,const fall::Body& b) {
        vector(address+0x80,b.position);
        vector(address+0xc0,{b.rotation.x,b.rotation.y,b.rotation.z});
        scalar(address+0xcc,b.rotation.w);
    }
    void compare(Ee& e) {
        // Some call return addresses also serve as branch targets.
        if (!result || e.cur_pc!=ret) return;
        for(unsigned i=0;i<used;++i) {
            const auto [address,expected_bits]=expected[i];
            const u32 value=address?e.r32(address):e.fpr[0];
            ++result->fall_words;
            if(value!=expected_bits && ++result->fall_mismatches<=5)
                std::cerr<<"TT fall "<<std::hex<<pc<<" at "<<address<<", native "<<expected_bits
                         <<", original "<<value<<std::dec<<'\n';
        }
        used=0;
        result=nullptr;
    }
};
}
void RiderCheck::attach_doll(Ee& ee,const Race& race) {
    auto work=std::make_shared<Prediction>();
    auto nested=std::make_shared<Prediction>();
    auto on_enter=[this,race,work,nested](Ee& e) {
        auto& p=e.cur_pc==0x3c7208?*nested:*work;
        if(p.result) throw std::runtime_error("Nested TT fall operation");
        p.pc=e.cur_pc;
        p.ret=e.g32(31);
        const auto a=p.pc==0x338b38 || p.pc==0x3c7058 || p.pc==0x3c7208 ? e.a(1):e.a(0);
        for(u32 i=0;i<race.count;++i) {
            const u32 first=race.bike(i)+0xa10+0xc60;
            if(a>=first && (a-first)%0x1d80<0x1080 && a<first+0x1d80+0x1080
               && (a-first)%0x1d80%0x180==0) p.result=&results[i];
        }
        if(!p.result) throw std::runtime_error("Unknown TT fall segment");
        const auto word=[&](u32 at){return F::raw(e.r32(at));};
        const auto vec=[&](u32 at){return V3{word(at),word(at+4),word(at+8)};};
        const auto quat=[&](u32 at){return Quat{word(at),word(at+4),word(at+8),word(at+12)};};
        const auto fp=[&](u32 n){return F::raw(e.fpr[n]);};
        fall::Body b;
        b.position=vec(a+0x80);
        b.rotation=quat(a+0xc0);
        b.velocity=vec(a+0x90);
        b.acceleration=vec(a+0xa0);
        b.spin=vec(a+0xd0);
        b.angular_acceleration=vec(a+0xe0);
        b.force=vec(a+0x70);
        b.torque=vec(a+0xb0);
        switch(p.pc) {
        case 0x3c4858:
            b.offset=vec(a+0x160);
            b.place(vec(e.a(1)),quat(e.a(1)+0x10));
            p.pose(a,b);
            break;
        case 0x3c62c0:
            b.contact_force(vec(e.a(1)),vec(e.a(2)),fp(12),fp(13),fp(14));
            p.vector(a+0x70,b.force);
            p.vector(a+0xb0,b.torque);
            ++p.result->supports;
            break;
        case 0x3c6828:
            for (u32 i=0;i<9;++i) b.inverse_inertia.m[i]=word(e.a(3)+4*i);
            b.impact(vec(e.a(1)),vec(e.a(2)),fp(12),fp(13),fp(14));
            p.vector(a+0x90,b.velocity);
            p.vector(a+0xd0,b.spin);
            ++p.result->impacts;
            break;
        case 0x3c5b68:
            b.mass=word(a);
            for(u32 i=0;i<9;++i) b.inverse_inertia.m[i]=word(a+0x40+4*i);
            b.resolve();
            p.vector(a+0x70,b.force);
            p.vector(a+0xb0,b.torque);
            p.vector(a+0xa0,b.acceleration);
            p.vector(a+0xe0,b.angular_acceleration);
            break;
        case 0x3c5d30:
            b.advance({fp(12),fp(13),fp(14),fp(15),fp(16)});
            p.pose(a,b);
            p.vector(a+0x90,b.velocity);
            p.vector(a+0xa0,b.acceleration);
            p.vector(a+0xd0,b.spin);
            p.vector(a+0xe0,b.angular_acceleration);
            ++p.result->substeps;
            break;
        case 0x3c6110:
            b.apply_joint(vec(e.a(1)),vec(e.a(2)));
            p.vector(a+0x70,b.force);
            p.vector(a+0xb0,b.torque);
            break;
        case 0x338b38: {
            b.half_size=vec(a+0xf0);
            const auto d=e.r32(e.a(0)+0x10d0) ? b.penetration(vec(e.a(2)),word(e.a(2)+0x10)) : F{};
            p.scalar(0,d);
            p.result->penetrations+=d<f(0);
            break;
        }
        case 0x3c7058: p.vector(e.a(0),b.point_velocity(vec(e.a(2)))); break;
        case 0x3c7208: p.vector(e.a(0),b.point_acceleration(vec(e.a(2)))); break;
        }
    };
    ee.add_probe(0x3b2158,[this,race](Ee& e){
        const auto d=e.g32(16);
        for(u32 i=0;i<race.count;++i) {
            const auto first=race.bike(i)+0xa10+0xc60;
            if(d!=first && d!=first+0x1d80) continue;
            auto& r=results[i];
            ++r.fall_setups;
            for(u32 k=0;k<fall::nodes.size();++k) {
                const auto b=fall::Body::segment(k);
                const auto a=d+k*0x180;
                Prediction p;
                p.result=&r;
                p.pc=0x3c4a80;
                p.ret=0x3b2158;
                p.scalar(a,b.mass);
                p.vector(a+0xf0,b.half_size);
                p.vector(a+0x160,b.offset);
                p.scalar(a+0x10,b.inertia.x);
                p.scalar(a+0x20,b.inertia.y);
                p.scalar(a+0x30,b.inertia.z);
                for(u32 j=0;j<9;++j) p.scalar(a+0x40+4*j,b.inverse_inertia.m[j]);
                p.compare(e);
            }
            return;
        }
        throw std::runtime_error("Unknown TT fall setup");
    });
    for (u32 pc:{0x3c62c0,0x3c6828,0x3c4858,0x3c5b68,0x3c5d30,0x3c6110,0x338b38,0x3c7058,0x3c7208})
        ee.add_probe(pc,on_enter);
    for (u32 pc:{0x32fd68,0x336480,0x3367c4,0x3367e0,0x331838,0x3318d8,0x331950,0x3319ec,
                 0x331d44,0x331dec,0x332138,0x3321d0,0x336c0c,0x336f04,0x3373a8,0x337494,
                 0x334324,0x3c71f0,0x334794,0x33495c,0x334598,0x334738,0x334a5c,0x334b98})
        ee.add_probe(pc,[work](Ee& e){work->compare(e);});
    for(u32 pc:{0x334044,0x3c6438}) ee.add_probe(pc,[nested](Ee& e){nested->compare(e);});
}
} // namespace tt
