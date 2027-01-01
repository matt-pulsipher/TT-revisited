#include "tt/bike_particles.h"

#include "tt/bike_tire.h"
#include "tt/rider_contacts.h"
#include "gt4r/base/program_random.h"
#include "gt4r/formats/model/car_model.h"
#include "gt4r/race/posture_math.h"
#include <algorithm>
#include <cstring>

namespace tt::motion {
namespace {
using namespace gt3r::ee;
using gt3r::sim::exact::vu0_random;
constexpr F zero{},one=F::raw(0x3f800000);

// 5F2C48, 5F2CA8, 5F2CC8. The material-to-effect table is indexed
// by the resolved wheel surface, not the triangle's raw material.
constexpr u8 surface_kind[]{0,0,1,2,3,4,5,0,0,0,0,0,5,5,5,5,5,5,5,5,5,5,5,5};
constexpr u32 intensity[]{0x3f7ecd6c,0x3b906e8d,0x3df2d44d,0x3f0298aa,0x3d1062b9,0x3f4468ec,0x3e8d7a99,0x3f711f4f};
constexpr u32 rotation[]{0x3bd8a573,0x3f800000,0x3f39fd7a,0x3ecee86c,0x3f7eda66,0x3e3548a9,0x3f331fdd,0x3d587d8a};

u32 colour(const std::array<F,3>& rgb,F shade) {
    // 477D28. Components are packed in GS units, with alpha initially zero.
    u32 result=0;
    for(int i=0;i<3;++i) {
        const F v=rgb[i]*shade*F(128.f);
        const int byte=to_int(min(max(v,zero)+F(.5f),F(255.f)));
        result|=u32(byte)<<(8*i);
    }
    return result;
}
} // namespace

WheelEffects wheel_effects(Record s) {
    WheelEffects effects{};
    effects.velocity={s(0x564),s(0x56c),-s(0x568)};
    for(u32 i=0;i<2;++i) {
        auto& q=effects.wheels[i];
        const auto w=wheel_offset(i),g=0x720+0x34*i;
        q.wheel=i;
        q.surface=s.byte(w+0x89);
        q.x=s(0)+s(w+0xc);
        q.h=s(w+0x8c);
        q.z=-(s(4)+s(w+0x10));
        q.yaw=s(0x590)+s(w);
        q.attr_a=s(g+0x14);
        q.normal={s(g+0x1c),s(g+0x20),s(g+0x24)};
        q.plane_d=s(g+0x28)-q.normal.y*F::raw(0x3d4ccccc);
        q.smoke_emit=s(w+0xbc);
        q.slip_ratio=s(w+0x38);
        q.hub_vx=s(w+0x28);
        q.rim_speed=s(w+0x20);
        q.ground_flags=s.byte(g+0x33);
    }
    return effects;
}

SmokeRules SmokeRules::read(ByteSpan env) {
    SmokeRules rules;
    if(env.size()<0x920 || std::memcmp(env.data(),"Env0",4))return rules;
    const Record e{env};
    for(u32 i=0;i<rules.kinds.size();++i) {
        const u32 a=0x4d0+i*0x44;
        auto& k=rules.kinds[i];
        k.color={e(a),e(a+4),e(a+8)};
        k.opacity=e(a+12);
        k.size=e(a+16);
        k.growth=e(a+20);
        k.rise=e(a+24);
        k.spin=e(a+28);
        k.fade=e(a+32);
        k.gravity=e(a+44);
        k.weight=e(a+48);
        const u32 duration=e.word(a+64);
        k.duration=duration<0x80000000u?int_to_f(int(duration)):int_to_f(int((duration>>1)|(duration&1)))*F(2.f);
    }
    rules.shade=e(0x910);
    if(e(0x38)>zero)rules.split_scale=one/e(0x38);
    return rules;
}

// 5F2CF8 is independent of the course's six surface classes.
const SmokeRules::Class SmokeRules::exhaust{
    {F::raw(0x3f4ccccc),F::raw(0x3f4ccccc),F::raw(0x3f4ccccc)},
    F::raw(0x3e4ccccc),F(.01f),F(2.5f),F::raw(0x3f666666),F(30.f),one,zero,one,one};

std::vector<ExhaustPort> exhaust_ports(ByteSpan car) {
    if(!gt4r::car::CarFile::is_car(car))throw gt3r::FormatError("Expected CAR4 for exhaust ports");
    const Record r{car};
    const size_t info=r.word(0x10),end=r.word(0x14);
    if(info<0x40 || end>car.size() || info>end || end-info<0x40)
        throw gt3r::FormatError("Invalid CAR4 exhaust header");
    const u32 n=r.word(info+0x38),start=r.word(info+0x3c);
    if(!n)return {};
    if(start<info || start>end || n>(end-start)/24)throw gt3r::FormatError("Invalid CAR4 exhaust list");
    std::vector<ExhaustPort> ports;
    for(u32 i=0;i<n;++i) {
        const auto a=start+24*i;
        ports.push_back({{r(a),r(a+4),r(a+8)},{r(a+12),r(a+16),r(a+20)}});
    }
    return ports;
}

void Smoke::exhaust(const SmokeRules& rules,const Input& bike,std::span<const ExhaustPort> ports,
                    const fall::Plane& ground,u32 seed,bool halves,gt3r::Vu0Random& rng,F dt) {
    // 2FE5A0. Idle smoke continues with the throttle closed.
    const auto s=bike.state,p=bike.params;
    if(ports.empty() || p.byte(0x30)!=1 || s.byte(0x461))return;
    const int rpm=s.half(0x51a),idle=gt3r::u16(p.half(0x20e)),limit=gt3r::u16(p.half(0x20c));
    F throttle=s.byte(0x540)?s(0x4a8):zero;
    if(rpm<2*idle && idle)
        throttle=max(throttle,min(one,int_to_f(2*idle-rpm)/int_to_f(idle))*F::raw(0x3e4ccccc));
    if(!limit)return;
    const F load=min(one,max(zero,throttle*(int_to_f(rpm)/int_to_f(limit))))*p(0x1128);
    if(load<F::raw(0x3c23d70a))return;

    // 3CB5E0. Spread more, fainter puffs along the path between 40 and 80 km/h.
    using namespace gt4r::race::posture;
    const V3 v{s(0x564),s(0x56c),-s(0x568)},origin{s(0x7f0),s(0x7f4),s(0x7f8)};
    const F speed2=dot(v,v),low=F::raw(0x4131c71c),floor=F::raw(0x3eb33333);
    F scale=one;
    if(speed2>F::raw(0x43f6e9df))scale=floor;
    else if(speed2>F::raw(0x42f6e9df)) {
        const F t=(sqrt(speed2)-low)/low;
        scale=t*floor+(one-t);
    }
    const F gain=load*F(.5f)+F(.5f);
    const int n=std::max(1,to_int((one/scale)*F(3.f)*(load+F::raw(0x3e2aaaaa))));
    const auto turn=from_euler(s(0x588),s(0x590),-s(0x58c));
    gt4r::ProgramRandom jitter{seed,true};
    TyreRequest q{};
    q.attr_a=one;
    q.smoke_emit=scale*F::raw(0x3eaaaaaa)*gain;
    const auto normal=ground.normal;
    q.normal={normal.x,normal.y,normal.z};
    q.plane_d=ground.d;
    for(const auto& port:ports) {
        const auto a=port.position,b=port.direction;
        const auto pos=rotate(turn,{a.x,a.y,a.z})+origin-v*dt;
        const auto jet=rotate(turn,{b.x,b.y,b.z})*F::raw(0x40b1c71c)*gain+v;
        const gt3r::sim::exact::Vec3 velocity{jet.x,jet.y,jet.z};
        for(int i=0;i<n;++i) {
            auto at=pos;
            if(i) {
                const F offset=(one/int_to_f(n))*dt*int_to_f(i);
                at=at-v*(offset+offset*(F::raw(jitter.next01_bits())-F(.5f))*F(.5f));
            }
            q.x=at.x;q.h=at.y;q.z=at.z;
            spawn(rules,q,0,s.byte(0x460),halves,rng,&velocity,(dt+dt)*int_to_f(i)+F::raw(0x3d4ccccc));
        }
    }
}

Smoke::Smoke() {
    for(int i=0;i+1<int(pool.size());++i)pool[i].next=i+1;
}

bool Smoke::emit(const SmokeRules& rules,const TyreRequest& q,u8 rider,bool halves,gt3r::Vu0Random& rng) {
    // 34B8F8 -> 2E14B0, wheel path (no extra translation velocity).
    if(unsigned(q.surface)>=std::size(surface_kind))return false;
    const u8 kind=surface_kind[q.surface];
    return spawn(rules,q,kind,rider,halves,rng,nullptr,rules.kinds[kind].size);
}

bool Smoke::spawn(const SmokeRules& rules,const TyreRequest& q,u8 kind,u8 rider,bool halves,
                  gt3r::Vu0Random& rng,const gt3r::sim::exact::Vec3* velocity,F size) {
    const auto& k=velocity?SmokeRules::exhaust:rules.kinds[kind];
    if(k.opacity<F::raw(0x3c23d70a) || q.smoke_emit<=F::raw(0x3a83126e))return false;
    int index=free;
    if(index>=0) {
        free=pool[index].next;
        pool[index].next=head;
        head=index;
        ++count;
    } else {
        // 2E1948 overwrites in place. The first minimum on the
        // active chain wins ties and keeps its link.
        F best(10000000.f);
        index=0;
        for(int i=head;i>=0;i=pool[i].next) {
            const auto level=pool[i].strength*pool[i].weight;
            if(level<best)best=level,index=i;
        }
    }
    Puff& p=pool[index];
    const auto draw=[&](){return vu0_random(rng);};
    const int variant=std::min(7,to_int(draw()*F(8.f)));
    p.shape=u8(variant|((q.wheel&1)<<5)|((index&3)<<6));
    if(velocity) {
        p.shape|=0x10;
        p.velocity=*velocity;
    }
    p.kind=kind;
    p.rider=rider&7;
    F shade=q.attr_a*(one-rules.shade)+rules.shade;
    if(halves)shade=shade*rules.split_scale;
    p.color=colour(k.color,shade);
    p.strength=q.smoke_emit*F::raw(intensity[variant]);
    p.size=size*p.strength;
    const F fifth=F::raw(0x3e4ccccc);
    p.vy=k.rise*((draw()-fifth)*F::raw(0x3e999999)+one);
    p.angle=draw()*F(360.f);
    p.weight=p.strength+(one-p.strength)*k.weight;
    p.decay=gt3r::u16(to_int(min(draw()*(k.duration+fifth)+one,F(255.f))*F(256.f)));
    p.phase=u8(to_int(draw()*F(64.f)));
    p.growth=u8(to_int(((draw()-F(.5f))*fifth+one)*F(128.f)));
    p.position={q.x,q.h,q.z};
    p.normal=q.normal;
    p.plane=q.plane_d;
    p.ground=-(q.normal.x*q.x+q.normal.z*q.z+q.plane_d)/q.normal.y;
    return true;
}

void Smoke::update(const SmokeRules& rules,F dt) {
    // 2E19A8. Growth and decay multipliers have already been rounded
    // to 1/128 and 1/256. The angle wraps by at most a single turn.
    int* link=&head;
    while(*link>=0) {
        const int i=*link;
        auto& p=pool[i];
        const auto& k=p.exhaust()?SmokeRules::exhaust:rules.kinds[p.kind];
        const F spin=(p.shape&32)?k.spin:-k.spin;
        p.angle=p.angle+spin*(F::raw(rotation[p.shape&7])/max(p.size,one))*dt;
        p.size=p.size+k.growth*dt*(int_to_f(p.growth)*F::raw(0x3c000000));
        p.strength=p.strength-k.fade*dt*(int_to_f(p.decay)*F::raw(0x3b800000));
        p.vy=p.vy-dt*F::raw(0x411cf5c2)*k.gravity;
        p.position.y=p.position.y+p.vy*dt;
        if(F(360.f)<p.angle)p.angle=p.angle-F(360.f);
        if(p.angle<zero)p.angle=p.angle+F(360.f);
        // 2E1B80. Moving puffs have drag and skip the plane retirement test.
        if(p.exhaust() && p.strength>zero) {
            const auto drift=[dt](F& x,F& speed) {
                speed=speed+(-speed*F(8.f))*dt;
                x=x+speed*dt;
            };
            drift(p.position.x,p.velocity.x);
            drift(p.position.y,p.velocity.y);
            drift(p.position.z,p.velocity.z);
        }
        if(p.strength<=zero || (!p.exhaust() && p.position.y+p.size*F::raw(0x3f9a8279)<p.ground)) {
            *link=p.next;
            p.next=free;
            free=i;
            --count;
        } else link=&p.next;
    }
}
} // namespace tt::motion
