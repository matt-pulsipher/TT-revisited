#include "tt/bike_events.h"

#include "tt/bike_tire.h"
#include "gt4r/base/program_random.h"

namespace tt::motion {
namespace {
constexpr F zero{},one=F::raw(0x3f800000);
}

// 2E5058. These are byte offsets in F, including the road records.
std::array<Sample,33> history(const Input& b) {
    const auto s=b.state;
    std::array<Sample,33> result{};
    unsigned n=0;
    auto copy=[&](u32 dest,u32 src){ result.at(n++)={dest,s(src)}; };
    for (u32 i=0;i<5;++i) copy(0x824+4*i,0x588+4*i);
    for (u32 i=0;i<2;++i) {
        const u32 w=wheel_offset(i),r=0x720+0x34*i;
        copy(0x838+4*i,w+0x94);
        copy(0x848+4*i,w);
        copy(0x858+4*i,w+4);
        copy(0x868+4*i,w+8);
        copy(0x878+4*i,w+0x24);
        copy(0x888+4*i,w+0xa4);
        copy(0x898+4*i,r+0x14);
        copy(0x8a8+4*i,r+0x18);
        copy(0x8b8+12*i,r);
        copy(0x8bc+12*i,w+0x8c);
        copy(0x8c0+12*i,r+8);
        copy(0x8e8+4*i,w+0xc0);
    }
    copy(0x8fc,0x680);
    copy(0x900,0x618);
    copy(0x904,0x61c);
    copy(0x908,0x4c4);
    return result;
}

// 2E5670. When relocate is set the caller must also run the course
// return, collision reset, view and pose initialization (3050F0).
Recovery recovery(const Input& b,bool allow_contact,unsigned slots) {
    int n=b.state.half(0x69e);
    u8 flags=b.state.byte(0x69d);
    // 30AA90 first reinitializes the bike with bit 0 set. A rolling
    // restart then clears that bit in 30AE38.
    if (n==1) return {allow_contact && slots>=2?-180:0,u8(!b.tuning.byte(0x39cb)),true};
    if (n<0) ++n;
    else if (n && n!=0x7fff) --n;
    return {n,flags,false};
}

F heat(const Input& b,unsigned i,Record k) {
    const auto w=wheel(b,i);
    const F rim=gt3r::ee::abs(w(0x20)),last=w(0xa4);
    const F scale=b.params(0x105c+4*i)*b.params(0x2d0+4*i);
    const F heating=b.state(0x4ac)==zero?zero:scale*w(0x64)*rim*k(0);
    const F cooling=(rim+k(8))*k(4)*(last+k(12));
    const F next=last+(heating-cooling)*b.state(0x468);
    return next>one?one:next<zero?zero:next;
}

u32 last_hit(const Input& b) {
    return b.state.byte(0x628)==2?b.state.word(0x624):0;
}

Service service(const Input& b,const ServiceContext& e) {
    const auto s=b.state;
    Service r{s.byte(0x4d1),false};
    if (!e.enabled || (r.flags&8) || s.byte(0x4d2)) return r;
    if (!s.byte(0x4d0)) {
        const u32 duration=e.minutes*60000;
        if (duration && e.time_thirds/3>=duration) return r;
        if (e.laps && s.half(0x4cc)>=e.laps) return r;
    }
    const u8 kind=s.byte(0x486);
    bool request=false;
    if (s(0x4ec)>zero && s(0x4e8)>F(500) && s(0x4c4)<e.next_service) {
        const F left=(e.next_service-s(0x4c4))+e.track_length;
        request=s(0x4f0)<left/(s(0x4e8)/s(0x4e4))*F::raw(0x3f866666);
    }
    // TT-specific gate. Fuel can request service even when tires cannot.
    if (e.wear && kind!=1 && kind!=2 && !s.byte(0x487)) {
        for (unsigned i=0;i<2;++i) {
            const auto w=wheel(b,i);
            if (w(0xac)<zero) r.tire=true;
            else if (w(0x50)<e.threshold) request=r.tire=true;
        }
    }
    if (request) {
        r.flags|=4;
        if (kind==2 || (kind==1 && !s.byte(0x5dd))) r.flags|=8;
    }
    return r;
}

Flaps flaps(const Input& b,u32 seed,std::array<u32,2> clocks) {
    constexpr F dt=F::raw(0x3c888888);
    gt4r::ProgramRandom rng{seed,true};
    Flaps result{};
    for (unsigned i=0;i<2;++i) {
        const auto w=wheel(b,i);
        const F a=gt3r::ee::abs(w(0x28)*F::raw(0x3dcccccc));
        const F range=(a>F(2)?F(2):a)-one;
        const auto draw=F::raw(gt4r::ProgramRandom::float_bits(rng.step()+clocks[i]));
        const F noise=(range+one)*draw;
        F x=w(0xc0),v=w(0xc4);
        v+=(((noise+noise-one)-x)*F(500)-v*F(10))*dt;
        x+=v*dt;
        if (x>one) { x=one; v=zero; }
        if (x< -one) { x=-one; v=zero; }
        result.wheels[i]={x,v};
    }
    result.seed=rng.s;
    return result;
}
} // namespace tt::motion
