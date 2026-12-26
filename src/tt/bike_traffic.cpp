#include "tt/bike_traffic.h"

namespace tt::motion {
namespace rules=gt4r::sim::rules;
namespace ex=gt3r::sim::exact;

// 2E4D58. Negative post-recovery time makes the bike invisible
// to the proximity and vehicle collision tests.
bool excluded(const Input& b) {
    return b.state.byte(0x461) || b.state.half(0x69e)<0 || b.hit.byte(0x1c)==4;
}

Traffic traffic(std::span<const Input> bikes,Pairs pairs,F lap,u8 rule) {
    const auto n=bikes.size();
    if (n>Pairs::kCars) throw gt3r::FormatError("Too many TT traffic slots");
    Traffic result{};
    result.pairs=pairs;
    std::array<ex::Car,Pairs::kCars> cars{};
    std::array<rules::NearCar,Pairs::kCars> view{};
    for (size_t i=0;i<n;++i) {
        const auto& b=bikes[i];
        const Record s=b.state,p=b.params,h=b.hit;
        if (p.byte(0x30)!=1) throw gt3r::FormatError("Expected TT motorcycle");
        auto& c=cars[i];
        auto& x=result.driver[i];
        view[i]={&c,&x};
        c.index=s.byte(0x460);
        c.ghost=excluded(b);
        c.x535=s.byte(0x4d1);
        c.p.body_front=p(0);
        c.p.body_rear=p(4);
        c.p.body_width=p(8);
        c.p.body_height=p(12);
        c.pos={s(0),s(4),s(8)};
        c.fwd={s(12),s(16),s(20)};
        c.lat={s(24),s(28),s(32)};
        c.f3e4=s(0x4c4);
        c.speed=s(0x55c);
        x.driver_line=h.byte(0x1c);
        x.follow=h.byte(0x51);
        x.course_rate=s(0x66c);
    }
    // 3A17F8 follows Online's pair rules, including the distant release.
    rules::proximity(std::span(view).first(n),result.pairs,lap,rule,false,true);
    for (size_t i=0;i<n;++i) {
        auto& x=result.driver[i];
        // 435DE0 returns immediately for type 1, before any car-zone
        // tests. Those cells and the two side gaps are write-only in
        // GT4's pair pass, so restore the 435D88 values here.
        x.zone={};
        x.gap_left=x.gap_right=F(1000);
        result.draft[i]=cars[i].slip_target;
    }
    return result;
}

// 39F9C0. No production bike opts in. Useful for testing inherited
// car branches separately from the motorcycle suspension and rider.
MovingPart speed_part(const Input& b) {
    const Record s=b.state,p=b.params;
    ex::Car c{};
    c.speed=s(0x55c);
    c.a_y=s(0x574);
    c.brake_pedal=s(0x4ac);
    c.dt=s(0x468);
    rules::NearExtra x{};
    x.speed_lo=p(0x10c4);
    x.speed_hi=p(0x10c8);
    x.speed_rate=p(0x10cc);
    x.speed_state=s.byte(0x5b2);
    x.speed_state2=s.byte(0x5b3);
    x.speed_part_state2=s(0x5b8);
    F position=s(0x5b4);
    rules::speed_part(c,x,p.byte(0x10c3),position);
    return {x.speed_state,x.speed_state2,position,x.speed_part_state2};
}
} // namespace tt::motion
