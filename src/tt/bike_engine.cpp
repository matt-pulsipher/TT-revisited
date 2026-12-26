#include "tt/bike_engine.h"
#include "tt/bike_setup.h"
#include <algorithm>

namespace tt {
using namespace gt4r;
using gt3r::ee::F;
using gt3r::ee::int_to_f;
namespace {
constexpr auto one = F::raw(0x3f800000), milli = F::raw(0x3a83126e), centi = F::raw(0x3c23d70a), tenth = F::raw(0x3dcccccc);
constexpr auto rpm_to_rad = F::raw(0x3dd6774e), gravity = F::raw(0x411ccccc);
} // namespace

// 2F35C0. The stock bikes have neither boost nor a power cap.
sim::rules::EngineBlock bike_engine(const sim::Spec& s) {
    sim::rules::EngineBlock out;
    const int n = s.b(0xbf);
    if (n < 2 || n > 24) throw FormatError("Invalid torque curve");
    const int last = s.b(0xbf + n);
    const int limit = std::max(100 * (s.b(0xbd) ? s.b(0xbd) : last), s.b(0xbe) * 100 + 200);
    out.torque.n = n;
    out.rev_limit = u16(limit);
    out.idle = u16(s.b(0xbc) * 10);
    for (int i = 0; i < n; ++i) {
        const int rpm = 100 * s.b(0xc0 + i);
        if (i && rpm <= 100 * s.b(0xbf + i)) throw FormatError("Unordered engine curve");
        out.torque.x[i] = int_to_f(rpm) * rpm_to_rad;
    }
    const F lo = s.low_factor() ? int_to_f(s.low_factor()) * centi : one;
    const F hi = s.h(0x10a) ? int_to_f(s.h(0x10a)) * milli : one;
    F scale = (s.h(0x108) ? int_to_f(s.h(0x108)) * milli : one) * centi;
    if (s.b(7) && s.b(7) != 100) scale = scale * (int_to_f(s.b(7)) / int_to_f(100));
    const F first = out.torque.x[0], top = out.torque.x[n-1];
    for (int i = 0; i < n; ++i) {
        int word = s.sh(0xd8 + i*2);
        if (i == n-1 && !word) word = s.sh(0xd6 + i*2);
        if (word < -1) word += 65536;
        const F x = out.torque.x[i];
        const F factor = lo + ((hi - lo) * (x - first)) / (top - first);
        out.torque.y[i] = (int_to_f(word) * gravity) * (scale * factor);
    }
    out.friction = (int_to_f(s.h(0xba)) * tenth) * gravity / top;
    return out;
}

sim::rules::DrivelineBlock bike_gears(const sim::Spec& s, int idle, F radius) {
    using gt3r::ee::to_int;
    constexpr auto circle=F::raw(0x40c90fda);
    sim::rules::DrivelineBlock d;
    const int n=s.gears(),kind=s.b(0x158);
    if (n < 2 || n > 6 || (kind != 0 && kind != 7) || s.b(0x154) > 1 || s.b(0x128) != 0 || !(radius>F{}))
        throw FormatError("Unsupported TT gearbox");
    d.gears=u8(n);
    d.kind=u8(kind);
    d.driven_axle=1;
    d.tire_radius[1]=radius;
    const F final = int_to_f(s.sh(0x150) < 500 ? 4000 : s.sh(0x150)) * milli;
    F second = one;
    if (s.b(0x154) == 1 && s.sh(0x152) >= 500) second = int_to_f(s.sh(0x152)) * milli;
    for (int i=0;i<=n;++i) {
        int raw=s.sh(0x138+2*i);
        if(raw<100) {
            if(i>1)throw FormatError("Missing bike gear");
            raw=i?4000:3500;
        }
        F reduction=(int_to_f(raw)*milli)*final;
        if(!i)reduction=-reduction;
        d.ratio[i]=reduction*second;
        d.gear_speed[i]=d.ratio[i]/radius;
    }
    const int clutch = std::max(s.b(0x160) * (kind == 7 ? 50 : 10), idle + 100);
    const int up=s.b(0xbe)*100;
    d.launch_rpm=u16(clutch);
    d.up_rpm=u16(up);
    for (int i=1;i<n;++i) {
        F omega = int_to_f(up) * rpm_to_rad;
        omega = (omega * d.ratio[i+1]) / d.ratio[i];
        int down = to_int((omega * int_to_f(60)) / circle);
        if (i == 1) down = (clutch + down) / 2;
        const F margin = d.gear_speed[i+1] * F::raw(0x4031c71b);
        down -= to_int((margin * int_to_f(60)) / circle);
        d.down_rpm[i-1]=u16(std::max(clutch + 500, down));
    }
    return d;
}

sim::GearChart gear_chart(const sim::Spec& spec) {
    // 1329D0 -> 2EDD18 -> 2EDC38. With Auto off the edited ratios are
    // authoritative. 2EDE60 reads the working radius at 583150.
    const auto engine=bike_engine(spec);
    return sim::gear_chart(bike_gears(spec,engine.idle,garage_radius(spec)),engine);
}

// 1329D0. The chart uses the actual final even while previewing Auto.
// 40D220 admits conventional and close-ratio transmissions (types 0, 2).
GearPlot gear_plot(db::SpecDb& db,sim::Equipment eq,bool automatic) {
    auto spec=bike_spec(db,eq);
    if(spec.b(0x158)!=0 && spec.b(0x158)!=2)return {};
    if(automatic && spec.b(0x157)) {
        generate_gear_ratios(eq,spec);
        spec=bike_spec(db,eq);
    }
    const auto g=gear_chart(spec);
    F top(1);
    for(int i=1;i<=g.gears;++i)top=std::max(top,int_to_f(g.high_rpm[i]));
    GearPlot points;
    for(int i=1;i<=g.gears;++i) {
        points.push_back({g.low_speed[i]/F(100),int_to_f(g.low_rpm[i])/top});
        points.push_back({g.high_speed[i]/F(100),int_to_f(g.high_rpm[i])/top});
    }
    return points;
}

sim::EngineFigures bike_figures(const sim::Spec& spec) {
    return sim::engine_figures(bike_engine(spec), F(1.f));
}
bool hides_engine_figures(db::SpecDb& db,const sim::Equipment& eq) {
    // 410930 tests bit 3 of GENERIC_CAR+14. The five works bikes
    // have normal engine curves in a race.
    const auto car=db::part_row(db,eq.part(sim::Equipment::Car));
    if(car.size()<=0x14)throw FormatError("Invalid TT GENERIC_CAR row");
    return (car[0x14]&8)!=0;
}

EnginePlot engine_plot(db::SpecDb& db,const sim::Equipment& eq,bool own_peaks,float ps,float kgfm) {
    EnginePlot plot;
    if(hides_engine_figures(db,eq))return plot;
    const auto e=bike_figures(bike_spec(db,eq));
    plot.power=e.ps;
    plot.torque=e.kgfm;
    plot.start_rpm=e.rpm.empty()?0:e.rpm.front();
    plot.limit=e.rev_limit;
    const F p=own_peaks?e.ps:std::max(e.ps,F(ps));
    const F t=own_peaks?e.kgfm:std::max(e.kgfm,F(kgfm));
    const F span=int_to_f(plot.limit-plot.start_rpm);
    for(size_t i=0;i<e.rpm.size();++i)
        plot.points.push_back({int_to_f(e.rpm[i]-plot.start_rpm)/span,
                               e.point_ps.at(i)/p,e.point_kgfm.at(i)/t});
    return plot;
}

int arcade_power(db::SpecDb& db,const sim::Equipment& eq,const sim::Spec& spec) {
    // 10D248 / 10E080 apply the same restriction to tuned values.
    return hides_engine_figures(db,eq)?0:gt3r::ee::to_int(bike_figures(spec).ps);
}
} // namespace tt
