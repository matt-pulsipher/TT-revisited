#include "tt/bike_rules.h"
#include <algorithm>

namespace tt::motion {
namespace {
// The two slip axes have four breakpoints each. Preserve the settings
// in their physical order. GT4R's slide builder performs the scaling.
struct Points {
    std::array<u8,4> x, y;
};
void response(Fields& settings, unsigned surface, unsigned channel, Points side, Points braking,
              Points drive, std::array<u8,3> gains, bool linear_speed, int base, int knee, int range) {
    const u32 off = 0x4cf0 + surface*160 + channel*40;
    for (int i=0;i<4;++i) settings.byte(off+i,i?4:1);
    for (int k=0;k<3;++k) {
        const auto& p = k==0 ? side : k==1 ? braking : drive;
        settings.byte(off+28+k,gains[k]);
        for(int i=0;i<4;++i) {
            settings.byte(off+4+8*k+i,p.x[i]);
            settings.byte(off+8+8*k+i,p.y[i]);
        }
    }
    settings.byte(off+31,linear_speed);
    settings.byte(off+32,base);
    settings.byte(off+33,knee);
    settings.byte(off+34,range);
}

void effects(Fields& g) {
    const Points slide{{14,30,118,127},{0,40,232,255}}, lock{{12,32,112,128},{0,32,224,255}},
        slip{{12,28,60,68},{0,52,224,255}}, fast{{28,60,236,255},slide.y};
    response(g,0,0,{{8,50,122,255},{0,56,128,183}},{{21,96,204,255},{0,88,143,155}},
             {{25,96,204,255},{0,88,143,155}},{30,30,30},true,0,3,0);
    response(g,0,1,slide,lock,slip,{4,3,3},false,7,1,30);
    response(g,0,2,slide,lock,slip,{3,4,3},false,0,10,12);
    response(g,0,3,slide,lock,slip,{15,15,15},false,0,0,0);
    response(g,1,0,{{8,36,102,255},{0,48,100,123}},{{4,64,156,255},{0,80,124,151}},
             {{2,64,156,255},{0,80,124,155}},{5,5,5},true,50,3,0);
    response(g,1,1,{{10,62,162,255},{0,60,196,203}},{{12,28,76,88},lock.y},{{12,20,48,72},slip.y},
             {20,8,8},false,50,10,10);
    response(g,1,2,{{14,46,106,255},{0,96,192,187}},lock,slip,{4,3,3},false,50,30,15);
    response(g,1,3,slide,lock,slip,{15,15,15},false,50,0,0);
    response(g,2,0,{{104,116,124,147},{0,40,128,151}},{{168,176,192,212},lock.y},{{196,204,220,240},slip.y},
             {3,1,1},true,30,0,0);
    response(g,2,1,fast,lock,slip,{5,5,2},true,0,1,40);
    response(g,2,2,{{48,88,236,255},slide.y},{{84,108,136,164},lock.y},{{56,76,100,140},{0,52,232,255}},
             {1,1,1},true,20,10,10);
    response(g,2,3,fast,lock,slip,{15,15,15},false,0,0,0);
    g.byte(0x4f04,5);
    g.byte(0x4f05,1);
    g.byte(0x4f06,5);
    g.byte(0x4f07,20);
    g.byte(0x4f08,43);
}

void table(Fields& data,u32 at,u32 x,u32 y,int n) {
    data.number(at,n);
    data.number(at+4,int(0x580000+x));
    data.number(at+8,int(0x580000+y));
}
} // namespace

BikeRules::BikeRules() {
    auto& g = tuning;
    // The loader expands integer settings on the EE. Keep multiplication
    // by 0.01 distinct from division by 100, even for the same percentage.
    const auto n=[](int x){return gt3r::ee::int_to_f(x);};
    const auto tenth_of=[&](int x){return (n(x)*F::raw(0x3dcccccc)).host();};
    const auto pct=[&](int x){return (n(x)*F::raw(0x3c23d70a)).host();};
    const auto ratio=[&](int x){return (n(x)/F(100)).host();};
    const auto milli=[&](int x){return (n(x)*F::raw(0x3a83126e)).host();};
    const auto rad=[&](int x){return (n(x)*F::raw(0x3c8efa34)).host();};
    const auto kmh=[&](int x){return (n(x)*F::raw(0x3e8e38e3)).host();};
    const auto slope=[&](int x){return (F(pct(x))/F::raw(0x3f490fd9)).host();};
    // 2E96A0 and 2EF900. Direct bars at parking speeds, bank above.
    direct.put(0,100);
    direct.put(8,25);
    direct.put(0x10,30);
    direct.put(0x18,tenth_of(200));
    direct.values(0x20,{rad(30),rad(75),rad(90),rad(90),rad(60),rad(60),rad(120),rad(150),rad(60),rad(75),rad(120),rad(150)});
    direct.number(0x50,1);
    direct.put(0x58,kmh(50));
    direct.put(0x60,kmh(250));
    direct.values(0x68,{rad(10),rad(10),rad(90),rad(90),rad(60),rad(60),rad(120),rad(150),rad(60),rad(75),rad(120),rad(150)});
    direct.number(0x98,1);
    const F toe=F(2)*F::raw(0x3ae4c385);
    direct.values(0xa0,{toe.host(),toe.host(),200,200,20,20});
    const F low(kmh(25)),high(kmh(30)),lock=F(1)-F(pct(70));
    direct.values(0x1d4,{low.host(),high.host(),lock.host(),((lock-F(1))/(high-low)).host()});
    direct.values(0x154,{.1f,.1f,.2f,2.5f});
    // 2E3E80, then 2E96A0. Digital rise and fall are rates per tick.
    g.values(0x2d08,{ratio(80),ratio(90),ratio(100),ratio(110),ratio(120)});
    g.number(0x2d1c,1);
    g.put(0x2dd0,pct(10));
    const auto rate=[&](int ticks){return gt3r::ee::min(F(1),F(100)/(n(ticks)*F(60))).host();};
    g.values(0x2dd8,{rate(10),rate(10),rate(5),rate(10),rate(1),rate(1),rate(5),rate(10)});
    for (u32 i : {2,3,4,5,6,13,14,15}) g.byte(0x2df8+i,1);
    g.put(0x2e10,tenth_of(10));
    g.byte(0x2e25,1);
    // 2EC620. Collision response over the two speed thresholds.
    g.values(0x2e50,{140,tenth_of(120),pct(60),kmh(10),kmh(200),kmh(1),kmh(50)});
    g.put(0x2e6c,(g(0x2e68)-g(0x2e64))/(g(0x2e60)-g(0x2e5c)));
    g.values(0x2e8c,{.45f,.29999998f});
    g.values(0x2e98,{-300000,.029999997f,1000000,11000000,.049999993f,-100000,.049999993f,6000000,5000000});
    // 2FF088. Steering, roll, bank limits, and rider feedback.
    g.values(0x31e8,{milli(40),milli(50),milli(150),tenth_of(200),tenth_of(25),0});
    g.values(0x3200,{rad(7),pct(70),30,tenth_of(50),50,rad(40),10});
    g.values(0x321c,{(F(1)/F(40)).host(),pct(60),kmh(10),kmh(60)});
    g.put(0x322c,F(1)/(g(0x3228)-g(0x3224)));
    g.put(0x3230,F(125)*F::raw(0x411ccccc));
    g.values(0x3234,{0,90,90});
    g.values(0x3240,{rad(23),0,pct(30),tenth_of(20),tenth_of(20),tenth_of(20)});
    for (u32 i : {0x3260,0x3268,0x326c,0x327c,0x3350,0x33ac,0x33b0,0x33b4}) g.number(i,1);
    g.values(0x3280,{tenth_of(100),tenth_of(100)});
    g.values(0x3290,{tenth_of(20),F::raw(0x42fb53cf).host(),0,pct(25),pct(75)});
    g.values(0x332c,{milli(40),milli(95),tenth_of(59),tenth_of(58)});
    g.half(0x333c,72);
    g.values(0x3340,{250,tenth_of(150),pct(40),kmh(30)});
    g.values(0x3354,{tenth_of(50),(F(100)/F(30)).host(),rad(3)});
    g.values(0x3360,{slope(68),slope(78),slope(105)});
    g.values(0x3370,{pct(180),pct(190),pct(200)});
    g.values(0x337c,{slope(90),pct(170),rad(60),rad(60),rad(45),0,pct(30),rad(23),0,pct(30),pct(60),pct(80)});
    g.values(0x33b8,{tenth_of(100),tenth_of(100),kmh(30),rad(10),rad(20),tenth_of(80),rad(20),tenth_of(5),rad(7),rad(30),tenth_of(8),tenth_of(90)});
    // Longitudinal resistance, material factors and steering compliance.
    g.byte(0x34c3,1);
    g.byte(0x34c4,1);
    table(g,0x34c8,0x34d4,0x34f4,8);
    // 3061F8 expands the response knots in units of 2 km/h and
    // thousandths. 306370..3063B4 converts the surface percentages.
    constexpr int speed[]{0,2,10,29,58,100,154,200};
    constexpr int resistance[]{0,0,10,15,32,72,144,255};
    for (u32 i=0;i<8;++i) {
        g.put(0x34d4+4*i,gt3r::ee::int_to_f(speed[i]*2)*F::raw(0x3e8e38e3));
        g.put(0x34f4+4*i,gt3r::ee::int_to_f(resistance[i])*F::raw(0x3a83126e));
    }
    constexpr int material[]{30,10,20,4000,30,20,10,10,10,10,10,10,60,10,10,20,10,10,10,10,10,10,10,10};
    // 306394. Height in mm and wavelength in tenths of a metre.
    constexpr int height[]{0,5,16,14,20,5,0,0,0,0,3,2,0,0,0,2,0,0,0,0,0,0,0,0};
    constexpr int length[]{5,5,45,40,50,5,10,10,10,10,5,4,5,10,10,5,10,10,10,10,10,10,10,10};
    for(u32 i=0;i<24;++i) {
        g.put(0x3514+4*i,pct(material[i]));
        g.put(0x3574+4*i,milli(height[i]));
        g.put(0x35d4+4*i,F::raw(0x40c90fda)/F(tenth_of(length[i])));
        g.byte(0x364c+i,1);
    }
    g.byte(0x3680,1);
    g.values(0x3694,{.017453289f,1000,50});
    g.values(0x36a4,{500000,3000000,0,2});
    table(g,0x36b4,0x36a4,0x36ac,2);
    g.values(0x36c0,{0,6,.5f,.5f});
    table(g,0x36d0,0x36c0,0x36c8,2);
    g.put(0x36e0,F(rad(45))/F(100));
    table(g,0x36e4,0x36c0,0x36dc,2);
    g.number(0x3840,1);
    // 3078B8. The knee is multiplied by 0.01 but the blend is
    // divided by 100. These round differently on the EE.
    for (u32 o : {0x3848,0x3858}) for(u32 i=0;i<2;++i) {
        g.put(o+4*i,F(8)*F::raw(0x3c23d70a));
        g.put(o+8+4*i,F(90)/F(100));
    }
    // Thresholds and feedback switches.
    g.byte(0x391c,10); g.byte(0x391d,10);
    g.byte(0x3934,1);
    g.byte(0x3945,7); g.byte(0x3946,5); g.byte(0x3947,30); g.byte(0x3948,60);
    g.byte(0x397c,2); g.byte(0x397e,100); g.byte(0x397f,1);
    g.byte(0x399e,1); g.byte(0x39a0,10);
    g.byte(0x39ac,1); g.byte(0x39ad,20); g.byte(0x39ae,40); g.byte(0x39af,150);
    g.byte(0x39c6,5); g.byte(0x39cb,30);
    g.byte(0x49a8,1); g.byte(0x49a9,5); g.byte(0x49b1,1);
    g.values(0x4b9c,{.5f,1,2,.5f});
    // ADLN rider profile scales, path correction and braking response.
    g.byte(0x2e2b,1);
    g.byte(0x32f2,100);
    g.byte(0x6390,6); g.byte(0x6391,15); g.byte(0x6392,40);
    g.byte(0x63aa,1);
    g.byte(0x63ac,1); g.byte(0x63ad,7); g.byte(0x63b0,1); g.byte(0x63b1,1);
    // 435728. The two adjacent 0.5 entries have different source units.
    g.put(0x63cc,tenth_of(100));
    g.put(0x63ec,tenth_of(20));
    g.values(0x641c,{tenth_of(20),tenth_of(1),tenth_of(10),tenth_of(40),tenth_of(5),pct(50),pct(80),pct(5)});
    g.put(0x649c,1);
    g.values(0x64a0,{1,ratio(110),ratio(120),ratio(130),ratio(135),ratio(140),ratio(150),ratio(160),ratio(170),ratio(180),ratio(190)});
    for (int i=0;i<11;++i) g.put(0x64d0+4*i,1);
    table(g,0x6500,0x64a0,0x64d0,11);
    g.values(0x650c,{ratio(60),ratio(65),-kmh(10),kmh(10),1,ratio(90)});
    for(int i : {0,2,3}) g.byte(0x6548+i,100);
    g.number(0x65e0,1);
    gains.values(0,{120,120,120,120,15,15,15,15});
    // 303748 uses a five-degree front-brake reduction threshold.
    brakes.values(0,{rad(15),2.5f,2.5f,1,2,pct(50),0,rad(5)});
    // 3A0888. Time constants, reference speed and ambient term.
    heat.put(0,F(1)/(F(7)*F::raw(0x46191fff)));
    heat.put(4,F(1)/(F(tenth_of(20))*F(100)));
    heat.put(8,kmh(100));
    heat.put(12,pct(5));
    assists.values(0,{pct(100),pct(10),pct(80),0,pct(160),0,pct(140),0,pct(300),0,0,pct(80),0});
    motion::effects(g);
    effects=cue_setup({g.read().data.subspan(0x4cf0)});
}

Conditions BikeRules::race() const {return {wear.read(),{F(1),F(1),F(1)}};}
AssistContext BikeRules::rider(float length) const {
    // 305ADC / 305AF8 install 50 km/h at C+2392B. Two-wheel
    // entries clear the separate empty-fuel cap at 2F0FB4.
    return {{0,0,50,0,0,0,F(length)},assists.read(),brakes.read()};
}
const BikeRules& default_rules() {
    static const BikeRules data;
    return data;
}
} // namespace tt::motion
