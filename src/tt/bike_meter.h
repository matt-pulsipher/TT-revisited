#pragma once
#include "tt/bike_motion.h"

namespace tt::motion {
// 3531DC..35342C. All three TT instruments consume these same values.
// In particular the brake bars show commands, not caliper pressures.
struct Meter {
    F throttle,front,rear,air;
    u32 metres;
    bool shift;
};

inline Meter meter(const Input& b) {
    const auto s=b.state,p=b.params;
    const F drag=p(0x10b4);
    return {
        s.byte(0x540)?s(0x4a8):F{},s(0x4ac),b.rear_pedal(),
        drag>F{}?-s(0x5c4)/(drag*F::raw(0x448ae38b)):F{},
        s.word(0x5f4),
        s.half(0x51a)>int(gt3r::rd16(p.data,0x26e)) || s.byte(0x541)!=0
    };
}

// 353980 -> 2E5CA0 latches the first nonzero steering sample at
// RaceDisplay +47. 3573E0 tests the current source (+4A), including
// after the reported angle has returned to zero. Split uses layouts
// 8 and 9 and never shows this instrument.
struct SteeringDisplay {
    bool moved=false;
    bool update(F angle,unsigned source,bool enabled,bool split) {
        if(angle!=F{})moved=true;
        return enabled && !split && moved && (source==0 || source==3);
    }
};

// 3534EC -> 2E68A8. Only a normal entry in control mode 0 or 1
// reaches the wear switch. Online's additional mode 4 was removed.
inline bool tire_display(Record state,bool enabled) {
    return enabled && !state.byte(0x461) && state.byte(0x486)<=1;
}

// 3536F0 passes panel index >> 1 to 2E5D80. B+215 is F+111,
// and wheel records are 0xF4 bytes apart. Negative levels are cold.
inline int tire_level(Record state,unsigned wheel) {
    return gt3r::s8(state.byte(0x111+0xf4*wheel));
}

// 3643F0 selects the face by its upper limit, independently of the
// limiter. These are TT's rotation commands to 364918, in degrees.
// The two circular panels have different mask orientations.
struct DialSweep {
    int face;
    F ticks,limiter,center;
};

inline DialSweep dial_sweep(int rpm,int redline,int range) {
    const int face=range<=12000?12:range<=16000?16:20;
    const F high=gt3r::ee::int_to_f(face*1000);
    const F value=gt3r::ee::int_to_f(rpm)/high;
    const F red=gt3r::ee::int_to_f(redline)/high;
    // 36478C..364800. Include the initial half-turn before truncating
    // to a whole tick. The standard draw enters with a zero bias.
    const F edge=value*F(180.f)+F(180.f);
    const int tick=gt3r::ee::to_int(edge/F(4.5f));
    return {face,gt3r::ee::int_to_f(tick)*F(4.5f)+F(2.25f),
            red*F(180.f),red*F(240.f)-F(60.f)};
}

struct BarSweep {F lit,limiter;};

// 365564..3655A4. The cockpit and both two-player panels share this
// scale. Keep the original binary32 factor and the two divisions.
inline BarSweep bar_sweep(int rpm,int redline) {
    if(redline<=0)return {};
    const F red=gt3r::ee::int_to_f(redline),high=red*F::raw(0x3faaaaaa);
    return {gt3r::ee::min(gt3r::ee::int_to_f(rpm)/high,F(1.f)),gt3r::ee::min(red/high,F(1.f))};
}

// 439488 then 363BA8. The mph factor and the order of rounding are
// observable at the integer boundaries of the digital display.
inline int meter_speed(F speed,bool miles) {
    F value=gt3r::ee::abs(speed)*F::raw(0x40666666);
    if(miles)value=value*F::raw(0x3f1f136a);
    return gt3r::ee::to_int(value);
}
// 352360, 35A188, 35E938. The last nine frames of the message's
// lifetime are the fade. The short numerals last 48 frames, START 60.
inline float signal_opacity(int steps,bool start) {
    const int left=(start?60:48)-steps;
    if(steps<0 || left<=0)return 0;
    return left>=9?1.f:left/9.f;
}
} // namespace tt::motion
