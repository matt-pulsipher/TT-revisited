#include "tt/race_judge.h"

namespace tt::race {
// 311D10 passes the pit count first, then the off-course count. The
// US TT road events use the ordinary pit rule (C+20A28 == 0).
static bool inhibited(motion::Record s) {
    return s.byte(0x4d3) || s.byte(0x486) || s.byte(0x487) || (s.byte(0x69d)&4);
}

// 306480 / 3A33C8 select cases 1, 2 and 3 of 3064D8. All 42
// COURSE rows in SCUS-97502 have surface type zero (+10).
void race_track_limits(motion::Fields& state, unsigned seconds, bool free_run) {
    const auto s=state.read();
    if(inhibited(s))return;
    if(s.byte(0x648)==2) {
        if(seconds && (free_run || s.byte(0x6b9)) && !s.half(0x62a))
            state.half(0x62a,60*seconds);
        if(!seconds && free_run && s.byte(0x6b9)) {
            state.byte(0x4d6,255);
            state.byte(0x4d3,2);
            return;
        }
    }
    state.byte(0x4d6,0);
}

void track_limits(motion::Fields& state, bool challenge, bool paved) {
    const auto s=state.read();
    if(inhibited(s))return;
    const bool pit=s.byte(0x649)==2;
    const bool off=s.byte(0x648)==2;
    // 3A3ED8..3A3F18 and 3A47F8..3A4818. Slot 47 is 5/0,
    // slot 49 is 4 (License disables it on dirt/snow). In 3064D8
    // case 5 goes straight to FF, case 4 increments unless strict.
    const bool count=off && (challenge || paved);
    const auto n=gt3r::u8((pit && !challenge) || (count && s.byte(0x6b9)) ? 255 :
                           count ? s.byte(0x4d6)+1 : 0);
    state.byte(0x4d6,n);
    // 306594 sets s7, not s6. The ordinary pit test shares bit 1
    // with off-course. Only the separate 438E10 zone sets bit 2.
    if(n>=(challenge?60:30))state.byte(0x4d3,2);
}

Fault violation(motion::Record s) {
    // 3A5358..3A5448. An already classified rider keeps the result.
    if(s.byte(0x4d2) || s.byte(0x486)==2)return Fault::None;
    if(gt3r::u16(s.half(0x6ba))>=300)return Fault::WrongWay;
    const auto flags=s.byte(0x4d3);
    if(flags&2)return Fault::OffCourse;
    if(flags&4)return Fault::PitLane;
    if((flags&1) || (s.byte(0x69d)&4))return Fault::Contact;
    return Fault::None;
}

// 3A4DA0 / 3A4F18. The TT stop-and-signal test (kind nine) has its
// own switch entry. The other US rows retain GT4's mode selection.
int end_mode(const gt4r::race::LicenseRules& rules,Fault fault) {
    if(rules.kind==9 && !rules.x41 && !rules.opponents && !rules.pylons) {
        if(fault==Fault::OffCourse || fault==Fault::Contact || fault==Fault::OutOfOrder)return 1;
        return 2;
    }
    if(fault==Fault::None)return gt4r::race::license_end_mode(rules);
    return gt4r::race::license_fail_mode(rules,static_cast<gt4r::race::LicenseFail>(fault));
}

// 3A5048 / 3766C8. Index zero tests against 0. The three medal
// thresholds start at index one. 40F218 substitutes the maximum time
// for an absent target, including the position-based challenges.
int test_result(gt3r::u32 time,const std::array<gt3r::u32,3>& targets) {
    if(!time)return 1;
    for(int i=0;i<3;++i)
        if(time<=(targets[i]?targets[i]:359999999u))return i+2;
    return 0;
}

// 2F26A4, before the collision pass. A hit within sixty ticks extends
// the same incident. F+64B also counts off-course excursions.
void contact_countdown(motion::Fields& state) {
    const auto ticks=state.bytes[0x64d];
    if(!ticks)return;
    state.byte(0x64d,ticks-1);
    if(ticks==1)state.byte(0x64c,state.bytes[0x64c]^2);
}

// 2F4CF0, separate from the impact-strength test. On a pursuit the
// rider hit carries the five-second liability timer. 2E57F0 consumes
// it only when a computer rider falls.
void mark_contact(motion::Fields& state, bool pursuit, int kind) {
    const auto s=state.read();
    if(!s.byte(0x487)) {
        if(!(s.byte(0x64c)&2) && s.byte(0x64b)<100)state.byte(0x64b,s.byte(0x64b)+1);
        state.byte(0x64c,s.byte(0x64c)|2);
        state.byte(0x64d,60);
    }
    if(pursuit && kind==1)state.half(0x6a0,300);
}
} // namespace tt::race
