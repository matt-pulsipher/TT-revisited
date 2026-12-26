#pragma once

#include "tt/bike_rules.h"
#include "gt4r/race/license_rules.h"
#include <array>

namespace tt::race {
// DynamicsConductor slots 47..52. The road pass writes the flags that
// the later License/TTChallenge callback reads after the timing gates.
enum class Fault : int { None=0, WrongWay=2, OffCourse=3, Contact=4, PitLane=5, OutOfOrder=6 };
void track_limits(motion::Fields& state, bool challenge, bool paved=true);
void race_track_limits(motion::Fields& state, unsigned seconds, bool free_run);
Fault violation(motion::Record state);
int end_mode(const gt4r::race::LicenseRules& rules,Fault fault);
int test_result(gt3r::u32 time,const std::array<gt3r::u32,3>& targets);
// 3A522C sends 5 directly for a pass outside live mode. In addition,
// 3A4708 (Challenge vf24) reports any finished rider once. On a miss
// that follows message 10. License vf24 is empty.
inline bool test_finish_event(bool challenge,bool replay,int code) {
    return challenge || (replay && code>0);
}
// 380538 opens all passes. 380780 takes the other school results.
// 37F2A8 opens a lost pursuit only for a disqualification.
inline bool test_movie(bool challenge,size_t riders,int code) {
    return !challenge || code>0 || code==-1 || (riders<2 && code==0);
}
// 37F3D0 opens a solo timed miss in the event-5 pass, before
// 37EC70 decrements the hold. The other test movies open afterwards.
inline unsigned test_recording_ticks(bool challenge,size_t riders,int code) {
    if(!test_movie(challenge,riders,code))return 0;
    return challenge && riders<2 && !code?479:480;
}
void contact_countdown(motion::Fields& state);
void mark_contact(motion::Fields& state, bool pursuit, int kind);
} // namespace tt::race
