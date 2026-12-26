#pragma once

namespace tt::replay {
// TT 10A204. Start at one of three positions, advance before each
// item (including a missing file or a movie). Phase two selects Dive.
constexpr unsigned title_seed(unsigned draw) {
    const auto group=(draw&15)/5;
    return group<3?group:2;
}
constexpr unsigned title_next(unsigned phase) {
    return phase==2?0:phase+1;
}

// 31B4C8, 31DD44 and 31BCF0. Count camera updates, independently of
// the race clock and Replay Theater's scrubber. Only the normal camera
// advances the slot. The first update also has a pending request for
// rider zero, consumed after the automatic switch.
struct TitleFocus {
    unsigned updates=0;
    int slot=0;
    int step(int target,int count,bool normal) {
        if(normal && count>0 && updates%900==0) {
            slot=(slot+1)%count;
            target=updates?slot:0;
        }
        if(updates<0x7fffffff)++updates;
        return target;
    }
};
} // namespace tt::replay
