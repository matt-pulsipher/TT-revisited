#pragma once

#include "tt_ee.h"

namespace tt {
// Race records in a private SCUS-97502 EE memory capture.
struct Race {
    using u32 = gt3r::u32;
    static constexpr u32 battle = 0x5d5ff0, free_run = 0x5d6380, challenge = 0x5d6aa0, table_offset = 0x241cc;
    u32 conductor = 0, table = 0, count = 0;
    u32 bike(u32 i = 0) const { return conductor + 0x6920 + i*0x4540; }
    u32 params(u32 i = 0) const { return conductor + 0xa8 + i*0x1168; }
    u32 entry(gt3r::ByteSpan ram, u32 i = 0) const;
    u32 controller(gt3r::ByteSpan ram,bool watching=false,u32 slot=0) const;
    gt3r::ByteSpan playback_buffer(gt3r::ByteSpan ram,u32 slot=0) const;
    // A timed replay can carry a copy of its own best run. Return
    // the start record separately from the physical riders.
    Race recording_field(gt3r::ByteSpan ram,u32* best_start=nullptr) const;
    const char* mode() const;
};
Race find_race(gt3r::ByteSpan ram, gt3r::u32 table = 0);
} // namespace tt
