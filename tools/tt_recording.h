#pragma once
#include "tt_race.h"
#include "tt/race_recording.h"

namespace tt {
int port_cases(const char* ram);
struct PlaybackInput {
    std::vector<recording::PadRecord> frames;
    gt3r::u32 bytes;
    bool repeat_last;
};
PlaybackInput checked_playback(gt3r::ByteSpan ram, Race race,unsigned slot=0);
int check_playback(const char* ram);
int replay_cases(const char* image);

struct RecordedInput {
    gt3r::u32 frame=0;
    gt3r::Bytes tape;
    RecordedInput(gt3r::ByteSpan ram,Race race,const char* file,unsigned steps,bool required);
    void supply(gt3r::diff::Ee& cpu,unsigned step) const;
    void report(gt3r::diff::Ee& cpu,Race race,unsigned i) const;
};
} // namespace tt
