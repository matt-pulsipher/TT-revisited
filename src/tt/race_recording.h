#pragma once

#include "gt4r/formats/replay/demonstration.h"
#include <vector>

namespace tt::recording {
using gt4r::replay::PadRecord;

// The controller stream already in the race, after the game has
// loaded a replay or stopped recording. Count T plays T-1 frames.
std::vector<PadRecord> play(gt3r::ByteSpan stream);
// Only for a live recorder in TT. Its header counts complete bytes,
// but 2E7D78 consumes the backing buffer up to the last frame.
std::vector<PadRecord> play_buffer(gt3r::ByteSpan buffer);
} // namespace tt::recording
