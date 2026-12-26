#pragma once
#include "gt4r/base/types.h"

namespace tt::recording {
// Nine hours of independent inputs at 60 Hz, 66 bytes per unmerged
// pair. The remaining space covers the opening, icon and event data.
constexpr size_t max_ticks=2*1024*1024;
constexpr size_t max_bytes=max_ticks*66+1024*1024;
inline bool bounded(gt3r::ByteSpan data) {
    return data.size()>=16 && data.size()<=max_bytes && gt3r::rd32(data,8)<=max_bytes;
}
} // namespace tt::recording
