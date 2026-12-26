#pragma once

// Research tools only. The ground test needs the program region alone, while
// the Free Run harness also needs the live heap and pointers of a full capture.
#include "ee.h"

namespace tt {
inline constexpr gt3r::u32 programStart = 0x100000, textEnd = 0x57866c;
// Flat, uncompressed RAM fixtures only. Check the US program before use.
gt3r::Bytes read_snapshot(const char* path);
void load_snapshot(gt3r::diff::Ee& ee, gt3r::ByteSpan ram);
void load_program(gt3r::diff::Ee& ee, const char* path);
} // namespace tt
