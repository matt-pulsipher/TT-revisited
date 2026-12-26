#pragma once
#include "tt_race.h"
#include "tt/ride_log.h"

namespace tt {
// Reconstruct the inputs in memory for ttsession's two-sided playback check.
enum class PlaybackSource { Demonstration, Personal };
game::RideLog comparison_playback(gt3r::ByteSpan ram,Race race,gt4r::db::SpecDb& db,
                                  const tour::Events& book,PlaybackSource source);
} // namespace tt
