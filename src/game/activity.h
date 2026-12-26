#pragma once

#include "gt4r/net/presence_text.h"

namespace tt::game {
struct Ride;

// Only display names and race progress go into the status. In particular,
// never use a save slot, player name, file name or direct network address.
gt4r::net::PresenceText menu_activity(const std::string& project, const std::string& page);
gt4r::net::PresenceText ride_activity(const Ride& ride, const std::string& course, const std::string& bike,
                                      int lap, int laps, int place, int field, bool finished, bool paused);
} // namespace tt::game
