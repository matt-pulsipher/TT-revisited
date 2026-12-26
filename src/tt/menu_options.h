#pragma once

#include "gt4r/menu/game.h"

namespace tt {
// The menu runtime and a direct race start must agree before applying
// any options the player has saved. GB uses mph on the European disc.
inline void language_defaults(gt4r::menu::GameState& game, const std::string& language) {
    game.options["language"] = game.options["default_language"] = language;
    game.units_by_language(language);
    if (language == "GB") game.options["unit_velocity"] = std::string("MPH");
}
} // namespace tt
