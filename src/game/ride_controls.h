#pragma once

#include "gt4r/app/game_options.h"

namespace gt4r {
class Screen;
std::unique_ptr<Screen> make_game_settings_screen(App&,std::shared_ptr<GameOptions>);
}

namespace tt::game {

// The launcher and Quick Ride open the same options file as TTOptionProject.
// A race launched by that project keeps the parent's live state in sync.
std::string profile_dir(gt4r::App& app);
std::shared_ptr<gt4r::GameOptions> pad_options(gt4r::App& app,gt4r::menu::GameState* live=nullptr);

} // namespace tt::game
