#pragma once

#include "app/menu_table.h"
#include "game/screens.h"
#include "gt4r/net/race_messages.h"
#include "online/race.h"

namespace tt::game {
class Instruments;

// Only presentation is local. Opening the menu never stops the race clock
// or the transport, and results always come from confirmed simulation steps.
class OnlineRide {
public:
    OnlineRide(const Ride&, race::Session&, int hold, Instruments&);
    online::Race session;
    bool manual;
    bool menu() const { return menu_ || session.results(); }
    void update(App&, double dt, int& camera, int views);
    void draw(Ui&, const gt3r::render::Mat4& view, const gt3r::render::Mat4& proj, SDL_FRect window);
    void overlay(Ui&, const std::string& camera, const std::string& course);
private:
    race::Session& world_;
    const Ride& ride_;
    Instruments& hud_;
    gt4r::net::RaceMessages messages_;
    std::array<online::Race::Result,online::kRiders> previous_{};
    gt3r::HitList hits_;
    gt3r::MenuConfirm retire_;
    gt3r::UiRect back_{}, settings_{};
    bool menu_ = false, results_shown_ = false;
    int row_ = 0;
    void action(int row, int direction, int& camera, int views);
    std::vector<size_t> order() const;
    void results(Ui&, const std::string& course);
};
} // namespace tt::game
