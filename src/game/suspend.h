#pragma once

#include "game/catalog.h"

namespace gt4r { class App; class Screen; }

namespace tt::game {

// A manual slot belongs to one disc release. Rebuild the live simulation
// from its own recorded inputs, then verify it before accepting input.
struct SuspendedRace {
    RideLog inputs;
    std::string expected;
    gt3r::u32 file_id = 0;
    int limit = 0;
    bool visible = true;

    static bool supports(const RidePlan& plan);
    static bool exists(const gt4r::App& app);
    static void save(gt4r::App&, const tour::Events&, const RideLog&, const race::Session&, int limit, bool visible);
    static SuspendedRace load(gt4r::App&, const tour::Events&);
    static void remove_if_current(gt4r::App&, gt3r::u32 file_id);
    bool restore(race::Session&, RideLog& recording, unsigned budget) const;
};

std::unique_ptr<gt4r::Screen> resume_race(gt4r::App& app);
} // namespace tt::game
