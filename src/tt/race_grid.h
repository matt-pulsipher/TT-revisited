#pragma once
#include "tt/events.h"
#include "gt4r/sim/ai/grid.h"

namespace tt::race {
struct GridBike {
    std::string car;
    int paint=-1;
    int plate=-1;
};

// TT has one draw stream for event entries, paint and race numbers.
// Its lifetime exceeds a visit to the menus. Tests supply a local stream.
gt4r::sim::ai::RaceRandom& grid_random();
std::vector<GridBike> draw_grid(gt4r::db::SpecDb&,const tour::Event&,GridBike player,
                                int opponents,gt4r::sim::ai::RaceRandom&);
std::vector<GridBike> preview_grid(gt4r::db::SpecDb&,const tour::Event&,gt4r::sim::ai::RaceRandom&);
} // namespace tt::race
