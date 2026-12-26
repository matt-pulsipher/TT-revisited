#pragma once

#include <array>
#include "base/ee_float.h"
#include "gt4r/sim/car_spec.h"
#include "gt4r/formats/db/race_events.h"

namespace tt {
// Same record sizes as GT4. TT adds one-based level settings in the tail.
enum BikeSetting : gt4r::u32 {
    // 4060E8 stores at garage+171,301,491. Each equipment sheet
    // starts eight bytes into the TT record and uses a 190 stride.
    NumberPlate = 0x169,
    Roller = 0x16a, PreloadFront = 0x16b, PreloadRear = 0x16c,
    SpringLevelFront = 0x16d, SpringLevelRear = 0x16e
};

// The level selector on stock TT parts. With only one level the low value wins.
int level_value(int low, int high, int levels, int index);

// The TT stock parts and the spec passed to race setup, before any race's
// aid switches. For edited equipment, set the level bytes above, then rebuild.
// Computed gearboxes take their design speed from Equipment::GearSlider.
gt4r::sim::Equipment stock_bike(gt4r::db::SpecDb& db, const std::string& label);
gt4r::sim::Equipment entered_bike(gt4r::db::SpecDb& db, const gt4r::db::Opponent& row);
gt4r::sim::Spec bike_spec(gt4r::db::SpecDb& db, const gt4r::sim::Equipment& equipment);
gt3r::ee::F garage_radius(const gt4r::sim::Spec& spec);
void generate_gear_ratios(gt4r::sim::Equipment& eq, const gt4r::sim::Spec& spec);
// The Settings page uses the last Auto final for the range of each ratio.
std::array<int,23> garage_gear_range(gt4r::db::SpecDb& db, const gt4r::sim::Equipment& eq);
void garage_auto(gt4r::db::SpecDb& db, gt4r::sim::Equipment& eq);
} // namespace tt
