#pragma once
#include "tt/progress.h"

namespace tt::test {
// CBR600RR RM, sheet B. Change Final before and after Auto, then
// edit fourth within the range calculated at the first final drive.
inline tour::Tune supersport() {
    tour::Tune t;
    t.front_tire=5;
    t.rear_tire=3;
    t.front_spring=5;
    t.rear_preload=7;
    t.front_brake=4;
    t.front_compression=6;
    t.gear=28;
    t.last_final=2560;
    t.final=2680;
    t.ratios[3]=1800;
    return t;
}
} // namespace tt::test

