#pragma once

#include "tt/release.h"
#include <array>

namespace tt::test {
// Independent totals from each retail disc's menu lists, excluding unused
// RACE rows. The challenge columns are solo, one rival and two rivals.
struct Counts {
    size_t bikes, starters, gear, series, prizes;
    std::array<int,3> grids;
    size_t earned_gear, results, unused_prize;
    size_t challenges() const {return grids[0]+grids[1]+grids[2];}
};
inline Counts counts(const Release& disc) {
    if(disc.key=="SCUS-97502")return {132,78,214,23,195,{8,68,16},165,224,53};
    if(disc.key=="SCES-53372")return {135,77,215,23,198,{8,69,16},168,225,54};
    if(disc.key=="SCPS-15105")return {125,71,202,22,185,{8,65,13},155,214,50};
    throw gt3r::FormatError("Unknown test disc");
}
} // namespace tt::test
