#pragma once

#include "tt/bike_setup.h"
#include "base/ee_float.h"

#include <array>
#include <bitset>

namespace tt {
// Stock human bike on pavement. The comparison checks all 0x1168 bytes.
// 'written' distinguishes assigned fields from zero-initialized space.
// Table pointers are stored as relative offsets. Only the original-program
// comparison rebases them to an EE address.
struct BikeParameters {
    static constexpr gt4r::u32 size = 0x1168;
    std::array<gt4r::u8, size> bytes{};
    std::bitset<size> written;
    std::bitset<size/4> pointers;
    // Retain the inputs to 309274 and 3A4C70 outside the EE block.
    // Each grid build starts from the spec, including after a restart.
    std::array<gt3r::ee::F,2> axle_base{};
    gt3r::ee::F pace_base{};
    void grid_grip(bool opponent, std::array<gt4r::u8,2> percent);
    std::array<gt4r::u8, size> relocated(gt4r::u32 base) const;
    void table(gt4r::u32 at, int count, gt4r::u32 x, gt4r::u32 y);
    gt3r::ee::F f(gt4r::u32 at) const;
    gt4r::u16 h(gt4r::u32 at) const;
    void put_byte(gt4r::u32 at, int value);
    void put_half(gt4r::u32 at, int value);
    void put(gt4r::u32 at, gt3r::ee::F value);
};

// Stock road setup. The spec may have individual spring, preload, damper,
// gearing and roller settings. Supply the bike's original CAR4 file.
BikeParameters bike_parameters(const gt4r::sim::Spec& spec, gt3r::ByteSpan car);
} // namespace tt
