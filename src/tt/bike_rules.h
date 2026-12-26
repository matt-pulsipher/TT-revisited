#pragma once

#include "tt/bike_step.h"

namespace tt::motion {
// Byte-addressed at the documented boundaries so that the ordinary native
// caller and the differential tests run the same code. No host pointers.
struct Fields {
    gt3r::Bytes bytes;
    explicit Fields(size_t size) : bytes(size) {}
    Record read() const { return Record{bytes}; }
    F operator()(u32 off) const { return read()(off); }
    float get(u32 off) const { return read()(off).host(); }
    void put(u32 off, F x) { gt3r::wr32(bytes, off, x.bits); }
    void put(u32 off, float x) { put(off, F(x)); }
    void number(u32 off, int x) { gt3r::wr32(bytes, off, u32(x)); }
    void half(u32 off, int x) { gt3r::wr16(bytes, off, u32(x)); }
    void byte(u32 off, int x) { bytes.at(off) = u8(x); }
    void values(u32 off, std::initializer_list<float> list) {
        for (auto value : list) put(off,value), off+=4;
    }
};

// Stock NTSC road race defaults. Bike-specific data comes from SpecDB
// and CAR4. Constants here are responses, unit conversions and switches
// observed at the inputs to the individual solvers.
struct BikeRules {
    Fields tuning{65536}, direct{0x220}, wear{0x6c}, gains{0x20}, brakes{0x20}, assists{0x34}, heat{16};
    CueSetup effects;
    BikeRules();
    Conditions race() const;
    AssistContext rider(float length) const;
};
const BikeRules& default_rules();
} // namespace tt::motion
