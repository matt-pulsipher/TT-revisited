#pragma once

#include "base/ee_float.h"

namespace tt::motion {
using gt3r::ByteSpan;
using gt3r::u32;
using gt3r::u8;
using gt3r::ee::F;

// Read-only views at a phase boundary. Offsets in this interface match
// docs/specs/physics.md. Never cast host structures over PS2 memory.
struct Record {
    ByteSpan data;
    F operator()(u32 offset) const { return F::raw(gt3r::rd32(data, offset)); }
    u32 word(u32 offset) const { return gt3r::rd32(data, offset); }
    u8 byte(u32 offset) const { return gt3r::read_le<u8>(data, offset); }
    int half(u32 offset) const { return gt3r::read_le<gt3r::s16>(data, offset); }
};

struct Input {
    Record state, params, hit;
    Record tuning;  // US settings from 580000, including per-mode switches
    Record direct;  // live steering and force settings from 767210
    u32 params_base = 0; // zero for native relative table pointers
    // 2E9F78. Linked braking follows the main pedal unless a separate
    // rear request is present. In independent mode zero is a release.
    F rear_pedal() const {
        const F rear=state(0x6ac);
        return state.byte(0x6b8) || rear>F{} ? rear : state(0x4ac);
    }
    bool alternate() const;
    bool flag(u8 mask) const { return state.byte(0x69d) & mask; }
};

struct Steering {
    F command, rate, request, low, high, direct_rate;
};
struct Filter {
    F angle, rate, acceleration;
};
struct Roll {
    F angle, rate, follower, velocity;
    int collision;
    bool reduced = false;
};

F wrap(F angle);
F projection(const Input& bike);
Steering handlebar(const Input& bike, F stick, bool skip_damping = false);
Steering steer(const Input& bike, int raw);
Filter bars(const Input& bike);
F weight_position(F follower);
Roll balance(const Input& bike);
} // namespace tt::motion
