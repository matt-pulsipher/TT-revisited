#pragma once

#include "tt/bike_motion.h"

namespace tt::motion {
constexpr u32 wheel_offset(unsigned i) {return 0x60+i*0xf4;}
Record wheel(const Input& b, unsigned i);
u32 tire_base(const Input& b, unsigned i);
F curve(Record data, u32 table, F x, u32 base=0, u32 y_table=0);

struct Drift {F angle, fade;};
struct Slip {F ratio, multiplier; int branch, direction;};
struct Brake {F torque; int flags;};
struct Grip {F longitudinal, allowance;};
struct Longitudinal {F drive, coast, scaled_drive, scaled_coast;};
struct Lateral {F angle, coefficient, side, secondary, camber, feedback;};

Drift drift(const Input& b, unsigned i);
Slip slip(const Input& b, unsigned i);
Brake brake(const Input& b, unsigned i);
Grip grip(const Input& b, unsigned i);
Longitudinal longitudinal(const Input& b, unsigned i);
Lateral lateral(const Input& b, unsigned i);
} // namespace tt::motion
