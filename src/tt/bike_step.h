#pragma once

#include "tt/bike_forces.h"
#include "tt/bike_cues.h"
#include "tt/bike_controls.h"

namespace tt::motion {
// The caller supplies a consistent phase-entry view. All subsequent
// changes use a private working copy. Rebind the state view before
// entering a new phase. The input is never modified.
F rolling(const Input& b);
struct Late {
    gt3r::Bytes state;
    std::array<int,2> pad;
    View view;
    Sway roll;
};

struct AssistContext {
    Limits limits;
    Record driver, settings;
};
struct Assisted {
    gt3r::Bytes state;
    int pace, speed;
};
// The scheduler visits all eligible slots at each boundary. These
// functions consume only their own slot and read-only shared data.
gt3r::Bytes preparation_step(const Input& b,const Conditions& event);
gt3r::Bytes wear_step(const Input& b,const Conditions& event);
gt3r::Bytes pad_step(const Input& b,Record frame);
gt3r::Bytes steering_step(const Input& b);
gt3r::Bytes slip_step(const Input& b);
Assisted assist_step(const Input& b,const AssistContext& x);
Assisted control_to_force(const Input& b,const AssistContext& x,const Conditions& event);
gt3r::Bytes display_step(const Input& b);
gt3r::Bytes bump_step(const Input& b);
Late body_step(const Input& b,const CueContext& x,F grid_heading);
gt3r::Bytes force_step(const Input& b,const Conditions& event);
} // namespace tt::motion
