#pragma once

#include "tt/bike_motion.h"
#include "gt4r/sim/rules_effects.h"

#include <array>

namespace tt::motion {
// External inputs for the late pass. View and pad records are indexed
// by slot. Tuning at 767188 is shared by both view selectors.
struct CueContext {
    Record view,pad,rates;
    u8 course;
    bool display,quiet;
    const gt4r::sim::rules::SlideTables* slides=nullptr;
};
struct Skid {
    int countdown;
    F intensity,pitch,smoke;
};
struct Slide {
    std::array<Skid,2> tires;
    F dirt;
};
struct Sound {
    int engine,load,spool;
    F blowoff;
};
struct View {
    F yaw,rate,acceleration,pitch,pitch_rate,yaw_error,pitch_error;
};
struct Sway {F rate,angle;};

struct CueSetup {
    std::array<F,46> sound;
    gt4r::sim::rules::SlideTables slides;
};
// 30EEE0. Convert the original row at 584CF0 once at race setup.
CueSetup cue_setup(Record raw);
// A replay running in an independent solo field is still a ghost to the viewer.
int draw_mode(Record state,bool ghost,bool display,bool quiet);
int draw_mode(const Input& b,const CueContext& context);
std::array<int,2> rumble(const Input& b,const CueContext& context);
Slide slide(const Input& b,const CueContext& context);
Sound sound(const Input& b,const CueContext& context);
View follow(const Input& b,const CueContext& context);
Sway sway(const Input& b,const CueContext& context);
} // namespace tt::motion
