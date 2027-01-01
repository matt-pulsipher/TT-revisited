#pragma once

#include "tt/race_input.h"
#include "gt4r/input/player_controls.h"
#include "gt4r/input/race_feedback.h"

namespace tt::motion { struct Field; }

namespace tt::input {

// The Classic layout uses menu bindings and race steering. Only mouse
// pedals contribute additional race buttons to this layout.
Response classic_input(const gt3r::PadState& menu,const gt3r::PadState& race,bool mouse_pedals);

gt4r::input::RaceInput device_input(const gt3r::InputManager& input,int index,
    const gt4r::input::WheelSettings& wheel,
    DigitalSteering& keys,bool touch_look_back=false);

// Read a finished physics step. The shared host mixer owns the devices.
gt4r::input::CarFeel bike_feel(const motion::Field& field,size_t slot);

} // namespace tt::input
