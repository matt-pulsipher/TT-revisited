#pragma once

#include "gt4r/input/race_input.h"

namespace tt::input {
using gt4r::input::GamePort;
using gt3r::s8;
using gt3r::u32;
using gt3r::ByteSpan;

// Smooth digital directions from either host layout into the signed
// 1/4096 units used by TT's bar controller. Leave analog samples alone.
class DigitalSteering {
    float position=0;
public:
    void apply(gt4r::sim::rules::PadFrame& frame);
};

struct PadSettings {
    s8 preset=1;
    std::array<s8,12> axes{0,-1,-1,-1,-1,-1,7,8,-1,-1,3,4};
    std::array<s8,16> buttons{0,1,18,19,7,10,4,5,2,3,8,6,-1,16,17,9};
    static PadSettings read(ByteSpan block);
    static PadSettings from(const gt4r::input::PortConfig& port);
};

// Byte 7 in the modern host layout uses the same independent actions
// as the original pad. Ghost and driving line have separate bindings.
gt3r::u8 rider_actions(bool tuck,bool fore,bool aft,bool look_back);

// Samples upstream of the PS2 calibration and menu bindings.
// Bit 0 is Select and bit 15 is Square. Stick centres are 127/128.
struct PadSample {
    GamePort::Pad pad=GamePort::Pad::DualShock2;
    gt3r::u16 buttons=0;
    std::array<gt3r::u8,16> axes{128,128,128,128};
};
GamePort calibrate(const PadSample& sample);

struct Response {
    gt4r::sim::rules::PadFrame frame;
    std::array<gt3r::ee::F,4> sticks;
    u32 views=0,menu=0,replay=0,special=0;
};

// PS2 pads and wheels, before the conductor posts its mail.
// Mode 0 driving, 1 replay viewing, 2 driving without the directional
// buttons, 3/4 other replay controls.
Response read_pad(const GamePort& port,const PadSettings& keys,int mode);
} // namespace tt::input
