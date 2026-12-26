#include "tt/race_input.h"
#include <algorithm>
#include <cmath>

namespace tt::input {
using namespace gt3r;
namespace host=gt4r::input;
using ee::F;

void DigitalSteering::apply(gt4r::sim::rules::PadFrame& f) {
    // Both host paths set bit 0 for analog steering.
    // Never carry a stick or wheel sample into the return of a key.
    if(f.flags&1) {
        position=0;
        return;
    }
    if(!f.steer && !position)return;
    const float target=f.steer>0?1:f.steer<0?-1:0;
    const float rate=target==0?.15f:.085f;
    position+=std::clamp(target-position,-rate,rate);
    f.steer=s16(std::lround(position*4096));
    if(f.steer)f.flags|=1;
}

PadSettings PadSettings::from(const host::PortConfig& port) {
    const auto& ds=port.of(host::Device::DualShock2);
    PadSettings out;
    if(ds.axes.size()!=out.axes.size() || ds.buttons.size()!=out.buttons.size())
        throw FormatError("Invalid DualShock 2 binding count");
    out.preset=ds.preset;
    std::copy(ds.axes.begin(),ds.axes.end(),out.axes.begin());
    std::copy(ds.buttons.begin(),ds.buttons.end(),out.buttons.begin());
    return out;
}

u8 rider_actions(bool tuck,bool fore,bool aft,bool look_back) {
    // 3FF370 clears both weight requests when they oppose one another.
    return u8((tuck?1:0)|(fore==aft?0:fore?2:4)|(look_back?8:0));
}

PadSettings PadSettings::read(ByteSpan data) {
    if(data.size()<29) throw FormatError("Short TT pad settings");
    PadSettings out;
    out.preset=s8(data[0]);
    for(unsigned i=0;i<12;++i) out.axes[i]=s8(data[i+1]);
    for(unsigned i=0;i<16;++i) out.buttons[i]=s8(data[i+13]);
    return out;
}

GamePort calibrate(const PadSample& sample) {
    GamePort port;
    port.pad=sample.pad;
    std::copy(sample.axes.begin(),sample.axes.end(),port.axis.begin());
    port.make_halves();
    // 4CA720 applies two *different* curves to the original stick
    // and the split axes. The halves precede the full-axis dead zone.
    for(int i=0;i<4;++i) {
        int a=sample.axes[i];
        port.axis[i]=s16(a<=90?(128*a+45)/90:
                       a<=165?128:128+((a-165)*127+45)/90);
    }
    for(int i=16;i<24;++i) port.axis[i]=s16((255*std::max(0,int(port.axis[i])-37)+45)/90);
    // Left to right in the first byte of the menu reply: Up, Down,
    // Left, Right, Confirm, Cancel, Start, Select.
    constexpr u16 actions[]{0x10,0x40,0x80,0x20,0x6000,0x9000,8,1};
    port.buttons=u64(sample.buttons)<<16;
    for(unsigned i=0;i<8;++i) if(sample.buttons&actions[i]) port.buttons|=1u<<i;
    return port;
}

Response read_pad(const GamePort& source,const PadSettings& keys,int mode) {
    if(source.wheel>3) throw FormatError("Unknown TT wheel");
    GamePort port=source;
    port.travel.fill(NAN);
    port.fine.fill(NAN);
    Response out{};
    auto stick=[&](int i){
        int v=port.axis[i];
        return ee::int_to_f(v-128+(v<128))/F(127.f);
    };
    out.sticks={stick(2),-stick(3),stick(0),-stick(1)};
    out.menu=u32(port.buttons)&0xffff;
    const auto bits=u32(port.buttons>>16);
    const auto wheel=u32(port.buttons>>32);
    const auto common=(bits&0xffff)|wheel;
    if(mode==1 || mode==3 || mode==4) {
        if(common&0x10) out.views|=4;
        if(common&0x40) out.views|=8;
        if(common&0x80) out.views|=0x80;
        if(common&0x20) out.views|=0x100;
        if(common&0x1000) out.views|=0x20;
        if(common&0x4000) out.views|=0x10;
        if(common&0x8000) out.views|=0x2000;
        if(common&0x2000) out.views|=0x40;
        if(bits&0x400) out.views|=0x801;
        if(bits&0x800) out.views|=0x1002;
        if(bits&0x100) out.views|=0x200;
        if(bits&0x200) out.views|=0x400;
        // 404CE8..404E10. Shoulder and stick buttons on the
        // three wheels have different meanings in a viewer.
        if(port.wheel==1 || port.wheel==2) {
            if(wheel&0x400)out.views|=1;
            if(wheel&0x800)out.views|=2;
            if(port.wheel==1 && (wheel&0x200))out.views|=0x10;
            if(port.wheel==2)out.views|=(wheel&0x300)<<1;
        } else if(port.wheel==3) {
            out.views|=(wheel&0x300)>>8;
            out.views|=(wheel&6)<<8;
        }
        if(mode!=3) {
            if(port.wheel) {
                if(port.wheel!=1 && (wheel&0x4000000))out.special|=8;
                if(wheel&0x80)out.views|=0x4000;
                if(wheel&0x20)out.views|=0x8000;
                if(wheel&0x10)out.views|=0x10000;
                if(wheel&0x40)out.views|=0x20000;
            }
            if(common&4) out.special|=2;
            if(common&0x2000) out.special|=4;
            if(bits&2) out.special|=8;
        }
        if(mode==1) return out;
        if(common&0x800) out.replay|=1;
        if(common&0x200) out.replay|=0x8000;
        if(common&0x400) {
            out.replay|=0x80;
            if(common&0x80) out.replay|=0x100;
            if(common&0x20) out.replay|=0x200;
        } else {
            if(common&0x10) out.replay|=0x20;
            if(common&0x40) out.replay|=0x40;
            if(common&0x80) out.replay|=4;
            if(common&0x20) out.replay|=8;
        }
        if(common&0x1000) out.replay|=0x10000;
        if(common&0x2000) out.replay|=0x20000;
        if(common&0x4000) out.replay|=0x2800;
        return out;
    }
    if(mode!=0 && mode!=2) return out;
    if(port.pad==GamePort::Pad::None && !port.wheel) return out;
    host::PortConfig config;
    auto& pad=config.of(host::Device::DualShock2);
    pad.buttons.assign(keys.buttons.begin(),keys.buttons.end());
    pad.axes.assign(keys.axes.begin(),keys.axes.end());
    auto original=host::read_port(port,config,mode==2?host::Mode::DriveNoDirections:host::Mode::Drive);
    out.frame=original.frame;
    out.menu=original.menu;
    out.special=original.special;
    out.views=original.views;
    return out;
}
} // namespace tt::input
