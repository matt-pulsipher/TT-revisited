#pragma once

#include "base/ee_float.h"

namespace tt::menu_draw {

// ToolTipFace. TT 1FA340 / 1FA4A8 / 1FA510, Online 3C16F8 / 3C1860 / 3C18C8.
// Each menu tick moves the target, then applies two independent followers.
// The face remains clipped while the line is coming up through its bottom.
struct PageHelp {
    using F=gt3r::ee::F;
    int mode=1, state=0, wait=0;
    bool half_rate=false, fits=false;
    F width,height,text_size,cell,rate;
    F target_x,target_y,shown_x,shown_y;

    float x() const {return shown_x.host();}
    float y() const {return shown_y.host();}

    void start(float text_width,float w,float h,F font_cell,int action=1,
               bool half=false,int language=1) {
        width=F(w);
        height=F(h);
        text_size=F(text_width);
        mode=action;
        half_rate=half;
        // 45F008 takes the double-byte advance, even on a Latin page.
        cell=font_cell>F{}?font_cell:F(8);
        rate=F(language==0?10:language==8?6:language==9||language==10?5:12.5f);
        fits=text_size<=width*F::raw(0x3f733333);
        reset(mode==0?F::raw(0x3e4ccccc):F{});
        step(false); // State 0 also executes state 1 on the first call.
    }

    void step(bool hold) {
        // 1FAA78 only stops a settled line. It skips both filters as well.
        const F error=target_y-shown_y;
        if(hold && state>=4 && error>F::raw(0xbdcccccc) && error<F::raw(0x3dcccccc))return;
        switch(state) {
        case 1:
        case 5:
            if(--wait<0)++state;
            break;
        case 2:
            if(target_y>F{})target_y-=rise();
            if(target_y<=F{}) {
                target_y=F{};
                if(fits)state=100;
                else {
                    wait=pictures(width*F::raw(0x3ecccccc)/cell/rate);
                    state=3;
                }
            }
            break;
        case 3:
            if(--wait<0)state=mode==2?4:10;
            break;
        case 4:
            target_x-=half_rate?delta(cell*rate)*F(0.5f):delta(cell*rate);
            if(target_x<-(text_size-width)) {
                wait=pictures(width*F(0.75f)/cell/rate);
                state=5;
            }
            break;
        case 6:
            if(target_y<height)target_y+=rise();
            if(target_y>=height)reset(F(1));
            break;
        case 10:
            target_x-=delta(cell*rate);
            if(target_x< -text_size) {
                wait=pictures(F(1));
                state=11;
            }
            break;
        case 11:
            if(--wait<0)reset(F(1));
            break;
        }
        shown_x+=(target_x-shown_x)*F::raw(0x3dcccccc);
        shown_y+=(target_y-shown_y)*F::raw(0x3e999999);
    }
private:
    F delta(F speed) const {return (half_rate?speed+speed:speed)/F(60);}
    F rise() const {return delta(F(mode==0?128:10000));}
    int pictures(F seconds) const {
        return gt3r::ee::to_int((half_rate?seconds*F(0.5f):seconds)*F(60));
    }
    void reset(F pause) {
        target_x=shown_x=fits?(width-text_size)*F(0.5f):width*F::raw(0x3d4ccccc);
        target_y=shown_y=height;
        wait=pictures(pause);
        state=1;
    }
};

} // namespace tt::menu_draw

