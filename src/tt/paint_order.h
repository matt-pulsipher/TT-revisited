#pragma once

#include "base/ee_math.h"

namespace tt {

// MCarGarage.sortByColor. The menu's swatch is brightened for
// display. Sorting starts from the original variation bytes instead.
inline gt3r::ee::F paint_order(int red,int green,int blue,bool bit26,bool bit56) {
    using namespace gt3r::ee;
    // 4AFB90 -> 4AFA40. Use the program's rounded channels, including
    // the comparison at quarter saturation.
    const auto channel=[](int v){return int_to_f(v)/F(255.f);};
    const F r=channel(red),g=channel(green),b=channel(blue);
    const F value=max(r,max(g,b)),span=value-min(r,min(g,b));
    const F zero=F::raw(0),one=F(1.f),turn=F(360.f);
    const F saturation=value==zero?zero:span/value;
    F order;
    if(saturation<F(.25f)) {
        order=(one-value)*F(152.f);
    } else {
        F hue;
        if(r==value)hue=(g-b)/span;
        else if(g==value)hue=(b-r)/span+F(2.f);
        else hue=(r-g)/span+F(4.f);
        hue*=F(60.f);
        if(hue<zero)hue+=turn;
        // 405110 wraps only above 360, so pure blue stays at the end.
        hue+=F(120.f);
        if(turn<hue)hue-=turn;
        order=hue+F(152.f);
    }
    // 4051B0 offsets one group of flagged paints by a full range.
    return order*F::raw(0x3b000000)+(bit56 && !bit26?one:zero);
}

} // namespace tt

