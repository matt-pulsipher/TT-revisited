#pragma once
#include "gt4r/menu/photo_natives.h"

namespace tt {
// The preview retains the upright RGB pixels even after card compression.
// Both the card icon and a separate USB encode use that same source.
inline gt3r::Bytes photo_rgb(const gt4r::menu::PhotoPicture& p) {
    if(p.width<=0 || p.height<=0 || size_t(p.width)*size_t(p.height)!=p.rgba.size())
        return {};
    gt3r::Bytes rgb(3*p.rgba.size());
    for(size_t i=0;i<p.rgba.size();++i)
        for(unsigned k=0;k<3;++k)rgb[3*i+k]=gt3r::u8(p.rgba[i]>>(8*k));
    return rgb;
}
} // namespace tt
