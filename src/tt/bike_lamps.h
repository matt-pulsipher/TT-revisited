#pragma once
#include "tt/bike_rig.h"
#include "gt4r/race/car_lamps.h"
#include <algorithm>
#include <cmath>

namespace tt {
struct BikeLamps {
    gt3r::race::CarLampSet body, fork;
    // 345FC8 uses the same three CAR4 lists as GT4R. +6C picks the
    // lamp's parent, independent of the fade flag and flashing pattern.
    static BikeLamps read(gt3r::ByteSpan file) {
        BikeLamps out;
        const auto info=gt3r::rd32(file,0x10);
        const auto defs=gt4r::race::read_car_lamps(file,info);
        for(unsigned i=0;i<defs.size();++i) {
            if(defs[i].empty())continue;
            const size_t base=gt3r::rd32(file,info+0x1c+8*i);
            for(size_t j=0;j<defs[i].size();++j) {
                const auto joint=gt3r::rd16(file,base+0x70*j+0x6c);
                auto& set=joint==1?out.fork:out.body;
                auto& list=i==0?set.head:i==1?set.tail:set.brake;
                auto rec=defs[i][j].rec;
                rec.exponent=std::min(32,rec.exponent);
                list.push_back(rec);
            }
        }
        return out;
    }
};
} // namespace tt
