#pragma once

#include "tt/rider_targets.h"
#include <cstdint>

namespace tt {

// J+20/24 and J+2B8/2BC, one pair per foot. Phase 1 marks support.
// When a foot moves back to the peg, it first holds its previous
// location (2) and then swings out to clear the bike (3).
struct FootReturn {
    enum Phase : unsigned { Peg, Support, Hold, Swing, Extended, Returning };
    unsigned phase=Peg;
    posture::F time{};
    bool swung=false; // sp+A38 also changes on the tick the swing ends
    static bool peg(unsigned side,posture::F speed,posture::F shift,posture::F rear);
    static bool steep(posture::F bank,posture::F road_bank);
    unsigned advance(bool on_peg,bool steep,std::uint32_t& seed);
};

// Dirt form only (3B50B0, 3B66AC, 3B8934). The lean timer belongs
// to the rider. The two boots have separate reach corrections.
struct DirtFeet {
    using F=posture::F;
    using V3=posture::V3;
    struct Leg {
        V3 tip{},direction{}; // previous foot end and thigh direction
        F thigh{},shank{},reach{};
    };
    std::array<Leg,2> leg{};
    F duration{}; // J+2D4
    struct Ground {
        V3 origin,seat,angles,normal;
        posture::Quat previous_inverse;
        F offset,bank;
    };
    struct Contact {
        V3 target{};
        bool edge=false;
    };
    void observe(const posture::Skeleton& previous);
    static F bank(F roll,posture::Quat rotation,V3 normal);
    static V3 extension(unsigned i,F thigh,F peg_x,F lean);
    Contact plant(unsigned i,V3 peg,V3 base,const Ground& g);
    void advance(unsigned i,FootReturn&,V3 angles,F bank,bool tuck,bool steep,bool braking,bool edge);
    bool heel(unsigned i,V3 normal,F offset,F& angle,F& velocity) const;
};

} // namespace tt
