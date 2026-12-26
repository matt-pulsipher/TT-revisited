#pragma once

#include "tt_race.h"
#include "tt/bike_hull.h"
#include "gt4r/sim/collide.h"
#include "gt4r/sim/ground.h"

#include <iosfwd>
#include <memory>

namespace tt {
gt4r::course::Runway read_road(gt3r::diff::Ee& e,gt3r::u32 c,gt3r::u32& point_base);
int contact_cases(const char* path);
struct CollisionCheck {
    using Ee=gt3r::diff::Ee;
    using u32=gt3r::u32;
    using F=gt3r::ee::F;
    void attach(Ee& e,Race race);
    bool report(std::ostream& out) const;
    gt3r::u64 bodies=0,compared=0,mismatches=0,walls=0,pairs=0,holds=0;
private:
    Race race{};
    motion::Hull hull{};
    u32 previous=0,pose=0;
    gt3r::u64 transforms=0,swept=0,crossings=0,impulses=0,downward=0;
    std::unique_ptr<gt4r::course::Runway> road;
    std::unique_ptr<gt4r::sim::RoadGround> ground;
    std::unique_ptr<gt4r::sim::collide::Walls> boundary;
    std::vector<gt4r::sim::collide::Body> predicted;
    std::vector<gt4r::sim::collide::Hit> hits;
    std::array<F,6> rumble{};
    u32 first=0,point_base=0,hit_count=0,effect_index=0;
    void begin(Ee& e,bool solo);
    void check(Ee& e,u32 a,u32 bits);
    void commit(Ee& e,u32 body);
};
} // namespace tt
