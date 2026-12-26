#pragma once
#include "gt4r/race/gadget_bodies.h"
#include "gt4r/sim/collide.h"
#include "gt4r/sim/ground.h"

namespace tt::race {
// Keep the GDGT kinds, placements and render records shared with GT4R.
// TT's judge and engine sound need the individual impacts at the end of
// the conductor step. Use the same collision bodies as the bike solver.
class CourseObjects final : public gt4r::race::GadgetBodies {
public:
    using Ground=gt4r::sim::RoadGround;
    using Gadgets=gt4r::race::Gadgets;
    using Walls=gt4r::sim::collide::Walls;
    using Bike=gt4r::sim::collide::Body;
    using Planes=std::array<std::array<gt3r::ee::F,4>,5>;
    struct Hit {unsigned slot,placement;gt3r::ee::F impulse;};
    const std::vector<Hit>& hits() const {return reports_;}
    static Planes planes(const Bike& bike);
    void reset(const Gadgets& objects,const Ground& ground);
    void step(const Gadgets& objects,const Ground& ground,const Walls& walls,std::span<const Bike* const> bikes);
    int road_hint(size_t i) const {return hints_.at(i);}
private:
    std::vector<int> hints_;
    std::vector<Hit> reports_;
};
} // namespace tt::race

