#pragma once
#include "tt_boundary.h"

namespace ttcheck {
// Stable EE addresses let the check identify individual placements even
// after the scene unlinks a spent board or a cone that left the runway.
class ObjectCheck {
    Boundary& check;
    u32 head;
    std::vector<u32> entries;
public:
    unsigned long long states=0;
    explicit ObjectCheck(Boundary& state,u32 list);
    struct Report {u32 bike,part,object,impulse;};
    static Report report(Ee& cpu);
    void compare(const tt::race::CourseObjects& native,std::span<const Report> calls={});
};
int object_layouts(Ee&,const gt3r::Volume&);
int object_impacts(Boundary&,tt::race::Session&,const gt4r::race::Gadgets&,u32 list,u32 course);
} // namespace ttcheck

