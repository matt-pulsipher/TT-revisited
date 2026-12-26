#pragma once

#include "tt/assets.h"
#include "gt4r/audio/race_sound.h"
#include "gt4r/formats/course/course_file.h"
#include "gt4r/sim/ground.h"
#include <array>
#include <memory>

namespace tt::test {
// Keep a real triangle for each combination of the two tunnel bits.
// Both the offline game test and EE comparison use these same cameras.
struct TunnelRoad {
    std::shared_ptr<gt4r::course::Runway> road;
    std::array<gt4r::audio::SoundListener,4> eye{};

    explicit TunnelRoad(const gt3r::Volume& volume) {
        using namespace gt4r;
        const auto bytes=tt::require(volume,"crs/tt_trialmt");
        const auto file=course::CourseFile::parse(bytes);
        road=std::make_shared<course::Runway>(course::Runway::parse(file.section(bytes,course::kSlotRunway)));
        const sim::RoadGround surface(*road);
        std::array<bool,4> found{};
        for(const auto& tri:road->triangles) {
            const unsigned type=(tri.kind&24)>>3;
            if(found[type])continue;
            auto& point=eye[type].position;
            point={0,1,0};
            for(auto i:tri.v) {
                const auto& v=road->vertices.at(i).pos;
                point.x+=v.x/3;point.y+=v.y/3;point.z+=v.z/3;
            }
            sim::GroundHit hit;
            found[type]=surface.cast_down(point,hit) && (hit.flags&24)==type*8;
        }
        for(bool hit:found)if(!hit)throw gt3r::FormatError("Missing Trial Mountain tunnel");
    }
};
} // namespace tt::test
