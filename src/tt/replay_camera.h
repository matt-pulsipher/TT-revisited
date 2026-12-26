#pragma once
#include "gt4r/race/dive_camera.h"
#include "gt4r/race/replay_view.h"
#include "tt/bike_sample.h"
#include "vfs/vfs.h"

namespace gt4r::sim::ai {class CourseLines;}

namespace tt::replay {
gt4r::race::ReplayView::Events step_view(gt4r::race::ReplayView&,const gt4r::race::ReplayPad&,bool skip_display);

// Inputs to GT4R's music-driven director. The scene and the audio use
// their own clocks when the viewer changes playback speed.
gt4r::race::DiveDirector::Tables camera_tables();
gt4r::race::MusicMarkers music_markers(gt3r::Vfs&,const std::string& track);

// 32B590. Center and tangent reference for a fixed camera alongside the course.
bool roadside(const gt4r::sim::ai::CourseLines&,motion::BikeSample,float length,float draw,
              gt3r::render::Vec3& at,gt3r::render::Vec3& before);

struct Music {
    std::string track;
    gt4r::race::MusicMarkers markers;
    float before=0,now=0;
    void advance(gt3r::Vfs&,const std::string& playing,float seconds);
    bool tick(gt4r::race::DiveClock&) const;
};
} // namespace tt::replay
