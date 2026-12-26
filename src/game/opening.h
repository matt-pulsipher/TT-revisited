#pragma once
#include "game/catalog.h"
#include "tt/race_session.h"
#include "gt4r/race/start_camera.h"
#include "gt4r/race/race_flow.h"
#include "gt4r/race/course_scene.h"
#include <array>

namespace tt::game {

// RACE +40/+41 and CameraSys::CameraPathanim (326690, 326978).
// The two sequences have distinct clips. Replays keep the camera
// for a second beyond the countdown. A live run dissolves to the rider
// during the last second before release.
struct Opening {
    gt4r::race::CameraMotion live, mirrored, replay;
    std::array<gt4r::race::StartCamera,2> cameras{},initial{};
    int views=0;
    gt4r::race::StartType type=gt4r::race::StartType::Rolling;
    int total=0;        // pre-release controller samples
    int camera_ticks=0; // 326690 receives the full clock before the first decrement
    int dissolve=0;
    bool snapshot[2]{};

    void load(const gt4r::race::CourseScene& track);
    void begin(const Ride& ride,const tour::Events& events,const tt::race::Session& race);
    void step();
    bool pose(gt4r::race::ViewPose& out,int player) const;
    void draw(gt3r::render::DrawOptions& options,int player);
    void skip();
    void seek(unsigned frame);
};
} // namespace tt::game
