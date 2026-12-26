#pragma once

#include "tt/race_session.h"
#include "gt4r/audio/race_sound.h"
#include "gt4r/race/drive_camera.h"

namespace gt4r::menu { struct GameState; }
namespace tt::game { struct RidePlan; }
namespace tt::tour { class Events; }
namespace tt::race {
std::shared_ptr<gt4r::audio::RacePlaylist> music_playlist(const gt4r::menu::GameState&,int position);
gt4r::audio::RaceMusic music_kind(const game::RidePlan&,const tour::Events&);
gt4r::audio::RaceSoundTables sound_tables();
// RNW4 material bits and flags to TT's per-course tire sound selection.
unsigned wheel_sounds(unsigned surfaces,unsigned flags);
// The shift gain is tracked for each bike, independent of the camera.
// Only the live camera target consumes a counted object's one-shot cue.
struct BikeSound {
    int fade=0,gear=1;
    gt4r::audio::CarSoundState step(motion::Machine& bike,const Entry& timing,bool hear_impacts,
                                     std::array<motion::F,3> depths={});
};
// One eye history per player. Supply only the sources heard from this
// view. A cut has no preceding eye with which to calculate Doppler.
struct Listener {
    gt4r::audio::CameraVelocity motion;
    gt4r::audio::SoundListener step(const gt4r::race::ViewPose& pose,int mode,float look,
        const gt4r::audio::CameraVelocity::View& key,bool cut,std::span<gt4r::audio::CarSoundState> sources);
};
} // namespace tt::race
