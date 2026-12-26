#include "tt/replay_camera.h"
#include "gt4r/sim/ai/course_lines.h"
#include "gt4r/formats/sound/sound_index.h"
#include "base/log.h"
#include <cmath>

namespace tt::replay {
namespace rr=gt4r::race;

rr::ReplayView::Events step_view(rr::ReplayView& view,const rr::ReplayPad& pad,bool skip_display) {
    auto changes=view.step(pad);
    // 31D0FC and 31D128 (Online 2389C0). Mode 4 and the title's
    // M+F0 flag both skip Display when cycling styles after Dive.
    if(skip_display && view.style()==rr::ReplayStyle::Display)view.begin(rr::ReplayStyle::Plain);
    return changes;
}

bool roadside(const gt4r::sim::ai::CourseLines& lines,motion::BikeSample bike,float length,float draw,
              gt3r::render::Vec3& at,gt3r::render::Vec3& before) {
    using motion::F;
    const int k=lines.resolve(6);
    if(k<0)return false;
    const F seconds=F(length)*(F(draw)*F::raw(0x3eb33333)+F(.5f));
    const F now=bike.station(F{});
    const F station=now+((now-bike.station(F(1.f)))*seconds)*F(60.f);
    // 2F0858 uses the line's stored height. The later ground query is
    // for the displaced eye. The two stations are one metre apart.
    auto point=[&](F distance,gt3r::render::Vec3& p) {
        F x,y,h;
        if(!lines.place(k,0,distance,x,y,h))return false;
        p={x.host(),h.host(),(-y).host()};
        return true;
    };
    return point(station,at) && point(station-F(1.f),before);
}

rr::DiveDirector::Tables camera_tables() {
    rr::DiveDirector::Tables t;
    // 31F150 → 31F108. Each draw consumes the shares from the left.
    // The overrun in the last occupied column absorbs the remainder.
    t.ways={{
        {.07f,.07f,.09f,.04f,.04f,.03f,.05f,.04f,1.57f},
        {.06f,.05f,.11f,.04f,.02f,0,.03f,.04f,1.65f},
        {.22f,.22f,.22f,.22f,0,0,0,1.12f,2.f}
    }};
    // 3AB948 selects one of 21 tints or 12 strong hues. GT4R expects
    // red, green, blue, black level, white level, then saturation.
    using Color=std::array<float,6>;
    for(const auto& rgb:std::array<std::array<float,3>,5>{{
            {1.36f,.94f,.70f},{1.20f,.90f,.90f},{1,.90f,1.10f},
            {.80f,1.04f,1.16f},{.90f,.94f,1.16f}}})
        t.tints.push_back({rgb[0],rgb[1],rgb[2],.03f,.90f,1});
    for(int i=0;i<5;++i) {
        const auto rgb=t.tints[i];
        t.tints.push_back({rgb[0],rgb[1],rgb[2],0,.60f,1});
    }
    for(int i=0;i<5;++i) {
        Color tint=t.tints[i];
        for(int j=0;j<3;++j)tint[j]=std::round(tint[j]*90)/100;
        tint[4]=1;
        t.tints.push_back(tint);
    }
    t.tints.insert(t.tints.end(),{
        {.8f,.65f,.55f,-.1f,1,.1f},{1,1,1,0,.7f,.7f},{1,1,1,0,.85f,0},
        {1,1,1,0,.5f,1},{1,1,1,.03f,.5f,.7f},{1,1,1,.05f,.5f,.5f}
    });
    t.hues={
        {1.3f,.4f,.3f,0,1,1},{1,.6f,.35f,0,1,1},{.3f,.64f,1,0,1,1},{.35f,.44f,1.4f,0,1,1},
        {.9f,.4f,.3f,0,.5f,1},{.7f,.45f,.45f,0,.5f,1},{.45f,.45f,.7f,0,.5f,1},{.35f,.4f,.9f,0,.5f,1},
        {1.1f,.4f,.3f,.05f,.3f,.5f},{.9f,.45f,.45f,.05f,.3f,.5f},
        {.45f,.45f,.9f,.05f,.3f,.5f},{.35f,.4f,1.1f,.05f,.3f,.5f}
    };
    return t;
}

rr::MusicMarkers music_markers(gt3r::Vfs& vfs,const std::string& track) {
    rr::MusicMarkers m;
    const auto dot=track.rfind('.');
    if(dot==std::string::npos)return m;
    const auto file=vfs.read(track.substr(0,dot)+".adm");
    if(!file)return m;
    try {
        const auto timing=gt4r::sound::parse_markers(*file);
        if(!timing.rate || !timing.length)return m;
        m.length=float(timing.length)/timing.rate;
        for(auto at:timing.tracks[0])m.at.push_back(float(at)/timing.rate);
    }catch(const std::exception& e) {
        LOG_WARN("TT replay markers %s: %s",track.c_str(),e.what());
    }
    return m;
}
void Music::advance(gt3r::Vfs& vfs,const std::string& playing,float seconds) {
    if(track!=playing) {
        track=playing;
        markers=music_markers(vfs,playing);
        now=0;
    }
    before=now;
    now+=seconds;
    if(markers.length>0 && now>=markers.length)now=std::fmod(now,markers.length);
}
bool Music::tick(rr::DiveClock& clock) const {
    return clock.step(markers.next(now),markers.passed(before,now));
}
} // namespace tt::replay
