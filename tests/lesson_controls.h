#pragma once

// A test rider for the ordinary License School path. Only send the
// same LX, Cross and Square samples available to a desktop player.
// No state from the guide is copied into the timed attempt.
#include "tt/race_session.h"
#include "tt/race_input.h"
#include "gt4r/input/player_controls.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string_view>

namespace tt::test {
struct LessonControls {
    std::string keys;
    unsigned time;
    int medal;
    int handover;
};

class LessonRider {
    struct Point {
        float distance,x,y,speed,roll,steering,direction;
    };
    std::vector<Point> path;
    std::ostringstream keys;
    int elapsed=0,changed=0,axis=0,gas=0,brake=0;
    input::DigitalSteering keyboard;

    void set(int& current,int value,float scale,const char* name) {
        if(current==value)return;
        if(elapsed>changed)keys<<"wait"<<elapsed-changed<<',';
        changed=elapsed;
        current=value;
        keys<<name<<'='<<std::setprecision(7)<<value/scale<<',';
    }

    motion::PadFrame input_frame(float stick,float pedal) {
        set(axis,int(std::lround(std::clamp(stick,-1.f,1.f)*4096)),4096,"steer");
        set(gas,int(std::lround(std::clamp(pedal,0.f,1.f)*255)),255,"gas");
        set(brake,int(std::lround(std::clamp(-pedal,0.f,1.f)*255)),255,"brake");
        gt3r::PadState pad{};
        pad.set_axis(gt3r::PadAxis::LX,axis/4096.f);
        if(gas || brake) {
            const auto button=unsigned(gas?gt3r::PadButton::Cross:gt3r::PadButton::Square);
            pad.buttons|=1u<<button;
            pad.pressure[button]=gas?gas:brake;
        }
        auto frame=gt4r::input::modern_input(pad,pad).frame;
        keyboard.apply(frame);
        ++elapsed;
        return frame;
    }

    static float direction(const motion::Fields& s) {
        return std::atan2(-s.get(0x564),s.get(0x568));
    }
    void learn(race::Session& game) {
        game.begin(true);
        for(int t=0;t<18000 && !game.done;++t) {
            const auto& s=game.field.bikes.front().state;
            path.push_back({game.entries.front().progress,s.get(0),s.get(4),s.get(0x55c),
                            s.get(0x58c),s.get(0x6a4),direction(s)});
            game.tick({});
        }
        if(!game.done || path.empty())throw gt3r::FormatError("Incomplete school guide");
        std::stable_sort(path.begin(),path.end(),[](const auto& a,const auto& b){return a.distance<b.distance;});
    }
    const Point& ahead(float at) const {
        const auto it=std::lower_bound(path.begin(),path.end(),at,
            [](const auto& p,float d){return p.distance<d;});
        return it==path.end()?path.back():*it;
    }

    // Test driving choices, in seconds and metres. The gear, bike,
    // judge and time limits are always taken from the event.
    struct Line {
        float look=.77f,margin=5,pace=1.016f,braking=13.2f,roll=.5f,gain=1,lead=0;
    };
    static Line line_for(std::string_view course,std::string_view key) {
        // The PAL tests use some different bikes and bronze targets. These
        // are the test rider's corner speeds and braking points only.
        if(key=="uklt20006" || key=="uklt30009")return {.74f,2,1.04f,13,.65f,1,.03f};
        if(key=="uklt40010")return {.74f,0,1.015f,13,.65f,1,.03f};
        if(key=="uklt20010" || key=="uklt30001" || key=="uklt30008" || key=="uklt40001")
            return {.77f,5,1.02f};
        if(key=="uklt30002")return {.77f,2,1.04f,20};
        if(key=="uklt40003")return {.77f,5,1.01f,20};
        if(key=="uklt40006")return {.70f,5,1.037f};
        if(course=="tt_suzuka")return {.74f,2,1,13,.65f,1,.03f};
        if(course=="tt_newyork")return {.914f,1,1.044f,13.073f,.579f,1.128f,-.014f};
        return {};
    }
    void follow(const race::Session& game,std::string_view key,const Line& line,float& stick,float& pedal) const {
        const auto& s=game.field.bikes.front().state;
        const float v=s.get(0x55c),h=s.get(0x590),station=game.entries.front().progress;
        const auto& here=ahead(station);
        const float dx=here.x-s.get(0),dy=here.y-s.get(4);
        const float error=dx*std::cos(h)+dy*std::sin(h);
        const float delta=direction(s)-here.direction;
        const float angle=std::atan2(std::sin(delta),std::cos(delta));
        auto blend=[station](float a,float b){return std::clamp(std::min(station-a,b-station)/40.f,0.f,1.f);};
        // Leave room at Mid-Field's edge and lift before the wall at Yosemite.
        const float side=key.ends_with("lt40006")?.5f*blend(1220,1500):key=="uklt20002"?-2.f*blend(60,240):0;
        const float trim=key.ends_with("lt20002")?1+(.845f-1)*blend(0,220):1;
        const float look=std::max(8.f,v*line.look);
        const float correction=2.f*(error+side+look*angle)*v*v/(look*look*9.81f);
        const float ratio=std::clamp(v/std::max(3.f,here.speed),.7f,1.15f);
        const float request=-ahead(station+line.lead*v).steering*(1+(ratio*ratio-1));
        stick=std::clamp(request+line.gain*correction+line.roll*(here.roll-s.get(0x58c)),-1.f,1.f);
        if(std::abs(stick)<.022f)stick=0;
        float limit=100;
        for(int k=0;k<130;k+=2) {
            const float speed=ahead(station+k+line.margin).speed*line.pace*trim;
            limit=std::min(limit,std::sqrt(speed*speed+line.braking*k));
        }
        pedal=v<limit-.4f?1:v>limit+1?-1:0;
    }

public:
    LessonControls ride(race::Session& game,const tour::Event& test) {
        if(!game.rules.exercise())learn(game);
        const auto line=line_for(test.data.course,test.data.label);
        game.begin();
        if(game.rules.standing)for(int t=race::start_hold_ticks(480);t>0;--t)game.hold({},t);
        float stick=0,pedal=0;
        int handover=0;
        for(int t=0;!game.done && t<21000;++t) {
            if(!game.entries.front().on_clock)++handover;
            else if((t-handover)%2==0) {
                if(game.rules.exercise()) {
                    const auto request=game.demonstrate();
                    pedal=(request.throttle-request.brake)/4096.f;
                    stick=-request.steer/4096.f;
                } else follow(game,test.data.label,line,stick,pedal);
            }
            const auto frame=input_frame(stick,pedal);
            game.tick(std::span(&frame,1));
        }
        const auto& rider=game.entries.front();
        if(!game.done || rider.failed || !rider.scored || !test.medal(game.result_time()))
            throw gt3r::FormatError(test.data.label+" missed at "+std::to_string(rider.progress)+" m "+
                                    rider.fault+" time "+std::to_string(game.result_time()));
        keys<<"wait"<<elapsed-changed<<",release";
        return {keys.str(),game.result_time(),test.medal(game.result_time()),handover};
    }
};
} // namespace tt::test

