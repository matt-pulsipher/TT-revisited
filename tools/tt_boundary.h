#pragma once
#include "assets.h"
#include "tt_race.h"
#include "tt/ride_log.h"
#include "tt/race_session.h"
#include <iostream>
#include <set>

namespace ttcheck {
using gt3r::ByteSpan;
using gt3r::u32;
using gt3r::diff::Ee;
using std::string;

struct Boundary {
    Boundary(Ee& cpu,const tt::Race& layout,ByteSpan snapshot):ref(cpu),race(layout),ram(snapshot) {}
    Ee& ref;
    tt::Race race;
    ByteSpan ram;
    std::set<string> failed;
    unsigned step=0;
    void difference(const string& name,u32 slot,u32 offset,u32 actual,u32 expected) {
        if(actual==expected || !failed.emplace(name).second)return;
        std::cerr<<"step="<<step<<" slot="<<slot<<" "<<name<<"+0x"<<std::hex<<offset
                 <<" native=0x"<<actual<<" original=0x"<<expected<<std::dec<<'\n';
    }
};

int race_level(Boundary&,gt3r::Volume&);
int race_music(Boundary&,gt3r::Volume&);
int race_sound(Boundary&,tt::race::Session&,gt3r::Volume&);
int leaf_particles(Boundary&,gt3r::Volume&);
void battle_setup(gt3r::Bytes&,const tt::Race&,tt::game::RidePlan&,unsigned);
void battle_pads(Boundary&);
int battle_wear(Boundary&,tt::race::Session&);
int series_grid(Boundary&,const tt::tour::Events&);
int series_save(Boundary&,gt4r::db::SpecDb&,const tt::tour::Events&);
int movie_sound(Boundary&);
int menu_units(Boundary&,gt3r::Volume&);
int menu_garage(Boundary&,gt3r::Volume&);
int menu_catalog(Boundary&,gt3r::Volume&);
int menu_arcade(Boundary&,gt3r::Volume&);
int garage_tuning(Boundary&,gt4r::db::SpecDb&,const tt::tour::Events&);
int page_help(Boundary&,gt3r::Volume&);
int instrument_checks(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int camera_motion(Boundary&);
int ghost_display(Boundary&);
int replay_effects(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int bike_joints(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int wheel_turn(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int bike_wheels(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int bike_detail(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&);
int director_checks(Boundary&,gt3r::Volume&,gt4r::db::SpecDb&,bool start);
int menu_draws(Boundary&,gt3r::Volume&);
int menu_calendar(Boundary&,gt3r::Volume&);
int title_playback(Boundary&,gt3r::Volume&,const tt::tour::Events&);
int wheel_particles(Boundary&,tt::race::Session&,ByteSpan);
int spark_contacts(Boundary&,tt::race::Session&,gt3r::Volume&,const tt::game::RidePlan&);
} // namespace ttcheck
