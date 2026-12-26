#include "tt_boundary.h"
#include "tt/ride_options.h"
#include "tt/race_input.h"
#include <algorithm>
#include <array>

namespace ttcheck {
using gt3r::diff::Arg;
using gt3r::FormatError;

// Feed menu selections to both entry builders. The original receives
// the system words, the port receives the choices from the launcher.
// Keep the two bikes already loaded in the Battle scene.
void battle_setup(gt3r::Bytes& ram,const tt::Race& race,tt::game::RidePlan& plan,unsigned index) {
    if(!plan.split() || race.count!=2 || index>=3)throw FormatError("Expected US two-player grid");
    const int distance=std::array{0,150,-250}[index];
    const int boost=int(index);
    const int damage=2-boost;
    const int laps=2+boost;

    gt4r::menu::GameState game;
    game.options["split_handicap"]=distance;
    game.options["split_boost_level"]=boost;
    game.options["split_tire_damage"]=damage;
    game.options["split_race_laps"]=laps;
    game.options["strict_judgment"]=int(index==1);

    Ee e;
    tt::load_snapshot(e,ram);
    const auto m=e.r32(race.conductor),scene=e.r32(m+0x84),user=e.r32(0x5857dc),sys=user+0x680;
    if(!user || user>ram.size()-0x2900 || !scene || e.r32(scene+0x6c)!=m)
        throw FormatError("Missing split battle options");
    e.w32(sys+0x1104,laps);
    e.w32(sys+0x1108,damage);
    e.w32(sys+0x110c,u32(distance));
    e.w32(sys+0x1110,boost);
    e.w32(sys+0x10fc,index==1);
    std::array<bool,2> manual{};
    for(unsigned i=0;i<2;++i) {
        const unsigned mode=(index+i)%3;
        const unsigned steering=(index+2-i)%3;
        const bool active=i==(index&1);
        manual[i]=index==i;
        const string suffix=i?"_2p":"_1p";
        game.options["professional_control"+suffix]=std::array{"NORMAL","SEMIPRO","PRO"}[mode];
        game.options["steering_assist"+suffix]=std::array{"AMATEUR","PROFESSIONAL","SIMULATION"}[steering];
        game.options["active_steering"+suffix]=int(active);
        // 5FA1D8 indexes Professional before Semi-Pro. D4 is the
        // transmission bit, separate from the order of the menu tiles.
        e.w32(sys+0x10dc+i*4,std::array{0,2,1}[mode]);
        e.w32(sys+0x1134+i*4,steering);
        e.w32(sys+0x113c+i*4,active);
        const u32 choice=user+0xe0+i*0xf0;
        e.w32(choice+0xd4,manual[i]);
        e.w32(choice+0xdc,1);
        e.w32(choice+0xe0,1);
    }
    tt::game::battle_options(plan,game,manual[0],manual[1]);
    tt::game::rider_options(plan,game);

    // Enter the system-option loop after screen and course selection.
    // Retain its two descriptors across calls into the entry writer.
    constexpr u32 scratch=0x78000;
    e.probe(0x10a49c,[&](Ee& cpu) {
        cpu.set32(18,sys);
        cpu.set32(22,0xffffffff);
        cpu.pc=0x10a500;
        cpu.npc=cpu.pc+4;
    });
    e.probe(0x10a5c4,[&](Ee& cpu) {
        cpu.write_bytes(scratch,gt3r::ByteSpan(cpu.host_ptr(cpu.g32(29),0x480),0x480));
        // Supply the existing scene and manager in place of allocation.
        cpu.set32(16,scene);
        cpu.set32(17,m);
        cpu.pc=0x10a5e8;
        cpu.npc=cpu.pc+4;
    });
    e.probe(0x10a680,[](Ee& cpu){cpu.pc=0x10a75c;cpu.npc=cpu.pc+4;});
    e.hle(0x10c6f8,[](Ee& cpu){cpu.set_v0(0);},"Keep the loaded outfits");
    e.call(0x10a458,{});
    e.call(0x3755c8,{Arg::ptr(scratch)});
    if(e.r32(scratch+12)!=u32(plan.laps) || e.r32(scratch+20)!=u32(plan.tire_damage) ||
       e.r32(scratch+24)!=u32(plan.handicap) || e.r32(scratch+28)!=u32(plan.boost))
        throw FormatError("Battle rules differ");
    e.read_bytes(scratch+12,ram.data()+m+12,20);
    gt3r::wr32(ram,m,e.r32(scratch+12));
    for(u32 i=0;i<2;++i) {
        const auto entry=race.entry(ram,i);
        // 33E858 normally runs during construction, before 10A668
        // assigns race numbers. Retain the later writes to the loaded
        // equipment and copy only the five fields from the descriptor.
        if(!e.r8(scratch+0x138+0x198*i+0x166) || e.r8(entry+0x117e)!=plan.strict_judgment ||
           e.r8(entry+0x1141)!=plan.plates[i])throw FormatError("Battle entry setup differs");
        e.read_bytes(entry+0x1176,ram.data()+entry+0x1176,10);
        ram[entry+0x1141]=e.r8(entry+0x1141);
        e.call(0x33e858,{Arg::ptr(scratch),Arg::ptr(entry)});
        e.read_bytes(entry+0x1170,ram.data()+entry+0x1170,5);
    }
}

// Press the two controllers independently through the whole countdown,
// then use rear braking and tuck with partial pressure on the other axes.
void battle_pads(Boundary& check) {
    for(u32 i=0;i<2;++i) {
        tt::input::PadSample raw;
        const auto tick=check.step;
        auto press=[&](unsigned bit,unsigned axis,gt3r::u8 amount) {
            raw.buttons|=1u<<bit;
            raw.axes[axis]=amount;
        };
        if(tick<755+i*65)press(14,10,i?192:255);
        else press(15,11,i?235:143);
        if(tick>680 && tick<850)press(9,15,168);
        if((tick/90+i)%2)press(8,14,255);
        if(tick==738+i*30)press(11,13,255);
        if(tick>650)raw.axes[2]=i?143:110;
        const auto pad=tt::input::read_pad(tt::input::calibrate(raw),{},0).frame;
        std::array<gt3r::u8,32> packet{};
        pad.to_bytes(packet.data());
        auto& e=check.ref;
        e.write_bytes(e.r32(check.race.bike(i)+12)+0x150,packet);
    }
}
} // namespace ttcheck
