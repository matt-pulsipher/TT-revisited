// Run the held-note path through the TT EE driver's last register
// packet. Both paths use the same GT3R SPU2 model for the actual PCM.
#include "tt_course_audio.h"
#include "tt/race_audio.h"
#include "gt4r/audio/race_sound.h"
#include "../tests/tunnel_road.h"
#include "gt4r/audio/sound_driver.h"
#include "gt4r/audio/sound_library.h"
#include "vfs/vfs.h"
#include <algorithm>
#include <array>
#include <iostream>

namespace tt {
namespace {
using gt3r::u32;
using gt3r::VoiceMixer;
using gt3r::VoiceParams;
using gt3r::diff::Arg;
using gt3r::diff::Ee;
using gt4r::audio::SoundDriver;
using gt4r::audio::SoundParams;

// Read the final SPU2 writes, retaining any parameter that the EE has
// not marked dirty on this frame (4C8C20). One block of 24 per core.
struct Packet {
    VoiceParams params;
    u32 voice=0,slot=0,bank=0;
    bool key=false,release=false;
    unsigned writes=0;
    void read(Ee& e) {
        const u32 core=e.a(0)+(slot/24)*0x1d0;
        const u32 channel=slot%24,mask=1u<<channel;
        const u32 p=core+8+16*channel,bits=e.r16(p);
        if(bits&1)params.pitch=gt4r::sound::game_pitch_for_spu(e.r16(p+2));
        auto signed_level=[&](u32 at){const int v=e.r16(at)&0x7fff;return gt3r::s16(v>=0x4000?v-0x8000:v);};
        if(bits&2)params.vol_l=signed_level(p+4);
        if(bits&4)params.vol_r=signed_level(p+6);
        if(bits&8)params.start=e.r32(p+8)-e.r32(bank+4);
        if(bits&16)params.adsr1=e.r16(p+12);
        if(bits&32)params.adsr2=e.r16(p+14);
        params.reverb=(e.r32(core+0x1a4)&mask)!=0;
        key=(e.r32(core+0x1b4)&mask)!=0;
        release=(e.r32(core+0x1b8)&mask)!=0;
        ++writes;
    }
};
} // namespace

int check_sound_output(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume) {
    gt3r::Vfs vfs(&volume);
    gt4r::audio::SoundLibrary sounds(vfs);
    constexpr u32 frames=SoundDriver::kSamplesPerUpdate;
    unsigned sounds_on=0,silent=0,packets=0,wet=0,tails=0,differences=0;
    gt3r::u64 samples=0;
    Ee e;
    // Run one sound thread, no competing lock owner or hardware steals.
    for(u32 addr:{0x4a4930,0x4a4970,0x4f4348})
        e.hle(addr,[](Ee& cpu){cpu.set_v0(0);},"Sound lock");
    u32 stream_mode=0;
    e.hle(0x4f45d8,[&](Ee& cpu){
        if(cpu.a(0)!=0x773fc0 || cpu.a(1)!=9)throw gt3r::FormatError("Expected PBGM mode call");
        stream_mode=cpu.r32(0x774000);
        cpu.set_v0(0);
    },"PBGM RPC");
    e.hle(0x4c9448,[](Ee& cpu){cpu.set_v0(1);},"Playing voice");
    Packet pkt;
    e.hle(0x4c9470,[&](Ee& cpu){pkt.read(cpu);cpu.set_v0(0);},"Read EE sound transfer");
    for(const auto& fx:sounds.effects().entries)if(!fx.sequence) {
        const auto bank=sounds.effect_bank(fx.bank);
        if(!bank || (fx.bank!=1 && fx.bank!=3) || fx.key!=60)throw gt3r::FormatError("Unexpected sound entry "+fx.name);
        for(bool mono:{false,true}) {
            load_snapshot(e,ram);
            const auto manager=e.r32(race.conductor),root=e.r32(manager+0x84);
            // The first course channel points at the race bank. The
            // count and second race banks follow it, stride 0x18.
            const auto inst=e.r32(root+0xe224)+0x18*(fx.bank-1);
            if(!e.r32(inst+0x14))throw gt3r::FormatError("Expected loaded TT race banks");
            constexpr u32 send=0x81000;
            for(u32 i=0;i<0x24;i+=4)e.w32(send+i,0);
            e.w32(send,inst);
            e.w32(send+8,fx.index);
            e.w32(send+12,fx.key);
            e.w32(send+0x1c,0xffffffff);
            VoiceMixer actual,reference;
            for(auto* mix:{&actual,&reference}) {
                mix->set_volume_ramp(false);
                mix->set_reverb(4,0xfff,0xfff);
            }
            SoundDriver driver(actual);
            driver.set_mono(mono);
            stream_mode=2;
            e.call(0x42bd98,{Arg::integer(mono?0:1)});
            if(stream_mode!=u32(mono))throw gt3r::FormatError("TT stream mode differs");
            pkt={};
            pkt.bank=inst;
            pkt.params.data=bank->adpcm;
            gt3r::VoiceId id;
            u32 native=0;
            for(int tick=0;tick<30;++tick) {
                if(tick<10) {
                    SoundParams p;
                    p.priority=0x7ffffffe;
                    p.left=tick==6?-.375f:.75f;
                    p.right=tick==8?-.5f:.3125f;
                    p.pitch=tick==0?1.f:.625f+float(tick)*.075f;
                    p.pan=tick==0?64:tick*13;
                    e.call(0x42ddb8,{Arg::ptr(send),Arg::integer(p.priority),Arg::integer(0),Arg::integer(p.pan),
                                     Arg::flt(p.left),Arg::flt(p.right),Arg::flt(p.pitch)});
                    const u32 note=e.r32(send+0x18);
                    if(!note)throw gt3r::FormatError("No note for "+fx.name);
                    e.call(0x4c4818,{Arg::ptr(note)});
                    const auto voice=e.r32(note);
                    if(!tick) {
                        native=driver.note_on(bank,fx.index,p);
                        if(bool(native)!=bool(voice))throw gt3r::FormatError("Voice allocation differs for "+fx.name);
                        if(!voice){++silent;break;}
                        ++sounds_on;
                        pkt.voice=voice;
                        pkt.slot=(voice-e.r32(voice+8)-0xa8)/0xe8;
                        if(pkt.slot>=46)throw gt3r::FormatError("Invalid TT sound slot");
                    } else driver.set_note(native,p);
                    if(voice!=pkt.voice)throw gt3r::FormatError("Voice changed for "+fx.name);
                    const u32 state=e.r32(voice+8);
                    if(state!=0x59d4a8 || e.r32(state)!=u32(!mono))throw gt3r::FormatError("TT driver mode differs");
                    e.call(0x4c8b10,{Arg::ptr(state)});
                    ++packets;
                    if(pkt.writes!=unsigned(tick+1))throw gt3r::FormatError("Missing sound packet");
                    if(!tick) {
                        if(!pkt.key)throw gt3r::FormatError("Expected key on for "+fx.name);
                        const auto& tone=bank->program(fx.index)->tones[0];
                        if(pkt.params.start!=tone.address || pkt.params.adsr1!=tone.adsr1 || pkt.params.adsr2!=tone.adsr2 ||
                           pkt.params.reverb!=(tone.flags!=0))throw gt3r::FormatError("Voice setup differs for "+fx.name);
                        if(pkt.params.reverb)++wet;
                        id=reference.key_on(pkt.params);
                    } else {
                        reference.set_pitch(id,pkt.params.pitch);
                        reference.set_volume(id,pkt.params.vol_l,pkt.params.vol_r);
                    }
                } else if(tick==10) {
                    e.call(0x42df80,{Arg::ptr(send),Arg::integer(0)});
                    e.call(0x4c8b10,{Arg::ptr(e.r32(pkt.voice+8))});
                    if(!pkt.release || pkt.writes!=11)throw gt3r::FormatError("Missing release for "+fx.name);
                    ++packets;
                    driver.note_off(native);
                    reference.key_off(id);
                }
                driver.update();
                std::array<gt3r::s16,2*frames> got{},expected{};
                actual.mix(got.data(),frames);
                reference.mix(expected.data(),frames);
                samples+=got.size();
                if(got!=expected) {
                    if(++differences<=8) {
                        const auto pos=std::mismatch(got.begin(),got.end(),expected.begin()).first-got.begin();
                        std::cerr<<fx.name<<" mono="<<mono<<" tick="<<tick<<" sample="<<pos<<" "<<got[pos]
                                 <<" expected "<<expected[pos]<<" levels "<<pkt.params.vol_l<<","<<pkt.params.vol_r
                                 <<" pitch "<<VoiceMixer::hardware_pitch(pkt.params.pitch)<<'\n';
                    }
                }
                if(tick>=12 && std::any_of(expected.begin(),expected.end(),[](auto x){return x!=0;}))++tails;
            }
        }
    }
    std::cout<<"voices="<<sounds_on<<" empty="<<silent<<" wet="<<wet<<" packets="<<packets<<" samples="<<samples
             <<" tails="<<tails<<" differences="<<differences<<'\n';
    return differences || !tails || !packets?1:0;
}

// A full field's held sends plus the course. Force the two different
// capacity limits separately. Bank, program, note generation and record
// ownership are compared before and after the sound thread runs.
int check_sound_pool(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume) {
    using namespace gt4r;
    gt3r::Vfs vfs(&volume);
    audio::SoundLibrary lib(vfs);
    VoiceMixer mixer;
    SoundDriver driver(mixer);
    Ee e;
    load_snapshot(e,ram);
    constexpr u32 pool=0x59c0e0,stride=0x34;
    const u32 course=e.r32(e.r32(race.conductor)+0x84)+0xe224;
    for(unsigned i=0;i<48;++i)if(e.r32(pool+i*stride+0x14))
        throw gt3r::FormatError("Expected idle held notes");
    for(u32 addr:{0x4a4930,0x4a4970})e.hle(addr,[](Ee& cpu){cpu.set_v0(0);},"Sound lock");
    e.hle(0x4c9448,[](Ee& cpu){cpu.set_v0(1);},"Playing voice");
    e.hle(0x4c9470,[](Ee& cpu){cpu.set_v0(0);},"No hardware");
    // Reset the idle free list to its new-driver order (4C8AB0).
    // Leave the last two channels to streams. Hold every voice active
    // in both drivers to isolate priority and age from sample length.
    constexpr u32 state=0x59d4a8,first=state+0xa8;
    e.w32(state+0x2c28,first);
    for(unsigned i=0;i<46;++i)e.w32(first+0xe8*i+12,i<45?first+0xe8*(i+1):0);
    struct Send {u32 at,id=0;};
    std::vector<Send> sends;
    for(unsigned rider=0;rider<race.count;++rider) {
        const u32 b=race.entry(ram,rider)+0x48c0;
        for(u32 k:{0x280,0x2a0,0x410,0x430,0x450,0x470,0x490})sends.push_back({b+k});
        for(u32 i=0;i<4;++i)for(u32 j=0;j<11;++j)if(e.r8(0x794e60+j))
            sends.push_back({b+0x4d8+0x1a0*i+0x20*j});
    }
    for(u32 i=0;i<10;++i)sends.push_back({course+i*0x24});
    const u32 inst=e.r32(course);
    unsigned accepted=0,refused=0,retired=0,empty=0,preempted=0,checks=0,errors=0;
    unsigned allocations=0;
    auto compare=[&](const Send& send) {
        int expected=-1;
        if(const u32 p=e.r32(send.at+24);p && e.r32(p+24)==e.r32(send.at+28)) {
            expected=int((p-pool)/stride);
            if(expected<0 || expected>=48 || e.r32(p+0x14)!=3 || e.r32(p+4)!=e.r32(send.at))
                throw gt3r::FormatError("Bad record in live sound pool");
        }
        const int got=driver.race_record(send.id);
        ++checks;
        if(got!=expected && ++errors<8)
            std::cerr<<"check "<<checks<<" record "<<got<<" expected "<<expected<<"\n";
        return expected;
    };
    for(unsigned t=0;t<80;++t) {
        for(unsigned j=0;j<sends.size();++j) {
            const unsigned i=(t%2?sends.size()-1-j:j);
            auto& s=sends[i];
            if((t>1 && (t+i)%17==0) || t==79) {
                if(compare(s)>=0) {
                    e.call(0x42df80,{Arg::ptr(s.at),Arg::integer(0)});
                    driver.race_stop(s.id);
                    s.id=0;
                    ++retired;
                }
                continue;
            }
            SoundParams p;
            p.left=p.right=t<2?0:float((17*i+13*t)%16)*.0625f;
            p.priority=audio::level_priority(p.left);
            const auto bank=lib.effect_bank(1+(e.r32(s.at)-inst)/0x18);
            const int index=e.r32(s.at+8);
            if(!bank || e.r32(s.at+4) || e.r32(s.at+16))throw gt3r::FormatError("Expected a held note");
            const bool stale=s.id && driver.race_record(s.id)<0;
            e.call(0x42ddb8,{Arg::ptr(s.at),Arg::integer(p.priority),Arg::integer(0),Arg::integer(64),
                             Arg::flt(p.left),Arg::flt(p.right),Arg::flt(1)});
            s.id=driver.race_send(s.id,bank,index,p);
            if(compare(s)>=0)++accepted;else ++refused;
            preempted+=stale;
        }
        e.call(0x4c4e90,{});
        e.call(0x4c8b10,{Arg::ptr(0x59d4a8)});
        driver.update();
        for(const auto& s:sends)if(const int row=compare(s);row>=0) {
            int voice=-1;
            driver.race_record(s.id,&voice);
            const auto addr=e.r32(pool+stride*row);
            const int expected=addr?int((addr-first)/0xe8):-1;
            if(!addr)++empty;
            ++allocations;
            if(voice!=expected && ++errors<8)
                std::cerr<<"tick "<<t<<" row "<<row<<" voice "<<voice<<" expected "<<expected<<"\n";
        }
    }
    std::cout<<"senders="<<sends.size()<<" accepted="<<accepted<<" refused="<<refused
             <<" retired="<<retired<<" preempted="<<preempted<<" unvoiced="<<empty
             <<" comparisons="<<checks<<" voice_checks="<<allocations<<" differences="<<errors<<"\n";
    return errors || !accepted || !refused || !preempted || !empty?1:0;
}

// A clean race driver, no engines or music. Trial Mountain's real
// runway supplies all four surface types. Take both bikes through
// separate tunnels, then let the reverb and release envelopes decay.
int check_sound_scene(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume) {
    using namespace gt4r;
    gt3r::Vfs vfs(&volume);
    auto lib=std::make_shared<audio::SoundLibrary>(vfs);
    const auto [road,eye]=tt::test::TunnelRoad(volume);
    VoiceMixer actual,reference;
    for(auto* mix:{&actual,&reference}) {
        mix->set_volume_ramp(false);
        mix->set_reverb(4,0xfff,0xfff);
    }
    SoundDriver driver(actual);
    audio::RaceSound native(vfs,actual,driver,lib,tt::race::sound_tables());
    native.set_course({},road);
    Ee e;
    load_snapshot(e,ram);
    const auto scene=e.r32(e.r32(race.conductor)+0x84);
    const u32 first=scene+0xe224,state=0x59d4a8;
    for(u32 i=0;i<46;++i)if(e.r8(state+0xa8+i*0xe8+0x1a)&1)
        throw gt3r::FormatError("Expected an idle sound driver");
    for(u32 addr:{0x4a4930,0x4a4970})e.hle(addr,[](Ee& cpu){cpu.set_v0(0);},"Sound lock");
    e.hle(0x4c9448,[](Ee& cpu){cpu.set_v0(1);},"Playing loops");
    auto bank=lib->effect_bank(1);
    std::array<Packet,9> packets;
    std::array<gt3r::VoiceId,9> voices;
    e.hle(0x4c9470,[&](Ee& cpu) {
        for(auto& p:packets)p.read(cpu);
        cpu.set_v0(0);
    },"Loop packets");
    unsigned differences=0,split=0,starts=0,releases=0,tail=0;
    constexpr unsigned end=180,frames=SoundDriver::kSamplesPerUpdate;
    for(unsigned t=0;t<end+30;++t) {
        if(t<end) {
            const unsigned kind=std::array<unsigned,6>{0,1,2,3,1,0}[t/30];
            const bool dual=t>=60 && t<120;
            const unsigned other=t<90?1:2;
            if(dual)++split;
            if(dual)native.set_more_cameras({eye[other]});
            else native.set_more_cameras({});
            native.update(std::span<const audio::CarSoundState>{},eye[kind],0);
            // 34E970. Level and reverb production are compared separately
            // by race-level and ambience. Use those inputs at the send.
            for(u32 i=0;i<10;++i) {
                const unsigned channel=i==5 || i==6?1:i==7 || i==8?2:4;
                const float level=kind==channel || (dual && other==channel)?native.master():0;
                const bool left=i==5 || i==8;
                e.call(0x42ddb8,{Arg::ptr(first+i*0x24),Arg::integer(audio::level_priority(level)),Arg::integer(0),
                                  Arg::integer(64),Arg::flt(left?level:0),Arg::flt(left?0:level),Arg::flt(1)});
            }
            e.call(0x4c4e90,{});
            for(u32 i=0;i<packets.size();++i) {
                auto& p=packets[i];
                const u32 at=first+i*0x24,note=e.r32(at+24),voice=note?e.r32(note):0;
                if(!voice || (t && p.voice!=voice))throw gt3r::FormatError("Lost a TT course loop");
                p.bank=e.r32(at);
                p.params.data=bank->adpcm;
                p.voice=voice;
                p.slot=(voice-state-0xa8)/0xe8;
            }
            const auto depth=actual.reverb_depth();
            reference.set_reverb_depth(depth,depth);
        } else if(t==end) {
            native.stop();
            for(u32 i=0;i<10;++i)e.call(0x42df80,{Arg::ptr(first+i*0x24),Arg::integer(0)});
        }
        if(t<=end) {
            e.call(0x4c8b10,{Arg::ptr(state)});
            for(unsigned i=0;i<packets.size();++i) {
                const auto& p=packets[i];
                auto& id=voices[i];
                if(p.key) {++starts;id=reference.key_on(p.params);}
                else if(p.release) {++releases;reference.key_off(id);}
                else {
                    reference.set_volume(id,p.params.vol_l,p.params.vol_r);
                    reference.set_pitch(id,p.params.pitch);
                }
            }
        }
        driver.update();
        std::array<gt3r::s16,frames*2> expected{},got{};
        actual.mix(got.data(),frames);
        reference.mix(expected.data(),frames);
        if(got!=expected && ++differences<=5) {
            const auto i=std::mismatch(got.begin(),got.end(),expected.begin()).first-got.begin();
            std::cerr<<"Course frame "<<t<<" sample "<<i<<" "<<got[i]<<" expected "<<expected[i]<<"\n";
        }
        if(t>=end && std::any_of(expected.begin(),expected.end(),[](auto x){return x!=0;}))++tail;
    }
    std::cout<<"starts="<<starts<<" releases="<<releases<<" split="<<split<<" samples="<<(end+30)*frames*2
             <<" tails="<<tail<<" differences="<<differences<<'\n';
    return differences || !tail || starts!=9 || releases!=9?1:0;
}
} // namespace tt
