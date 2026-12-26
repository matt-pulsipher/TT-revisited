// Compare TT's two output switches and all four PBGM voice volumes. Use
// the integer MIPS subset common to the EE and IOP for these leaf paths.
// No IOP scheduler or SPU hardware runs here.
#include "tt_course_audio.h"
#include "gt4r/audio/race_sound.h"
#include "gt4r/audio/stream_voices.h"
#include <zlib.h>
#include <array>
#include <fstream>
#include <iostream>

namespace tt {
int check_sound_stream(gt3r::ByteSpan ram,const char* path) {
    using namespace gt3r;
    using namespace gt3r::diff;
    using namespace gt4r::audio;
    Bytes data(2u<<20);
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    if(!in || in.tellg()!=std::streamoff(data.size()) ||
       !in.seekg(0).read(reinterpret_cast<char*>(data.data()),std::streamsize(data.size())))
        throw FormatError("Expected a 2 MiB iopMemory.bin from the same TT race");
    auto code=[&](u32 start,u32 end,u32 check){
        if(crc32(0,data.data()+start,end-start)!=check)
            throw FormatError("Expected TT US 1.00 PBGM and PDI sound modules at their race addresses");
    };
    code(0xa592c,0xa5a00,0x93630a68);
    code(0xa7160,0xa730c,0x2808b93d);
    code(0xaa5ac,0xaa67c,0x18f90fbd);
    code(0xaa9a8,0xaabc0,0xa703484f);
    code(0xacec4,0xaced4,0x4dd86ebc);
    code(0xad238,0xad25c,0x79e26986);

    Ee ee,iop;
    load_snapshot(ee,ram);
    iop.load_program(ByteSpan(data).subspan(0xa592c),0xa592c,0xad200,0,0,0);
    constexpr u32 server=0xad430,voices=0xad838,request=0x14000,driver=0x59d4a8;
    if(iop.r32(server)!=0x5042474d || iop.r32(server+4)!=0xaa9a8 ||
       iop.r32(server+0x214)!=server+0x1fc || iop.r32(server+0x218)!=0xa592c ||
       iop.r32(server+0x21c)!=voices || iop.r16(voices+0x40)!=0x2d || iop.r16(voices+0x44)!=0x2f)
        throw FormatError("Expected TT with a stereo music stream playing");
    // Preserve the playing stream. Command 4 drives its common gain.
    // The independent channel trims, multiplier and fade must be unity.
    for(u32 offset:{0x200,0x204,0x208,0x20c})
        if(iop.r32(server+offset)!=0x8000)throw FormatError("Expected a fully faded-in music stream");
    auto unlocked=[](Ee& c){c.set_v0(0);};
    for(u32 fn:{0x4a4930,0x4a4970,0x4f4348})ee.hle(fn,unlocked);
    for(u32 fn:{0xa88e4,0xa88ec,0xad100,0xad108})iop.hle(fn,unlocked);
    unsigned commands=0,writes=0,gains=0,differences=0;
    std::array<u32,4> volume{};
    constexpr std::array<u32,4> regs{0x2d,0x12d,0x2f,0x12f};
    iop.hle(0xa8858,[&](Ee& c){
        if(writes>=4 || c.a(0)!=regs[writes])throw FormatError("Unexpected stream parameter write");
        volume[writes++]=u32(c.a(1));
        c.set_v0(0);
    },"Capture SPU2 volume");
    // Dispatch the actual RPC, intercept the queued work item, and run
    // its worker immediately after the RPC returns.
    u32 worker=0;
    iop.hle(0xaa704,[&](Ee& c){worker=u32(c.a(0));c.set_v0(0);},"PBGM work queue");
    ee.hle(0x4f45d8,[&](Ee& c){
        const auto command=u32(c.a(1));
        if(c.a(0)!=0x773fc0 || (command!=9 && command!=4))throw FormatError("Unexpected PBGM command");
        ++commands;
        iop.w32(request,c.r32(0x774000));
        worker=~0u;
        iop.call(iop.r32(server+4),{Arg::integer(command),Arg::ptr(request)});
        if(worker!=(command==9?0u:1u))throw FormatError("Unexpected PBGM worker");
        writes=0;
        iop.call(worker?0xaa5ac:0xaa634,{Arg::integer(iop.r32(server+0x16c+4*worker))});
        if(writes!=4)throw FormatError("Missing SPU2 parameter write");
        c.set_v0(0);
    },"Deliver PBGM command");
    const std::array<std::string,3> names{"MONOPHONIC","STEREO","PROLOGIC2"};
    for(int mode:{-1,0,1,2,3}) {
        const u32 before=ee.r32(driver);
        const auto sent=commands;
        ee.call(0x42bd98,{Arg::integer(mode)});
        if(mode<0 || mode>2) {
            if(commands!=sent || ee.r32(driver)!=before)++differences;
            continue;
        }
        const auto selected=race_sound_options({{"sound_type",names[mode]}}).mode;
        const bool mono=selected==OutputMode::Mono;
        if(ee.r32(driver)!=u32(selected) || commands!=sent+1 || worker!=0 || iop.r8(server+0x210)!=mono)
            ++differences;
        for(int raw=0;raw<=32768;++raw) {
            const float level=float(raw)/32768.f;
            ee.call(0x4b5d80,{Arg::flt(level)});
            if(worker!=1 || iop.r32(server+0x170)!=u32(raw))throw FormatError("PBGM gain request differs");
            ++gains;
            for(int v=0;v<2;++v)for(int s=0;s<2;++s) {
                const auto value=StreamVoices::speaker_level(StreamVoices::voice_level(level),v,s,mono);
                if(volume[2*v+s]!=u32(value) && ++differences<=8)
                    std::cerr<<"mode="<<mode<<" gain="<<raw<<" voice="<<v<<" speaker="<<s
                             <<" TT="<<volume[2*v+s]<<" native="<<value<<'\n';
            }
        }
    }
    std::cout<<"commands="<<commands<<" gains="<<gains<<" registers="<<4*gains<<" differences="<<differences<<'\n';
    return differences!=0;
}
} // namespace tt
