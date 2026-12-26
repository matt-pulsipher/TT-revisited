#include "tt_race.h"

#include <algorithm>
#include <stdexcept>

namespace tt {
using namespace gt3r;

const char* Race::mode() const {
    switch (table) {
    case 0x5c92a0: return "SinglePlayer";
    case battle: return "Battle2P";
    case 0x5d61b8: return "FreePractice";
    case free_run: return "FreeRun";
    case 0x5d6548: return "License";
    case 0x5d6710: return "MachineTest";
    case 0x5d68d8: return "Mission";
    case Race::challenge: return "TTChallenge";
    case 0x5d6c68: return "Training";
    default: return nullptr;
    }
}

u32 Race::entry(ByteSpan ram, u32 i) const {
    if (i >= count) throw std::runtime_error("TT entry out of range");
    const auto ptr = [&](u32 base, u32 offset, u32 need) {
        if (base > ram.size() || offset + 4 > ram.size() - base) throw std::runtime_error("Missing TT race record");
        const u32 p = rd32(ram, base + offset);
        if ((p & 3) || p < 0x100000 || p > ram.size() || need > ram.size() - p)
            throw std::runtime_error("Invalid TT entry pointer");
        return p;
    };
    const u32 entries = ptr(ptr(ptr(conductor, 0, 0x64), 0x60, 12), 8, 4*count);
    return ptr(entries, 4*i, 0x4844);
}

u32 Race::controller(ByteSpan ram,bool watching,u32 slot) const {
    if(slot>=count || (slot && (slot!=1 || table!=battle)))throw FormatError("Missing input slot");
    const u32 d=rd32(ram,bike(slot)+0xc);
    // 3EB278 checks +1CC first. In playback 3EB380 also checks
    // +1D0 before it reads even the first packet at +DC. Ghosts can
    // be inhibited, but a player's recorded input must advance.
    if(d<0x100000 || d%4 || d>ram.size()-0x1d4 || rd32(ram,d+0xd0)!=0x5d7378 ||
       rd32(ram,d+0x1c8)>u32(watching) || !rd32(ram,d+0x1cc) ||
       (rd32(ram,d+0x1c8) && rd32(ram,d+0x1d0)))
        throw FormatError("Need slot "+std::to_string(slot)+" on a live RaceInput");
    return d;
}

ByteSpan Race::playback_buffer(ByteSpan ram,u32 slot) const {
    const auto d=controller(ram,true,slot),r=d+0xdc,base=rd32(ram,r+0x48),capacity=rd32(ram,r+0x4c);
    if(!rd32(ram,d+0x1c8) || base<0x100000 || base>ram.size() || capacity>ram.size()-base ||
       capacity<8 || rd32(ram,r)!=base+8) throw FormatError("Expected TT replay playback");
    if(slot) {
        const auto first=playback_buffer(ram);
        const size_t offset=size_t(first.data()-ram.data());
        if(base<offset+first.size() && offset<base+capacity)
            throw FormatError("Battle recording buffers overlap");
    }
    return ram.subspan(base,capacity);
}

Race Race::recording_field(ByteSpan ram,u32* best_start) const {
    if(best_start)*best_start=0;
    // A School, Free Run or Time Trial ghost has its own RaceInput.
    // Even a dormant one consumes wheel draws. It does not have a
    // second rider's place, time or pad stream in the portable file.
    if((table!=0x5d6548 && table!=free_run) || count!=2)return *this;
    if(bike(1)>ram.size() || ram.size()-bike(1)<0x566 ||
       !ram[bike(1)+0x104+0x461] ||
       rd16(ram,entry(ram,1)+0x117c)!=0)
        throw FormatError("Unexpected second entry in a solo recording");
    const auto d=rd32(ram,bike(1)+0xc);
    if(d<0x100000 || d>ram.size()-0x1d4 || (d&3) || rd32(ram,d+0xd0)!=0x5d7378)
        throw FormatError("Missing ghost controller");
    const auto buffer=rd32(ram,d+0x124);
    if(buffer<0x100000 || buffer>ram.size()-8)throw FormatError("Missing ghost buffer");
    // A time trial can have a complete recording in a disabled slot.
    // 3A2CFC and 3EB388 skip both restoration and controller playback
    // when +1D0 is set. The allocation still consumes wheel draws.
    const bool inhibited=table==free_run && rd32(ram,d+0x1c8)==1 && rd32(ram,d+0x1d0);
    if(!inhibited && rd64(ram,buffer)) {
        // 376390 can copy the player's 64 KiB best into slot one. A
        // manually selected ghost may have different settings, inputs
        // and crossings. Never discard an active one as an empty slot.
        const auto reject=[] {throw FormatError("Use Replay Theater to capture this ride without its ghost");};
        if(table!=free_run || rd32(ram,d+0xd8)!=2 || rd32(ram,d+0x1c8)!=1 ||
           rd32(ram,d+0x1cc)!=1 || rd32(ram,d+0x1d0))reject();
        const auto player=controller(ram,true);
        const auto best=rd32(ram,player+0x144),start=rd32(ram,d+0x134);
        if(best<0x100000 || (best&3) || best>ram.size()-0x70 || rd32(ram,best+4)!=2 ||
           start<0x100000 || (start&3) || start>ram.size()-0x10000 ||
           buffer!=start+0x4994 || rd32(ram,d+0x128)!=0xb664 || rd32(ram,d+0xdc)!=buffer+8)reject();
        const auto saved=rd32(ram,best+0x60);
        if(saved<0x100000 || (saved&3) || saved>ram.size()-0x10000 ||
           (saved<start+0x10000 && start<saved+0x10000) ||
           rd32(ram,best+0x50)!=saved+0x4994 || rd32(ram,best+0x54)!=0xb664 ||
           !std::equal(ram.begin()+start,ram.begin()+start+0x10000,ram.begin()+saved))reject();
        if(best_start)*best_start=start;
    }
    return {conductor,table,1};
}

Race find_race(ByteSpan ram, u32 table) {
    if (ram.size() != diff::Ee::kRamSize) throw std::runtime_error("Expected 32 MiB of TT EE memory");
    Race result;
    for (u32 c = 0x7a69cc; c + Race::table_offset + 4 <= ram.size(); c += 4) {
        Race r{c, rd32(ram, c + Race::table_offset)};
        if ((table && table != r.table) || !r.mode()) continue;
        if (!rd32(ram, c) || rd32(ram, r.bike()) != rd32(ram, c) || rd32(ram, r.bike()+4) != c ||
            rd32(ram, r.bike()+16) != r.params() || ram[r.params()+0x30] != 1) continue;
        r.count = rd32(ram, c + 0x23968);
        if (!r.count || r.count > 6) continue;
        if (result.conductor) throw std::runtime_error("Multiple live TT race conductors");
        result = r;
    }
    if (!result.conductor)
        throw std::runtime_error(table == Race::free_run ? "No TT Free Run bike found. Capture during a time trial"
                                                        : "No live TT race conductor found");
    return result;
}
} // namespace tt
