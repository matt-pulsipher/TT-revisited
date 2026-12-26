#include "tt/race_recording.h"

#include <algorithm>
#include <bit>
#include <cstdlib>

namespace tt::recording {
namespace {
using namespace gt3r;

struct Reader {
    ByteSpan data;
    size_t at=0;
    u32 get(unsigned width) {
        if(at+width>data.size()*8)
            throw FormatError("Truncated TT controller stream");
        u32 result=0;
        for(unsigned i=0;i<width;++i,++at) {
            const auto index=at/8;
            result=(result<<1) | ((data[index]>>(7-at%8))&1u);
        }
        return result;
    }
    u32 positive() {
        unsigned k=0;
        while(get(1)) if(++k>20) throw FormatError("Invalid TT stream code");
        return (1u<<k)+get(k);
    }
    u32 run(u32 remaining) {
        // 2E84A0 closes with gamma(run), gamma(1) and counts only
        // complete bytes. Infer a short last run only if its surviving
        // bits are exactly the prefix implied by the total frame count.
        const auto k=std::bit_width(remaining)-1;
        const unsigned width=2*k+1;
        const auto available=data.size()*8-at;
        if(available<width && width-available<=6) {
            const auto saved=at;
            const u64 prefix=(((u64(1)<<k)-1)<<(k+1)) | (remaining-(1u<<k));
            if(get(unsigned(available))==(prefix>>(width-available))) return remaining;
            at=saved;
        }
        const auto size=positive();
        if(size>remaining) throw FormatError("TT run exceeds controller frame count");
        return size;
    }
    int difference() {
        static constexpr int base[]{0,2,10,42,170,682,2730,10922};
        auto c=get(3);
        const bool minus=get(1);
        int magnitude=base[c]+int(get(2*c+1));
        return minus?-magnitude:magnitude;
    }
};

void change(Reader& bits,PadRecord& p) {
    const auto mask=bits.positive()-1;
    if(mask>1023) throw FormatError("Invalid TT change mask");
    auto& a=p.bytes;
    auto byte=[&](unsigned i){a[i]=u8(int(a[i])+bits.difference());};
    auto half=[&](unsigned i) {
        const auto x=u16(int(rd16(a,i))+bits.difference());
        a[i]=u8(x);a[i+1]=u8(x>>8);
    };
    if(mask&256) byte(0);
    if(mask&128) byte(1);
    if(mask&16) byte(2);
    if(mask&2) half(4);
    if(mask&1) byte(7);
    if(mask&4) half(8);
    if(mask&8) half(10);
    if(mask&64) half(12);
    if(mask&32) half(14);
    if(mask&512) {
        const unsigned length=bits.positive()-1;
        if(length>16) throw FormatError("Too much TT controller mail");
        a[3]=u8(length);
        for(unsigned i=0;i<length;++i) byte(16+i);
    }
}

std::vector<PadRecord> decode(ByteSpan stream,bool loaded) {
    if(stream.size()<8) throw FormatError("Short TT recording header");
    const auto count=rd32(stream,0),size=rd32(stream,4);
    if(size<8 || size>stream.size() || count>0x100000) throw FormatError("Invalid TT recording size");
    Reader bits{stream.first(loaded?stream.size():size).subspan(8)};
    PadRecord p{};
    std::vector<PadRecord> out;
    out.reserve(count);
    int previous=0;
    u32 left=0;
    for(u32 n=1;n<count;++n) {
        int steer=p.steer(),aim=2*steer-previous;
        previous=steer;
        if(std::abs(steer)>=16) {
            u16 x=u16(std::clamp(aim,-4096,4096));
            p.bytes[4]=u8(x);p.bytes[5]=u8(x>>8);
        }
        if(!left) {
            // Empty mask + gamma(T) + terminator can fit entirely
            // inside the discarded partial byte for short idle takes.
            if(loaded) {
                // 2E84F8 reports whole bytes only. 2E7DAC stops on
                // the frame counter before testing the remaining run.
                // Use the actual resident bits, including the last
                // partial byte and any subsequent zero-mask packets.
                change(bits,p);
                left=bits.positive();
            } else if(n==1 && size==8 && count<=7) left=count;
            else {
                change(bits,p);
                left=bits.run(count-n+1);
            }
        }
        --left;
        out.push_back(p);
    }
    return out;
}
} // namespace

std::vector<PadRecord> play(ByteSpan stream) {return decode(stream,false);}
std::vector<PadRecord> play_buffer(ByteSpan buffer) {return decode(buffer,true);}
} // namespace tt::recording
