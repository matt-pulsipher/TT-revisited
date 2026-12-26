#include "tt/bike_contact.h"

namespace tt::motion {
namespace ee=gt3r::ee;

// 2E72F0. Read all six components even though only yaw is integrated
// by the planar collision calculation.
ContactPose contact_pose(const Input& b) {
    ContactPose out{};
    constexpr std::array<u32,13> map{0,4,8,0x564,0x568,0x56c,0x588,0x58c,0x590,0x5a0,0x5a4,0x59c,0x4c8};
    for (size_t i=0;i<map.size();++i) out[i]=b.state.word(map[i]);
    return out;
}

// 2E7418. The view kick uses the old vehicle axes and the change
// in world velocity before clamping the contact height.
ContactResult receive(const Input& b, Record pose, Record view) {
    const auto g=b.tuning,s=b.state;
    ContactResult z{};
    z.kick_forward=view(0x1c);
    z.kick_side=view(0x20);
    F forward{},side{};
    for (u32 i=0;i<3;++i) {
        z.position[i]=pose(4*i);
        z.velocity[i]=pose(12+4*i);
        const F delta=z.velocity[i]-s(0x564+4*i);
        forward+=s(0xc+4*i)*delta;
        side+=s(0x18+4*i)*delta;
    }
    if (g.byte(0x2e2b) && !view.word(0x24)) {
        F speed=ee::sqrt(forward*forward+side*side);
        if (speed>g(0x2e5c)) {
            F scale(1);
            if (speed>g(0x2e60)) {
                scale=g(0x2e60)/speed;
                speed=g(0x2e60);
            }
            scale*= (g(0x2e64)+g(0x2e6c)*(speed-g(0x2e5c)))/speed;
            z.kick_forward=forward*scale;
            z.kick_side=side*scale;
            z.kicked=true;
        }
    }
    z.yaw=pose(0x20);
    z.yaw_rate=pose(0x2c);
    z.pitch_rate=s(0x5a0);
    z.roll_rate=s(0x5a4);
    if (g.word(0x2d1c)) {
        if (b.flag(4) && z.position[2]<s(0x38)) {
            z.position[2]=s(0x38)+F::raw(0x38d1b715);
            z.velocity[2]=F{};
        }
        z.pitch_rate=pose(0x24);
        z.roll_rate=pose(0x28);
    }
    const F hi=F::raw(0x41490fd9);
    for (F* rate:{&z.yaw_rate,&z.roll_rate,&z.pitch_rate}) {
        if (*rate>hi) *rate=hi;
        else if (*rate< -hi) *rate=-hi;
    }
    return z;
}

// 2F4AB0. TT uses a lower impulse denominator on a two-wheel wall hit.
Impact impact(Impact old,int kind,int other,F strength,bool special) {
    constexpr F floor=F::raw(0x3e4ccccc);
    F level;
    if (kind==0) level=strength/F(7500);
    else if (kind==1) level=strength+strength;
    else if (kind==2 && special) {
        level=ee::abs(strength/F(50));
        if (level<floor) level=floor;
    } else return old;
    if (level>F(1)) level=F(1);
    if (level<floor) level=F{};
    if (level>old.level) return {level,u8(kind),u8(other)};
    return old;
}

// Conductor slot +1A8. Timed penalties and immediate failure use
// different rules for the back half of a bike and for course objects.
Penalty penalty(const Input& b,RaceLimits limits,bool immediate,int kind,int part,F strength) {
    const auto s=b.state;
    Penalty result{s.half(0x62a)&0xffff,limits.objects,s.byte(0x64a),s.byte(0x4d3)};
    if (s.byte(0x486) || s.byte(0x487) || s.byte(0x4d2) || b.flag(4)) return result;
    if (!immediate) {
        if (!limits.seconds || (limits.seconds==255?result.flagged:result.ticks)) return result;
    }
    const bool front=(part>=0 && part<=3) || (part>=8 && part<=10);
    if (kind==0 || kind==1) {
        if (!front && (kind==1 || !immediate)) return result;
        const int threshold=kind?limits.pair_threshold:limits.wall_threshold;
        if (!s.byte(0x6b9) && threshold) {
            const F amount=kind?strength*F(100):strength/b.params(0x48);
            if (threshold==255 || ee::to_int(amount)<threshold) return result;
        }
    } else if (kind==2 && immediate) {
        if (limits.max_objects) {
            if (result.objects<limits.max_objects) ++result.objects;
            return result;
        }
    } else return result;
    if (immediate) result.invalid|=1;
    else if (limits.seconds==255) result.flagged=1;
    else result.ticks=limits.seconds*60;
    return result;
}
} // namespace tt::motion
