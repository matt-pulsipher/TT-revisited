#include "tt/rider_gesture.h"

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;

namespace {
constexpr F kZero{};
constexpr F kHalf = F::raw(0x3f000000);         // 0.5 (3B9E00, 3B9E40, 3B9FF8, 3BA05C, 3BA09C, 3BA0E8, 3BA174)
constexpr F kOne = F::raw(0x3f800000);          // 1 (3B9E64)
constexpr F kGravity = F::raw(0x411ccccc);      // 9.8 (3B9C48)
constexpr F kTenth = F::raw(0x3dcccccc);        // 0.1 (3B9C9C)
constexpr F kStrainRoll = F::raw(0x3f060a90);   // 30 deg (3B9C10)
constexpr F kCalmRoll = F::raw(0x3eb2b8c1);     // 20 deg (3B9CDC)
constexpr F kCalmLine = F::raw(0x3db2b8c1);     // 5 deg (3B9D00)
constexpr F kMinSpeed = F::raw(0x41055555);     // 8.333333 m/s, 30 km/h (3B9D98)
constexpr F kNear = F::raw(0x43610000);         // 225 = 15 m squared (3B9DB0)
constexpr F kMiddle = F::raw(0x451c4000);       // 2500 = 50 m squared (3B9DE0)
constexpr F kFar = F::raw(0x461c4000);          // 10000 = 100 m squared (3B9E20)
constexpr F kRestart = F::raw(0x3f733333);      // 0.95 (3B9E8C)
constexpr F kRollPad = F::raw(0x3d32b8c1);      // 2.5 deg (3BA1D0)

// The decay of gestures 4..7: x - ((rate * dt) * 0.5) (3BA018..3BA028 and the three copies).
F decay(F x, F rate, F dt) { return x - ((rate * dt) * kHalf); }
} // namespace

bool gesture_strained(const RiderGestureInput& in) {
    if (!in.seat_zero) return true;                            // 3B9C04 -> 3B9C34
    return kStrainRoll <= ee::abs(-in.roll);                   // 3B9C1C..3B9C2C
}

bool gesture_calm(bool strained, const RiderGestureInput& in) {
    if (strained) return false;                                // 3B9C38
    const GestureOptions& o = in.options;
    if (!(ee::abs(in.lateral) <= o.lateral_g * kGravity)) return false;        // 3B9C54..3B9C6C
    if (!((-o.braking_g) * kGravity <= in.longitudinal)) return false;         // 3B9C7C..3B9C94
    if (!(in.record_4 <= kTenth)) return false;                                // 3B9CA8..3B9CB8
    if (!(in.record_8 <= kTenth)) return false;                                // 3B9CC0..3B9CD0
    if (!(ee::abs(-in.roll) <= kCalmRoll)) return false;                       // 3B9CD8..3B9CF8
    return ee::abs(in.line_azimuth) <= kCalmLine;                              // 3B9D00..3B9D18
}

bool approach_timer(RiderGesture& s, bool calm, const RiderGestureInput& in) {
    if (!in.nearest_found) return false;                       // 3B9D1C
    const V3 p = in.nearest;
    const F m = ((p.x * p.x) + (p.y * p.y)) + (p.z * p.z);     // 3B9D20..3B9D50
    if (s.gesture == 4 || s.gesture == 5) return false;        // 3B9D58, 3B9D70
    if (in.solo) return false;                                 // 3B9D7C
    if (!(kZero < p.z)) return false;                          // 3B9D84..3B9D90: only a bike behind counts
    if (!(kMinSpeed < in.speed)) return false;                 // 3B9D94..3B9DA8

    const F rate = in.options.approach_rate;
    if (m < kNear) {
        s.approach = s.approach + (rate * in.step);            // 3B9DC4..3B9DDC
    } else if (m < kMiddle) {
        s.approach = s.approach + ((rate * kHalf) * in.step);  // 3B9DF8..3B9E18, stored at 3B9E58
    } else if (m < kFar) {
        s.approach = s.approach - ((rate * kHalf) * in.step);  // 3B9E38..3B9E58
    }

    if (kOne < s.approach) {                                   // 3B9E5C..3B9E74
        if (calm) {                                            // 3B9E7C -> 3B9EA0
            s.side = 0;
            s.gesture = 4;                                     // J+2F4 is left above 1
        } else {
            s.approach = kRestart;                             // 3B9E84..3B9E9C
        }
    } else if (s.approach < kZero) {                           // 3B9EC8..3B9EEC
        s.approach = kZero;
    }
    return true;
}

RiderGestureResult rider_gesture(const RiderGesture& state, const RiderGestureInput& in) {
    RiderGestureResult r;
    r.state = state;
    RiderGesture& s = r.state;
    r.seen = s.gesture;                                        // 3B9BF0: lw s7, J+0C
    r.strained = gesture_strained(in);
    r.calm = gesture_calm(r.strained, in);
    r.approach_counted = approach_timer(s, r.calm, in);

    const GestureOptions& o = in.options;
    // 3B9EF4..3B9F1C: J+0C is loaded again, so a gesture 4 set by the timer runs below
    // in the same call. Jump table 5F8400, unsigned below 15.
    switch (static_cast<std::uint32_t>(s.gesture)) {
    case 0: case 1:                                            // 3B9F28
        if (in.countdown || in.near_bank_limit) {
            s.gesture = 0;                                     // 3B9F40..3B9F4C
        } else if (-in.local_z < o.reverse_speed) {            // 3B9F50..3B9F58
            s.gesture = 3;
            s.side = 0;                                        // 3B9FBC..3B9FC8
        } else if (!in.riding || !in.solo || r.strained || !in.flag_40) {
            s.gesture = 1;                                     // 3B9F80..3B9F9C -> 3BA26C
        } else {
            s.gesture = 14;                                    // 3B9FA4..3B9FC8
            s.side = 0;
        }
        break;
    case 3:                                                    // 3B9FD8
        if (o.reverse_speed <= -in.local_z) s.gesture = 1;     // 3B9FE0 -> 3BA26C
        break;
    case 4:                                                    // 3B9FF8
        s.approach = decay(s.approach, o.glance_rate, in.step);
        if (s.approach < kHalf || r.strained || !in.riding) {  // 3BA034..3BA04C
            s.approach = kHalf;                                // 3BA054..3BA068
            s.gesture = 5;
        }
        break;
    case 5:                                                    // 3BA080
        s.approach = decay(s.approach, o.glance_rate, in.step);
        if (s.approach < kZero) {                              // 3BA0C0..3BA0C8
            s.approach = kZero;
            s.gesture = 1;
        }
        break;
    case 6:                                                    // 3BA0E8
        s.bike_glance = decay(s.bike_glance, o.bike_rate, in.step);
        if (s.bike_glance < kHalf) {                           // 3BA124..3BA12C
            s.gesture = 7;
            s.target_id = -1;                                  // 3BA148..3BA154, stored at 3BA278
        }
        break;
    case 7:                                                    // 3BA158
        s.bike_glance = decay(s.bike_glance, o.bike_rate, in.step);
        if (s.bike_glance < kZero) {                           // 3BA198..3BA1A0
            s.bike_glance = kZero;
            s.gesture = 1;
        }
        break;
    case 12: case 13: case 14: {                               // 3BA1C0
        const F limit = o.roll_margin + kRollPad;              // 3BA1E0
        // 3BA1E4..3BA23C. Gesture 13 ends past +limit, 12 past -limit, 14 on neither.
        const bool past = (limit < in.roll && s.gesture == 13) || (limit < -in.roll && s.gesture == 12);
        if (past || r.strained || !in.riding || !in.flag_40) s.gesture = 1; // 3BA240..3BA278
        break;
    }
    default:                                                   // 2, 8..11 -> 3BA27C; >= 15 -> 3BA280
        break;
    }
    return r;
}
} // namespace tt::fall
