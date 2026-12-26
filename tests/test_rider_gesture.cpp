// Synthetic checks for the gesture transitions of the primary riding producer
// (3B0F80, 3B9BD4..3BA27C). They test the decoded control flow and arithmetic;
// they are not a comparison against captured records.
#include "tt/rider_gesture.h"

#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
using tt::fall::RiderGesture;
using tt::fall::RiderGestureInput;
using tt::fall::RiderGestureResult;
using tt::fall::rider_gesture;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Seat zero riding forward at 20 m/s, upright, with no bike nearby.
RiderGestureInput cruising() {
    RiderGestureInput in;
    in.seat_zero = true;
    in.riding = true;
    in.speed = f(20);
    in.local_z = f(-20);
    return in;
}

RiderGesture at(std::int32_t gesture) {
    RiderGesture s;
    s.gesture = gesture;
    s.side = 7;
    s.target_id = 3;
    return s;
}

void strain_and_calm() {
    using tt::fall::gesture_calm;
    using tt::fall::gesture_strained;
    RiderGestureInput in = cruising();
    check(!gesture_strained(in), "upright seat zero is not strained");
    in.seat_zero = false;
    check(gesture_strained(in), "another seat is always strained");
    in = cruising();
    in.roll = F::raw(0xbf060a90);
    check(gesture_strained(in), "-30 deg roll is strained (<=)");
    in.roll = F::raw(0x3f060a8f);
    check(!gesture_strained(in), "just under 30 deg is not");

    in = cruising();
    check(gesture_calm(false, in), "defaults are calm");
    check(!gesture_calm(true, in), "strained is never calm");
    in.lateral = f(-2.46f);
    check(!gesture_calm(false, in), "|lateral| above 0.25 g");
    in.lateral = f(-2.44f);
    check(gesture_calm(false, in), "|lateral| below 0.25 g");
    in.longitudinal = f(-2.46f);
    check(!gesture_calm(false, in), "braking harder than 0.25 g");
    in.longitudinal = f(50);
    check(gesture_calm(false, in), "any forward acceleration is calm");
    in.record_8 = F::raw(0x3dcccccd);
    check(!gesture_calm(false, in), "R+8 above 0.1");
    in.record_8 = F::raw(0x3dcccccc);
    in.record_4 = F::raw(0x3dcccccd);
    check(!gesture_calm(false, in), "R+4 above 0.1");
    in.record_4 = f(-5);
    in.roll = F::raw(0xbeb2b8c2);
    check(!gesture_calm(false, in), "roll beyond 20 deg");
    in.roll = F::raw(0xbeb2b8c1);
    check(gesture_calm(false, in), "roll at 20 deg");
    in.line_azimuth = F::raw(0x3db2b8c2);
    check(!gesture_calm(false, in), "racing line beyond 5 deg");
}

void approach() {
    RiderGestureInput in = cruising();
    in.nearest_found = true;
    in.nearest = {f(3), f(0), f(10)};            // 10.4 m behind
    RiderGesture s = at(1);

    // Within 15 m: + 0.05 / 60 per tick.
    RiderGestureResult r = rider_gesture(s, in);
    check(r.approach_counted, "near bike behind counts");
    check(r.state.approach.bits == (F::raw(0x3d4ccccc) * F::raw(0x3c888888)).bits, "near rate");
    check(r.state.gesture == 1 && r.seen == 1, "no change below 1");

    // 15..50 m: half rate. 50..100 m: half rate down, then clamped at zero.
    in.nearest = {f(0), f(0), f(30)};
    r = rider_gesture(s, in);
    check(r.state.approach.bits == ((F::raw(0x3d4ccccc) * f(0.5f)) * F::raw(0x3c888888)).bits, "middle rate");
    in.nearest = {f(0), f(0), f(70)};
    r = rider_gesture(s, in);
    check(r.approach_counted && r.state.approach.bits == 0, "far rate clamps at +0");
    s.approach = f(0.5f);
    r = rider_gesture(s, in);
    check(r.state.approach.bits == (f(0.5f) - (F::raw(0x3d4ccccc) * f(0.5f)) * F::raw(0x3c888888)).bits, "far rate");
    in.nearest = {f(0), f(0), f(100)};
    r = rider_gesture(s, in);
    check(r.state.approach.bits == f(0.5f).bits, "100 m and beyond: unchanged");

    // Gates.
    in.nearest = {f(0), f(0), f(10)};
    RiderGestureInput g = in;
    g.nearest.z = f(-10);
    check(!rider_gesture(s, g).approach_counted, "a bike ahead does not count");
    g = in;
    g.speed = F::raw(0x41055555);
    check(!rider_gesture(s, g).approach_counted, "30 km/h is not above the minimum");
    g = in;
    g.solo = true;
    check(!rider_gesture(s, g).approach_counted, "solo skips the timer");
    g = in;
    g.nearest_found = false;
    check(!rider_gesture(s, g).approach_counted, "no bike, no timer");

    // Above 1: calm -> gesture 4 (side 0, timer kept), which runs its decay in the same call.
    s.approach = f(1);
    r = rider_gesture(s, in);
    const F raised = f(1) + (F::raw(0x3d4ccccc) * F::raw(0x3c888888));
    const F decayed = raised - ((f(1.5f) * F::raw(0x3c888888)) * f(0.5f));
    check(r.calm && r.seen == 1 && r.state.gesture == 4 && r.state.side == 0, "calm approach looks back");
    check(r.state.approach.bits == decayed.bits, "gesture 4 decays in the same call");

    // Not calm: the timer restarts at 0.95.
    g = in;
    g.line_azimuth = f(0.2f);
    r = rider_gesture(s, g);
    check(!r.calm && r.state.gesture == 1 && r.state.approach.bits == F::raw(0x3f733333).bits, "restart at 0.95");

    // Gestures 4 and 5 skip the timer.
    RiderGesture four = at(4);
    four.approach = f(0.9f);
    r = rider_gesture(four, in);
    check(!r.approach_counted && r.state.gesture == 4, "gesture 4 holds above 0.5");
}

void gestures() {
    RiderGestureInput in = cruising();
    const F dt = F::raw(0x3c888888);

    // 0/1: the countdown and the bank limit choose 0.
    RiderGestureInput g = in;
    g.countdown = true;
    check(rider_gesture(at(1), g).state.gesture == 0, "countdown -> 0");
    g = in;
    g.near_bank_limit = true;
    check(rider_gesture(at(1), g).state.gesture == 0, "bank limit -> 0");
    // Rolling backwards faster than 0.4167 m/s -> 3, side 0.
    g = in;
    g.local_z = f(0.42f);
    RiderGestureResult r = rider_gesture(at(0), g);
    check(r.state.gesture == 3 && r.state.side == 0, "rolling back -> 3");
    g.local_z = f(0.41f);
    check(rider_gesture(at(0), g).state.gesture == 1, "slow roll back -> 1");
    // The default ending of 0/1 is 1; 14 needs riding, solo, not strained and B+7A1 bit 40.
    check(rider_gesture(at(0), in).state.gesture == 1, "0 -> 1");
    g = in;
    g.solo = true;
    g.flag_40 = true;
    r = rider_gesture(at(1), g);
    check(r.state.gesture == 14 && r.state.side == 0, "-> 14");
    RiderGestureInput h = g;
    h.riding = false;
    check(rider_gesture(at(1), h).state.gesture == 1, "not riding -> 1");
    h = g;
    h.seat_zero = false;
    check(rider_gesture(at(1), h).state.gesture == 1, "strained -> 1");

    // 3 holds while rolling back and ends otherwise.
    g = in;
    g.local_z = f(1);
    check(rider_gesture(at(3), g).state.gesture == 3, "3 holds");
    g.local_z = F::raw(0x3ed55555);
    check(rider_gesture(at(3), g).state.gesture == 1, "3 ends at exactly the threshold");

    // 4 -> 5 below 0.5, set to 0.5; 5 -> 1 below 0, set to 0.
    RiderGesture s = at(4);
    s.approach = f(0.5f);
    r = rider_gesture(s, in);
    check(r.state.gesture == 5 && r.state.approach.bits == f(0.5f).bits, "4 -> 5");
    s.approach = f(2);
    r = rider_gesture(s, in);
    check(r.state.gesture == 4, "4 holds");
    g = in;
    g.riding = false;
    check(rider_gesture(s, g).state.gesture == 5, "4 ends when not riding");
    s = at(5);
    s.approach = f(0.02f);
    r = rider_gesture(s, in);
    check(r.state.gesture == 5 && r.state.approach.bits == (f(0.02f) - ((f(1.5f) * dt) * f(0.5f))).bits, "5 holds");
    r = rider_gesture(r.state, in);
    check(r.state.gesture == 1 && r.state.approach.bits == 0, "5 -> 1");

    // 6 -> 7 below 0.5 with J+14 = -1; 7 -> 1 below 0.
    s = at(6);
    s.bike_glance = f(0.5f);
    r = rider_gesture(s, in);
    check(r.state.gesture == 7 && r.state.target_id == -1 && r.state.side == 7, "6 -> 7");
    check(r.state.bike_glance.bits == (f(0.5f) - ((f(0.5f) * dt) * f(0.5f))).bits, "6 decay");
    s.bike_glance = f(1);
    check(rider_gesture(s, in).state.gesture == 6, "6 holds");
    s = at(7);
    s.bike_glance = f(0.001f);
    r = rider_gesture(s, in);
    check(r.state.gesture == 1 && r.state.bike_glance.bits == 0 && r.state.target_id == 3, "7 -> 1");

    // 12/13/14 with flag 40 set.
    g = in;
    g.flag_40 = true;
    g.roll = f(0.3f);       // past 10 + 2.5 deg
    check(rider_gesture(at(13), g).state.gesture == 1, "13 ends rolled positive");
    check(rider_gesture(at(12), g).state.gesture == 12, "12 holds rolled positive");
    check(rider_gesture(at(14), g).state.gesture == 14, "14 ignores roll");
    g.roll = f(-0.3f);
    check(rider_gesture(at(12), g).state.gesture == 1, "12 ends rolled negative");
    check(rider_gesture(at(13), g).state.gesture == 13, "13 holds rolled negative");
    g.roll = f(0.2f);       // inside 12.5 deg
    check(rider_gesture(at(13), g).state.gesture == 13, "13 holds inside");
    g.flag_40 = false;
    check(rider_gesture(at(14), g).state.gesture == 1, "14 ends without flag 40");

    // Gestures with no arm.
    for (std::int32_t k : {2, 8, 9, 10, 11, 15, -1}) {
        RiderGesture q = at(k);
        q.approach = f(0.3f);
        q.bike_glance = f(0.3f);
        r = rider_gesture(q, in);
        check(r.state.gesture == k && r.state.approach.bits == q.approach.bits &&
                  r.state.bike_glance.bits == q.bike_glance.bits && r.state.side == 7,
              "no-op gesture");
    }
}
} // namespace

int main() {
    try {
        strain_and_calm();
        approach();
        gestures();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "rider gesture: ok\n";
    return 0;
}
