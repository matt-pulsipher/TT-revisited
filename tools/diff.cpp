// Run consecutive SCUS-97502 Free Run steps in the GT3 research interpreter.
// See docs/specs/physics.md for offsets, excluded calls and capture protocol.
#include "tt_rider.h"

#include <array>
#include <bit>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
using namespace gt3r;
using namespace gt3r::diff;

constexpr u32 bike = 0x6920, params = 0xa8, state = 0x104;
constexpr u32 front = 0x164, rear = front + 0xf4;

struct Snapshot {
    Bytes ram;
    tt::Race race;
    u32 conductor = 0;

    explicit Snapshot(const char* path) : ram(tt::read_snapshot(path)),
        race(tt::find_race(ram, tt::Race::free_run)), conductor(race.conductor) {}

    u32 bits(u32 off) const { return rd32(ram, conductor + bike + off); }
    float param(u32 off) const { return read_le<float>(ram, conductor + params + off); }
};

struct Field { const char* name; u32 offset; };
constexpr Field fields[] = {
    {"x_m", state}, {"z_m", state+4}, {"height_m", state+8},
    {"speed_mps", state+0x55c}, {"side_mps", state+0x560},
    {"pitch_rad", state+0x588}, {"roll_rad", state+0x58c}, {"heading_rad", state+0x590},
    {"ground_roll_rad", state+0x598}, {"yaw_rate", state+0x59c}, {"roll_rate", state+0x5a4},
    {"steer_command", state+0x488}, {"steer_rate", state+0x4a0},
    {"lean_request", state+0x6a4}, {"lean_follower", state+0x678},
    {"roll_moment", state+0x6bc}, {"throttle", state+0x4a8}, {"brake", state+0x4ac},
    {"engine_rad_s", state+0x51c}, {"ratio_factor", state+0x538},
    {"front_steer", front}, {"rear_steer", rear},
    {"front_rim_mps", front+0x20}, {"rear_rim_mps", rear+0x20},
    {"front_slip", front+0x38}, {"rear_slip", rear+0x38},
    {"front_load_n", front+0x48}, {"rear_load_n", rear+0x48},
    {"front_travel_m", front+0x94}, {"rear_travel_m", rear+0x94},
    {"front_brake_nm", front+0x78}, {"rear_brake_nm", rear+0x78},
    {"front_camber_n", state+0x450}, {"rear_camber_n", state+0x454}
};

struct Calls {
    unsigned timers = 0, skipped = 0, riders = 0, wheels = 0, cvt = 0, force = 0;
};

// Optional counts for compare_programs.py. Use add_probe so the normal player
// checks remain active. Only addresses and hit counts leave the interpreter.
struct Profile {
    std::vector<u64> hits;

    void attach(Ee& ee) {
        hits.resize((tt::textEnd - tt::programStart) / 4);
        for (u32 pc = tt::programStart; pc < tt::textEnd; pc += 4)
            ee.add_probe(pc, [this](Ee& cpu) { ++hits[(cpu.cur_pc - tt::programStart) / 4]; });
    }

    void print() const {
        std::cout << "pc,hits\n";
        for (size_t i = 0; i < hits.size(); ++i)
            if (hits[i]) std::cout << std::hex << tt::programStart + 4*i << std::dec << ',' << hits[i] << '\n';
    }
};

void observe(Ee& ee, u32 b, Calls& calls, bool rider) {
    ee.hle(0x504a80, [&](Ee& e) { ++calls.timers; e.set_v0(0); }, "hardware timer");
    if (rider) tt::enable_rider_rotations(ee);
    else ee.hle(0x32ef68, [&](Ee& e) { ++calls.skipped; e.set_v0(0); }, "auxiliary model update (VU0)");
    ee.probe(0x2f8158, [b, &calls](Ee& e) { if (e.a(0) == b) ++calls.force; });
    ee.probe(0x2fdf60, [b, &calls](Ee& e) { if (e.a(0) == b) ++calls.riders; });
    ee.probe(0x312010, [b, &calls](Ee& e) { if (e.a(0) == b) ++calls.wheels; });
    ee.probe(0x306cc8, [b, &calls](Ee& e) { if (e.a(0) == b) ++calls.cvt; });
}

void step(Ee& ee, Calls& calls, const Snapshot& before, const Snapshot* after, tt::RiderCheck* rider) {
    const u32 c = before.conductor, b = c + bike;
    if (after && (after->conductor != c || after->bits(0) != before.bits(0) ||
                  after->param(0x48) != before.param(0x48) || after->param(0x2d4) != before.param(0x2d4)))
        throw std::runtime_error("Expected two states from the same run");

    const auto param = [&](u32 off) { return ee.rf(c + params + off); };
    std::cout << std::setprecision(10)
              << "slots=" << ee.r32(c + 0x23968) << "\nkind=" << unsigned(ee.r8(c + params + 0x252))
              << "\nbike_kg=" << ee.r16(c + params + 0x1094)
              << "\nmass_kg=" << param(0x48) << "\nsprung_kg=" << param(0x4c)
              << "\nwheelbase_m=" << param(0x18) << "\ntrail_m=" << param(0x1134)
              << "\nfront_radius_m=" << param(0x2d0) << "\nrear_radius_m=" << param(0x2d4)
              << "\nrake_cos=" << param(0x104c) << "\nrake_sin=" << param(0x1050)
              << "\nbank_cos=" << ee.rf(b + state + 0x6a8)
              << "\nlean_target_limit_rad=" << param(0x113c)
              << "\nlean_target_tan=" << param(0x1138)
              << "\nroll_gain_a=" << param(0x130) << "\nroll_gain_b=" << param(0x134)
              << "\nangle_gain=" << ee.rf(b + state + 0x6c0) << "\nrate_gain=" << ee.rf(b + state + 0x6c4)
              << "\nflags=" << unsigned(ee.r8(b + state + 0x69d))
              << "\nfall_timer=" << ee.r16(b + state + 0x69e)
              << "\nspecial_roll=" << unsigned(ee.r8(b + state + 0x648))
              << "\nfollower_rate=" << ee.rf(b + state + 0x67c)
              << "\ndt_s=" << ee.rf(b + state + 0x468) << '\n';
    // The wheel peak and fade seen at the next boundary were calculated
    // during preparation, before the new roll and suspension contacts.
    if (after) {
        for (u32 off : {front, rear}) {
            const char* end = off == front ? "front" : "rear";
            std::cout << end << "_observed_peak_n=" << std::bit_cast<float>(after->bits(off + 0x4c))
                      << '\n' << end << "_observed_fade=" << std::bit_cast<float>(after->bits(off + 0x60))
                      << '\n';
        }
    }

    // In a series this is the previous computed state. Observations are
    // only read for validation and error reporting, never copied into the EE.
    std::array<float, std::size(fields)> initial{};
    for (size_t i = 0; i < initial.size(); ++i) initial[i] = ee.rf(b + fields[i].offset);
    calls = {};
    if (rider) rider->results = {};
    auto result = ee.call(0x2f2140, {Arg::ptr(c), Arg::integer(0)});
    std::cout << "instructions=" << result.instructions << "\ntimer_calls=" << calls.timers
              << "\nmodel_skips=" << calls.skipped << "\nplayer_force_calls=" << calls.force
              << "\nplayer_lean_calls=" << calls.riders << "\nplayer_wheel_calls=" << calls.wheels
              << "\nplayer_cvt_calls=" << calls.cvt << '\n';
    if (calls.force != 1 || calls.riders != 1 || calls.wheels != 2)
        throw std::runtime_error("Expected one complete two-wheel player step");
    if (rider) {
        const ByteSpan ram(ee.host_ptr(0, Ee::kRamSize), Ee::kRamSize);
        for (u32 slot = 0; slot < before.race.count; ++slot) {
            const auto pose = tt::CapturedPose::read(ram, before.race, slot);
            const auto key = "rider." + std::to_string(slot) + ".";
            std::cout << key << "buffer=" << pose.buffer << '\n' << key << "mode=" << pose.mode << '\n';
            const auto& control = rider->results[slot];
            std::cout << key << "solved=" << control.solved << '\n' << key << "falling=" << control.falling
                      << '\n' << key << "compared=" << control.compared << '\n'
                      << key << "mismatches=" << control.mismatches << '\n'
                      << key << "fall_words=" << control.fall_words << '\n'
                      << key << "fall_mismatches=" << control.fall_mismatches << '\n'
                      << key << "segment_steps=" << control.substeps << '\n'
                      << key << "grip_words=" << control.grip_words << '\n'
                      << key << "grip_mismatches=" << control.grip_mismatches << '\n'
                      << key << "bone_words=" << control.bone_words << '\n'
                      << key << "bone_mismatches=" << control.bone_mismatches << '\n'
                      << key << "first_mismatch=" << control.first_mismatch << '\n';
            if (after) {
                const auto err = pose.compare(tt::CapturedPose::read(after->ram, after->race, slot));
                std::cout << key << "max_m=" << err.position << '\n' << key << "max_rad=" << err.angle
                          << '\n' << key << "same_bits=" << err.exact << '\n';
            }
        }
    }
    std::cout << "field,before,step";
    if (after) std::cout << ",observed,abs_error,same_bits";
    std::cout << '\n';
    for (size_t i = 0; i < initial.size(); ++i) {
        const auto [name, off] = fields[i];
        const float value = ee.rf(b + off);
        if (!std::isfinite(initial[i]) || !std::isfinite(value)) throw std::runtime_error("Nonfinite sample");
        std::cout << name << ',' << initial[i] << ',' << value;
        if (after) {
            const float observed = std::bit_cast<float>(after->bits(off));
            if (!std::isfinite(observed)) throw std::runtime_error("Nonfinite comparison");
            std::cout << ',' << observed << ',' << std::abs(double(value) - observed)
                      << ',' << (ee.r32(b + off) == after->bits(off));
        }
        std::cout << '\n';
    }
}
} // namespace

int main(int argc, char** argv) {
    int first = 1;
    bool series = false, profile = false, rider = false;
    for (; first < argc; ++first) {
        const std::string_view arg(argv[first]);
        if (arg == "--series") series = true;
        else if (arg == "--profile") profile = true;
        else if (arg == "--rider") rider = true;
        else break;
    }
    const int files = argc - first;
    if ((files && std::string_view(argv[first]).starts_with("--")) || (series ? files < 2 : (files < 1 || files > 2))) {
        std::cerr << "Usage: ttdiff [--profile] [--rider] before.ram [next.ram]\n"
                     "       ttdiff [--profile] [--rider] --series before.ram frame1.ram [frame2.ram ...]\n";
        return 2;
    }
    try {
        const Snapshot before(argv[first]);
        Calls calls;
        Profile counts;
        Ee ee;
        tt::load_snapshot(ee, before.ram);
        observe(ee, before.conductor + bike, calls, rider);
        tt::RiderCheck check;
        if (rider) check.attach(ee, before.race);
        if (profile) counts.attach(ee);
        if (first + 1 == argc) step(ee, calls, before, nullptr, rider ? &check : nullptr);
        for (int i = first + 1; i < argc; ++i) {
            const Snapshot after(argv[i]);
            if (series) std::cout << "step_index=" << i - first << '\n';
            step(ee, calls, before, &after, rider ? &check : nullptr);
        }
        if (profile) counts.print();
    } catch (const std::exception& e) {
        std::cerr << "ttdiff: " << e.what() << '\n';
        return 1;
    }
}
