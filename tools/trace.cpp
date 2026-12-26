// Run a sustained sequence in a private TT race snapshot. With no new
// input provider, all external controller and clock data stay as captured.
#include "tt_rider.h"
#include "tt_motion.h"
#include "tt_collision.h"
#include "tt_driver.h"
#include "tt_recording.h"

#include <charconv>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string_view>

namespace {
using namespace gt3r;
using diff::Ee;
using diff::Arg;

unsigned count(std::string_view text) {
    unsigned n = 0;
    const auto end = text.data()+text.size();
    auto r = std::from_chars(text.data(), end, n);
    if (r.ec != std::errc() || r.ptr != end || !n || n > 1000000)
        throw std::invalid_argument("Expected 1 to 1000000 steps");
    return n;
}

struct Slot {
    u32 forces = 0, cvt = 0, wheels = 0, reduced = 0;
    u32 falls = 0, resets = 0, detached = 0, stopped = 0;
    bool off = false;

    void sample(Ee& e, u32 f, unsigned n, unsigned i, bool report) {
        const auto flags = e.r8(f+0x69d);
        const bool down = flags & 4;
        falls += down && !off;
        resets += !down && off;
        off = down;
        detached += down;
        stopped += (flags & 1) != 0;
        if (report) std::cout << n << ',' << i << ',' << unsigned(flags) << ',' << e.r16(f+0x69e);
        for (u32 off : {0, 4, 8, 0x55c, 0x560, 0x58c, 0x590, 0x488, 0x6a4, 0x678, 0x4a8, 0x4ac, 0x6ac,
                        0x51c, 0x538, 0xa8, 0x19c, 0x450, 0x454}) {
            const auto v = e.rf(f+off);
            if (!std::isfinite(v)) throw std::runtime_error("Nonfinite state");
            if (report) std::cout << ',' << v;
        }
        if (report) std::cout << ',' << e.rf(f+0x4c4) << ',' << s16(e.r16(f+0x4cc)) << ','
            << unsigned(e.r8(f+0x540)) << ',' << unsigned(e.r8(f+0x486)) << ',' << unsigned(e.r8(f+0x487))
            << ',' << e.rf(f+0x4b4) << ',' << e.rf(f+0xc4) << ',' << e.rf(f+0x1b8)
            << ',' << e.rf(f+0x5ec) << ',' << e.rf(f+0x5e8);
    }
};

// Run the very same scheduler twice. Compare the conductor through its
// mode table, including parameters, all slots, contacts and rider records.
int paired(const char* file,unsigned steps,const char* tape) {
    const auto ram=tt::read_snapshot(file);
    const auto race=tt::find_race(ram);
    tt::RecordedInput input(ram,race,tape,steps,false);
    Ee original,native;
    for (auto* machine:{&original,&native}) {
        tt::load_snapshot(*machine,ram);
        tt::enable_rider_rotations(*machine);
        machine->call(0x30eee0,{}); // rebuild late cues with EE arithmetic
        machine->hle(0x504a80,[](Ee& e){e.set_v0(0);},"hardware timer");
    }
    tt::NativeMotion port;
    port.attach(native);
    constexpr u32 size=tt::Race::table_offset+4;
    const u32 c=race.conductor;
    u64 instructions[2]{};
    for (unsigned n=1;n<=steps;++n) {
        for (auto* e:{&original,&native}) {
            input.supply(*e,n);
            const auto result=e->call(0x2f2140,{Arg::ptr(c),Arg::integer(0)},50000000);
            instructions[e==&native]+=result.instructions;
        }
        if (original.r32(0x773e60)!=native.r32(0x773e60))
            throw std::runtime_error("Wheel effect seed diverged at step "+std::to_string(n));
        if (std::memcmp(original.host_ptr(c,size),native.host_ptr(c,size),size)) {
            unsigned diffs=0;
            for (u32 i=0;i<size;i+=4) {
                const u32 a=original.r32(c+i),b=native.r32(c+i);
                if (a==b) continue;
                if (++diffs<=12) {
                    std::cerr<<"step "<<n<<std::hex<<" C+"<<i;
                    if (i>=0x6920 && i<race.bike(race.count)-c)
                        std::cerr<<" B["<<(i-0x6920)/0x4540<<"]+"<<(i-0x6920)%0x4540;
                    std::cerr<<" original "<<a<<", native "<<b<<std::dec<<'\n';
                }
            }
            std::cerr<<diffs<<" different conductor words\n";
            return 1;
        }
    }
    std::cout<<"mode="<<race.mode()<<"\nslots="<<race.count<<"\nsteps="<<steps
             <<"\nconductor_bytes="<<u64(size)*steps<<"\noriginal_instructions="<<instructions[0]
             <<"\nremaining_instructions="<<instructions[1]<<'\n';
    for (const auto& [key,n]:port.calls) std::cout<<"native."<<key<<'='<<n<<'\n';
    return port.calls["force"] && port.calls["body"]?0:1;
}

int run(const char* file, unsigned steps, bool csv, bool riders, bool timing, const char* tape) {
    const auto ram = tt::read_snapshot(file);
    const auto race = tt::find_race(ram);
    tt::RecordedInput input(ram,race,tape,steps,timing);
    Ee ee;
    tt::load_snapshot(ee, ram);
    tt::enable_rider_rotations(ee);
    tt::RiderCheck poses;
    tt::MotionCheck motion;
    tt::CollisionCheck collisions;
    tt::DriverCheck drivers;
    ee.call(0x30eee0,{});
    poses.attach(ee, race);
    motion.attach(ee);
    collisions.attach(ee,race);
    drivers.attach(ee,race);
    std::array<Slot, 6> slots{};
    for (u32 i=0; i<race.count; ++i) slots[i].off = ram[race.bike(i)+0x104+0x69d] & 4;
    const auto slot = [&](u32 bike) -> Slot& {
        for (u32 i=0; i<race.count; ++i) if (race.bike(i) == bike) return slots[i];
        throw std::runtime_error("Invalid TT race bike");
    };
    ee.hle(0x504a80, [](Ee& e){ e.set_v0(0); }, "hardware timer");
    ee.add_probe(0x2f8158, [&](Ee& e){ ++slot(e.a(0)).forces; });
    ee.add_probe(0x312010, [&](Ee& e){ ++slot(e.a(0)).wheels; });
    ee.add_probe(0x306cc8, [&](Ee& e){ ++slot(e.a(0)).cvt; });
    ee.add_probe(0x381670, [&](Ee& e){ ++slot(e.a(1)).reduced; });

    if (csv) std::cout << std::setprecision(10)
        << "step,slot,flags,timer,x_m,z_m,height_m,speed_mps,side_mps,roll_rad,heading_rad,steer,lean,follower,"
           "throttle,brake,rear_brake,engine_rad_s,ratio,front_load_n,rear_load_n,front_camber_n,rear_camber_n,"
           "station_m,lap,gear,source,driver,applied,front_pressure,rear_pressure,odometer_m,speed_display";
    if (timing) std::cout << ",race_ticks,sim_ticks,pace,station_mps,sector,place,reverse_count,race_flags,finished,"
                             "invalid_lap,base_ms,best_ms,last_split_ms,penalty_ticks,pad0,pad1,pad2,pad3";
    if (riders) {
        std::cout << ",rider_mode,rider_buffer";
        for (size_t i=0;i<tt::CapturedPose::offsets.size();++i)
            for (const char* name:{"x","y","z","qx","qy","qz","qw"}) std::cout << ",bone" << i << '_' << name;
    }
    if (csv) std::cout << '\n';
    u64 instructions = 0;
    for (unsigned n = 1; n <= steps; ++n) {
        input.supply(ee,n);
        const auto result = ee.call(0x2f2140, {Arg::ptr(race.conductor), Arg::integer(0)}, 50000000);
        instructions += result.instructions;
        for (u32 i=0; i<race.count; ++i) {
            slots[i].sample(ee,race.bike(i)+0x104,n,i,csv);
            if (timing) input.report(ee,race,i);
            if (riders) {
                const auto pose = tt::CapturedPose::read(ByteSpan(ee.host_ptr(0,Ee::kRamSize),Ee::kRamSize),race,i);
                std::cout << ',' << pose.mode << ',' << pose.buffer;
                for (const auto& bone:pose.bones) {
                    for (float v:bone.position) std::cout << ',' << v;
                    for (float v:bone.rotation) std::cout << ',' << v;
                }
            }
            if (csv) std::cout << '\n';
        }
    }
    auto& out = csv ? std::cerr : std::cout;
    out << "mode=" << race.mode() << "\nslots=" << race.count << "\nsteps=" << steps
        << "\ninstructions=" << instructions << '\n';
    bool ok = motion.report(out);
    ok = collisions.report(out) && ok;
    ok = drivers.report(out) && ok;
    for (u32 i=0; i<race.count; ++i) {
        const auto& r = poses.results[i];
        const auto& s = slots[i];
        const auto field = [&](const char* key, unsigned value) {
            out << "slot." << i << '.' << key << '=' << value << '\n';
        };
        field("forces", s.forces);
        field("wheels", s.wheels);
        field("cvt", s.cvt);
        field("low_speed_steps", s.stopped);
        field("fall_steps", s.detached);
        field("falls", s.falls);
        field("recoveries", s.resets);
        field("solves", r.solved);
        field("reduced", s.reduced);
        field("reduced_words",r.reduced_words);
        field("reduced_mismatches",r.reduced_mismatches);
        if (r.reduced_mismatches || r.reduced_words!=140*s.reduced) ok=false;
        field("separated", r.falling);
        field("fall_setups",r.fall_setups);
        field("support_points",r.supports);
        field("impact_points",r.impacts);
        field("fall_words",r.fall_words);
        field("fall_mismatches",r.fall_mismatches);
        field("segment_steps",r.substeps);
        field("penetrations",r.penetrations);
        if(r.fall_mismatches) ok=false;
        field("target_words", r.compared);
        field("target_mismatches", r.mismatches);
        field("grip_words",r.grip_words);
        field("grip_mismatches",r.grip_mismatches);
        field("shift_words",r.shift_words);
        field("shift_mismatches",r.shift_mismatches);
        if(r.grip_mismatches || r.shift_mismatches)ok=false;
        field("bone_words", r.bone_words);
        field("bone_mismatches", r.bone_mismatches);
        field("first_bone_offset", r.first_mismatch);
        if (r.mismatches || r.bone_mismatches || r.compared != 56*r.solved || r.bone_words != 140*r.solved) ok = false;
    }
    return ok ? 0 : 1;
}
} // namespace

int main(int argc, char** argv) {
    const char* tape=nullptr;
    if (argc>=4 && std::string_view(argv[1])=="--inputs") {
        tape=argv[2];
        argc-=2;
        argv+=2;
    }
    const bool full=argc>1 && std::string_view(argv[1])=="--full-csv";
    const bool race_csv=full || (argc>1 && std::string_view(argv[1])=="--race-csv");
    const bool playback=argc==3 && std::string_view(argv[1])=="--playback";
    const bool ports=argc==3 && std::string_view(argv[1])=="--ports";
    const bool replay=argc==3 && std::string_view(argv[1])=="--replay";
    const bool timing = argc == 3 && std::string_view(argv[1]) == "--timing";
    const bool drivers = argc == 3 && std::string_view(argv[1]) == "--drivers";
    const bool contacts = argc == 3 && std::string_view(argv[1]) == "--contacts";
    const bool sweep = argc == 3 && std::string_view(argv[1]) == "--sweep";
    const bool riders = full || (argc > 1 && std::string_view(argv[1]) == "--rider-csv");
    const bool csv = riders || race_csv || (argc > 1 && std::string_view(argv[1]) == "--csv");
    const bool pair = argc > 1 && std::string_view(argv[1]) == "--paired";
    if ((tape && !csv && !pair) || argc != (csv || pair ? 4 : 3)) {
        std::cerr << "Usage: tttrace [--inputs tape] [--csv|--rider-csv|--race-csv|--full-csv|--paired] before.ram steps\n"
                     "       tttrace --sweep|--contacts|--drivers|--timing|--ports|--replay|--playback race.ram\n";
        return 2;
    }
    try {
        if (playback) return tt::check_playback(argv[2]);
        if (pair) return paired(argv[2],count(argv[3]),tape);
        if (ports) return tt::port_cases(argv[2]);
        if (replay) return tt::replay_cases(argv[2]);
        if (timing) return tt::timing_cases(argv[2]);
        if (drivers) return tt::driver_cases(argv[2]);
        if (contacts) return tt::contact_cases(argv[2]);
        if (sweep) return tt::motion_cases(argv[2]);
        return run(argv[1+csv], count(argv[2+csv]), csv, riders, race_csv, tape);
    } catch (const std::exception& e) {
        std::cerr << "tttrace: " << e.what() << '\n';
        return 1;
    }
}
