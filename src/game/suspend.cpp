#include "game/suspend.h"

#include "gt4r/app/app.h"
#include "gt4r/save/codec.h"
#include "gt4r/save/host_files.h"
#include "tt/race_session.h"
#include "tt/replay_limits.h"
#include "tt/storage.h"
#include "vfs/mod_manifest.h"
#include "base/log.h"

namespace tt::game {
namespace {
using namespace gt3r;
namespace host = gt4r::host;
using tour::storage::pack;
constexpr u32 kSuspend = 0x31585454; // TTX1, separate from ordinary Replay Theater files

std::string path(const gt4r::App& app) { return app.games_dir() + "race.ttrs"; }

Bytes read_slot(const gt4r::App& app) {
    const auto name = path(app);
    const auto size = host::size(name).value_or(0);
    if (size >= 16 && size <= recording::max_bytes) {
        if (auto data = host::read(name); data && recording::bounded(*data)) return std::move(*data);
    }
    throw FormatError("Cannot read the suspended TT race.");
}

// The same per-bike checks used for network synchronization, plus
// the setup, start hold, position and the optional Arcade clock.
std::string state_of(const race::Session& world) {
    const auto& field = world.field;
    std::string result = pack(field.steps, world.held_ticks, field.seed, world.clock.race,
                              world.clock.elapsed, world.timer.ticks(), field.bikes.size());
    for (size_t i = 0; i < field.bikes.size(); ++i) {
        const auto& bike = field.bikes[i];
        const auto& row = world.entries.at(i);
        result += " " + pack(gt4r::save::crc32(bike.params.bytes), gt4r::save::crc32(bike.state.bytes),
                             gt4r::save::crc32(bike.driver.bytes), row.place, row.laps, row.best, row.time);
    }
    return result;
}
} // namespace

bool SuspendedRace::supports(const RidePlan& plan) {
    return (plan.mode == Mode::Single || plan.mode == Mode::Duel) &&
           !plan.photo && !plan.championship && plan.event.empty();
}

bool SuspendedRace::exists(const gt4r::App& app) { return host::is_file(path(app)); }

void SuspendedRace::save(gt4r::App& app, const tour::Events& events, const RideLog& log,
                         const race::Session& world, int limit, bool visible) {
    if (!supports(log.plan) || world.done || world.rules.online || world.rules.playback ||
        world.field.steps != log.steps.size() || world.held_ticks != log.countdown.size())
        throw FormatError("A complete live recording is needed to suspend.");
    auto file = log.file(events, false);
    IniDocument meta;
    meta.set("race", "options", pack(limit, visible));
    meta.set("race", "mods", vfs::structural_mod_manifest(app.vfs()->mods()).sha256);
    meta.set("race", "state", state_of(world));
    const auto text = meta.serialize();
    file.other.emplace_back(kSuspend, Bytes(text.begin(), text.end()));
    const auto bytes = file.encode();
    if (!recording::bounded(bytes) || !host::make_dirs(app.games_dir()) || !host::write_safely(path(app), bytes))
        throw FormatError("Could not write the suspended race.");
}

SuspendedRace SuspendedRace::load(gt4r::App& app, const tour::Events& events) {
    SuspendedRace run;
    const auto data = read_slot(app);
    run.file_id = gt4r::save::crc32(data);
    const auto file = RideLog::File::decode(data);
    const auto* section = file.section(kSuspend);
    if (!section || section->empty() || section->size() > 4096)
        throw FormatError("Invalid suspended race.");
    const auto meta = IniDocument::parse({reinterpret_cast<const char*>(section->data()), section->size()});
    if (meta.get("race", "mods") != vfs::structural_mod_manifest(app.vfs()->mods()).sha256)
        throw FormatError("Restore the mods used to suspend this race.");
    tour::storage::unpack(meta.get("race", "options").value_or(""), run.limit, run.visible);
    run.expected = meta.get("race", "state").value_or("");
    run.inputs = RideLog::read(events, file);
    if (run.expected.empty() || run.limit < 0 || run.limit > 32767 || run.inputs.steps.empty() ||
        !supports(run.inputs.plan) || run.inputs.replay_ghost)
        throw FormatError("Invalid suspended race settings.");
    return run;
}

bool SuspendedRace::restore(race::Session& world, RideLog& log, unsigned budget) const {
    // Use the live recorder so splits, best laps and a later suspension
    // include the whole race. Never publish a result during restoration.
    while (budget-- && log.steps.size() < inputs.steps.size()) {
        if (log.countdown.size() < inputs.countdown.size()) {
            log.hold(world, inputs.countdown[log.countdown.size()], int(inputs.countdown.size() - log.countdown.size()));
            continue;
        }
        const auto& step = inputs.steps[log.steps.size()];
        if (step.reset & 1) world.reset(0);
        const auto before = log.steps.size();
        log.record(world, step);
        if (world.done || log.steps.size() != before + 1) throw FormatError("The suspended race ended early.");
    }
    if (log.steps.size() < inputs.steps.size()) return false;
    if (state_of(world) != expected) throw FormatError("The restored race differs from the saved race.");
    return true;
}

void SuspendedRace::remove_if_current(gt4r::App& app, u32 file_id) {
    // A second process can have saved a newer race while this one ran.
    try {
        if (exists(app) && gt4r::save::crc32(read_slot(app)) == file_id && !host::remove(path(app)))
            LOG_WARN("Could not remove the completed TT race");
    } catch (const std::exception& e) {
        LOG_WARN("Preserving suspended race: %s", e.what());
    }
}
} // namespace tt::game
