#include "game/replay_benchmark.h"

#include <SDL3/SDL_timer.h>

namespace tt::game {
void ReplayBenchmark::prepare(race::Session& world, const RideLog& log) {
    const auto start = world.capture();
    while (world.field.steps < log.steps.size()) {
        const auto before = world.field.steps;
        if ((before % 64) == 0 && report.check_timeout(SDL_GetTicksNS())) return;
        if (!log.play(world) || world.field.steps != before + 1) {
            report.fail("TT replay stopped before the last recorded input");
            return;
        }
    }
    expected = world.capture();
    if (!world.restore(start)) {
        report.fail("Cannot restore the start of the TT replay");
        return;
    }
    gt3r::benchmark::ReplayFacts facts;
    facts.course = log.plan.track;
    facts.car = log.plan.model;
    facts.input_frames = gt3r::u32(log.steps.size());
    facts.exact_record_frames = expected->steps;
    facts.tick_hz = 60;
    report.note_playback_start(facts);
}

bool ReplayBenchmark::matches(const race::Session& world) const {
    if (expected->bikes.size() != expected->entries.size() ||
        expected->clock.race != world.clock.race || expected->seed != world.field.seed ||
        expected->bikes.size() != world.field.bikes.size() || expected->entries.size() != world.entries.size()) return false;
    for (size_t i = 0; i < expected->bikes.size(); ++i) {
        const auto& bike = world.field.bikes[i];
        if (expected->bikes[i].state.bytes != bike.state.bytes || expected->bikes[i].driver.bytes != bike.driver.bytes ||
            expected->entries[i].time != world.entries[i].time || expected->entries[i].best != world.entries[i].best) return false;
    }
    return true;
}

void ReplayBenchmark::tick(const race::Session& world, gt3r::u32 previous) {
    if (world.field.steps != previous + 1) return report.fail("TT replay did not advance by one tick");
    report.note_sim_ticks(1);
    if (world.field.steps == expected->steps) report.finish(matches(world), world.field.steps);
}
} // namespace tt::game
