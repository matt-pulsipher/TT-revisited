#pragma once

#include "gt4r/app/benchmark.h"
#include "tt/race_session.h"
#include "tt/ride_log.h"

#include <optional>

namespace tt::game {

// A TT replay stores inputs. Run them once without rendering, then check
// the measured playback against that result, including every AI rider.
class ReplayBenchmark {
    gt4r::BenchmarkSession& report;
    std::optional<race::Session::Snapshot> expected;
    bool matches(const race::Session& world) const;
public:
    explicit ReplayBenchmark(gt4r::BenchmarkSession& report) : report(report) {}
    void prepare(race::Session& world, const RideLog& log);
    void tick(const race::Session& world, gt3r::u32 previous);
    bool ready() const { return expected.has_value(); }
};
} // namespace tt::game
