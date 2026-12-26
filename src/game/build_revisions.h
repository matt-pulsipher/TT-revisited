#pragma once

#include "base/build_info.h"
#include "tt_revision.h"

#include <array>
#include <string>
#include <utility>

namespace tt::game {
// GT4's own build information includes its original nested engine pin.
// TT selects GT3 independently. Report the trees the executable used.
inline std::array<std::pair<const char*, std::string>, 3> build_revisions() {
    const auto& engines = gt3r::build_info();
    gt3r::SourceInfo app;
    app.revision = tt::revision;
    app.state = !tt::status_known ? gt3r::TreeState::Unknown :
                tt::dirty ? gt3r::TreeState::Modified : gt3r::TreeState::Clean;
    return {{{"TT revision", app.revision_text()},
             {"GT4 revision", engines.source.revision_text()},
             {"GT3 revision", engines.engine.revision_text()}}};
}
} // namespace tt::game
