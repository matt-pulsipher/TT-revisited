#pragma once

#include "gt4r/menu/game_internal.h"
#include "gt4r/save/host_files.h"
#include <algorithm>

namespace tt::tour {
// The ordinary and film/print managers share the disc's space query.
inline int free_kb(gt4r::menu::Runtime& runtime) {
    // As in GT4R, a native library has no shared 8 MB limit. 8000 is
    // the disc scripts' sentinel for an unformatted memory card.
    if(!runtime.config().console_card)return 7999;
    // Console mode counts one KB for the directory and rounds each file up.
    const auto& root=runtime.data_dir();
    if(root.empty())return 7999;
    int free=std::max(0,7999-gt4r::menu::photos_kb(runtime));
    const auto account=[&](const char* path,const char* extension) {
        for(const auto& file:gt4r::host::entries(root+path)) {
            if(file.dir || !file.name.ends_with(extension))continue;
            const auto bytes=std::min<gt4r::u64>(file.size,gt4r::u64(free)*1024);
            free-=int((bytes+1023)/1024);
        }
    };
    account(runtime.region()=="us"?"/tt/riders":"/riders",".ttr");
    account("/replays",".ttrp");
    return free;
}
} // namespace tt::tour

