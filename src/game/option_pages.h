#pragma once

#include "gt4r/menu/app_button.h"
#include "gt4r/menu/runtime.h"

namespace tt::game {

// The top-level tiles and a direct script link are separate ways into
// Options. The latter can leave the original dialog alive behind the
// host editor. Only its Cancel action should reach it.
struct OptionPage {
    using Way=gt4r::menu::AppButton;
    using Key=gt4r::menu::Key;
    using Runtime=gt4r::menu::Runtime;
    Way way=Way::None;
    explicit OptionPage(Runtime& r) {
        if(!r.finished() && r.project() && r.current_page())
            way=gt4r::menu::app_button(r.project()->name(),r.current_page()->name);
    }
    bool hidden() const {return way==Way::Keys || way==Way::Display;}
    bool allows(Key key) const {return !hidden() || key==Key::Cancel;}
    static int player(Runtime& r) {
        auto* page=r.current_page();
        if(!page || page->name!="KeyconfigRoot")return 0;
        const auto port=r.vm().lookup("TTOptionProject::KeyconfigRoot::port");
        return port.is_number() && port.as_float()==1?1:0;
    }
};

} // namespace tt::game
