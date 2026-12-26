#pragma once
#include "tt/riding_form.h"
#include "gt4r/menu/native.h"

namespace tt::riding {
// Both MGame and MModelViewFace copy an MRidingForm at the call.
// Later changes to the script object must not mutate either copy.
inline Style read_style(const gt4r::script::Value& value) {
    auto object=value.as<gt4r::menu::Object>();
    if(!object)return preset(1);
    auto get=[&](const char* key){return int(object->number(key));};
    auto style=preset(get("form"),std::clamp(get("riderHeight"),120,220));
    for(size_t i=0;i<style.values.size();++i) {
        const auto s=limits(i,style.type);
        style.values[i]=std::clamp(get(s.label),s.min,s.max);
    }
    return style;
}
} // namespace tt::riding
