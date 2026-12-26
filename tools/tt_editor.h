#pragma once
#include "tt/assets.h"
#include "tt/riding_form.h"
#include <string_view>

namespace tt {
Form stage_form(gt3r::Bytes& ram,gt3r::u32 entry,std::string_view preset);
int check_form_balance(gt3r::ByteSpan ram);
int check_rider_editor(gt3r::ByteSpan ram,const gt3r::Volume& volume,gt4r::db::SpecDb& db);
}
