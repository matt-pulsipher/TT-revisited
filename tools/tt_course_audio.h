#pragma once
#include "tt_race.h"
#include "tt/assets.h"

namespace tt {
int check_sound_stream(gt3r::ByteSpan ram,const char* path);
int check_sound_output(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume);
int check_sound_pool(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume);
int check_sound_scene(gt3r::ByteSpan ram,const Race& race,gt3r::Volume& volume);
int check_course_audio(gt3r::ByteSpan ram,const Race& race,const gt3r::Volume& volume,gt4r::db::SpecDb& db);
}
