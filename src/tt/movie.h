#pragma once

#include "gt4r/menu/faces_movie.h"
#include "video/movie.h"

namespace tt {
// TT 1B2D98 and Online 356110. Despite the script setter at 1D0C50,
// 1B2F1C passes track zero even when the face names a particular track.
struct MovieSound { int kind, track; };
constexpr MovieSound movie_sound(const gt4r::menu::MovieFaceSettings& face) {
    return {face.audio ? (face.ac3 ? 2 : 1) : 0, 0};
}
bool has_ac3_decoder();
std::unique_ptr<gt3r::video::Movie> open_movie(gt3r::Vfs& vfs, const std::string& path,
                                               const gt4r::menu::MovieFaceSettings& face);
} // namespace tt
