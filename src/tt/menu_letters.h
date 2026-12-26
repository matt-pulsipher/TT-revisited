#pragma once

#include "gt4r/menu/kanji_font.h"

namespace tt {
// The host UI borrows the largest menu face. In TT's jp_menu.kf each
// face has a pair of palettes. Use the second (ink over transparency),
// just as the disc pages do. Index 1 is clear and 15 is solid ink.
inline std::optional<std::vector<gt3r::u8>> menu_letter(const gt4r::menu::KanjiFont& font,
                                                       const gt4r::menu::KanjiFace& face, gt3r::u32 code) {
    if (font.faces.size() != 2 || font.palettes.size() != 4)
        return gt4r::menu::letter_coverage(face, code);
    int cell = face.cell(code);
    if (cell < 0 && code == 0xff65) cell = face.cell(0x30fb);
    if (cell < 0 && code != 0x3000) return std::nullopt;
    const auto& palette = font.palettes[&face == &font.faces.front() ? 1 : 3];
    std::vector<gt3r::u8> alpha(size_t(face.cell_width) * size_t(face.cell_height));
    if (cell >= 0)
        for (int y = 0; y < face.cell_height; ++y)
            for (int x = 0; x < face.cell_width; ++x)
                alpha[size_t(y) * face.cell_width + x] = gt3r::u8(palette[face.pixel(cell, x, y)] >> 24);
    return alpha;
}
} // namespace tt
