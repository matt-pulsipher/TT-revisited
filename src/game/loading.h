#pragma once

#include "formats/tex1.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace tt::game {
// The logo is a TT.VOL picture. The rotating light lives in the running
// program instead. Draw two opposite trails of nine antialiased dots.
// The program advances one dot every third tick (1047A0).
inline gt3r::Tex1::Image loading_dots() {
    gt3r::Tex1::Image image;
    image.width = image.height = 64;
    image.rgba.resize(64 * 64);
    for (int i = 0; i < 18; ++i) {
        const float angle = float(i) * std::numbers::pi_v<float> / 9;
        const float x = 31.5f + 18.5f * std::cos(angle);
        const float y = 31.5f + 18.5f * std::sin(angle);
        const auto phase = (i + 3) % 9;
        const gt3r::u32 shade = phase == 8 ? 106 : 14 + 25 * phase;
        for (int v = int(y) - 2; v <= int(y) + 3; ++v)
            for (int u = int(x) - 2; u <= int(x) + 3; ++u) {
                const float coverage = std::clamp(2.55f - std::hypot(float(u) - x, float(v) - y), 0.f, 1.f);
                if (coverage > 0)
                    image.rgba[64 * v + u] = (gt3r::u32(coverage * 255) << 24) | (shade * 0x010101u);
            }
    }
    return image;
}
} // namespace tt::game
