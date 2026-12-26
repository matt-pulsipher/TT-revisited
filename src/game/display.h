#pragma once

namespace tt::game {
// SCUS-97502 at 640 x 480. The same displacement is visible on the
// title, menu pages, both race displays and their overlaid movies.
// Apply once, before the host scales the picture. Pointer input inverts it.
inline constexpr float page_top = -2.f;
} // namespace tt::game

