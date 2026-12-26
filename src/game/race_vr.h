#pragma once

#if GT3R_XR
#include "game/visual.h"
#include "xr/xr_session.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace tt::game {
// The bike camera already includes TT's suspension, rider position and lean.
// Locate the headset relative to that pose once, then draw both eyes from the
// same simulation tick. Only the HUD is drawn into the transparent panel.
struct HeadsetRide {
    gt3r::xr::Session* session = nullptr;
    render::Mat4 base, reflection;

    void begin(gt3r::xr::Session* xr, ViewPose& pose, float& aspect, bool mounted) {
        if (!xr || !xr->settings().stereo || !xr->eyes_valid()) return;
        for (int i = 0; i < 2; ++i) {
            const auto& eye = xr->eye(i);
            if (!eye.canvas || eye.width <= 0 || eye.height <= 0) return;
        }
        session = xr;
        reflection = pose.view;
        base = render::inverse(pose.view);
        if (!mounted || xr->settings().level_horizon) {
            const float yaw = std::atan2(pose.view.at(2,0), pose.view.at(2,2));
            base = render::translate(pose.eye) * render::rotate_y(yaw);
        }
        if (mounted) {
            const auto& st = xr->settings();
            base = base * render::translate({0, st.seat_height, -st.seat_forward});
        }
        const auto head = base * xr->head().matrix();
        pose.eye = head.transform_point({0,0,0});
        pose.view = render::inverse(head);
        // Conservative symmetric lens for shared culling. The actual image
        // uses each runtime-provided asymmetric projection below.
        float h = 0.05f, w = 0.05f;
        for (int i = 0; i < 2; ++i) {
            const auto& e = xr->eye(i);
            h = std::max({h, -e.tan_down, e.tan_up});
            w = std::max({w, -e.tan_left, e.tan_right});
        }
        aspect = w / h;
        pose.fov = 2 * std::atan(h / .75f);
    }

    void draw(SDL_Renderer* renderer, const ViewPose& pose, float far_plane, Items& items,
              render::DrawOptions options, render::View3D& left, render::View3D& right) const {
        options.reflection_view = reflection;
        // The sky follows the eye so it has no binocular parallax.
        std::vector<std::pair<size_t,render::Mat4>> sky;
        for (size_t k = 0; k < items.size(); ++k) {
            const auto& t = items[k].transform;
            if (t.at(0,3)==pose.eye.x && t.at(1,3)==pose.eye.y && t.at(2,3)==pose.eye.z)
                sky.emplace_back(k,t);
        }
        for (int i = 0; i < 2; ++i) {
            const auto& e = session->eye(i);
            const auto world = base * e.pose.matrix();
            const auto eye = world.transform_point({0,0,0});
            for (const auto& [k,t] : sky) items[k].transform = render::translate(eye-pose.eye) * t;
            SDL_SetRenderTarget(renderer, e.canvas);
            SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
            SDL_RenderClear(renderer);
            (i == 0 ? left : right).draw(renderer, {0,0,float(e.width),float(e.height)},
                render::inverse(world), e.projection(pose.near,far_plane), eye, items, options);
        }
        for (const auto& [k,t] : sky) items[k].transform = t;
        SDL_SetRenderTarget(renderer, session->canvas());
        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 0);
        SDL_RenderClear(renderer);
        session->submit_stereo();
    }
};
} // namespace tt::game
#endif
