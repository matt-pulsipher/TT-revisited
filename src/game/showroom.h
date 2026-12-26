#pragma once

#include "game/catalog.h"
#include "gt4r/app/app.h"
#include "render/view3d.h"

namespace tt::game {
// A live turntable shared by the garage, event setup and bike selection.
class Showroom {
    std::unique_ptr<gt3r::render::View3D> view;
    std::unique_ptr<gt3r::render::GpuModel> model;
    gt3r::render::OrbitCamera camera;
    std::string loaded, error;
    double time = 0;
    int paint = -1;
    bool per_pixel = false;

public:
    void advance(double dt);
    void draw(gt4r::App& app, gt3r::Ui& ui, const Bike& bike, int color, SDL_FRect rect,bool overlay=false);
    void event(const SDL_Event& event) { camera.handle_event(event); }
};
} // namespace tt::game
