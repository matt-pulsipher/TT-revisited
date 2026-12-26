#pragma once

#include "base/ee_float.h"
#include "gt4r/menu/faces_car.h"
#include <algorithm>
#include <cmath>

namespace tt::studio {
// MCarModel 13C0A8. TT adds a third mode to the GT4 turntable. The
// selection page reads current_ry back to choose the next stop, so keep
// the EE step and rounding even when the host draws at a different rate.
inline void advance(gt4r::menu::CarMotion& m) {
    using gt3r::ee::F;
    const auto follow = [](float now, float target, float rate) {
        return F(now) + (F(target) - F(now)) * F(rate);
    };
    F alpha = follow(m.cur_alpha, m.alpha, m.alpha_speed) + F(m.alpha_step);
    m.cur_alpha = std::clamp(alpha.host(), 0.f, 1.f);
    if (m.motion == 0) return;
    if (m.motion == 1 || m.motion == 3) {
        constexpr auto dt = F::raw(0x3c888888);
        F yaw(m.yaw), distance = F(m.r[1]) - yaw;
        if (distance < F{}) distance += F(360);
        const bool slowing = m.motion == 3 && distance < F(30);
        // 4AFD60, 4AFE20. Keep moving forward. In the last thirty
        // degrees the torque falls and the drag rises.
        const F ratio = slowing ? distance / F(30) : F(1);
        if (ratio > F{}) {
            F velocity = F(m.spin_velocity) + (F(m.spin_force) + ratio * F(80)) * dt;
            velocity -= velocity * (F(4) / ratio) * dt;
            yaw += velocity * dt;
            m.spin_velocity = velocity.host();
            m.spin_force = 0;
        }
        if (slowing && (ratio <= F{} || yaw > F(m.r[1]))) {
            yaw = F(m.r[1]);
            m.spin_force = m.spin_velocity = 0;
            m.motion = 0;
        }
        m.yaw = std::fmod(yaw.host(), 360.f);
        if (m.yaw < 0) m.yaw += 360;
    } else if (m.motion == 2) {
        m.yaw = follow(m.yaw, m.r[1], F::raw(0x3e4ccccc).host()).host();
    }
    for (int i = 0; i < 3; ++i) m.cur[i] = follow(m.cur[i], m.t[i], m.pos_speed).host();
    m.cur_rx = follow(m.cur_rx, m.r[0], m.rot_speed).host();
    m.cur_rz = follow(m.cur_rz, m.r[2], m.rot_speed).host();
}
} // namespace tt::studio
