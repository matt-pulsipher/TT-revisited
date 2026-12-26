#pragma once

#include "tt/rider_targets.h"

namespace tt::fall {
using posture::F;
using posture::V3;
using posture::Quat;
using posture::Mat3;

// DynamDoll segment order at 3C4F40. The head probe belongs to the
// shoulder segment, and hands and feet follow the solved chain.
constexpr std::array<int, 11> nodes{
    posture::kPelvis, posture::kMiddleSpine, posture::kScapula,
    posture::kLUpperArm, posture::kRUpperArm, posture::kLForearm, posture::kRForearm,
    posture::kLThigh, posture::kRThigh, posture::kLShank, posture::kRShank};

struct Rate {
    F step, drag, spin_drag, max_speed, max_spin;
};

struct Body {
    F mass{};
    V3 inertia{};
    Mat3 inverse_inertia{};
    V3 force{}, position{}, velocity{}, acceleration{}, torque{};
    Quat rotation = posture::identity();
    V3 spin{}, angular_acceleration{}, half_size{}, offset{};

    static Body segment(unsigned index);
    void place(V3 origin,Quat orientation);
    V3 corner(unsigned index) const;
    F penetration(V3 normal,F d) const;
    V3 point_velocity(V3 local) const;
    V3 point_acceleration(V3 local) const;
    void apply_joint(V3 local,V3 world_force);
    void contact_force(V3 local,V3 normal,F load,F friction,F moment);
    void impact(V3 local,V3 normal,F inverse_mass,F friction,F restitution);
    void resolve();
    void advance(Rate rate);
};

// D+1080. The same probe follows the scapula during launch, ground
// and wall detection. The contact point and flags are independent of
// the two offsets used to place it.
struct Head {
    V3 offset{};                               // +1080 shoulder-local center
    F radius=F::raw(0x3da3d70a);               // +1090
    V3 cranium{F{},F::raw(0x3d999999),F{}};    // +10A0 cranium-local center
    V3 contact{};                              // +10B0 lowest point
    bool impact=false,resting=false;           // +10C0,+10C4
    V3 center(const Body& shoulder) const;
    void clear() {impact=resting=false;}
};

} // namespace tt::fall
