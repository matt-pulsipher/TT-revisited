#pragma once

#include "tt/rider_spring.h"
#include "tt/rider_lean.h"
#include "tt/riding_form.h"

namespace tt::riding {

// Both getters start from the signed profile index and the power of ten
// in the form selected by the user, then apply TT's unit conversion.
F length_setting(const Form& form,int index);
F angle_setting(const Form& form,int index);
F pelvis_angle(F hang);

struct TorsoInput {
    V3 base{},previous{};
    F speed{},shift{},followed{},hip_turn{};
    bool standing{},tucked{},steep_pitch{},steep_bank{},braking{},raised{},swing{},placed{};
};
struct Torso {
    fall::TorsoLean lean{};
    V3 saddle_velocity{};                 // J+9C..A4
    F hip_yaw_rate{},hip_roll_rate{};     // J+200/204
    F head_goal{},head_rate{};            // J+1F8/1F4
    F tuck{},tuck_rate{};                 // J+2B0/2B4
    F pitch_goal{},pitch_alt_goal{};      // J+220/238
    int mode=0;                           // J+1D68
    void advance(RidingRecord& pose,const Form& form,const TorsoInput& in);
};

} // namespace tt::riding
