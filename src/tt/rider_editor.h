#pragma once
#include "tt/bike_rig.h"
#include "tt/rider_targets.h"
#include "tt/riding_form.h"

namespace tt::riding {
// 424CA8. Loaded tire sections and the original fork construction
// determine the position and pitch of a banked showroom bike.
struct EditorMount {
    explicit EditorMount(gt4r::ByteSpan block);
    RiderFrame place(posture::F degrees) const;
private:
    struct Wheel { posture::F y,z,ring,half; };
    std::array<Wheel,2> wheels;
};

// ModelViewFace keeps the lean spring on the model group. A form
// change copies the profile without resetting this state.
struct EditorMotion {
    posture::F bank{},velocity{};
    void step(posture::F roll);
    RiderTargets pose(posture::Skeleton& rider,const BikeRig& rig,const Form& form,
                      const RiderFrame& frame,posture::F steer) const;
};
} // namespace tt::riding
