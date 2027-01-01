#pragma once
#include "tt/rider_pose.h"
#include <optional>
#include "tt/rider_clearance.h"
#include "tt/rider_getup.h"
#include "tt/rider_velocity.h"

namespace tt {

// The per-seat state owned by a running game, ghost or replay checkpoint.
// The course, immutable motion data and rest dimensions stay with the host.
struct RiderState {
    RiderPose riding;
    fall::SeatedMotion motion{};
    fall::Detached detached{};
    posture::Skeleton seated{};
    std::uint32_t seed=0x8ba29f87;
    struct ExhaustFrame {
        std::uint32_t seed;
        stride::Plane ground;
    };
    std::optional<ExhaustFrame> exhaust;
    bool ready=false,placed=false,buffer=false,reduced=false; // base seat +3B28
    const posture::Skeleton& skeleton() const {return detached.active?detached.skeleton:seated;}
    void place(const motion::Machine& bike,const BikeRig& rig,
               const posture::Skeleton& rest,const motion::Field* field);
    void advance(const motion::Machine& bike,const BikeRig& rig,
                 const posture::Skeleton& rest,bool reset,const motion::Field* field,
                 const fall::RecoveryClip* clip,posture::V3 driver_shift={});
    fall::clearance::Clearance check_wall(motion::Machine& bike,const BikeRig& rig,
                                           const fall::walls::EdgeQuery& edges);
    static bool full_solve(unsigned slot,unsigned count,bool buffer,bool forced=false,
                           bool reduced=false,bool override_slot=false);
    static constexpr std::uint32_t draw(std::uint32_t seed) {return seed*0x0900d309u+1;}
    static std::uint32_t finish_seed(std::uint32_t seed,posture::V3 angles);
    static posture::F signed_speed(posture::V3 angles,posture::V3 velocity,posture::F speed);
};
} // namespace tt
