// A full detached frame, including both the detailed and the reduced
// contact paths. The separate phase tests check the individual impulses.
#include "tt/rider_getup.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
namespace fall=tt::fall;
void check(bool ok,const char* message) {
    if(!ok)throw std::runtime_error(message);
}
Skeleton seated(float height) {
    const float dimensions[]={.3f,.42f,.44f,.20f,.10f,.12f,.14f,.16f,.06f,.10f,.10f,1.f,.28f,.26f,.08f};
    std::array<F,15> sizes{};
    for(int i=0;i<15;++i)sizes[i]=f(dimensions[i]);
    auto pose=build_skeleton(sizes);
    pose[kPelvis].q=about_x(f(.1f));
    pose[kLUpperArm].q=about_y(f(.1f));
    pose[kLShank].q=about_x(f(-.32f));
    fall::writeback::place_skeleton(pose,{f(.4f),f(height),f(-.1f)});
    return pose;
}

void flight(int slots,bool detail) {
    fall::Detached rider;
    fall::Scene scene;
    int floors=0,walls=0;
    scene.detail=detail;
    scene.lookup=[&](V3) {++floors;return scene.ground;};
    scene.edges=[&](const auto&,auto,auto&) {++walls;};
    fall::LaunchInput input{};
    input.seat_zero=true;
    input.gain=f(1);
    input.field_count=slots;
    input.velocity.x=f(1);
    input.seed=4;
    input.origin={F{},f(2),F{}};
    const auto initial=seated(2);
    const auto launch=rider.launch(initial,input,scene);
    const unsigned n=detail?3:2;
    check(launch.state.substeps==n,"Field size chooses integration count");
    for(const auto& b:rider.doll.body)
        check(b.velocity.x==f(1) && b.mass>F{},"Each body receives the launch velocity");
    const auto saved=rider;
    rider.advance(scene,input.origin,{});
    check(floors==int(11*n),"Each body needs a new ground plane every substep");
    check(walls==int(detail?n+2:2),"Substep, pose and first-frame wall groups");
    check(rider.skeleton[kPelvis].pos.y<initial[kPelvis].pos.y,"Gravity moves the detached skeleton");
    check(rider.skeleton[kLFoot].pos.y!=initial[kLFoot].pos.y,"Display bones follow the solved chain");
    check(rider.doll.clock.first_contact<f(0),"No floor contact above the road");
    check(rider.doll.clock.time==rider.doll.state_time,"Uninterrupted airborne time");
    const auto after=rider;
    rider.advance(scene,input.origin,{});
    check(walls==int(detail?2*n+3:3),"Initial bike-to-pelvis test runs just once");
    auto restored=saved;
    restored.advance(scene,input.origin,{});
    for(int i=0;i<kNodes;++i) {
        const auto& b=restored.skeleton[i];
        const auto& expected=after.skeleton[i];
        check(b.pos.x==expected.pos.x && b.pos.y==expected.pos.y && b.pos.z==expected.pos.z &&
              b.q.x==expected.q.x && b.q.y==expected.q.y && b.q.z==expected.q.z && b.q.w==expected.q.w,
              "A copied seat reproduces all 20 bones");
    }
    for(int i=0;i<55;++i)rider.advance(scene,input.origin,{});
    check(F{}<=rider.doll.clock.first_contact,"The falling rider reaches the ground");
    for(const auto& b:rider.skeleton.bone) {
        const auto q=b.q;
        check(std::isfinite(b.pos.y.host()) && std::abs((q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w).host()-1.f)<.001f,
              "Reassembled rotations remain normalized");
    }
}

void recovery() {
    fall::Scene scene;
    fall::Detached rider;
    fall::LaunchInput in{};
    in.field_count=1;
    rider.launch(seated(.4f),in,scene);
    scene.lookup=[](V3){return fall::Plane{axis_y(),f(-10)};};
    for(const auto& plane:rider.doll.ground_planes(scene))
        check(plane.d==F{},"Separate overhead deck fails the pelvis distance test");
    rider.doll.state=0;
    unsigned calls=0;
    const auto lookup=[&](F time) {
        ++calls;
        check(time==scene.rate.step*f(float(calls)),"Motion clock advances before sampling");
        fall::Rotations turns{};
        for(auto& turn:turns)turn=matrix(identity());
        return turns;
    };
    auto no_clip=rider;
    no_clip.advance(scene,{},{});
    rider.advance(scene,{},lookup);
    check(rider.skeleton[kLHand].pos.x==no_clip.skeleton[kLHand].pos.x,
          "Zero elapsed time has zero blend");
    rider.advance(scene,{},lookup);
    check(calls==2,"Recovery motion sampled once per tick");
    // A held sequence clamps slightly below its wrap point. When the
    // clock stops there, the original skips the physical step too.
    const F end=rider.rising.time+scene.rate.step*f(.5f);
    const F stopped=end-scene.rate.step*F::raw(0x3a83126e);
    const auto hold=[&](F time) {
        check(time==stopped,"Recovery sequence holds just before its end");
        fall::Rotations turns{};
        for(auto& turn:turns)turn=matrix(identity());
        return turns;
    };
    rider.advance(scene,{},hold,end);
    check(rider.rising.time==stopped,"Stored time is the held sample time");
    const auto clock=rider.doll.clock.time;
    const auto hand=rider.skeleton[kLHand].pos.x;
    rider.advance(scene,{f(100),F{},F{}},hold,end);
    check(rider.doll.clock.time==clock && rider.skeleton[kLHand].pos.x==hand,
          "Held motion preserves the body clock and pose");
    const auto target=seated(10);
    fall::GetUp::blend(rider.skeleton,target,f(1));
    check(rider.skeleton[kPelvis].pos.y==f(10),"Full blend reaches destination");
}
}

int main() {
    flight(1,true);
    flight(2,true);
    flight(4,false);
    recovery();
    std::cout<<"TT detached rider frames passed\n";
}
