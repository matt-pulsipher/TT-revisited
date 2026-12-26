#include "tt/rider_feet.h"
#include "tt/rider_arms.h"

#include <iostream>
#include <stdexcept>

namespace {
using namespace tt::posture;
using Foot=tt::FootReturn;
void check(bool ok,const char* message) {
    if(!ok)throw std::runtime_error(message);
}
void gates() {
    check(Foot::peg(0,F::raw(0x4031c71c),F{},F{}),"Left threshold is inclusive");
    check(!Foot::peg(0,F::raw(0x4031c71b),F::raw(0xbd4ccccc),f(1)),"No left brake veto");
    check(Foot::peg(0,F{},F::raw(0xbd4ccccd),F{}),"Weight shifted to the other side");
    check(Foot::peg(1,F::raw(0xbce38e37),F{},F{}),"Right threshold is inclusive");
    check(!Foot::peg(1,f(-1),f(-1),F::raw(0x3dcccccc)),"Exact pedal threshold");
    check(Foot::peg(1,f(-1),f(-1),F::raw(0x3dcccccd)),"Separate pedal");
    check(Foot::steep(f(-1.3f),F{}) && !Foot::steep(f(1.3f),f(.3f)),"Bank relative to the road");
}
void returns() {
    constexpr auto draw=[](std::uint32_t s){return s*0x0900d309u+1;};
    std::uint32_t seed=0;
    Foot foot;
    check(foot.advance(false,true,seed)==Foot::Support && seed==0,"Support does not draw");
    // The first draw is 1. A hold shorter than one tick starts swinging
    // immediately. The new swing timer also loses this tick.
    check(foot.advance(true,false,seed)==Foot::Swing && seed==draw(draw(0)),"Short hold");
    check(f(.08f)<foot.time && foot.time<f(.09f),"First swing step");
    for(int i=0;i<8;++i)foot.advance(true,false,seed);
    check(foot.phase==Foot::Peg && foot.time==F{} && seed==draw(draw(0)),"End of swing");
    seed=16;
    foot.advance(false,false,seed);
    check(foot.advance(true,false,seed)==Foot::Hold && seed==draw(16),"Long hold");
    check(foot.advance(false,false,seed)==Foot::Support && foot.time==F{},"Foot down cancels hold");
    check(foot.advance(true,true,seed)==Foot::Peg && seed==draw(draw(draw(16))),"Steep return takes both draws");
}
void arms() {
    tt::riding::Arms arms{};
    tt::RidingRecord r{};
    tt::grips::Targets bars{};
    bars.grip[0]={f(-.4f),f(.6f),f(-.5f)};
    bars.grip[1]={f(.4f),f(.6f),f(-.5f)};
    arms.advance(r,bars,{},f(.5f),false,false,false,false,false);
    check(r.at(0x38)==bars.grip[0].x && r.at(0x44)==bars.grip[1].x,"Hand placement");
    bars.grip[0].x=f(-.35f);
    arms.advance(r,bars,{},f(.5f),false,false,false,false,false);
    check(r.at(0x38)==bars.grip[0].x && arms.velocity[0].x==F{},"Steering has no hand lag");
    arms.advance(r,bars,{},f(.5f),false,false,false,false,true);
    check(r.at(0x38)<bars.grip[0].x && r.at(0x44)==bars.grip[1].x && r.at(0x80)<r.at(0x84),"Left gesture");
}
} // namespace
int main()try {
    gates(); returns(); arms();
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
