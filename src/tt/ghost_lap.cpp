#include "tt/ghost_lap.h"
#include "tt/bike_recovery.h"

namespace tt::game {
using gt3r::u32;
using motion::F;

GhostLap::GhostLap(Session& shadow,const RideLog& input,Notify changed):
    ride(shadow),log(input),notify(std::move(changed)),
    first(u32(log.ghost_lap().first)),last(u32(log.ghost_lap().last)),time(log.ghost_lap().time),
    license(log.plan.mode==Mode::License),target(first) {
    if(!time || first>=last || last>log.steps.size() || (!log.plan.timed() && !license) || !log.plan.grid.empty() ||
       ride.entries.size()!=1)throw gt3r::FormatError("Expected one recorded TT lap");
}

bool GhostLap::adopt(const Session& live,const Session::Snapshot& start) {
    if(license || start.steps!=first || !ride.restore_ghost(live,start))return false;
    save_start();
    return true;
}

bool GhostLap::prepare(u32 budget) {
    if(mark)return true;
    while(ride.held_ticks<log.countdown.size() || ride.field.steps<first) {
        if(!budget)return false;
        --budget;
        if(!log.play_hold(ride) && !log.play(ride))
            throw gt3r::FormatError("Ghost recording ended before the start line");
        if(notify)notify(Action::Update);
    }
    if(ride.field.steps!=first)throw gt3r::FormatError("Invalid ghost start step");
    save_start();
    if(notify)notify(Action::Save);
    return true;
}

void GhostLap::save_start() {
    // 300070 copies the crossing, then calls 2E6FE0 before the
    // fractional alignment. Repeat laps can share this reset state.
    auto& bike=ride.field.bikes.front();
    if(log.replay_ghost)log.replay_ghost->restore_wheels(bike.state.bytes);
    if(!license)motion::reset_view(bike);
    mark=ride.capture();
}

void GhostLap::restore() {
    if(!mark || !ride.restore(*mark))throw gt3r::FormatError("Invalid ghost start");
    if(notify)notify(Action::Restore);
}

GhostLap::Snapshot GhostLap::capture()const {
    return {ride.capture(),target,live_fraction,lap_offset,live_laps,showing,aligned,ahead};
}
bool GhostLap::restore(const Snapshot& saved) {
    if(!mark || !ride.restore(saved.session))return false;
    target=saved.target;
    live_fraction=saved.live_fraction;
    lap_offset=saved.lap_offset;
    live_laps=saved.live_laps;
    showing=saved.showing;
    aligned=saved.aligned;
    ahead=saved.ahead;
    return true;
}

bool GhostLap::restart(const RideLog& input) {
    // A promoted best lap can share a growing RideLog with its successor.
    if(&input!=&log || first!=input.first || last!=input.last || time!=input.best)return false;
    if(mark)restore();
    target=first;
    live_fraction={};
    lap_offset=live_laps=0;
    showing=aligned=ahead=false;
    return true;
}

void GhostLap::sync(Session& live,bool rewind,RideLog* recording) {
    // 3A2CC0 restores the crossing immediately. Never defer the extra
    // ghost turn (and its two draws) to a later live controller step.
    if(!mark)prepare(~u32{});
    else if(rewind)restore();
    const auto& step=ride.field.steps;
    F share{};
    const bool align=!license && !aligned;
    if(align) {
        // 3A2CC0 subtracts the recorded fraction before storing F+470.
        // A negative share advances just the ghost for one tick, then
        // wraps the fraction. The offset stays fixed until the next line.
        const auto& saved=mark->entries.front();
        share=live_fraction-saved.line_fraction;
        if(share<F{}) {
            share+=F(1.f);
            ++target;
            // 3A2D6C runs 2F2140 for slot one alone. It advances
            // the shared wheel stream as well as the ghost's input.
            live.field.ghost_draws();
            if(recording && live.field.steps && recording->steps.size()>=live.field.steps)
                recording->steps[live.field.steps-1].ghost_advance=true;
        }
        lap_offset=live_laps-saved.laps;
    }
    while(step<target) {
        if(!license && step+1==target)ride.field.seed=live.field.ghost_seed;
        if(!log.play(ride))break;
        if(notify)notify(Action::Update);
    }
    if(align) {
        // 3A2D80. Any extra tick uses the fraction in the restored bike.
        ride.field.bikes.front().state.put(0x470,share);
        aligned=true;
    }
    showing=step==target && step<last;
}

void GhostLap::place(Session& live) {
    // 30DEF0 compares station using the ghost's two bracketing
    // samples. Preserve the old order on exact ties. Never insert
    // a dummy AI rider into the physical participant list.
    auto& player=live.entries.front();
    auto& body=live.field.bikes.front().state;
    const auto& other=ride.field.bikes.front().state;
    timing::Field order{};
    order.count=2;
    order.order[0]=int(ahead);
    order.order[1]=int(!ahead);
    order.riders[0]=timing::Rider::read(body.read());
    auto& ghost=order.riders[1];
    ghost=timing::Rider::read(other.read());
    ghost.crossings+=lap_offset;
    ghost.type=2;
    order.rank();
    ahead=order.order[0]==1;
    player.place=ahead?2:1;
    body.byte(0x4cf,player.place);
    player.ghost=race::Entry::GhostPoint{other.get(0),-other.get(4),ghost.distance().host()};
}

bool GhostLap::step(Session& live,bool crossing,RideLog* recording) {
    const auto& player=live.entries.front();
    showing=false;
    if(!license && !player.on_clock) {
        prepare(40);
        return false;
    }
    const bool rewind=!license && (crossing || player.scored);
    if(rewind) {
        target=first;
        live_fraction=player.line_fraction;
        live_laps=player.laps;
        aligned=false;
    } else if(target<last)++target;
    sync(live,rewind,recording);
    if(!license && showing)place(live);
    else ahead=false;
    return showing;
}
} // namespace tt::game
