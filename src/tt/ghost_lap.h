#pragma once

#include "tt/race_session.h"
#include "tt/ride_log.h"
#include <functional>

namespace tt::game {
// GT4R also runs its ghost in a separate world. Keep a TT ghost's
// controller, scenery, rider and lap clock private. Wheel motion
// uses the two program draws reserved for slot one in the live field.
class GhostLap {
public:
    using Session=race::Session;
    enum class Action { Update, Save, Restore };
    using Notify=std::function<void(Action)>;
    GhostLap(Session& shadow,const RideLog& log,Notify notify={});
    // A newly promoted lap has a matching live snapshot. A file uses
    // only ordinary controller records until it reaches that same tick.
    bool adopt(const Session& live,const Session::Snapshot& start);
    // Rebuild the recorded start in the private world. It must be ready
    // before alignment consumes any draws from the live wheel stream.
    bool prepare(gt3r::u32 budget);
    bool restart(const RideLog& input);
    // A Theater seek must restore both independent fields at the
    // same boundary, including a turn belonging only to slot one.
    struct Snapshot {
        Session::Snapshot session;
        gt3r::u32 target;
        motion::F live_fraction;
        int lap_offset,live_laps;
        bool showing,aligned,ahead;
    };
    Snapshot capture()const;
    bool restore(const Snapshot& saved);
    bool step(Session& live,bool crossing,RideLog* recording=nullptr);
    gt3r::u32 best()const{return time;}
    bool visible()const{return showing;}
    motion::F fraction()const{return ride.field.bikes.front().state(0x470);}
private:
    Session& ride;
    const RideLog& log;
    Notify notify;
    const gt3r::u32 first,last,time;
    const bool license;
    gt3r::u32 target;
    std::optional<Session::Snapshot> mark;
    motion::F live_fraction{};
    int lap_offset=0,live_laps=0;
    bool showing=false,aligned=false,ahead=false;
    void save_start();
    void restore();
    void sync(Session& live,bool rewind,RideLog* recording);
    void place(Session& live);
};
} // namespace tt::game
