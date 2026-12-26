#pragma once
#include "game/screens.h"
#include "game/visual.h"
#include "tt/ghost_lap.h"

namespace tt::game {
class Ghost {
    using Session=tt::race::Session;
    std::shared_ptr<const RideLog> log;
    std::unique_ptr<Session> ride;
    std::optional<BikeVisual::Snapshot> appearance;
    std::unique_ptr<BikeVisual> rider;
    std::unique_ptr<GhostLap> lap;
public:
    struct Moment {
        Session::Snapshot race;
        BikeVisual::Snapshot rider;
    };
    Ghost(App&,const Catalog&,const CourseScene&,std::shared_ptr<const RideLog>,const Session&,const Moment*);
    bool restart(const RideLog& input){return lap->restart(input);}
    struct Snapshot {
        GhostLap::Snapshot lap;
        BikeVisual::Snapshot rider;
        size_t size_bytes()const{return lap.session.size_bytes()+rider.size_bytes();}
    };
    Snapshot capture()const{return {lap->capture(),rider->capture()};}
    bool restore(const Snapshot& saved) {
        if(!lap->restore(saved.lap))return false;
        rider->restore(saved.rider,*ride,0);
        return true;
    }
    bool replay(Session& live){return log->play(live,lap.get());}
    bool prepare(u32 budget){return lap->prepare(budget);}
    void step(Session& live,bool crossing,RideLog* recording){lap->step(live,crossing,recording);}
    void draw(Items&,const motion::Machine& player,const ViewPose&,int picture,const BikeDetail::View&);
    u32 best() const {return lap->best();}
};
} // namespace tt::game
