#include "game/activity.h"
#include "game/catalog.h"

namespace tt::game {
namespace {
const char* activity_name(const Ride& ride) {
    if (ride.online) return "Online battle";
    if (ride.demo || ride.attract) return "Watching a demonstration";
    if (ride.school_preview) return "License School preview";
    if (ride.replay) return "Watching a replay";
    if (ride.photo) return "Photo Ride";
    switch (ride.mode) {
    case Mode::Single: return "Arcade race";
    case Mode::Duel: return "Duel";
    case Mode::TimeTrial: return "Time Trial";
    case Mode::Battle: return "2P Battle";
    case Mode::Practice: return "Practice";
    case Mode::License: return "License School";
    case Mode::Challenge: return "Challenge";
    case Mode::Championship: return ride.championship ? "Championship" : "Race Event";
    case Mode::Free: return "Free Run";
    }
    return "Riding";
}
} // namespace

gt4r::net::PresenceText menu_activity(const std::string& project, const std::string& page) {
    gt4r::net::PresenceText t;
    if (project == "boot") t.details = "Starting the game";
    else if (project == "arcade") t.details = page == "TopRoot" ? "Title menu" : "Arcade";
    else if (project == "ttmode" || project == "event" || project == "ranking") t.details = "TT Mode";
    else if (project == "setting") t.details = "Bike setup";
    else if (project == "license") t.details = "License School";
    else if (project == "challenge") t.details = "Challenge";
    else if (project.starts_with("option")) t.details = "Options";
    else if (page == "ReplayTheaterRoot") t.details = "Replay Theater";
    else if (project == "memcard") t.details = "Saving and loading";
    else if (project.starts_with("photo") || project == "labomode") t.details = "Photo Lab";
    else t.details = "In the menus";
    return t;
}

gt4r::net::PresenceText ride_activity(const Ride& ride, const std::string& course, const std::string& bike,
                                      int lap, int laps, int place, int field, bool finished, bool paused) {
    gt4r::net::RacePresence r;
    r.car = bike;
    r.replay = ride.replay || ride.demo || ride.attract || ride.school_preview;
    r.lap = ride.mode == Mode::License || ride.photo ? 0 : lap;
    r.laps = ride.timed() ? 0 : laps;
    r.place = place;
    r.cars = field;
    r.finished = finished;
    auto t = gt4r::net::race_presence(r);
    t.details = activity_name(ride);
    if (!course.empty()) t.details += " · " + course;
    if (paused) t.state = t.state.empty() ? "Paused" : "Paused · " + t.state;
    return t;
}
} // namespace tt::game
