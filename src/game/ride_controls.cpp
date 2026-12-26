#include "game/ride_controls.h"
#include "game/screens.h"
#include "tt/menu_options.h"
#include <algorithm>
#include "tt/ride_options.h"
#include "gt4r/save/host_files.h"

namespace tt::game {
std::string profile_dir(gt4r::App& app) {
    return app.disc() && app.disc()->info().region!="us"?app.games_dir():app.save_dir();
}

namespace {
namespace host=gt4r::host;
class PadOptions final:public gt4r::GameOptions {
    std::string file;
    std::unique_ptr<gt4r::menu::GameState> local;
    gt4r::menu::GameState* game;
    bool dirty=false;
public:
    PadOptions(gt4r::App& app,gt4r::menu::GameState* live)
        :file(profile_dir(app)+"/gt4r-options.txt"),game(live) {
        if(game)return;
        local=std::make_unique<gt4r::menu::GameState>();
        game=local.get();
        if(auto* disc=app.disc()) {
            game->option_defaults(disc->info().region);
            language_defaults(*game,initial_language(app));
        } else game->option_defaults("us");
        if(auto values=host::read_text(file))game->options_from_text(*values);
    }
    gt4r::menu::GameState* state() override {return game;}
    void changed() override {dirty=true;}
    std::string close() override {
        if(!dirty)return {};
        const auto text=game->options_text();
        if(!host::write_safely(file,{reinterpret_cast<const gt3r::u8*>(text.data()),text.size()}))
            return "Cannot save TT controller options.";
        dirty=false;
        return {};
    }
};
} // namespace

std::shared_ptr<gt4r::GameOptions> pad_options(gt4r::App& app,gt4r::menu::GameState* live) {
    return std::make_shared<PadOptions>(app,live);
}

// Apply the same settings before building the scene from a disc project,
// a host setup page or a direct start. The owner outlives the race.
void race_options(Ride& ride,gt4r::menu::GameState& g) {
    ride.game=&g;
    ride.settings=gt4r::menu::settings_of(g);
    if(auto it=g.options.find("replay_2p_split");it!=g.options.end())
        if(auto value=std::get_if<gt3r::s32>(&it->second))ride.replay_split=*value!=0;
    if(!ride.replay && (ride.mode==Mode::License || ride.mode==Mode::Challenge))
        return attempt_controls(ride,g,ride.demo);
    // Event Preview takes 109DC0 -> 339990 with no garage entry.
    if(ride.demo && ride.mode==Mode::Championship) {
        ride.manual=false;
        ride.separate=false;
        ride.auto_tuck=true;
        ride.strict_judgment=false;
        ride.active_steering=0;
        ride.steering_type={};
        return;
    }
    // 15E498, 10AFD0 and 10A624. Existing replays use the setting
    // stored at the start of the ride, independent of today's options.
    if(!ride.replay) {
        rider_options(ride,g);
        // 3755C8 supplies these to 2F0D98 only on RaceArcadeSingle.
        // Quick Options and a fresh grid use the same constructor.
        if(ride.mode==Mode::Single || ride.mode==Mode::Duel) {
            const auto& kind=ride.settings->penalty;
            ride.arcade_penalty=kind=="SPEED_LIMITATION"?1:kind=="PASSING_PITLANE"?2:0;
            ride.tire_damage=std::clamp(ride.settings->tire_damage,0,2);
            if(ride.settings->laps>0)ride.laps=std::min(99,ride.settings->laps);
        }
        // 10B040 and 10B0C8 write !automatic_gear to
        // entry +1170. Arcade instead
        // transfers QuickTuneTransmission (10D398, 10E1D0).
        if(ride.mode==Mode::Championship ||
           ride.mode==Mode::Free || ride.mode==Mode::Practice)ride.manual=!ride.settings->automatic;
    }
}

} // namespace tt::game
