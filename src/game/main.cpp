// Same SDL3 callback lifecycle as GT3R and GT4R.
#define SDL_MAIN_USE_CALLBACKS 1
#include "game/build_revisions.h"
#include "gt4r/app/app.h"
#include "gt4r/app/app_identity.h"
#include "gt4r/settings/run_mode.h"
#include "net/join_link.h"
#include <SDL3/SDL_main.h>
#include <cstdio>
#include <string_view>
#include <vector>

SDL_AppResult SDL_AppInit(void** state, int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h" || arg == "--version") {
            std::printf("%s %s\n", gt4r::kAppName, GT4R_VERSION);
            if (arg == "--version") {
                for (const auto& [name, revision] : tt::game::build_revisions())
                    std::printf("%s  %s\n", name, revision.c_str());
            } else
                std::puts("usage: ttr [disc.iso|disc.chd] [options]\n"
                          "  --screen game|title|hub|career|theater|quickrace|online|eventcreator|race|controls|settings|saves|saveeditor|database|cars|courses|cameraeditor\n"
                          "  --browse path\n"
                          "  --keys script  --shot file.png  --shot-frame number  --fast  --headless\n"
                          "  --host  --join CODE  ttr://join/CODE\n"
                          "  --record video.mp4  --record-frames number  --stats path\n"
                          "  --benchmark ride.ttrp --benchmark-out result.json [--benchmark-warmup frames]\n"
                          "Supported discs: US 1.00, Europe 1.00, Japan 1.02.\n"
                          "TTR_LANGUAGE sets the initial European language (GB, FR, DE, ES or IT).\n"
                          "Set TTR_DATA_DIR for a separate folder with settings and saves.");
            return SDL_APP_SUCCESS;
        }
    }
    gt3r::net::set_join_link_config({"ttr", 47652});
    // Scripts and benchmarks run in a separate profile, even when an
    // interactive instance is already listening for desktop join links.
    const std::vector<std::string> args(argv + 1, argv + argc);
    const auto mode = gt4r::settings::RunMode::of(args, SDL_getenv);
    if (!mode.scripted && !SDL_getenv("TTR_NET_LOOPBACK"))
        for (const auto& arg : args)
            if (gt3r::net::is_join_link(arg) && gt3r::net::hand_over_join_link(arg)) return SDL_APP_SUCCESS;
    auto* app = new gt4r::App;
    *state = app;
    return app->init(argc, argv) ? SDL_APP_CONTINUE : SDL_APP_FAILURE;
}

SDL_AppResult SDL_AppIterate(void* state) { return static_cast<gt4r::App*>(state)->iterate(); }

SDL_AppResult SDL_AppEvent(void* state, SDL_Event* event) { return static_cast<gt4r::App*>(state)->event(*event); }

void SDL_AppQuit(void* state, SDL_AppResult) {
    if (auto* app = static_cast<gt4r::App*>(state)) {
        app->shutdown();
        delete app;
    }
}
