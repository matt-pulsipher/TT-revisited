#include "game/best_shot.h"
#include "gt4r/menu/game.h"
#include "gt4r/menu/native.h"
#include "base/log.h"
#include <algorithm>

namespace tt::game {
BestShots::BestShots(App& app):ProjectScreen(app) {
    runtime.before_initialize=[this](Widget& page){bind(page);};
    start("bestshot");
}

std::string BestShots::name(int index){return "tt_bestshot_"+std::to_string(index);}

void BestShots::bind(Widget& page) {
    if(page.name!="TopRoot")return;
    auto face=child(page,"PR");
    if(!face)return;
    auto method=[&](const std::string& key,script::NativeFunction fn){
        auto call=script::Vm::native(face->path()+"::"+key,std::move(fn));
        face->members[key]=std::make_shared<script::Variable>(std::move(call));
    };
    // mPhotoRenderFace, 1822B8. TopRoot's script watcher polls the
    // live count, creates its own icons and scrolls when it adds a row.
    method("beginMakeBestShot",[this](auto&,auto&,auto){
        // Re-entering the project after developing keeps the existing grid.
        making=pictures.empty();
        return Value{};
    });
    method("getBestShotCount",[this](auto&,auto&,auto){return Value::integer(int(pictures.size()));});
    method("isBestShotMaking",[this](auto&,auto&,auto){return Value::integer(making);});
    method("getBestShotIcon",[this](auto&,auto&,script::Args a){
        const int i=a.empty()?-1:a.back().i;
        return Value::string(i>=0 && i<int(pictures.size())?name(i):"");
    });
}

void BestShots::append(Shoot::ExposurePair pair,SDL_Renderer* renderer) {
    // 2CDA98 draws both axes into a square 128-pixel icon. The project
    // gives the image face its display aspect. Read before the menu/HUD.
    using Surface=std::unique_ptr<SDL_Surface,decltype(&SDL_DestroySurface)>;
    Surface src(SDL_RenderReadPixels(renderer,nullptr),SDL_DestroySurface);
    if(!src)return;
    constexpr int edge=128;
    Surface out(SDL_CreateSurface(edge,edge,SDL_PIXELFORMAT_RGBA32),SDL_DestroySurface);
    const int width=std::min(src->w,src->h*4/3);
    SDL_Rect crop{(src->w-width)/2,0,width,src->h};
    if(!out || !SDL_BlitSurfaceScaled(src.get(),&crop,out.get(),nullptr,SDL_SCALEMODE_LINEAR))return;
    gt3r::Tex1::Image icon{edge,edge,{}};
    auto* first=static_cast<const gt3r::u32*>(out->pixels);
    for(int y=0;y<edge;++y){
        auto* row=first+y*(out->pitch/4);
        for(int x=0;x<edge;++x)icon.rgba.push_back(row[x]|0xff000000u);
    }
    runtime.game().chunk_pictures[name(int(pictures.size()))]=std::move(icon);
    pictures.push_back(std::move(pair));
}

void BestShots::complete() {
    making=false;
    if(trace_ui())LOG_INFO("TT Best Shot count=%zu",pictures.size());
}
bool BestShots::exit(const std::string&) {
    const auto game=runtime.vm().lookup("game").as<menu::Object>();
    const int chosen=game->get("labo_list_index").i;
    if(runtime.game().menu_result=="bestdev" && chosen>=0 && chosen<int(pictures.size())){
        index=chosen;
        if(trace_ui())LOG_INFO("TT Best Shot develop=%d",chosen+1);
    } else closed=true;
    return true;
}
void BestShots::resume() {
    refocus=index;
    index=-1;
    runtime.game().menu_result.clear();
    start("bestshot");
}
void BestShots::changed() {
    if(refocus<0)return;
    for(auto& root:runtime.open_pages())if(root->name=="TopRoot"){
        if(auto item=child(*root,"ScrollWindow/clip/space/item"+std::to_string(refocus))) {
            runtime.set_focus(*root,item);
            refocus=-1;
            break;
        }
    }
}
} // namespace tt::game
