#pragma once
#include "game/screens.h"
#include "gt4r/menu/project.h"

namespace tt::game {
struct Picture {
    SDL_Texture* texture = nullptr;
    Picture() = default;
    Picture(const Picture&) = delete;
    ~Picture() { if (texture) SDL_DestroyTexture(texture); }
    void read(SDL_Renderer* r, const gt3r::Tex1::Image* img) {
        if (!img || texture) return;
        texture = SDL_CreateTexture(r, SDL_PIXELFORMAT_RGBA32, SDL_TEXTUREACCESS_STATIC, int(img->width), int(img->height));
        if (!texture) return;
        SDL_SetTextureBlendMode(texture, SDL_BLENDMODE_BLEND);
        SDL_SetTextureScaleMode(texture, SDL_SCALEMODE_LINEAR);
        SDL_UpdateTexture(texture, nullptr, img->rgba.data(), int(img->width * 4));
    }
    void draw(Ui& ui, SDL_FRect area,double angle=0,int alpha=255) {
        if (!texture) return;
        SDL_SetTextureAlphaMod(texture,Uint8(alpha));
        SDL_RenderTextureRotated(ui.renderer(),texture,nullptr,&area,angle,nullptr,SDL_FLIP_NONE);
    }
};

class Art {
    menu::Project project;
    std::map<std::string,Picture> cache;
public:
    Art(App& app,std::string module):project([vfs=app.vfs()](std::string path){
        if (path.starts_with("projects/")) path.insert(8,"-tt");
        return vfs->read(path);
    },std::move(module),menu_language(*app.db())) {}
    void draw(Ui& ui,const std::string& page,const std::string& name,SDL_FRect area,double angle=0,int alpha=255) {
        auto [i,fresh]=cache.try_emplace(page+"/"+name);
        if(fresh)i->second.read(ui.renderer(),project.image(page,"image/"+name+".png"));
        i->second.draw(ui,area,angle,alpha);
    }
};
} // namespace tt::game
