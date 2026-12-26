#pragma once
#include "game/photo.h"
#include "game/project.h"

namespace tt::game {
// The icon grid is the disc's bestshot project. Keep the camera and the
// neighboring instants together while that page is still collecting marks.
class BestShots final:public ProjectScreen {
    std::vector<Shoot::ExposurePair> pictures;
    int index=-1,refocus=-1;
    bool closed=false,making=false;
    void bind(Widget&);
    void changed()override;
    bool exit(const std::string&)override;
    static std::string name(int index);
public:
    explicit BestShots(App&);
    void append(Shoot::ExposurePair,SDL_Renderer*);
    bool scanning()const{return making;}
    void complete();
    bool done()const{return closed;}
    const Shoot::ExposurePair* selection()const{return index<0?nullptr:&pictures.at(index);}
    void resume();
};
} // namespace tt::game
