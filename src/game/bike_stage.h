#pragma once
#include "game/screens.h"
#include "game/visual.h"
#include "gt4r/menu/runtime.h"
#include "gt4r/menu/model_motion.h"
#include "gt4r/menu/faces_car.h"
#include "gt4r/app/menu_cars.h"

namespace tt::game {
class BikeStage {
    struct GroupView {
        std::string key;
        std::vector<std::unique_ptr<render::GpuModel>> models;
        std::optional<riding::EditorMount> mount;
        riding::EditorMotion editor;
        std::optional<u64> stepped;
        std::unique_ptr<BikeVisual> seated;
        std::unique_ptr<Human> figure;
        std::optional<menu::SkeletonMotion> clip;
        u64 first=0;
    };
    struct View {
        std::map<int,GroupView> groups;
        std::weak_ptr<menu::LiveWidget> owner;
        std::unique_ptr<render::View3D> view;
        std::unique_ptr<render::GpuModel> bike;
        std::unique_ptr<MenuCars> room,mirror;
        MenuCars* backdrop=nullptr;
        std::unique_ptr<Human> rider;
        BikeShadow shadow;
        render::Mat4 stand;
        std::array<render::Mat4,Motorcycle::Count> rest;
        std::optional<menu::SkeletonMotion> motion;
        std::string model, suit, stage;
        u64 frame=0, first=0;
        float shift=0,light_time=0,character_time=0;
        bool gear=false;
        bool failed=false;
    };
    App& app;
    Library db;
    std::unique_ptr<MenuCars> selection;
    std::optional<menu::StageMotion> char_light;
    std::map<const menu::LiveWidget*,View> views;
    void studio(View&,menu::LiveWidget&,menu::Project*,const std::string&,const menu::Rect&,const SDL_FRect&,float,const Outfit&);
    void show(View&,menu::LiveWidget&,menu::Project*,const std::string&,const menu::Rect&,const SDL_FRect&,float,const Outfit&);
public:
    explicit BikeStage(App& app):app(app),db(library(app)){}
    void draw(const menu::LiveWidget&,menu::Project*,const std::string&,const menu::Rect&,const SDL_FRect&,float,const Outfit&);
};
} // namespace tt::game
