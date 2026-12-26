#include "game/bike_stage.h"
#include "gt4r/app/menu_face3d.h"
#include "base/log.h"
#include "tt/bike_physics.h"
#include "gt4r/formats/model/mdls.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace tt::game {
using namespace render;
using menu_face3d::kDeg;
void BikeStage::draw(const menu::LiveWidget& w,menu::Project* files,const std::string& page,const menu::Rect& at,
                     const SDL_FRect& rect,float opacity,const Outfit& outfit) {
    if(!app.gpu() || !files || rect.w<=0 || rect.h<=0) return;
    std::erase_if(views,[](auto& v){return v.second.owner.expired();});
    View& v=views[&w];
    if(v.failed)return;
    auto& face=const_cast<menu::LiveWidget&>(w);
    if(!v.view) {
        v.view=std::make_unique<View3D>(*app.gpu());
        v.owner=face.self();
    }
    try {
        if(w.is("ModelViewFace"))studio(v,face,files,page,at,rect,opacity,outfit);
        else show(v,face,files,page,at,rect,opacity,outfit);
    }
    catch(const std::exception& e){v.failed=true;LOG_WARN("TT stage %s: %s",page.c_str(),e.what());}
}
void BikeStage::show(View& f,menu::LiveWidget& face,menu::Project* files,const std::string& page,
                     const menu::Rect& at,const SDL_FRect& dst,float opacity,const Outfit& equipment) {
    auto& vm=face.runtime->vm();
    auto model=vm.attribute(menu::widget_value(face.self()),"car_model").as<menu::CarModelObject>();
    auto& gpu=*app.gpu();
    auto s=menu::car_face_settings(face.data);
    if(!model)return;
    auto& m=model->m;
    const auto frame=face.runtime->motion_frame();
    int number=-1;
    if(auto it=face.extras.find("car_data of "+s.car_code);it!=face.extras.end())
        if(auto car=std::dynamic_pointer_cast<gt4r::script::Variable>(it->second)) {
            auto plate=vm.attribute(car->value,"decken");
            if(plate.is_number())number=int(plate.as_float());
        }
    const std::string key=s.car_code+"#"+std::to_string(s.car_color)+"#"+std::to_string(number)
                         +(app.per_pixel_reflections()?"#p":"");
    if(f.model!=key) {
        f.model=key;
        f.bike.reset();
        if(!s.car_code.empty()) {
            auto& b=db->bikes.at(db->bike(s.car_code));
            auto name="car/menu/"+b.model;
            auto bytes=required(*app.vfs(),name);
            auto paint=app.vfs()->read(name+".pat");
            auto machine=painted_bike(*app.vfs(),bytes,paint?ByteSpan(*paint):ByteSpan{},s.car_color,0,number,app.per_pixel_reflections());
            f.shadow.load(gpu,bytes,machine,0);
            f.stand=machine.stand.matrix();
            f.rest=machine.transforms(machine.stand.steer);
            auto scene=std::move(machine).display();
            f.bike=std::make_unique<GpuModel>(gpu,scene,false,true);
        }
    }
    const std::string bg=face.data.text("setBGModelPath"),motion=face.data.text("setCharacterMotionPath");
    const bool turntable=bg.ends_with("tt_select_bg.mdl");
    if(f.stage!=bg) {
        f.stage=bg;
        f.room.reset();
        f.backdrop=nullptr;
        f.motion.reset();
        if(turntable) {
            if(!selection) {
                selection=std::make_unique<MenuCars>(app);
                selection->load_stage();
                char_light=menu::StageMotion::parse(required(*app.vfs(),"menu/select_tt/charLight.mot"));
            }
            f.backdrop=selection.get();
        } else if(!bg.empty()) {
            f.room=std::make_unique<MenuCars>(app);
            if(auto file=files->entry(page,bg)) {
                const auto count=gt4r::mdls::read_header(*file).models;
                for(unsigned i=0;i<count && i<8;++i) {
                    gt4r::mdls::Options options;
                    options.model=int(i);
                    auto layer=gt4r::mdls::build_model(*file,options,bg);
                    for(auto& mesh:layer.meshes)for(auto& p:mesh.primitives)p.flags|=gt3r::scene::kNoDepthWrite;
                    f.room->stage_.push_back(std::make_unique<GpuModel>(gpu,layer));
                }
            }
            auto program=[&](const char* key)->std::unique_ptr<menu::StageMotion>{
                auto path=face.data.text(key);
                if(!path.empty())if(auto file=files->entry(page,path))
                    return std::make_unique<menu::StageMotion>(menu::StageMotion::parse(*file));
                return {};
            };
            f.room->camera_motion_=program("setCameraMotionPath");
            f.room->light_motion_=program("setLightMotionPath");
            f.backdrop=f.room.get();
        }
        if(!motion.empty())if(auto file=files->entry(page,motion))
            f.motion=menu::SkeletonMotion::parse(*file);
    }
    auto* room=f.backdrop;
    const bool suit=model->number("phase")!=0;
    const auto character=face.data.text("character");
    const float camera_speed=model->number("cameraSpeed",1);
    if(!f.frame || f.frame>frame)f.first=f.frame=frame;
    for(auto t=f.frame;t<frame && t<f.frame+10;++t) {
        m.step();
        // TT 17B408 and 1A9BB8. Run the selection clips forward for
        // equipment, rewind when leaving it and restart the rider clip.
        if(turntable) {
            if(suit && !f.gear) {
                f.gear=true;
                f.character_time=0;
            } else {
                const auto* clip=room?room->camera_motion_.get():nullptr;
                const float limit=clip?std::max(0.f,clip->length()-.0001f):1.f;
                const float step=(suit?1.f:-1.f)/60;
                f.shift=std::clamp(f.shift+camera_speed*step,0.f,limit);
                f.light_time=std::clamp(f.light_time+step,0.f,limit);
                if(!suit && f.shift<=0)f.gear=false;
            }
        }
        f.character_time+=(turntable?1:camera_speed)/60;
    }
    f.frame=frame;
    static const bool trace=std::getenv("TTR_TRACE_STAGE")!=nullptr;
    if(trace)LOG_INFO("TT stage frame=%llu %s m=%d placed=%s xyz=%.6f,%.6f,%.6f ry=%.6f a=%.6f phase=%d character=%s",
        (unsigned long long)frame,s.car_code.c_str(),m.motion,m.placed_car.c_str(),m.cur[0],m.cur[1],m.cur[2],
        m.yaw,m.cur_alpha,int(suit),character.c_str());
    auto camera=s.view;
    float yaw=m.yaw;
    Vec3 position{m.cur[0],m.cur[1],m.cur[2]};
    if(room) {
        position.z=-position.z;
        yaw+=180;
    }
    Mat4 view=menu_face3d::view_of(camera);
    const menu::Rect page_area{0,0,640,480};
    const auto bounds=menu_face3d::on_screen(page_area,at,dst);
    Mat4 projection=menu_face3d::projection_of(camera,at,page_area);
    Vec3 eye{camera.camera_trans[0],camera.camera_trans[1],camera.camera_trans[2]};
    DrawOptions light;
    Projection cast;
    if(room) {
        auto loop=[](const menu::StageMotion* motion,float time) {
            if(!motion || time<=motion->length())return time;
            const float start=motion->loop_start();
            return start+std::fmod(time-start,std::max(.001f,motion->length()-start));
        };
        room->begin_frame(face.runtime->frame(),frame);
        room->stage_time_=turntable?f.shift:loop(room->camera_motion_.get(),f.character_time);
        if(room->stage_camera(camera,view,projection,eye)) {
            const auto zoom=std::clamp(model->number("zoom",1),.6f,1.f);
            projection.at(0,0)/=zoom;
            projection.at(1,1)/=zoom;
        }
        room->stage_time_=turntable?f.light_time:loop(room->light_motion_.get(),f.character_time);
        if(auto* motion=room->light_motion_.get()) {
            room->draw_backdrops(room->backdrops(),view,projection,eye,bounds,opacity);
            menu::light_by_motion(camera,*motion,room->stage_time_);
            for(float& c:camera.world_ambient)c=0;
            const auto* source=camera.lights[0].pos;
            const float k=source[1]>.01f?-1/source[1]:0;
            cast=Projection::onto({0,.002f,0},{0,1,0},{source[0]*k,0,source[2]*k},
                motion->named_at("shadowDarkness0",room->stage_time_,.7f));
        } else if(!room->stage_.empty()) {
            room->draw_backdrops({{room->stage_.front().get(),{},-2}},view,projection,eye,bounds,opacity);
        }
        light.env_sphere=room->stage_environment();
    }
    Items items;
    Mat4 pose;
    if(f.bike) {
        pose=translate(position)*rotate_z(m.cur_rz*kDeg)*rotate_x(m.cur_rx*kDeg)*rotate_y(yaw*kDeg);
        f.shadow.draw(items,cast,pose*f.stand,f.rest);
    }
    // 17A570 requires both a character and a clip. ChallengeRoot runs
    // the same camera move as Arcade, but only Arcade sets a character.
    const bool show_rider=f.motion && !character.empty() && (!turntable || f.shift>.01f);
    if(show_rider) {
        auto kit=equipment;
        if(character.find('+')==std::string::npos) {
            auto code=character.substr(character.find_last_of('/')+1);
            if(code.starts_with("pdi_") && db->events.gear.contains(code)) {
                kit={};kit.suit=code;
            }
        }
        const auto id=kit.suit+kit.helmet+kit.boots+kit.pants+kit.gloves;
        if(!f.rider || f.suit!=id) {
            f.suit=id;
            f.rider=std::make_unique<Human>(gpu,*app.vfs(),kit,0,true);
        }
        float time=f.character_time;
        if(time>f.motion->length())time=f.motion->loop_start()+
            std::fmod(time-f.motion->loop_start(),std::max(.01f,f.motion->length()-f.motion->loop_start()));
        f.rider->update(f.motion->nodes(time,Mat4{}));
        f.rider->cast(items,cast);
    }
    if(f.bike)items.push_back({f.bike.get(),pose,-2});
    ItemLights human;
    if(show_rider && f.rider) {
        const size_t begin=items.size();
        f.rider->draw(items,false);
        if(turntable && char_light) {
            auto c=camera;
            menu::light_by_motion(c,*char_light,f.light_time);
            for(auto& lamp:c.lights)if(lamp.on) {
                const auto n=human.count++;
                const Vec3 dir=normalize({lamp.pos[0],lamp.pos[1],lamp.pos[2]});
                human.dir[n][0]=dir.x;
                human.dir[n][1]=dir.y;
                human.dir[n][2]=dir.z;
                for(int k=0;k<3;++k) {
                    human.ambient[k]+=lamp.amb[k];
                    human.diffuse[n][k]=lamp.dif[k];
                    human.specular[n][k]=lamp.spe[k];
                }
            }
            for(size_t i=begin;i<items.size();++i)items[i].lights=&human;
        }
    }
    if(items.empty())return;
    if(!light.env_sphere && room)light.env_sphere=room->env_texture(files,page,s.env_image);
    if(light.env_sphere) {
        light.reflection_strength=model->number("facingBias",1.5f);
        light.reflection_fresnel=light.reflection_strength>0?
            model->number("facingAttenuation",.8f)/light.reflection_strength:0.f;
    }
    if(room)for(int c=0;c<3;++c) {
        const float brightness=model->number("light"+std::to_string(c),1);
        camera.world_ambient[c]*=brightness;
        for(auto& lamp:camera.lights) {
            lamp.amb[c]*=brightness;
            lamp.dif[c]*=brightness;
            lamp.spe[c]*=brightness;
        }
    }
    menu_face3d::light(camera,light);
    light.clear[3]=0;
    // The selection model's 120-picture fade includes the bike's shadow.
    // The room has already been drawn at the page's opacity.
    light.composite_alpha=opacity*std::clamp(m.cur_alpha,0.f,1.f);
    if(s.mirror && !s.advanced && f.bike) {
        // The normal car faces (including SplitRoot) add a separate
        // image of the inverted model before the opaque pass. Keep
        // a target per face so the two bikes can have different paints.
        if(!f.mirror)f.mirror=std::make_unique<MenuCars>(app);
        f.mirror->draw_mirror({{f.bike.get(),pose,-2}},light,view,projection,eye,bounds);
    }
    light.mod_shaders=DrawOptions::ShaderMods::MenuCar;
    const auto px=app.menu_model_size(bounds);
    light.fixed_width=px.x;
    light.fixed_height=px.y;
    f.view->draw(app.renderer(),bounds,view,projection,eye,items,light);
}
} // namespace tt::game
