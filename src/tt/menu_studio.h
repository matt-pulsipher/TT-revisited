#pragma once

// The scripts provide the model slots, lights and camera used by
// mModelViewFace (US v1.00 registration, 190718). Retain their state on
// the widget so reopening a project also releases its model references.
#include "gt4r/menu/native.h"
#include "gt4r/menu/runtime.h"
#include "gt4r/menu/faces_car.h"
#include <array>
#include "tt/menu_style.h"
#include <map>
#include <optional>

namespace tt::studio {
namespace menu=gt4r::menu;
namespace script=gt4r::script;
using script::Value;

struct Group {
    std::array<float,3> rotation{},position{};
    std::map<int,std::string> models;
    std::string motion,car,folder;
    int paint=0;
    float steer=0;
    bool shadow=false,seated=false;
    std::optional<riding::Style> profile;
    int height=175;
};

struct Studio : menu::Object {
    Studio():Object("MModelViewFace") {}
    menu::FaceView camera;
    float target[3]={0,0,0};
    std::map<int,Group> groups;
    std::string env;
    float zoom=1,aspect=0;
    float shadow[4]={0,0,0,.5f};
};

inline std::shared_ptr<Studio> scene(const menu::LiveWidget& w) {
    if(auto it=w.extras.find("tt.scene");it!=w.extras.end())
        if(auto ref=std::dynamic_pointer_cast<script::Variable>(it->second))
            return ref->value.as<Studio>();
    return {};
}

inline std::shared_ptr<script::Reference> member(menu::LiveWidget& w,const std::string& key) {
    using menu::arg_number;
    using menu::arg_text;
    using menu::arg_int;
    auto s=scene(w);
    if(!s) {
        s=std::make_shared<Studio>();
        w.extras["tt.scene"]=std::make_shared<script::Variable>(menu::object_value(s));
    }
    auto& view=s->camera;
    const auto scalar=[&](float& x) {
        auto ref=std::make_shared<menu::Accessor>();
        ref->read=[s,&x] { return Value::number(x); };
        ref->write=[s,&x](const Value& v){if(v.is_number())x=v.as_float();};
        return ref;
    };
    if(key=="zoom")return scalar(s->zoom);
    if(key=="aspect")return scalar(s->aspect);
    if(key=="near")return scalar(view.near);
    if(key=="far")return scalar(view.far);
    if(key=="fovy")return scalar(view.view_angle);
    if(key.size()==2 && (key[0]=='t'||key[0]=='l') && key[1]>='x' && key[1]<='z')
        return scalar((key[0]=='t'?view.camera_trans:s->target)[key[1]-'x']);
    if(!key.starts_with("allocate") && !key.starts_with("setModel") && !key.starts_with("getModel") &&
        !key.starts_with("setCamera") && !key.starts_with("load") && !key.starts_with("setLight") &&
        !key.starts_with("setShadow") && key!="setAmbient" && key!="setDiffuse" && key!="setSpecular" &&
        key!="setRenderShadow" && key!="setupRider" && key!="applyColorPatch" && key!="setRidingForm" &&
        key!="setEnvmapTarget" && key!="setFlickerFree" && key!="setAntialias" && key!="freeLocalHeap")
        return {};
    auto call=[s,key](script::Vm& vm,const Value&,script::Args args) {
        auto& v=s->camera;
        int index=arg_int(args,0);
        auto read=[&](float* xyz,int start=0) {
            for(int i=0;i<3;++i)xyz[i]=arg_number(args,start+i);
        };
        if(key=="loadEnvmap" || key=="loadEnvmapModel")s->env=arg_text(args,0);
        else if(key=="freeLocalHeap")s->groups.clear();
        else if(key=="setCameraPerspective") {
            v.view_angle=arg_number(args,0);
            s->aspect=arg_number(args,1);
            v.near=arg_number(args,2,.1f);
            v.far=arg_number(args,3,32);
        } else if(key=="setCameraPosition")read(v.camera_trans);
        else if(key=="setCameraLookAt")read(s->target);
        else if(key=="setShadowColor") {
            read(s->shadow);
            s->shadow[3]=arg_number(args,3);
        } else if(index>=0 && index<3 && (key=="setLightEnable" || key=="setLightPosition" ||
                   key=="setAmbient" || key=="setDiffuse" || key=="setSpecular")) {
            auto& l=v.lights[index];
            if(key=="setLightEnable")l.on=arg_int(args,1)!=0;
            else if(key=="setLightPosition")read(l.pos,1);
            else read(key=="setAmbient"?l.amb:key=="setDiffuse"?l.dif:l.spe,1);
        } else if(index>=0 && index<8 && (key=="setModelRotate" || key=="setModelTranslate" ||
                key=="getModelRotate" || key=="getModelTranslate" || key=="setModelSteerAngle" ||
                key=="setRenderShadow" || key=="setupRider" || key=="loadCar" || key=="applyColorPatch" ||
                key=="loadModel" || key=="loadMotion" || key=="setRidingForm")) {
            auto& g=s->groups[index];
            if(key=="setModelRotate")read(g.rotation.data(),1);
            if(key=="setModelTranslate")read(g.position.data(),1);
            if(key=="getModelRotate" || key=="getModelTranslate") {
                const auto& k=key=="getModelRotate"?g.rotation:g.position;
                return Value::array({Value::number(k[0]),Value::number(k[1]),Value::number(k[2])});
            }
            if(key=="setModelSteerAngle")g.steer=arg_number(args,1);
            if(key=="setRenderShadow")g.shadow=arg_int(args,2)!=0;
            if(key=="setRidingForm" && args.size()>1)g.profile=riding::read_style(args[1]);
            if(key=="setupRider") {
                g.seated=arg_int(args,1)!=0;
                if(g.profile)g.height=g.profile->height;
            }
            if(key=="loadCar") {
                g.car.clear();
                if(args.size()>1 && args[1].as<menu::Object>()) {
                    auto code=vm.call(vm.attribute(args[1],"getCarCode"),{});
                    if(code.kind==script::Kind::String)g.car=code.as_string();
                }
                g.folder=arg_text(args,2);
            }
            if(key=="applyColorPatch")g.paint=arg_int(args,1);
            if(key=="loadModel") {
                auto path=arg_text(args,2);
                int slot=arg_int(args,1);
                if(path.empty())g.models.erase(slot);
                else g.models[slot]=std::move(path);
            }
            if(key=="loadMotion")g.motion=arg_text(args,1);
        }
        // The host owns storage and render targets. Readiness is immediate
        // from the script's point of view. The drawer resolves paths once.
        return Value::integer(1);
    };
    return std::make_shared<script::Variable>(script::Vm::native("MModelViewFace."+key,std::move(call)));
}
} // namespace tt::studio
