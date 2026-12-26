#pragma once
#include "tt/menu_graph.h"
#include "gt4r/menu/runtime.h"

namespace tt::studio {
// MUpdateContext.getGpbBinary (1FD9B0). Keep the file bytes alive
// independently of the page. An absent second path must stay nil.
struct PackFile final:gt4r::menu::Object {
    gt3r::Bytes bytes;
    explicit PackFile(gt3r::Bytes data):Object("MBinary"),bytes(std::move(data)){}
};
inline gt4r::script::Value binary(gt4r::menu::Runtime& rt,const std::string& path) {
    auto* project=rt.project();
    if(!project || path.empty())return {};
    auto* current=rt.current_page();
    auto file=project->entry(current?current->name:std::string{},path);
    if(!file)for(const auto& page:rt.open_pages())if(page.get()!=current) {
        file=project->entry(page->name,path);
        if(file)break;
    }
    return file?gt4r::menu::object_value(std::make_shared<PackFile>(std::move(*file))):gt4r::script::Value{};
}

// Each graph has its own clock. Two faces read the same file to draw
// the wider border first, then a colored strip with textured endpoints.
struct GraphFace final:gt4r::menu::Object {
    GraphFace():Object("MGraphFace"){}
    Graph line;
    struct End {
        float length=0,ratio=1;
        std::string image;
    };
    End head,tail;
};
inline std::shared_ptr<GraphFace> graph_face(const gt4r::menu::LiveWidget& w) {
    if(auto i=w.extras.find("tt.graph");i!=w.extras.end())
        if(auto p=std::dynamic_pointer_cast<gt4r::script::Variable>(i->second))
            return p->value.as<GraphFace>();
    return {};
}
inline std::shared_ptr<gt4r::script::Reference> graph_member(gt4r::menu::LiveWidget& w,const std::string& key) {
    using gt4r::script::Value;
    if(key!="mpnt" && key!="index" && key!="velocity" && key!="action_enabled" && key!="repeat" && key!="turn_back" &&
       key!="head_length" && key!="head_ratio" && key!="head_image_path" &&
       key!="tail_length" && key!="tail_ratio" && key!="tail_image_path")return {};
    auto s=graph_face(w);
    if(!s) {
        s=std::make_shared<GraphFace>();
        w.extras["tt.graph"]=std::make_shared<gt4r::script::Variable>(gt4r::menu::object_value(s));
    }
    auto ref=std::make_shared<gt4r::menu::Accessor>();
    auto& line=s->line;
    if(key=="mpnt") {
        ref->write=[s](const Value& v){if(auto file=v.as<PackFile>())s->line.load(file->bytes);};
    } else if(key=="velocity") {
        ref->read=[s]{return Value::number(s->line.velocity());};
        ref->write=[s](const Value& v){s->line.velocity(v.as_float());};
    } else if(key=="action_enabled" || key=="turn_back" || key=="repeat") {
        auto& field=key=="action_enabled"?line.enabled:key=="repeat"?line.repeat:line.turn_back;
        ref->read=[s,&field]{return Value::integer(field);};
        ref->write=[s,&field](const Value& v){field=v.truthy();};
    } else {
        auto& end=key.starts_with("head_")?s->head:s->tail;
        if(key.ends_with("_image_path")) {
            ref->read=[s,&end]{return Value::string(end.image);};
            ref->write=[s,&end](const Value& v){end.image=v.is_nil()?std::string{}:v.to_string();};
        } else {
            float& field=key=="index"?line.index:key.ends_with("_ratio")?end.ratio:end.length;
            ref->read=[s,&field]{return Value::number(field);};
            ref->write=[s,&field](const Value& v){field=v.as_float();};
        }
    }
    return ref;
}
} // namespace tt::studio
