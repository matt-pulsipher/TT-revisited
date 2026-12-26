// Included in GT4R's actors.cpp (TT target only). A TT widget may have
// several named actors, even when a script assigns a new default actor.
// The prototype, its copies and an actor obtained by doCopy each have
// their own clocks. The script can address these before onLoad.
namespace {
struct LayoutInterpolator final : Actor {
    struct Section {
        float before, during, after, tension;
        int mode;
    };
    std::vector<Section> sections;
    std::vector<float> from, to;
    std::string attribute;
    int loops = 0, pass = 0;
    float time = 0, start = 0, end = 0;
    bool pause = false, reverse = false;

    explicit LayoutInterpolator(const Widget& spec) : Actor("M" + spec.type) {
        attribute = spec.text("attribute_name");
        if (auto sep = attribute.rfind("::"); sep != std::string::npos) attribute.erase(0, sep+2);
        pause = spec.number("pause") != 0;
        loops = int(spec.number("loop_count"));
        start = spec.number("start_delay");
        end = spec.number("end_delay");
        if (auto p = spec.find("section")) for (auto& s : p->widgets)
            sections.push_back({s.number("start_duration"), s.number("interpolation_period", .5f),
                                s.number("end_duration"), s.number("tension"), int(s.number("interpolation_mode"))});
        auto values = [&](const char* name) {
            std::vector<float> v;
            if (auto p = spec.find(name)) {
                for (auto& a : p->values) v.push_back(std::strtof(a.c_str(), nullptr));
                for (auto& item : p->items) for (auto& a : item.values) v.push_back(std::strtof(a.c_str(), nullptr));
            }
            return v;
        };
        from = values("start_value");
        to = values("end_value");
        flag_field(*this, "pause", &pause);
        flag_field(*this, "out", &reverse);
        number_field(*this, "loop_count", &loops);
        method("warp", [this](Vm&,const Value&, Args){ apply(reverse ? 0 : 1); return Value{}; });
    }
    void apply(float f) const {
        auto w = widget.lock();
        if (!w || from.empty() || from.size() != to.size()) return;
        auto mix = [&](size_t i) { return from[i]+(to[i]-from[i])*f; };
        if (attribute=="scale" && from.size()>=2) {
            w->set_property("sx", Value::number(mix(0)));
            w->set_property("sy", Value::number(mix(1)));
        } else if (attribute=="face_color") {
            auto& props = w->data.properties;
            auto at = std::find_if(props.begin(), props.end(), [](auto& p){ return p.name=="color"; });
            if (at==props.end()) {
                props.push_back(Property{"color",{}, {}, {}, {},true});
                at=props.end()-1;
            }
            at->items.resize(from.size()/4);
            for(size_t i=0; i<at->items.size(); ++i) {
                auto& p=at->items[i];
                p.type="RGBA";
                p.values.resize(4);
                for(size_t c=0;c<4;++c) p.values[c]=std::to_string(std::clamp(int(mix(i*4+c)+.5f),0,255));
            }
        } else if (!attribute.empty()) w->set_property(attribute,Value::number(mix(0)));
    }
    void rewind() override { time=0; pass=0; apply(reverse?1:0); }
    void step() override {
        if (pause || (loops>0 && pass>=loops)) return;
        float t = time-start;
        time+=1.f/60;
        bool back=reverse;
        for (const auto& s : sections) {
            t-=s.before;
            if(t<s.during+s.after) {
                float f = t<0 ? 0 : (s.during<=0 ? 1 : std::min(1.f,t/s.during));
                if (s.mode) f=.5f-.5f*std::cos(3.14159265f*f);
                f+=s.tension*f*(1-f);
                apply(back ? 1-f : f);
                return;
            }
            t-=s.during+s.after;
            back=!back;
        }
        apply(back?1:0);
        if(t>=end){++pass;time=0;}
    }
};

std::shared_ptr<Actor> layout_actor(Runtime& rt, const Widget& spec) {
    std::shared_ptr<Actor> a;
    if (spec.type.ends_with("Interpolator")) {
        a=std::make_shared<LayoutInterpolator>(spec);
        common_methods(a);
    } else {
        auto& vm=rt.vm();
        auto make=vm.lookup("main::menu::M"+spec.type);
        if (make.is_nil()) return {};
        a=vm.call(make,{}).as<Actor>();
        if (!a) return {};
        if (auto* fade=dynamic_cast<FadeActor*>(a.get())) {
            fade->source=spec.number("source");
            fade->destination=spec.number("destination");
            fade->now=fade->source;
            fade->slope=spec.number("slope");
            fade->src_over=spec.number("srcOver");
            fade->dest_over=spec.number("destOver");
            fade->velocity=std::abs(spec.number("velocity",2.f))/60.f;
            fade->repeat=spec.number("repeat")!=0;
            fade->out=spec.number("out")!=0;
            number_field(*a,"source",&fade->source);
            number_field(*a,"destination",&fade->destination);
        } else if (auto* move=dynamic_cast<MoveActor*>(a.get())) {
            auto xy=[](float* dst, std::optional<Rect> r) { if (r) {dst[0]=r->x; dst[1]=r->y;} };
            xy(move->source,spec.rect("source"));
            xy(move->destination,spec.rect("destination"));
            move->out=spec.number("out")!=0;
            move->flip=spec.number("flip")!=0;
            move->warp();
            number_field(*a,"sourceX",&move->source[0]);
            number_field(*a,"sourceY",&move->source[1]);
        } else if (auto* spin=dynamic_cast<RotateActor*>(a.get())) {
            spin->out=spec.number("out")!=0;
            spin->flip=spec.number("flip")!=0;
            number_field(*a,"source",&spin->source);
        }
    }
    a->set("name",Value::string(spec.name()));
    a->method("doCopy",[&rt,spec](Vm&,const Value&,Args){return object_value(layout_actor(rt,spec));});
    return a;
}
} // namespace

void install_named_actors(LiveWidget& w) {
    const auto* list=w.data.find("actor_list");
    if (!list || !w.runtime) return;
    for (const auto& def:list->widgets) {
        auto a=layout_actor(*w.runtime,def);
        if (!a || def.name().empty()) continue;
        a->layout_name=def.name();
        a->widget=w.self();
        w.define(a->layout_name,object_value(a));
        if(!w.actor)w.actor=a;
        a->attached(w);
        w.runtime->track_actor(a);
    }
}
