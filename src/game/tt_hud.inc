// Built inside GT4R's RaceHud translation unit. Map TT's placements into
// its display elements, so the renderer, text metrics, edge anchors,
// modifiers, map rasterizer and movie player use the same coordinate space.
void RaceHud::Impl::tt_layouts() {
    using namespace race::element;
    // SCUS-97502 5F47B8 + 5F4648 (best / last) or 5F4700 (total / best).
    const auto normal=[](bool long_race) {
        return race::DisplayLayout{{
            {kPosition,56,86,42,45,6,1},{kLapCount,135,74,100,0,6,1},
            {kMap,24,96,0,0,4,0},{kLapTime,335,58,0,0,2,1},
            {kLapWord,135,21,0,0,6,0},{kPositionWord,56,21,0,0,6,0},
            {kEventLine,320,100,580},{kMessage,320,224},
            {kReplaySign,32,34,400,107,4,0},{kReplayMode,20,22,132,20,4,0},
            {long_race?kTotalTime:kBestTime,550,58,82,15,14,0},
            {long_race?kBestTime:kLastTime,550,110,82,15,14,0},
            {kBestWord,550,21,0,0,14,0},{kLastWord,550,74,0,0,14,0}
        }};
    };
    layout=normal(false);
    total=normal(true);
    // 5F4C18, 5F4E10. The two horizontal slices have separate origins.
    split[0].places={
        {kPosition,45,8,42,45,6,0},{kMap,24,52,0,0,4,0},{kLapTime,335,25,0,0,2,1},
        {kBestTime,550,42,82,15,14,0},{kLastTime,550,90,82,15,14,0},
        {kBestWord,550,8,0,0,14,0},{kLastWord,550,55,0,0,14,0},
        {kEventLine,320,48,500,0,2,1},{kMessage,320,120},
        {kReplaySign,32,16,400,107,4,0},{kReplayMode,20,16,132,20,4,0}
    };
    split[1].places={
        {kPosition,46,86,42,45,6,1},{kMap,0,110,0,0,4,0},{kLapTime,218,58,0,0,6,1},
        {kBestTime,360,58,82,15,6,0},{kLastTime,360,110,82,15,6,0},
        {kPositionWord,46,21,0,0,6,0},{kBestWord,360,21,0,0,6,0},{kLastWord,360,74,0,0,6,0},
        {kEventLine,203,120,390,0,6,2},{kMessage,203,220,0,0,6,2},
        {kReplaySign,15,34,400,107,4,0},{kReplayMode,15,22,132,20,4,0}
    };
    // License tests use the single-race best time plus their targets.
    school=layout;
    // Challenge display, 5F5198.
    challenge.places={
        {kPosition,56,86,42,45,6,1},{kMap,24,96,0,0,4,0},
        {kLapTime,335,58,0,0,2,1},{kPositionWord,56,21,0,0,6,0},
        {kEventLine,320,120,580},{kMessage,320,224},
        {kReplaySign,32,34,400,107,4,0},{kReplayMode,20,22,132,20,4,0},
        {kBestTime,550,58,82,15,14,0},{kBestWord,550,21,0,0,14,0}
    };
}

// 38DC30. The sign and its card strips come from the race GPB.
// The board is composed in a 120 x 139 image, shown at 120 x 133.
void RaceHud::Impl::challenge_board(const HudState& s) {
    const auto rect=race::place_rect({0,600,44,120,133,13,0},120,133,true);
    const auto opacity=s.opacity*s.board_opacity;
    constexpr float sy=133.f/139;
    constexpr u32 yellow=0x8000b4b4,green=0x8050c864;
    draw_picture(picture("signboard_base"),rect,kNeutral,opacity);
    const auto& strip=picture("signboard_card");
    auto card=[&](float x,float y,float width,float height) {
        draw_picture(strip,{rect.x+x,rect.y+y*sy,width,height*sy},kNeutral,opacity);
    };
    card(3,6,114,30);
    auto name=font("hn_20R",120,1);
    name.sy*=sy;
    const auto width=text_width(font("hn_20R",100,1),s.board_rider);
    draw_text(name,rect.x+56,rect.y+27*sy,kCentered,yellow,opacity,s.board_rider,width>104?104/width:1);
    auto line=[&](const std::string& chars,float card_width,float stride,float y,float height,float x,float baseline,float scale,u32 color) {
        auto face=font("FC_48",scale,1);
        face.sy*=sy;
        float left=3;
        for(char ch:chars) {
            if(ch!=' ') {
                card(left,y,card_width,height);
                draw_text(face,rect.x+x,rect.y+baseline*sy,kCentered,color,opacity,std::string(1,ch));
            }
            x+=stride;
            left+=stride;
        }
    };
    line(s.board_order,27,29,39,39,17,70,54,yellow);
    line(s.board_value,36,39,81,52,22,124,72,s.board_urgent?green:yellow);
}

void RaceHud::Impl::motorcycle(const HudState& s) {
    const float o=s.opacity;
    const float bottom=s.split==1?240:480;
    const float right=s.split==2?race::place_x({0,420,0,0,0,6,0},true)
                                :race::place_x({0,620,0,0,0,13,0},true);
    const float left=race::place_x({0,32,0,0,0,4,0},true);
    auto at=[&](const std::string& key,float x,float y,float opacity=1,u32 tint=kNeutral,int ax=0,int ay=0) {
        const Picture& p=picture(key);
        draw_picture(p,{x-p.w*ax,y-p.h*ay,p.w,p.h},tint,o*opacity);
    };
    // The angular mask in the pack is a row of forty pie slices. Clip
    // its own texture to the lit angle, preserving its authored tick gaps.
    auto sector=[&](const char* name,float x,float y,float from,float to,u32 color,size_t layer=0){
        const Picture& p=picture(name,layer);
        if(!p.texture || from>=to)return;
        const auto c=race::gs_color(color,o);
        const SDL_FColor shade{c.r/255.f,c.g/255.f,c.b/255.f,c.a/255.f};
        const auto vertex=[&](float u,float v) {
            return SDL_Vertex{to_ui(x+p.w*u,y+p.h*v),shade,{u,v}};
        };
        auto edge=[&](float theta){
            const float a=theta*kPi/180,c=std::cos(a),d=std::sin(a);
            const float k=.5f/std::max(std::abs(c),std::abs(d));
            return vertex(std::clamp(.5f+c*k,0.f,1.f),std::clamp(.5f+d*k,0.f,1.f));
        };
        SDL_SetTextureColorMod(p.texture,255,255,255);
        SDL_SetTextureAlphaMod(p.texture,255);
        std::array<SDL_Vertex,24> triangles;
        int n=0;
        auto prev=edge(from);
        for(float end=45*(1+std::floor(from/45));;end+=45) {
            auto next=edge(std::min(to,end));
            triangles[n++]=vertex(.5f,.5f);
            triangles[n++]=prev;
            triangles[n++]=next;
            if(end>=to)break;
            prev=next;
        }
        SDL_RenderGeometry(r,p.texture,triangles.data(),n,nullptr,0);
    };
    // 363BA8, 363CA8, 365A58. The dark unlit segments are glyphs too.
    auto speed=[&](float x,float y){
        const auto f=font("TTmeter",100,1);
        draw_text(f,x,y,kEndsAtPen,0x26000000u,o,"888");
        draw_text(f,x,y,kEndsAtPen,kTextGray,o,std::to_string(tt::motion::meter_speed(gt3r::ee::F(s.speed),mph)));
    };
    auto gear=[&](float x,float y) {
        if(s.stepless)return;
        const auto f=font("TTmeter",80,1);
        draw_text(f,x+44,y+4,kEndsAtPen,0x26000000u,o,"8");
        if(s.gear>0)draw_text(f,x+44,y+4,kEndsAtPen,kTextGray,o*(s.clutch_closed?1:.5f),std::to_string(s.gear));
        if(s.show_suggested_gear) {
            const auto g=font("TTmeter",60,1);
            draw_text(g,x,y,kEndsAtPen,0x26000000u,o,"8");
            draw_text(f,x+17,y+4,kEndsAtPen,0x26000000u,o,":");
            if(s.suggested_gear>0 && (!s.suggested_blink||std::fmod(s.time,.4)<.2)) {
                draw_text(g,x,y,kEndsAtPen,kTextGray,o,std::to_string(s.suggested_gear));
                draw_text(f,x+17,y+4,kEndsAtPen,0x800000F0u,o,":");
            }
        }
    };
    auto odometer=[&](float x,float y){
        char trip[16];
        std::snprintf(trip,sizeof(trip),"%06d",race::odometer_figure(s.odometer_m.value_or(0),mph));
        draw_text(font("TToddmeter",100,1),x,y,kEndsAtPen,kTextGray,o,trip);
    };
    const auto dial=tt::motion::dial_sweep(s.rpm,int(s.red_line),int(s.rev_dial));
    const int high=dial.face;
    // +48 of RaceTTCombinationMeterBase is zero on the retail bikes.
    // The throttle readout uses +24, independently of the fuel icon.
    const float indicator=.3f;
    if(s.split || s.meter==2) {
        // RaceTTSimpleMeter (3653F8), the cockpit's bar. The source
        // span is [25,169] on its 176 px line. Redline is at 75%.
        const float pen=right-20,x=pen-5.5f-176,y=bottom-22-18;
        const auto& line=picture("TT_meterM_line");
        at("TT_meterM_base",x,y);
        const auto bar=tt::motion::bar_sweep(s.rpm,int(s.red_line));
        auto interval=[&](float lo,float hi,u32 tint) {
            if(!line.texture || lo>=hi)return;
            const auto c=race::gs_color(tint,o);
            SDL_SetTextureColorMod(line.texture,c.r,c.g,c.b);
            SDL_SetTextureAlphaMod(line.texture,c.a);
            const SDL_FRect src{25+144*lo,0,144*(hi-lo),line.h};
            const auto dst=to_ui({x+src.x,y,src.w,src.h});
            shape::render_texture(r,line.texture,&src,&dst);
        };
        interval(0,bar.lit.host(),kTextGray);
        interval(bar.limiter.host(),1,0x80000099u);
        interval(bar.limiter.host(),bar.lit.host(),0x800000ffu);
        at("TT_meterM_kizaki",x,y);
        at(mph?"tt_meter_mph":"tt_meter_kmph",right,bottom,1,kNeutral,1,1);
        at("TT_meterM_tng",x,y,indicator);
        speed(pen,bottom-59);
        gear(pen-44,bottom-(s.split?110:164));
    } else if(s.meter==1) {
        // RaceTTCenterMeter (364E68) on the road camera. Its 166×172
        // dial pivots at (86,81), independently of the wider backing.
        const float x=234,y=bottom-172;
        at("TT_meterC_base",x,y);
        if(!s.bike_maker.empty())at("mlogo_"+s.bike_maker,290,y+47.5f);
        at(mph?"TT_meterC_mph":"TT_meterC_km",x+210,bottom,1,kNeutral,1,1);
        at("TT_meterC_tng",x,y,indicator);
        draw_dial({x,y,166,172},"TT_meterC_"+std::to_string(high),{.ox=3,.oy=-5,.radius=68},
                  s.rpm,0,1000*high,0,240,1e30f,needle_from[1],o);
        needle_set=true;
        sector("TT_meterC_mask",x,y,150+dial.center.host(),330,kNeutral);
        speed(x+198,y+111);
        gear(x-44,y+113);
        odometer(x+184,bottom-28);
    } else {
        // Combination meter (3643F0, 364570). 164 units, anchored at
        // the bottom right. Quantize only the moving edge, not redline.
        const float x=right-164,y=bottom-164;
        at("tt_meter_bg_"+std::to_string(high),x,y);
        at(mph?"tt_meter_mph":"tt_meter_kmph",right,bottom,1,kNeutral,1,1);
        at("tt_meter_gas",x,y,indicator);
        at("tt_meter_shift",x,y,s.shift_lamp?1:.3f,s.shift_lamp?0x800000C8u:0x80000000u);
        const float lit=std::clamp(dial.ticks.host()-180.f,0.f,180.f);
        sector("tt_meter_mask",x,y,135,135+lit,kNeutral);
        // 3647FC and 364844 pass texture indices 0 and 1 to 364918.
        // The redline occupies a separate authored strip on the same face.
        sector("tt_meter_mask",x,y,135+dial.limiter.host(),315,kNeutral,1);
        speed(right-20,y+105);
        gear(right-64,y);
        odometer(right-34,bottom-28);
    }
    {
        // 363E08 reads the flag set by 364298. With wear disabled the
        // two masks remain visible in half-opacity black.
        auto tint=[&](int i){return s.tires_on?(0x80000000u|s.tire_rgb[i]):0x40000000u;};
        at("tire_wear_F",left,bottom,1,tint(0),0,1);
        at("tire_wear_R",left,bottom,1,tint(1),0,1);
        // 363DA0. Interpolate the normalized air resistance. It changes
        // with the rider's posture and slipstream even at a fixed speed.
        const auto air=std::clamp(s.air_load,0.f,1.f);
        auto& arrow=picture("air_reg");
        const u32 color=0x80000000u|u32(204*air)|(u32(204*(1-air))<<16);
        draw_picture(arrow,{left,bottom-arrow.h,arrow.w,arrow.h},color,o,1,true);
        if(s.show_inputs) {
            const float y=bottom-25;
            fill({left-8,y-52,7,54},0,0,0,.5f*o);
            fill({left+25,y-52,7,54},0,0,0,.5f*o);
            auto bar=[&](float x,float base,float height,float level,bool brake){
                const float value=height*std::clamp(level,0.f,1.f);
                if(value>0)fill({x,base-value,3,value},brake?200:136,brake?0:160,brake?0:160,o);
            };
            bar(left+27,y,50,s.throttle,false);
            bar(left-6,y-26,24,s.brake,true);
            bar(left-6,y,24,s.rear_brake,true);
        }
    }
}
