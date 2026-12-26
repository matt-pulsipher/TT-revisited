// Compare the script API with TT's underlying calendar, unit and sound calls.
#include "tt_boundary.h"
#include "tt/ride_options.h"
#include "tt/movie.h"
#include "tt/menu_api.h"
#include "tt/menu_draw.h"
#include "tt/paint_order.h"
#include "gt4r/menu/game_internal.h"
#include "tt/title_replay.h"
#include "gt4r/menu/runtime.h"
#include "disc/volume.h"

#include <array>
#include <bit>

namespace ttcheck {
namespace {
using namespace gt4r;
using gt3r::diff::Arg;

string read_text(Ee& cpu,u32 p) {
    string text;
    for(int i=0;i<64;++i) {
        const auto c=cpu.r8(p+i);
        if(!c)return text;
        text.push_back(char(c));
    }
    throw FormatError("Unterminated unit string");
}

menu::Runtime disc_menu(gt3r::Volume& volume) {
    menu::Runtime::Config config;
    config.product="SCUS-97502";
    config.region="us";
    config.language="US";
    config.list=[&](const string& path){return volume.list_dir(path);};
    return menu::Runtime([&](string path) {
        if(path.starts_with("projects/"))path.insert(8,"-tt");
        if(path=="config/config-main.adc")path="config/config-tt.adc";
        if(auto* e=volume.find(path))return std::optional{volume.read(*e)};
        return std::optional<gt3r::Bytes>{};
    },config);
}
} // namespace

// There are two independent reasons to write the card. TT consumes both
// on the same query. Compare what the scripts see, including repeat reads,
// while the original calendar and the native one advance independently.
int menu_calendar(Boundary& check,gt3r::Volume& volume) {
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto& state=rt.game();
    using script::Value;
    const auto game=vm.lookup("game");
    const auto diary=vm.attribute(game,"calendar");
    auto call=[&](const Value& owner,const char* method,std::vector<Value> args={}) {
        return vm.call(vm.attribute(owner,method),args);
    };
    auto& cpu=check.ref;
    const auto status=cpu.r32(0x5857dc);
    const auto calendar=status+0x2b80+0x1dd08;
    if(!status || cpu.r32(calendar)!=0x5d9130 || cpu.r32(calendar+4)!=state.today ||
       cpu.r32(status+0x28b8) || cpu.r32(calendar+8) || cpu.r32(calendar+0x18))
        throw FormatError("Use a US TT state with a fresh calendar");
    const auto need_save=[&] {
        cpu.call(0x401418,{Arg::ptr(status)});
        check.difference("isNeedSave",0,0,call(game,"isNeedSave").truthy(),cpu.g32(2));
    };
    const auto integer=Value::integer;
    const auto text=Value::string;
    const auto c=Arg::ptr(calendar);
    const auto label=[&](const string& name) {
        constexpr u32 tmp=0x81000;
        for(unsigned i=0;i<=name.size();++i)cpu.w8(tmp+i,name[i]);
        return Arg::ptr(tmp);
    };
    // Pair each event with and without a general change. Run past
    // the first anniversary and check that a second read returns false.
    for(unsigned i=0;i<378;++i) {
        need_save();
        if(i%2) {
            call(game,"setNeedSave");
            cpu.call(0x4014a0,{Arg::ptr(status)});
            if(i%4==1)need_save();
        }
        const int time=80000+i;
        // Run through the script interface on one side and the functions
        // below the Adhoc argument conversion on the other.
        const auto kind=i/2%7;
        switch(kind) {
        case 0:
            call(diary,"incDate");
            cpu.call(0x3f6998,{c});
            break;
        case 1:
            call(diary,"putPresentCarEvent",{text("honda_forza_z_05"),integer(i%4)});
            cpu.call(0x3f69d0,{c,label("honda_forza_z_05"),Arg::integer(i%4),Arg::integer(4)});
            break;
        case 2:
            call(diary,"putRunRaceEvent",{text("tt_sunday_0001"),text("2"),{},integer(time)});
            cpu.call(0x3f6aa8,{c,label("tt_sunday_0001"),Arg::integer(1),Arg::integer(14),Arg::integer(time)});
            break;
        case 3:
            call(diary,"putRunLicenseEvent",{text("uslt10001"),text("silver"),{},integer(time)});
            cpu.call(0x3f6b28,{c,label("uslt10001"),Arg::integer(10),Arg::integer(14),Arg::integer(time)});
            break;
        default: {
            constexpr int kinds[]{1,3,4};
            const int course=kinds[kind-4];
            const int best=course==1?time:menu::kNoTime;
            call(diary,"putRunCourseEvent",{text("tt_tsukuba"),text(course==1?"FREERUN":course==3?"PRACTICE":"PHOTO"),
                 {},{},integer(best)});
            cpu.call(0x3f6cd0,{c,label("tt_tsukuba"),Arg::integer(course),Arg::integer(15),
                     Arg::integer(14),Arg::integer(best)});
            break;
        }
        }
        const auto row=calendar+0x20;
        check.difference("ring",0,0x18,u32(state.diary.size()),cpu.r32(calendar+0x18));
        if(state.diary.empty())throw FormatError("Missing day");
        const auto& event=state.diary.back();
        const auto type=cpu.r8(row);
        check.difference("event",type,0,event.type,type);
        // TT only initializes fields belonging to that event type.
        if(type) {
            check.difference("place or paint",type,1,event.b1,cpu.r8(row+1));
            check.difference("note",type,2,event.b2,cpu.r8(row+2));
            if(type==8)check.difference("course kind",type,3,event.b3,cpu.r8(row+3));
            if(type!=1)check.difference("time",type,4,event.word,cpu.r32(row+4));
            check.difference("identifier",type,8,u32(event.code),cpu.r32(row+8));
            check.difference("table",type,12,u32(event.code>>32),cpu.r32(row+12));
        }
        check.difference("today",0,4,state.today,cpu.r32(calendar+4));
        cpu.call(0x3f6d88,{c});
        check.difference("getElapsedDate",0,0,u32(call(diary,"getElapsedDate").as_float()),cpu.g32(2));
        need_save();
        ++check.step;
    }
    need_save();
    std::cout<<"calendar-days="<<check.step<<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

// TT 14E0A0 / 14E2E0 ultimately move the selected place to the
// front with 3FBC08. Test the ordering and date independently of
// file storage, then read the list through MCarGarage.
int menu_garage(Boundary& check,gt3r::Volume& volume) {
    using script::Value;
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto& game=rt.game();
    const auto garage=vm.attribute(vm.lookup("game"),"garage");
    auto call=[&](const Value& owner,const char* method,std::vector<Value> args={}) {
        return vm.call(vm.attribute(owner,method),args);
    };
    auto& cpu=check.ref;
    constexpr u32 table=0x80000,handle=0x89000,object=0x89100,units=0x5865d0;
    const auto row=[](u32 i){return table+8+32*i;};
    constexpr u32 count=menu::GameState::kGarageSize;
    game.garage.clear();
    game.garage.resize(count);
    const auto label=Value::string("honda_forza_z_05");
    for(u32 i=0;i<count;++i) {
        cpu.call(0x3fb288,{Arg::ptr(row(i))});
        auto& place=game.garage[i];
        place.used=true;
        place.record.emplace();
        if(!i)place.car=label.to_string();
        place.day=menu::GameState::kFirstDay+17*i;
        cpu.call(0x3fb678,{Arg::ptr(row(i)),Arg::integer(place.day)});
        cpu.call(0x3fb640,{Arg::ptr(row(i))});
        check.difference("date",i,0,place.day,cpu.g32(2));
        check.difference("new rank",i,0,place.ride_rank,cpu.r32(row(i)+0x18)&1023);
    }
    for(u32 i:{999,0,3,75,500,75,75,9,3,999,500,0,987,1,2,1}) {
        ++check.step;
        call(garage,"changeRidingCar",{Value::integer(i)});
        cpu.call(0x3fbc08,{Arg::ptr(table),Arg::integer(i)});
        check.difference("selected",i,0,game.riding_car,i);
        for(u32 k=0;k<count;++k)
            check.difference("ride rank",k,0,game.garage[k].ride_rank,cpu.r32(row(k)+0x18)&1023);
    }
    // Start and stop immediately inside the Adhoc wrapper, including
    // conversion to the player's power unit and the final rounding.
    u32 exit=0;
    cpu.w32(handle,object);
    cpu.probe(0x12f76c,[&](Ee& e){exit=e.g32(31);e.set32(18,handle);});
    cpu.hle(0x29ea18,[&](Ee& e){e.set32(31,exit);},"Read integer");
    unsigned powers=0,index=0;
    game.garage.resize(1);
    for(const char* name:{"PS","HP","BHP","CH","KW","CV","PF"}) {
        game.options["unit_power"]=string(name);
        cpu.w32(units+4,index++);
        for(u32 n=0;n<257;++n) {
            const auto ps100=100*n+n*13%100;
            game.garage.front().power=ps100;
            cpu.w32(object+0x180,ps100);
            cpu.call(0x12f76c,{});
            const auto list=call(garage,"pickupCar",{label});
            if(!list.items() || list.items()->size()!=1)throw FormatError("No garage power row");
            const auto value=call(list.items()->front(),"getCurrentPower");
            check.difference("garage power",index,ps100,value.i,cpu.a(1));
            ++powers;
        }
    }
    std::cout<<"garage-dates="<<count<<" ranks="<<count*(check.step+1)<<" powers="<<powers
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

// The program sorts an Adhoc array of references, first by garage slot
// (128B38), then by the column. Give it the same slots as the native menu.
// Only VM storage, reference lifetimes and the database fetch are supplied.
int menu_catalog(Boundary& check,gt3r::Volume& volume) {
    using script::Value;
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto& game=rt.game();
    auto db=tt::database(volume);
    const auto bikes=db.cars();
    auto* table=db.table("GENERIC_CAR");
    const auto api=vm.lookup("menu");
    const auto cars=vm.attribute(api,"MCarData");
    const auto functions=vm.attribute(api,"MCarGarage");
    const auto garage=vm.attribute(vm.lookup("game"),"garage");
    auto call=[&](const Value& owner,const char* method,std::vector<Value> args={}) {
        return vm.call(vm.attribute(owner,method),args);
    };
    auto& cpu=check.ref;
    constexpr u32 array=0x80000,vector=0x80020,entries=0x80100,scratch=0x80600,units=0x5865d0;
    const auto object=[](u32 i){return 0x81000+0x200*i;};
    const auto record=[](u32 i){return 0x94000+0x500*i;};
    if(!table || bikes.size()!=132)throw FormatError("Expected US motorcycle catalog");
    auto copy_row=[&](Ee& e,u32 i,u32 target) {
        const auto bytes=table->row(bikes.at(i).id);
        if(bytes.size()<0x17 || bytes.size()>32)throw FormatError("Invalid motorcycle row");
        for(u32 k=0;k<32;++k)e.w8(target+k,k<bytes.size()?bytes[k]:0);
    };
    u32 count=0,heap=0;
    cpu.hle(0x2bda28,[&](Ee& e) {
        e.set_v0(heap);
        heap+=(e.a(0)+15)&~15u;
        if(heap>=0xff000)throw FormatError("Unexpected allocation in garage sort");
    },"Sort scratch");
    for(u32 pc:{0x2bda70,0x2c0fe8,0x2c1050})cpu.hle(pc,[](Ee&){},"Reference lifetime");
    cpu.hle(0x294f40,[&](Ee& e){e.set_v0(count);},"Array count");
    cpu.hle(0x295260,[&](Ee& e) {
        if(e.a(1)>=count)throw FormatError("Invalid garage array index");
        e.set_v0(entries+4*e.a(1));
    },"Script array entry");
    cpu.hle(0x128470,[](Ee& e) {
        e.w32(e.a(0),e.r32(e.a(1)));
        e.set_v0(e.a(0));
    },"Cast MCarGarage");
    cpu.hle(0x4109f8,[&](Ee& e) {
        copy_row(e,e.a(0),e.a(1));
        e.set_v0(1);
    },"GENERIC_CAR row");
    cpu.w32(array,vector);
    cpu.w32(vector+0x14,entries);
    cpu.w32(units+4,1);
    game.options["unit_power"]=string("HP");
    game.garage.clear();
    game.garage.resize(bikes.size());
    u32 fields=0,orders=0,positions=0;
    for(u32 i=0;i<bikes.size();++i) {
        const auto& bike=bikes[i];
        auto& slot=game.garage[i];
        slot.used=true;
        slot.record.emplace();
        slot.car=bike.label;
        slot.day=menu::GameState::kFirstDay+i%5;
        slot.ride_rank=i%4?i:1023;
        slot.power=(5+i%16)*100;
        slot.weight=(5+i%16)*(10+i%7);
        const auto p=object(i);
        cpu.w32(p+0x14,record(i));
        cpu.w32(record(i)+0x4d8,0);
        cpu.w64(record(i)+8,i);
        cpu.w32(p+0x17c,slot.weight);
        cpu.w32(p+0x180,slot.power);
        cpu.w32(p+0x184,slot.day);
        cpu.w32(p+0x188,i);
        cpu.w32(p+0x190,slot.ride_rank);
        copy_row(cpu,i,scratch);
        auto field=[&](const char* name,u32 pc,int bit=0) {
            cpu.call(pc,{Arg::ptr(scratch),Arg::integer(bit)});
            check.difference(name,i,0,call(cars,name,{Value::string(bike.label)}).i,cpu.g32(2));
            ++fields;
        };
        field("IsStrange",0x4108e0);
        field("GetOpenModelType",0x4108f8);
        field("NotForSell",0x410930,0);
        field("RaceForbidden",0x410930,2);
        field("IsTestCar",0x410930,5);
        field("GetModelYear",0x410838);
    }
    const auto all=call(garage,"pickup");
    if(!all.items() || all.items()->size()!=bikes.size())throw FormatError("Incomplete garage");
    for(u32 i=0;i<bikes.size();++i) {
        const auto& bike=bikes[i];
        const auto& owned=all.items()->at(i);
        copy_row(cpu,i,scratch);
        auto member=[&](const char* name,u32 pc,int bit=0) {
            cpu.call(pc,{Arg::ptr(scratch),Arg::integer(bit)});
            check.difference(name,i,0,call(owned,name).i,cpu.g32(2));
            ++fields;
        };
        member("isStrange",0x4108e0);
        member("isOpenCar",0x410930,4);
        member("isChangeWheelDisabled",0x410910);
        member("isChangeWingDisabled",0x410900);
        member("isHideRealSpec",0x410930,3);
        member("getRegulationDisplacement",0x410940);
        member("getSettingCategory",0x410948);

        auto name=[&](const char* method,u32 offset,u32 lookup) {
            cpu.call(offset,{Arg::ptr(scratch)});
            cpu.call(lookup,{Arg::integer(cpu.g32(2))});
            const auto orig=read_text(cpu,cpu.g32(2));
            const auto got=call(cars,method,{Value::string(bike.label)}).to_string();
            check.difference(method,i,0,got==orig,1);
            ++fields;
            return orig;
        };
        name("GetMaker",0x410848,0x410d40);
        name("GetCountry",0x410840,0x410de8);
        name("GetCategory",0x4108a0,0x410880);
        const auto tuner=name("GetTuner",0x410850,0x410d88);
        auto list=call(owned,"getTunerList");
        check.difference("tuner list",i,0,list.items() && list.items()->size()==1 &&
                         list.items()->front().to_string()==tuner,1);
        ++fields;
    }
    // Let TT convert the raw name and variation records. Its string
    // tables and numbered paint rows are supplied by the same US disc.
    const auto* names=db.table("CAR_NAME_american");
    const auto* words=db.strings("american_StrDB");
    const auto* variation_index=db.table("CAR_VARIATION_american");
    const auto* variations=db.table("VARIATIONamerican");
    if(!names || !words || !variation_index || !variations)throw FormatError("US menu records missing");
    cpu.hle(0x40cf70,[&](Ee& e) {
        const auto row=names->row(bikes.at(e.r32(e.a(0))).id);
        const auto text=words->at(gt3r::rd32(row,8));
        if(text.size()>=256)throw FormatError("Unexpected short name length");
        for(u32 k=0;k<text.size();++k)e.w8(scratch+k,text[k]);
        e.w8(scratch+text.size(),0);
        e.set_v0(scratch);
    },"Short name bytes");
    auto variation=[&](u32 i,u32 paint) -> ByteSpan {
        const auto link=variation_index->row(bikes.at(i).id);
        size_t first=0;
        const auto n=variations->rows(gt3r::rd32(link,0),first);
        for(size_t j=0;j<n;++j) {
            const auto row=variations->row_at(first+j);
            if(gt3r::rd32(row,4)==paint+1)return row;
        }
        throw FormatError("No paint for "+bikes.at(i).label);
    };
    bool custom=false;
    u32 rgb=0,flags=0;
    cpu.hle(0x40d428,[&](Ee& e) {
        if(custom) {
            e.w32(e.a(2)+0x24,rgb);
            e.w32(e.a(2)+0x28,flags);
        } else {
            const auto row=variation(e.r32(e.a(0)),e.a(1));
            for(u32 k=0x24;k<0x34;k+=4)e.w32(e.a(2)+k,gt3r::rd32(row,k));
        }
        e.set_v0(1);
    },"Variation row");
    auto key=[&](u32 i,u32 paint,u32 color,u32 extra) {
        cpu.w8(record(i)+8+0x18,paint);
        cpu.call(0x4051b0,{Arg::ptr(record(i))});
        const auto order=tt::paint_order(color&255,(color>>8)&255,(color>>16)&255,
                                         color&(1u<<26),extra&(1u<<24));
        check.difference(custom?"paint boundary":"paint order",i,color,order.bits,cpu.fpr[0]);
    };
    u32 colors=0,edges=0;
    for(u32 i=0;i<bikes.size();++i) {
        for(u32 paint=0;paint<bikes[i].paints;++paint) {
            const auto row=variation(i,paint);
            key(i,paint,gt3r::rd32(row,0x24),gt3r::rd32(row,0x28));
            ++colors;
        }
        const auto choice=i%bikes[i].paints;
        game.garage[i].paint=choice;
        game.garage[i].record->active()[0x18]=choice;
        cpu.w8(record(i)+8+0x18,choice);
    }
    custom=true;
    constexpr u32 levels[]{0,1,2,3,4,63,64,127,128,191,192,193,254,255};
    for(u32 red:levels)for(u32 green:levels)for(u32 blue:levels)for(u32 mask=0;mask<4;++mask) {
        rgb=red|(green<<8)|(blue<<16)|((mask&1)<<26);
        flags=(mask>>1)<<24;
        key(0,0,rgb,flags);
        ++edges;
    }
    custom=false;
    struct Column {const char* name; u32 pc;};
    constexpr Column columns[]{
        {"sortByCategory",0x1296b0},{"sortByDisplacement",0x129f38},{"sortByCountry",0x129ad8},
        {"sortByTuner",0x129b48},{"sortByYear",0x129720},{"sortByPower",0x128ec8},
        {"sortByWeight",0x128f38},{"sortByPWR",0x128fa8},{"sortByRideHistory",0x129018},
        {"sortByDate",0x128e58},{"sortByName",0x1290f8},{"sortByColor",0x129790}
    };
    for(u32 n:{1,2,16,17,31,65,132}) {
        count=n;
        auto list=call(garage,"pickup");
        if(!list.items() || list.items()->size()!=bikes.size())throw FormatError("Incomplete garage");
        list.items()->resize(n);
        std::reverse(list.items()->begin(),list.items()->end());
        for(u32 i=0;i<n;++i)cpu.w32(entries+4*i,object(n-i-1));
        cpu.w32(vector+0x18,entries+4*n);
        cpu.w32(vector+0x1c,entries+4*n);
        for(auto column:columns)for(int up:{1,0}) {
            ++check.step;
            heap=0xc0000;
            cpu.call(column.pc,{Arg::ptr(array),Arg::integer(up)});
            call(functions,column.name,{list,Value::integer(up)});
            ++orders;
            for(u32 i=0;i<n;++i) {
                auto index=call(list.items()->at(i),"getGarageIndex").i;
                const auto ref=cpu.r32(entries+4*i);
                check.difference(string(column.name)+(up?" up":" down"),n,i,index,cpu.r32(ref+0x188));
                ++positions;
            }
        }
    }
    std::cout<<"fields="<<fields<<" orders="<<orders<<" positions="<<positions
             <<" colors="<<colors<<" edges="<<edges
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

// Invoke TT's Arcade and Challenge selectors. Supply the Adhoc arguments,
// disc records and result storage. Keep the original row unpacking, missing
// record path, level clamp and race, tire and course decisions.
int menu_arcade(Boundary& check,gt3r::Volume& volume) {
    using script::Value;
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto db=tt::database(volume);
    const auto api=vm.lookup("menu");
    const auto cars=vm.attribute(api,"MCarData");
    const auto courses=vm.attribute(api,"MCourseData");
    const auto* info=db.table("ARCADEINFO_NORMAL");
    const auto* names=db.labels("ARCADEINFO_NORMAL");
    const auto* tracks=db.table("COURSE");
    const auto* course_labels=db.labels("COURSE");
    const auto* races=db.labels("RACE");
    if(!info || !names || !tracks || !course_labels || !races)throw FormatError("Missing US arcade data");

    auto& cpu=check.ref;
    constexpr u32 result=0x80000,args=0x80010,values=0x80020,vtable=0x80100,label=0x80210;
    for(u32 i=0;i<3;++i) {
        cpu.w32(args+4*i,values+8*i);
        cpu.w32(values+8*i+4,vtable);
    }
    const auto method=[&](u32 slot,auto handler) {
        cpu.w32(vtable+slot,0);
        cpu.w32(vtable+slot+4,0x81000+slot);
        cpu.hle(0x81000+slot,handler,"Adhoc argument");
    };
    method(0x18,[](Ee& e){e.w32(e.a(0),label);});
    method(0x60,[](Ee& e){e.set_v0(label);});
    method(0x68,[](Ee& e){e.set_v0(e.r32(e.a(0)));});
    cpu.hle(0x2adc48,[](Ee& e){e.w32(e.a(0),e.r32(e.a(1)));},"Adhoc cast");
    for(u32 pc:{0x2adbf0,0x40eb38,0x40eb70})cpu.hle(pc,[](Ee&){},"Object lifetime");
    cpu.hle(0x40fb40,[&](Ee& e) {
        const auto id=names->id(read_text(e,e.a(0)));
        e.set_v0(id?*id:~0ull);
    },"Arcade index");
    cpu.hle(0x40fbb0,[](Ee& e){e.set_v0(~0ull);},"No alternate arcade row");
    cpu.hle(0x40fc00,[&](Ee& e) {
        e.set_v0(course_labels->id(read_text(e,e.a(0))).value_or(~0u));
    },"Course index");
    const auto copy=[](Ee& e,ByteSpan row,u32 target) {
        for(u32 i=0;i<row.size();++i)e.w8(target+i,row[i]);
        e.set_v0(!row.empty());
    };
    cpu.hle(0x411258,[&](Ee& e){copy(e,info->row(e.a(1)),e.a(2));},"ARCADEINFO_NORMAL bytes");
    cpu.hle(0x40b940,[&](Ee& e){copy(e,tracks->row(e.a(1)),e.a(3));},"COURSE bytes");

    // Stop at the selected race ID or the value being returned to Adhoc.
    struct Answer {u32 value;};
    cpu.hle(0x40ec90,[](Ee& e){throw Answer{u32(e.a(1))};},"Selected RACE");
    cpu.hle(0x29ea18,[](Ee& e){throw Answer{u32(e.a(1))};},"Integer result");
    cpu.hle(0x4a8368,[](Ee& e){throw Answer{u32(e.a(0))};},"Course kind");
    const auto native=[&](u32 pc,const string& name,u32 n,int type=0,int level=0) {
        cpu.w32(result,0);
        cpu.w32(values+8,type);
        cpu.w32(values+16,level);
        cpu.w32(label-16,name.size());
        cpu.w32(label-8,2);
        for(u32 i=0;i<=name.size();++i)cpu.w8(label+i,name[i]);
        try {
            cpu.call(pc,{Arg::ptr(result),Arg::integer(n),Arg::ptr(args)});
        } catch(const Answer& answer) {
            return answer.value;
        }
        if(pc!=0x174b90)throw FormatError("Missing Arcade result");
        return ~0u;
    };
    u32 codes=0,flags=0,dry=0,challenge=0,normal=0,dirt=0,course_count=0,multi=0;
    for(const auto& bike:db.cars()) {
        const auto key=Value::string(bike.label);
        for(const auto& [name,pc]:{std::pair{"IsTireNormal",0x174dd0u},{"IsDirtRunnable",0x174ef0u}}) {
            const auto got=vm.call(vm.attribute(cars,name),std::array{key}).i;
            const auto ref=native(pc,bike.label,1);
            check.difference(name,bike.id,0,got,ref);
            (pc==0x174dd0?normal:dirt)+=ref;
            ++flags;
        }
        for(int kind=0;kind<4;++kind)for(int level=0;level<=3;++level) {
            const auto ref=native(0x174b90,bike.label,3,kind,level);
            const auto got=vm.call(vm.attribute(cars,"GetRaceCode"),
                                   std::array{key,Value::integer(kind),Value::integer(level)});
            const auto* expected=ref==~0u?nullptr:races->label(ref);
            if(ref!=~0u && !expected)throw FormatError("Unresolved stock race");
            check.difference("GetRaceCode",bike.id,4*kind+level,
                             expected?got.to_string()==*expected:got.kind==script::Kind::Nil,1);
            if(expected && kind==0 && level==0) {
                check.difference("Single Race",bike.id,0,*expected=="tt_a_"+bike.label,1);
                ++dry;
            }
            if(expected && kind==2 && level==0) {
                check.difference("Challenge",bike.id,0,*expected=="ttc01_"+bike.label,1);
                ++challenge;
            }
            ++codes;
        }
    }
    for(const auto id:tracks->ids()) {
        const auto* course=course_labels->label(id);
        if(!course)throw FormatError("Unlabeled US course");
        const auto& name=*course;
        const auto key=Value::string(name);
        const auto count=native(0x1914c0,name,1);
        const auto kind=read_text(cpu,native(0x1915c0,name,1));
        check.difference("GetMaxCarNum",id,0,vm.call(vm.attribute(courses,"GetMaxCarNum"),std::array{key}).i,count);
        check.difference("GetType",id,0,vm.call(vm.attribute(courses,"GetType"),std::array{key}).to_string()==kind,1);
        check.difference("US dry route",id,0,kind=="dry",1);
        ++course_count;
        multi+=count>1;
    }
    // 3F62E8 / 3F6308 insert unique 64-bit codes in ascending order.
    // The menu stores equivalent sets of labels. Exercise repeats and
    // the all-available override without conflating either with ownership.
    constexpr u32 access=0x84000;
    for(u32 p=8;p<0x2408;p+=8)cpu.w64(access+p,~0ull);
    cpu.w32(access+0x2408,0);
    const auto game=vm.lookup("game");
    rt.game().available_cars.clear();
    rt.game().available_courses.clear();
    const auto vehicles=db.cars();
    const auto ids=tracks->ids();
    u32 queries=0;
    auto apply=[&](const string& name,u32 id,bool course,bool add) {
        const auto op=course?(add?"setCourseAvailable":"isCourseAvailable"):
                             (add?"setCarAvailable":"isCarAvailable");
        auto pc=course?(add?0x3f6308:0x3f63b8):(add?0x3f62e8:0x3f6398);
        cpu.call(pc,{Arg::ptr(access),Arg::integer(id)});
        const auto got=vm.call(vm.attribute(game,op),std::array{Value::string(name)});
        if(!add) {
            check.difference(op,id,queries,got.truthy(),cpu.g32(2));
            ++queries;
        }
    };
    for(int pass=0;pass<5;++pass) {
        if(pass==1 || pass==4) {
            // Insert in reverse order. The second pass also re-adds every
            // code from the first pass, with no gaps between duplicates.
            for(size_t i=vehicles.size();i--;)if(pass==4 || i%3) {
                const auto& b=vehicles[i];
                apply(b.label,b.id,false,true);
                apply(b.label,b.id,false,true);
            }
            for(size_t i=ids.size();i--;)if(pass==4 || i%2)
                apply(*course_labels->label(ids[i]),ids[i],true,true);
        }
        cpu.w32(access+0x2408,pass==2);
        if(pass==2)vm.call(vm.attribute(game,"setAllAvailable"),{});
        else rt.game().all_available=false;
        for(const auto& bike:vehicles)apply(bike.label,bike.id,false,false);
        for(const auto id:ids)apply(*course_labels->label(id),id,true,false);
    }
    std::cout<<"access="<<queries<<" codes="<<codes<<" flags="<<flags<<" dry="<<dry<<" challenge="<<challenge
             <<" normal="<<normal<<" dirt="<<dirt<<" courses="<<course_count<<" multi="<<multi
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

// MRandom and MPlayList share ProgramRandom, but only unseeded
// script calls add a hardware counter to the draw.
int menu_draws(Boundary& check,gt3r::Volume& volume) {
    using script::Value;
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto& cpu=check.ref;
    const auto api=vm.attribute(vm.lookup("menu"),"MRandom");
    const auto option=vm.attribute(vm.lookup("game"),"option");
    const auto natives=menu::natives_of(rt);
    if(!natives)throw FormatError("Missing TT game interfaces");
    auto& rng=natives->random;
    const auto integer=Value::integer;
    constexpr u32 shared=0x773e60,base=0x81000;
    u32 ticks=0,exit=0;
    cpu.hle(0x504a80,[&](Ee& e){e.set32(2,ticks);},"Controlled timer");
    cpu.hle(0x29ea18,[&](Ee& e){e.set32(31,exit);},"Read integer");
    for(u32 pc:{0x26e124,0x26e1b4})cpu.probe(pc,[&](Ee& e){exit=e.g32(31);});
    cpu.w32(shared,rng.s);
    for(unsigned i=0;i<1024;++i) {
        const int lo=i%2?165:-19,hi=i%2?181:i%4?600000:7;
        const auto seed=u32(0x27182818u*i+57u);
        cpu.set32(17,lo);
        cpu.set32(19,hi);
        cpu.set32(5,seed);
        cpu.call(0x26e1b4,{});
        const std::array<Value,3> args{integer(lo),integer(hi),integer(s32(seed))};
        const auto got=vm.call(vm.attribute(api,"GetValue"),args);
        check.difference("seeded",i,0,got.i,cpu.a(1));
        check.difference("seed isolation",i,0,rng.s,cpu.r32(shared));
        ticks=i%3?seed:0;
        cpu.set32(17,lo);
        cpu.set32(19,hi);
        cpu.call(0x26e124,{});
        const auto timed=tt::menu_draw::timed(rng,ticks,lo,hi);
        check.difference("timed",i,0,timed,cpu.a(1));
        check.difference("generator",i,0,rng.s,cpu.r32(shared));
        ++check.step;
    }
    // Consecutive rebuilds use the preceding list's next seed. Include
    // muted rows and the wrap search after all active tracks are assigned.
    unsigned rebuilds=0,rows=0;
    for(bool slide:{false,true}) {
        auto& list=slide?rt.game().slide_playlist:rt.game().bgm_playlist;
        const auto obj=vm.attribute(option,slide?"slide_playlist":"bgm_playlist");
        for(u32 count:{1,6,21,32,127,128})for(u32 mask=0;mask<4;++mask) {
            list.rows=count;
            list.seed=u16(389*count+mask);
            cpu.w32(base,count);
            cpu.w16(base+8,list.seed);
            for(u32 i=0;i<count;++i) {
                const bool enabled=mask==0 || (mask==1 && i%3) || (mask==2 && i==count-1);
                list.row[i].enabled=enabled;
                cpu.w8(base+0x19+16*i,enabled);
            }
            for(int round=0;round<5;++round) {
                const bool shuffle=round!=2;
                cpu.call(shuffle?0x3fe7b0:0x3fe748,{Arg::ptr(base)});
                vm.call(vm.attribute(obj,shuffle?"initShuffle":"initStraight"),{});
                ++rebuilds;
                check.difference("playlist position",count,4,list.position,cpu.r16(base+4));
                check.difference("playlist none",count,7,list.none,cpu.r8(base+7));
                check.difference("playlist seed",count,8,list.seed,cpu.r16(base+8));
                for(u32 k=0;k<count;++k) {
                    check.difference("played",count,k,list.row[k].played,cpu.r8(base+0x18+16*k));
                    check.difference("song order",count,k,u8(list.row[k].order),cpu.r8(base+0x1a+16*k));
                    ++rows;
                }
                ++check.step;
            }
        }
    }
    std::cout<<"seeded=1024 timed=1024 rebuilds="<<rebuilds<<" tracks="<<rows
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

int menu_units(Boundary& check,gt3r::Volume& volume) {
    auto rt=disc_menu(volume);
    rt.boot();
    auto& vm=rt.vm();
    auto& game=rt.game();
    using script::Value;
    const auto api=vm.attribute(vm.lookup("menu"),"MUnit");
    const auto call=[&](const char* fn,float arg) {
        const std::array<Value,1> args{Value::number(arg)};
        return vm.call(vm.attribute(api,fn),args);
    };
    auto& cpu=check.ref;
    constexpr u32 units=0x5865d0,args=0x81000,number=args+16,table=args+32,getter=args+192;
    cpu.w32(args,number);
    cpu.w32(number+4,table);
    cpu.w32(table+0x70,0);
    cpu.w32(table+0x74,getter);
    float argument=0;
    cpu.hle(getter,[&](Ee& c){c.fpr[0]=std::bit_cast<u32>(argument);},"Menu number");
    struct Answer {string value;};
    cpu.hle(0x29ea18,[](Ee& c){throw Answer{std::to_string(int(c.a(1)))};},"Integer result");
    for(u32 pc:{0x188bcc,0x188d64,0x188f14})
        cpu.probe(pc,[](Ee& c){throw Answer{read_text(c,c.g32(29))};});
    const auto compare=[&](const string& fn,const string& value,const string& expected) {
        if(value!=expected && check.failed.insert(fn).second)
            std::cerr<<"step="<<check.step<<" "<<fn<<" x="<<argument<<" native="<<value<<" original="<<expected<<'\n';
        ++check.step;
    };
    const auto check_call=[&](const char* fn,u32 address,bool text,float value) {
        argument=value;
        const auto got=call(fn,value);
        try {
            cpu.call(address,{Arg::ptr(args+256),Arg::integer(1),Arg::ptr(args)});
            throw FormatError("Missing TT unit result");
        } catch(const Answer& original) {
            if(text)compare(fn,got.as_string(),original.value);
            else if(got.is_number() && got.as_float()==float(std::stoi(original.value)))++check.step;
            else compare(fn,got.is_number()?std::to_string(got.as_float()):"non-number",original.value);
        }
    };
    const auto label=[&](const char* fn,u32 address) {
        cpu.call(address,{Arg::ptr(units)});
        compare(fn,call(fn,0).as_string(),read_text(cpu,cpu.g32(2)));
    };
    for(int i=0;i<2;++i) {
        game.options["unit_velocity"]=string(i?"MPH":"KMPH");
        cpu.w32(units,i);
        label("GetUnitOfVelocity",0x4391c8);
        for(int n=0;n<=400;++n) {
            const float v=n+.05f*(n%10);
            check_call("GetVelocityForDisplay",0x189098,false,v);
            check_call("GetVelocityString",0x188e60,true,v);
        }
        for(int n=0;n<=128;++n) {
            check_call("GetCourseLengthString",0x188b30,true,n*161.375f);
            check_call("GetCourseHeightString",0x188cc8,true,n*1.65f);
        }
    }
    int i=0;
    for(const char* name:{"PS","HP","BHP","CH","KW","CV","PF"}) {
        game.options["unit_power"]=string(name);
        cpu.w32(units+4,i++);
        label("GetUnitOfPower",0x439200);
        for(int n=0;n<=256;++n) {
            const float ps=n+(n%8)*.125f;
            check_call("GetPowerForDisplay",0x189270,false,ps);
            cpu.call(0x4394e8,{Arg::ptr(units),Arg::flt(ps)});
            const auto rating=gt3r::ee::to_int(gt3r::ee::F::raw(cpu.fpr[0]));
            cpu.call(0x439200,{Arg::ptr(units)});
            compare("replay power",tt::options::power(ps,game.power_unit()),
                    std::to_string(rating)+read_text(cpu,cpu.g32(2)));
        }
    }
    i=0;
    for(const char* name:{"KGFM","FTLB","NM"}) {
        game.options["unit_torque"]=string(name);
        cpu.w32(units+8,i++);
        label("GetUnitOfTorque",0x4392a0);
        for(int n=0;n<=256;++n)check_call("GetTorqueForDisplay",0x189428,false,n*.1f);
    }
    std::cout<<"unit-checks="<<check.step<<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

// Run the US title dispatcher without entering the movie player or a
// replay file. The original timer draw and Adhoc list are inputs. The
// C++ side runs the actual US configuration with GT4R's menu runtime.
int title_playback(Boundary& check,gt3r::Volume& volume,const tt::tour::Events& events) {
    auto rt=disc_menu(volume);
    rt.boot();
    tt::tour::Menu menu_data(rt,events);
    rt.start_project("boot");
    rt.update();
    auto& game=rt.game();
    auto& d=game.demonstration;
    auto& cpu=check.ref;
    const u32 status=cpu.r32(0x5857dc),original=status+0x2b10;
    constexpr u32 tmp=0x81000;
    cpu.call(0x19ab38,{Arg::ptr(tmp)});
    const auto dir=read_text(cpu,tmp);
    if(dir!="replayTT/" || d.count!=15 || d.repeat!=3 || d.replay_time!=150)
        throw FormatError("Missing US demonstration configuration: "+dir+" count="+std::to_string(d.count));
    struct Item { int index;bool dive; };
    std::vector<Item> items;
    std::set<string> files;
    u32 draw=0;
    int picked=0;
    cpu.hle(0x4b2ac8,[&](Ee& e){e.set_v0(draw);},"Controlled title draw");
    cpu.hle(0x28fa68,[&](Ee& e){
        picked=int(e.r32(original+0x48));
        e.w32(e.a(0),1);
        e.w32(original,3);
        e.set_v0(1);
    },"US setNextDemo result");
    cpu.hle(0x3faec0,[](Ee& e){e.set_v0(0);},"No card list");
    cpu.hle(0x109f50,[&](Ee& e){
        items.push_back({picked,e.a(3)!=0});
        e.set_v0(1);
    },"Observe the requested replay");
    cpu.hle(0x109d08,[&](Ee& e){
        items.push_back({-1,false});
        e.set_v0(1);
    },"Observe the requested opening");
    for(int interval:{0,1,2,3,5,10})for(int restart:{0,1})for(draw=0;draw<16;++draw) {
        game.options["demo_movie_interval"]=interval;
        d.index=draw%15;
        d.movie_left=interval-1;
        d.restart=restart;
        cpu.w32(status+0x17f4,interval);
        cpu.w32(original+0x48,d.index);
        cpu.w32(original+0x60,restart);
        cpu.w32(original+0x6c,d.movie_left);
        items.clear();
        cpu.call(0x10a1b8,{});
        if(items.size()!=size_t(d.repeat))throw FormatError("Unexpected title sequence length");
        auto phase=tt::replay::title_seed(draw);
        for(size_t i=0;i<items.size();++i) {
            const auto prev=d.title_phase;
            const auto step=menu::autodemo_step(rt,i==0);
            if(!step)throw FormatError("Missing demonstration "+std::to_string(i));
            if(i)check.difference("phase",draw,i,d.title_phase,tt::replay::title_next(prev));
            phase=tt::replay::title_next(phase);
            const auto [index,dive]=items[i];
            if(index<0) {
                if(step->project!="demo_movie" || step->arg!="opening")throw FormatError("Wrong title movie");
            } else {
                const auto name=string("Rdemo0")+(index<10?"0":"")+std::to_string(index);
                if(step->replay!=dir+name+"/"+name || step->disc_data.empty())
                    throw FormatError("Wrong demonstration path "+step->replay+" for "+name);
                files.insert(name);
                check.difference("title Dive",draw,i,phase==2,dive);
            }
            ++check.step;
        }
        if(menu::autodemo_step(rt,false))throw FormatError("Title sequence did not stop");
        check.difference("title index",draw,0x48,d.index,cpu.r32(original+0x48));
        check.difference("movie countdown",draw,0x6c,d.movie_left,cpu.r32(original+0x6c));
    }

    // 31B7F0. Exercise the manager down to the subject selection, before
    // projection and the VU calls. Supply the clock and the one-shot request
    // clear normally done at 31BD04 and 31BBDC after projection.
    const u32 manager=cpu.r32(check.race.conductor),race=cpu.r32(manager+0x84);
    const u32 camera=cpu.r32(race+0xd80),entrants=cpu.r32(manager+0x60);
    const auto port=cpu.call(cpu.r32(cpu.r32(race+0x64)+70*8+4),{Arg::ptr(race)}).v0.lo;
    if(cpu.r32(entrants)!=4)throw FormatError("Use the four-rider ts1 state");
    struct Dispatch {bool dive;};
    cpu.probe(0x31ddec,[](Ee&){throw Dispatch{false};});
    cpu.probe(0x31f610,[](Ee&){throw Dispatch{true};});
    unsigned cameras=0;
    // Sample the mode when the camera chooses its shot. A change then
    // clears this pad's transients, including the mode, to 2 (3A5EB4).
    u32 observed_mode=0;
    cpu.probe(0x31cf60,[&](Ee& e){observed_mode=e.a(3);});
    cpu.w32(manager+0xf0,1);
    cpu.w32(manager+0xbc,0);
    for(u32 n=1;n<=4;++n)for(int mode:{2,3})for(int dive:{0,1})for(unsigned options=0;options<4;++options) {
        cpu.w32(entrants,n);
        cpu.w32(race+0xd8c,mode);
        cpu.w32(port+0x198,1);
        cpu.call(0x3eb120,{Arg::ptr(port),Arg::integer(mode)});
        cpu.w32(status+0x17c4,options>>1);
        cpu.w32(status+0x17c8,options&1);
        cpu.call(0x109d60,{Arg::ptr(race),Arg::integer(dive)});
        cpu.call(0x33af10,{Arg::ptr(race)});
        cpu.call(0x31b360,{Arg::ptr(camera),Arg::ptr(manager)});
        check.difference("title style",n,0x160,dive?2:1,cpu.r32(camera+0x160));
        tt::replay::TitleFocus focus;
        int subject=0;
        for(u32 tick=0;tick<=3601;++tick) {
            subject=focus.step(subject,n,!dive);
            if(tick%900>1 && tick%900!=899)continue;
            observed_mode=0;
            cpu.w32(camera+0xcf0,tick);
            if(tick)cpu.w32(camera+0x1b4,0xffffffff);
            try {
                if(!tick)cpu.call(0x33b0f0,{Arg::ptr(race)});
                else cpu.call(0x31b7f0,{Arg::ptr(camera),Arg::ptr(manager),Arg::ptr(cpu.r32(race+0x70)),
                              Arg::integer(cpu.r32(race+0xe08)==0)});
                throw FormatError("Missing demonstration camera dispatch");
            }catch(const Dispatch& got) {
                check.difference("title camera",n,tick,dive,got.dive);
            }
            check.difference("input mode",n,tick,tick?mode:2,observed_mode);
            if(!tick)cpu.call(0x31aa88,{Arg::ptr(camera),Arg::integer(0),Arg::ptr(port)});
            check.difference("title slot",n,tick,focus.slot,cpu.r32(camera+0xcec));
            check.difference("title rider",n,tick,subject,cpu.r16(camera+0x1c));
            ++cameras;
        }
    }
    std::cout<<"title-items="<<check.step<<" files="<<files.size()<<" cameras="<<cameras
             <<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}

int movie_sound(Boundary& check) {
    using namespace gt4r;
    auto& cpu=check.ref;
    constexpr u32 player=0x81000,face=0x81400,worker=0x82000;
    struct Queued {};
    struct Request {u32 flags;};
    // Keep the face logic, queue write, worker transfer and MPEG flags.
    // Supply just a nonempty name, the locks and the worker's open result.
    for(u32 pc:{0x1b3090,0x1b2fe8,0x4bcaa0,0x4fa860,0x4fa840,0x4f8588,0x4bd590})
        cpu.hle(pc,[](Ee&){},"Movie devices and locks");
    cpu.hle(0x1d2628,[](Ee& c){c.set_v0(448);},"Picture height");
    cpu.hle(0x1d25d0,[](Ee& c){c.set_v0(1);},"Movie path available");
    cpu.hle(0x4bbf88,[](Ee& c){c.set_v0(1);},"Worker ready");
    cpu.probe(0x4bc944,[](Ee&){throw Queued{};});
    cpu.hle(0x4bd120,[](Ee& c){throw Request{u32(c.a(0))};},"MPEG start flags");
    for(int audio=0;audio<2;++audio)for(int ac3=0;ac3<2;++ac3)
    for(int track:{0,1,2,15})for(int repeat=0;repeat<2;++repeat) {
        menu::MovieFaceSettings settings;
        settings.audio=audio;
        settings.ac3=ac3;
        settings.audio_track=track;
        settings.repeat=repeat;
        cpu.w32(player+0xe4,worker);
        cpu.w32(player+0x104,0);
        cpu.w32(face+8,640);
        cpu.w32(face+0x10,1);
        cpu.w32(face+0x14,audio);
        cpu.w32(face+0x18,repeat);
        cpu.w32(face+0x1c,ac3);
        cpu.w32(face+0x20,track);
        cpu.w32(worker+0x190,0);
        cpu.w32(0x5a07f8,0);
        try {
            cpu.call(0x1b2d98,{Arg::ptr(player),Arg::ptr(face),Arg::integer(0)});
            throw FormatError("TT did not queue the movie");
        } catch(const Queued&) {}
        const auto sound=tt::movie_sound(settings);
        check.difference("movie kind",track,0x230,sound.kind,cpu.r32(worker+0x230));
        check.difference("movie track",track,0x238,sound.track,cpu.r32(worker+0x238));
        cpu.call(0x4bc7a0,{Arg::ptr(worker)});
        try {
            cpu.call(0x4bc160,{Arg::ptr(worker)});
            throw FormatError("TT did not start the movie");
        } catch(const Request& req) {
            const u32 expected=sound.track|(repeat?0x10:0)|(sound.kind==2?0x60:sound.kind==1?0x40:0);
            check.difference("MPEG request",track,0,expected,req.flags);
        }
        ++check.step;
    }
    std::cout<<"movie-requests="<<check.step<<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}
} // namespace ttcheck
