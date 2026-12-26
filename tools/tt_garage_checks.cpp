// Compare combined tuning changes on the same active Garage sheet.
// Keep the original record, setters, Auto calculation, slider limits,
// sheet selection and copy to the player's race entry.
#include "tt_boundary.h"
#include "tt/tuning.h"
#include "tt/bike_engine.h"
#include <algorithm>
#include <array>
#include <cstring>

namespace ttcheck {
using gt3r::diff::Arg;
using gt4r::FormatError;
using E=gt4r::sim::Equipment;
namespace db=gt4r::db;

int garage_tuning(Boundary& check,db::SpecDb& db,const tt::tour::Events& events) {
    auto& ref=check.ref;
    const auto manager=ref.r32(check.race.conductor),game=ref.r32(0x5857dc);
    const auto record=game+0x2b80+0x7f68,player=check.race.entry(check.ram)+0xfd8;
    constexpr u32 car=0x81000,self=0x82000,result=0x82010,array=0x82100;
    constexpr u32 argument=0x83000,value=0x83100,table=0x83200,number=0x83300;
    std::memset(ref.host_ptr(car,0x3000),0,0x3000);
    ref.w32(self,car);
    ref.w32(car+0x14,record);
    ref.w32(table+0x6c,number);
    ref.w32(argument,value);
    ref.w32(value+4,table);
    ref.hle(number,[](Ee& e){e.set_v0(e.r32(e.g32(4)));},"Integer argument");
    ref.hle(0x128470,[](Ee& e){e.w32(e.g32(4),e.r32(e.g32(5)));e.set_v0(e.g32(4));},"Cast MCarGarage");
    for(u32 fn:{0x128418,0x2931c8,0x29cef0,0x4fa710})
        ref.hle(fn,[](Ee& e){e.set_v0(0);},"Script lifetime and output");
    bool curves=false;
    ref.hle(0x2951d0,[&](Ee& e){
        if(e.g32(5)!=(curves?6:23))throw FormatError("Unexpected Garage result size");
        e.w32(e.g32(4),0);
    },"Create script array");
    std::array<int,23> actual{};
    unsigned item=0;
    ref.hle(0x295260,[&](Ee& e){
        item=e.g32(5);
        if(item>=actual.size())throw FormatError("Invalid gear range slot");
        e.set_v0(array+4*item);
    },"Array index");
    ref.hle(0x29ea18,[&](Ee& e){
        actual.at(item)=int(e.g32(5));
        e.w32(e.g32(4),0);
    },"Return integer");
    const auto range=[&](const E& eq,bool automatic) {
        ref.w32(value,automatic);
        actual.fill(-1);
        ref.call(0x133670,{Arg::ptr(result),Arg::ptr(self),Arg::integer(1),Arg::ptr(argument)});
        const auto expected=tt::garage_gear_range(db,eq);
        // 2F8F28 only writes through the last forward gear. A seventh
        // pair beyond the end of a six-speed has no defined value.
        for(int i=0;i<=8+2*expected[4];++i)
            check.difference("gear limits",check.step,i,expected.at(i),actual.at(i));
        return expected;
    };
    constexpr u32 graph=0x84000;
    unsigned plots=0,points=0,auto_words=0;
    unsigned allocated=0;
    ref.hle(0x4a45f8,[&](Ee& e){
        if(e.g32(4)==0x1868)e.set_v0(0x90000);
        else if(e.g32(4)==0x804 && allocated<2)e.set_v0(graph+0x1000*allocated++);
        else throw FormatError("Unexpected graph allocation");
    },"Graph buffer");
    ref.hle(0x4a45d0,[](Ee& e){
        if(e.g32(4) && e.g32(4)!=0x90000)throw FormatError("Unexpected graph release");
    },"Status buffer");
    ref.hle(0x1b3dd8,[](Ee& e){e.w32(e.g32(4),0);},"Graph result");
    ref.hle(0x1b3ae8,[](Ee&){},"Release graph");
    const auto chart=[&](const E& eq,bool automatic) {
        // Settings refreshes the current bike first. Otherwise this
        // call uses the last bike loaded in the captured race.
        ref.call(0x132288,{Arg::ptr(car)});
        check.difference("chart radius",check.step,0x10,
                         tt::garage_radius(tt::bike_spec(db,eq)).bits,ref.r32(0x583150));
        allocated=0;
        ref.w32(graph,0);
        ref.w32(value,automatic);
        ref.call(0x1329d0,{Arg::ptr(result),Arg::ptr(self),Arg::integer(1),Arg::ptr(argument)});
        const auto native=tt::gear_plot(db,eq,automatic);
        ++plots;
        check.difference("gear graph count",check.step,0,native.size(),ref.r32(graph));
        for(size_t i=0;i<native.size();++i) {
            ++points;
            for(u32 j=0;j<2;++j) {
                u32 offset=4+8*i+4*j;
                check.difference(automatic?"auto chart":"manual chart",check.step,offset,
                                 native[i][j].bits,ref.r32(graph+offset));
            }
        }
    };
    unsigned samples=0,withheld=0;
    using gt3r::ee::F;
    std::array<u32,4> peaks{};
    ref.hle(0x29b380,[&](Ee& e){
        peaks.at(item-2)=e.fpr[12];
        e.w32(e.g32(4),0);
    },"Float result");
    ref.hle(0x299ab0,[](Ee&){},"Release float");
    ref.w32(table+0x74,number+8);
    ref.hle(number+8,[](Ee& e){e.fpr[0]=e.r32(e.g32(4));},"Float argument");
    const auto engine=[&](const E& eq,int sheet) {
        // All normal settings calls use the bike's peaks. Also exercise
        // fixed scales both below and above the current bike's output.
        curves=true;
        allocated=0;
        peaks={};
        ref.w32(value,0);
        for(int i:{1,2}) {
            const auto p=value+16*i;
            ref.w32(argument+4*i,p);
            ref.w32(p,F(i==1?80:5).bits);
            ref.w32(p+4,table);
        }
        int argc=sheet==0?0:sheet==1?1:3;
        ref.call(0x132bf0,{Arg::ptr(result),Arg::ptr(self),Arg::integer(argc),Arg::ptr(argument)});
        curves=false;
        const auto native=tt::engine_plot(db,eq,!argc,argc==3?80:1000,argc==3?5:200);
        check.difference("curves",sheet,0,native.points.empty()?0:2,allocated);
        if(!allocated) {
            ++withheld;
            return;
        }
        const std::array<F,4> vals{native.power,native.torque,F(float(native.start_rpm)),F(float(native.limit))};
        for(size_t i=0;i<4;++i)check.difference("engine figures",sheet,i,vals[i].bits,peaks[i]);
        for(u32 series=0;series<2;++series) {
            const auto points=graph+series*0x1000;
            check.difference("engine points",sheet,series,native.points.size(),ref.r32(points));
            for(unsigned i=0;i<native.points.size();++i) {
                const auto p=native.points[i];
                check.difference("engine x",sheet,i,p.x.bits,ref.r32(points+4+8*i));
                check.difference(series?"torque":"power",sheet,i,(series?p.torque:p.power).bits,ref.r32(points+8+8*i));
                ++samples;
            }
        }
    };
    const auto adjust=[&](int offset,int setting) {
        const auto setter=[&]() -> u32 {
            switch(offset) {
            case tt::SpringLevelFront:return 0x405e28;
            case tt::SpringLevelRear:return 0x405e50;
            case tt::PreloadFront:return 0x405e78;
            case tt::PreloadRear:return 0x405ea0;
            case E::Dampers:return 0x405a80;
            case E::Dampers+2:return 0x405b18;
            case E::Dampers+4:return 0x405bb0;
            case E::Dampers+6:return 0x405c48;
            case E::BrakeFront:return 0x4058a8;
            case E::BrakeRear:return 0x4058d0;
            case tt::Roller:return 0x405858;
            case E::GearSlider:return 0x405808;
            default:throw FormatError("Unknown TT slider");
            }
        }();
        ref.call(setter,{Arg::ptr(record),Arg::integer(setting)});
        if(offset>=E::Dampers && offset<E::Dampers+8)
            ref.call(setter+0x28,{Arg::ptr(record),Arg::integer(setting)});
    };
    unsigned changes=0,autos=0,ranges=0,parts=0,bytes=0,finals=0;
    const auto bikes=db.cars();
    for(const auto& bike:bikes) {
        ref.call(0x405020,{Arg::ptr(record)});
        if(!ref.call(0x408750,{Arg::ptr(record),Arg::integer(bike.id)}).v0.lo)
            throw FormatError("Could not create Garage record");
        // Finish the new-bike handoff before measuring power. 408750
        // alone leaves the factory running-in distance at -300 km.
        ref.call(0x2e4610,{Arg::ptr(record+0x4e8),Arg::integer(0)});
        ref.call(0x408888,{Arg::ptr(record)});
        ref.call(0x4060e8,{Arg::ptr(record),Arg::integer(-1)});
        E stock=tt::stock_bike(db,bike.label);
        stock.set_b(0x166,events.bikes.at(bike.label).no_wear);
        const auto row=db::part_row(db,stock.part(E::Gear));
        ref.write_bytes(car+0x3c,row);
        const auto file=db.car_file(stock.part(E::Car));
        if(!file || file->size()<8)throw FormatError("No TT parts list");
        std::array<tt::tour::Tune,3> saved{};
        for(int sheet=0;sheet<3;++sheet) {
            ++check.step;
            ref.w32(record+0x4d8,sheet);
            E eq=stock;
            const auto limits=range(eq,false);
            ++ranges;
            if(!sheet) {
                chart(eq,false);
                engine(eq,sheet);
                continue;
            }
            // Fit an exhaust and a pair of tires, then change every
            // available adjustment at once. Leave sheet A untouched.
            for(int type:{20,25,26}) {
                const auto slot=type==20?E::Muffler:type==25?E::FrontTire:E::RearTire;
                auto id=eq.part(slot);
                for(size_t i=8;i+16<=file->size();i+=16) {
                    const auto choice=gt3r::read_le<gt3r::u64>(*file,i);
                    if(int(choice>>32)!=type || choice==eq.part(slot))continue;
                    id=choice;
                    if(sheet==1)break;
                }
                if(id==eq.part(slot))continue;
                ref.call(0x4082e8,{Arg::ptr(record),Arg::integer(id),Arg::ptr(car+0x30),Arg::integer(0)});
                eq.set_part(slot,id);
                ++parts;
            }
            for(const auto& a:tt::tour::adjustments(db,eq)) {
                int level=sheet==1?a.high:a.low;
                adjust(a.offset,level);
                eq.set_b(a.offset,level);
                if(a.pair)eq.set_b(a.offset+1,level);
                ++changes;
            }
            if(row[0x25]) {
                const auto final=[&](int n) {
                    ref.call(0x4057e0,{Arg::ptr(record),Arg::integer(n)});
                    eq.set_h(E::FinalDrive,n);
                };
                if(limits[0]>0 && limits[0]<limits[1])final(limits[sheet-1]);
                ref.call(0x134408,{Arg::ptr(result),Arg::ptr(self)});
                tt::garage_auto(db,eq);
                ++autos;
                const auto at=record+8+sheet*0x190;
                for(int i=0;i<=limits[4];++i) {
                    const auto offset=E::GearRatios+2*i;
                    check.difference("Auto gear",sheet,offset,eq.h(offset),ref.r16(at+offset));
                    ++auto_words;
                }
                const auto bounds=range(eq,true);
                ++ranges;
                if(limits[0]>0 && limits[0]<limits[1]) {
                    final(limits[2-sheet]);
                    ++finals;
                    if(range(eq,false)!=bounds)throw FormatError("Final edit moved Auto bounds");
                    ++ranges;
                }
                for(int i=1;i<=bounds[4];++i) {
                    const int ratio=bounds[7+2*i+((i+sheet)%2)];
                    ref.call(0x4057b0,{Arg::ptr(record),Arg::integer(i),Arg::integer(ratio)});
                    eq.set_h(E::GearRatios+2*i,ratio);
                }
            }
            chart(eq,false);
            if(row[0x25])chart(eq,true);
            engine(eq,sheet);
            saved[sheet]=tt::tour::changes(db,stock,eq);
        }
        for(int sheet:{2,0,1}) {
            ref.w32(record+0x4d8,sheet);
            ref.call(0x10b128,{Arg::ptr(manager)});
            const E eq=tt::tour::apply(db,stock,saved[sheet]);
            for(unsigned i=0;i<eq.bytes.size();++i) {
                if(i>=E::GearRatios+2*(1+row[0x24]) && i<E::FinalDrive)continue;
                check.difference("mixed setup",sheet,i,eq.b(i),ref.r8(player+i));
                ++bytes;
            }
        }
    }
    std::cout<<"bikes="<<bikes.size()<<" sheets="<<check.step<<" parts="<<parts
             <<" changes="<<changes<<" auto="<<autos<<" limits="<<ranges<<" finals="<<finals
             <<" words="<<auto_words<<" charts="<<plots<<" points="<<points
             <<" samples="<<samples<<" withheld="<<withheld
             <<" bytes="<<bytes<<" differences="<<check.failed.size()<<'\n';
    return check.failed.empty()?0:1;
}
} // namespace ttcheck

