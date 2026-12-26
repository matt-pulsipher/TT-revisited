#include "tt_demo.h"
#include "tt_recording.h"
#include "tt/riding_form.h"
#include "tt/tuning.h"
#include "tt/race_session.h"

#include <algorithm>
#include <string_view>

namespace tt {
namespace {
using namespace gt3r;
using game::Mode;
using game::RideLog;
using std::string;

// A copied best has T-1 decoded frames. TT holds the final frame
// for the T-th tick. Find the one interval in the full visit supplying
// all of those frames. Linear matching bounds the work on held pads.
RideLog::Lap own_lap(ByteSpan ram,u32 start,std::span<const recording::PadRecord> visit) {
    const auto lap=recording::play_buffer(ram.subspan(start+0x4994,0xb664));
    const u32 time=rd32(ram,start+0x10);
    if(!time || time>=timing::no_time || lap.empty() || lap.size()+1>=visit.size())
        throw FormatError("Incomplete best run in this replay");
    std::vector<size_t> prefix(lap.size());
    const auto advance=[&](size_t matched,const recording::PadRecord& pad) {
        while(matched && pad!=lap[matched])matched=prefix[matched-1];
        return matched+(pad==lap[matched]);
    };
    for(size_t i=1;i<lap.size();++i)prefix[i]=advance(prefix[i-1],lap[i]);
    size_t first=0,matched=0;
    for(size_t i=1;i+1<visit.size();++i) {
        matched=advance(matched,visit[i]);
        if(matched<lap.size())continue;
        if(first)throw FormatError("Ambiguous best run in this replay");
        first=i+1-lap.size();
        matched=prefix[matched-1];
    }
    if(!first)throw FormatError("This ghost came from a different ride. Use Replay Theater");
    return {first,first+lap.size()+1,time};
}

// 10A1B8. This is the name of the running title request, not a
// caller-provided filename. Limit it to the fifteen US program slots.
void check_title_slot(ByteSpan ram) {
    const auto user=rd32(ram,0x5857dc);
    if(user<0x100000 || user>ram.size()-0x2b20)throw FormatError("Missing US title state");
    const auto d=user+0x2b10;
    string name(reinterpret_cast<const char*>(ram.data()+d+4),8);
    if(rd32(ram,d)!=3 || !name.starts_with("Rdemo0") || name>"Rdemo014" || ram[d+12] ||
       name[6]<'0' || name[6]>'1' || name[7]<'0' || name[7]>'9')
        throw FormatError("Expected an active US title recording");
}

// 10E488 and 111458 both run the SinglePlayer conductor. Its table
// identifies neither the race project nor a qualifying grid. Follow
// the manager back to the owning project, just as 2CE458 does.
u32 project_table(ByteSpan ram,u32 manager) {
    const u32 project=rd32(ram,manager+0x84);
    if(project<0x100000 || (project&3) || project>ram.size()-0x70 || rd32(ram,project+0x6c)!=manager)
        throw FormatError("Missing running replay project");
    return rd32(ram,project+0x64);
}

// 10B128 copies the active garage sheet into entry zero. Take the
// settings from the recording even if the profile now rides another bike.
tour::Tune recorded_tune(ByteSpan entry,gt4r::db::SpecDb& db,const string& label) {
    gt4r::sim::Equipment eq;
    std::copy_n(entry.begin()+0xfd8,eq.bytes.size(),eq.bytes.begin());
    const auto stock=stock_bike(db,label);
    const auto tune=tour::changes(db,stock,eq);
    if(bike_spec(db,tour::apply(db,stock,tune)).bytes!=bike_spec(db,eq).bytes)
        throw FormatError("Cannot reproduce the recorded garage setup");
    return tune;
}

// 10D398 (Single Race) and 10E1D0 (Time Trial) apply the same
// three sliders to a stock machine. The second compound only has
// a separate source when the race actually has opponents.
tour::ArcadeTune quick_tune(ByteSpan entry,gt4r::db::SpecDb& db,const string& label,int other) {
    using E=gt4r::sim::Equipment;
    const auto stock=stock_bike(db,label);
    const auto sheet=entry.subspan(0xfd8);
    tour::ArcadeTune a{sheet[0x160],sheet[0x161],other};
    a.power=int(sheet[E::PowerPct])-100;
    a.weight=int(sheet[E::WeightPct])-100;
    if(sheet[E::GearSlider]!=stock.bytes[E::GearSlider])a.speed=sheet[E::GearSlider];
    if(!a.valid_levels())throw FormatError("Invalid Arcade tuning");
    return a;
}

// At 109F50 and 10A930 the US game has already loaded its recording.
// 37BDA8 gives RaceReplayInformation a vtable at +134 and stores the
// replay pointer at +138. Follow the active call, since older rides and
// menu rows can remain in memory after a different playback starts.
bool has_replay_header(ByteSpan ram,u32 m,bool theater) {
    const u32 race=rd32(ram,m+0x84);
    if(race<0x100000 || race>ram.size()-0x70 || rd32(ram,race+0x6c)!=m)
        throw FormatError("Missing running replay project");
    // 2CE458 saves s1, s2, s3 and ra in a 30h frame. In the title
    // caller s2 is the recording and s3 the manager. Theater keeps
    // the manager in s2 and the recording at the caller's sp.
    const u32 ret=theater?0x10ad00:0x10a12c;
    u32 header=0;
    for(size_t sp=ram.size()-0x10000;sp+0x1c0<=ram.size();sp+=16) {
        if(rd32(ram,sp+0x28)!=ret || rd32(ram,sp+8)!=race ||
           rd32(ram,sp+(theater?0x10:0x18))!=m)continue;
        const auto info=sp+0x30+(theater?0x50:0);
        const auto ptr=rd32(ram,info+0x138);
        if(header || rd32(ram,info+0x134)!=0x5d41f0 ||
           ptr!=rd32(ram,sp+(theater?0x30:0x10)) || ptr<0x100000 ||
           ptr>ram.size()-0x1a24 || (ptr&3))
            throw FormatError("Invalid active replay information");
        header=ptr;
    }
    // An instant replay still has the preceding session's lap tables.
    // There is no loaded replay object in that case. Theater registers
    // its buffer at 7641C0+1C (199FD8 and 10A9E4).
    if(theater && !header && !rd32(ram,0x7641dc))return false;
    if(!header || (theater && header!=rd32(ram,0x7641dc)) ||
       rd32(ram,header+4)!=0x4e315454 || rd32(ram,header+8)!=0x10000 ||
       rd32(ram,header+0x50)!=rd32(ram,m) ||
       rd64(ram,header+0xb0)!=rd64(ram,m+0x68) ||
       rd64(ram,header+0xb8)!=rd64(ram,m+0x78))
        throw FormatError("Wrong recording for this race");
    const auto total=rd32(ram,header+0xc0),best=rd32(ram,header+0xc4);
    if(!total && best==0xffffffff)return true;
    if(!best || best>total || total>=timing::no_time)
        throw FormatError("Invalid recorded times");
    return true;
}

// 115270 publishes Quick work at 579774. 114738 saves the School
// caller at sp+18, and its call to 10B458 saves the work pointer at
// sp-18. Quick can be playing the guide OR the previous attempt.
// 1143DC loads the guide before clearing canReplay on return, so the
// foreground caller takes precedence over this still-set flag.
PlaybackSource school_source(ByteSpan ram,u32 m) {
    using enum PlaybackSource;
    if(rd32(ram,m+0xf0))throw FormatError("Unexpected School title state");
    const auto project=rd32(ram,m+0x84),work=rd32(ram,0x579774);
    const bool quick=rd32(ram,m+0xdc)!=0;
    if(project<0x100000 || project>ram.size()-0x70 || rd32(ram,project+0x6c)!=m)
        throw FormatError("Missing School replay project");
    for(size_t sp=ram.size()-0x10000;sp+0x30<=ram.size();sp+=16) {
        if(rd32(ram,sp+8)!=project || rd32(ram,sp+0x10)!=m)continue;
        const auto ret=rd32(ram,sp+0x28);
        if(!quick && ret==0x10ad00 && rd32(ram,0x7641dc))return Personal;
        if(work<0x100000 || work>ram.size()-0x4fc || (work&3))continue;
        if(quick) {
            if(rd32(ram,sp+0x18)!=0x1141b8 || rd32(ram,sp-0x10)!=0x1147a8 ||
               rd32(ram,sp-0x18)!=work)continue;
            const auto can_replay=rd32(ram,work+0x470);
            if(can_replay<=1)return can_replay?Personal:Demonstration;
        } else if(rd32(ram,sp+0x18)==work) {
            if(ret==0x11440c)return Demonstration;
            if(ret==0x1143d0)return Personal;
        }
    }
    throw FormatError("Expected a School replay in Quick, full screen or Replay Theater");
}

tour::Gear outfit(ByteSpan entry,const tour::Events& book) {
    // 10C6F8 / 4129C8 leave the six equipment IDs immediately before
    // the set ID and riding form. Apply the same part order as MRider.
    tour::Gear gear;
    auto part=[&](unsigned i) {
        const u32 id=rd32(entry,0x11b4+4*i);
        if(!id || id==0xffffffff)return string{};
        const auto item=book.equipment_ids.find(id);
        if(item==book.equipment_ids.end() || book.gear.at(item->second).kind!=int(i+1))
            throw FormatError("Unknown recorded riding gear");
        return item->second;
    };
    gear.helmet=part(0);
    auto suit=part(1);
    if(suit.empty())suit=part(2);
    if(!suit.empty())gear.suit=suit;
    gear.pants=part(3);
    gear.gloves=part(4);
    gear.boots=part(5);
    gear.form=riding_form(entry);
    gear.height=entry[0x11f0];
    if(gear.height<160 || gear.height>190)throw FormatError("Invalid recorded height");
    return gear;
}
} // namespace

RideLog comparison_playback(ByteSpan ram,Race race,gt4r::db::SpecDb& db,
                            const tour::Events& book,PlaybackSource source) {
    if(book.release.region!="us")throw FormatError("Playback checks require the US disc");
    const auto input=checked_playback(ram,race).frames;
    const auto second=race.table==Race::battle?checked_playback(ram,race,1).frames:std::vector<recording::PadRecord>{};
    if(!race.count || race.count>4 || ram[race.conductor+0x20a24]!=2)
        throw FormatError("Expected a running TT replay");
    const auto m=rd32(ram,race.conductor);
    if(m<0x100000 || m>ram.size()-0x96c)throw FormatError("Missing race manager");
    const auto id=rd32(ram,m+0x68),track=rd32(ram,m+0x78);
    const bool personal=source==PlaybackSource::Personal;
    // 109F50/109D60 and 31D128. Only title playback sets the
    // title-camera flag. M+DC distinguishes the Quick background.
    const bool school_ghost=race.table==0x5d6548 && race.count==2;
    const bool solo=race.table==Race::free_run && race.count==1;
    if(race.table==0x5d6548) {
        if(school_source(ram,m)!=source)
            throw FormatError(personal?"Expected a personal School replay":"This is your School ride, not a demonstration");
    } else if(personal && (rd32(ram,m+0xf0) || rd32(ram,m+0xdc)))
        throw FormatError("Expected a full-screen personal replay");
    // 2E8A48 / 2FDBA8 restore a rolling player's bike at the line.
    // A full visit starts on the course and reconstructs that state
    // from the approach. No recorded times may exist to catch a mixup.
    if(personal && race.table==Race::free_run && rd32(ram,race.controller(ram,true)+0xd8))
        throw FormatError("Expected a full visit for playback comparison");
    u32 best_start=0;
    race=race.recording_field(ram,&best_start);
    // 10A458 calls the Battle project twice, live and replay. Both
    // controllers start together and include the same countdown.
    if(race.table==Race::battle) {
        if(!personal || race.count!=2 || id!=book.time_trial.id || project_table(ram,m)!=0x5ccfe0)
            throw FormatError("Unexpected 2P Battle project");
        if(second.size()!=input.size())throw FormatError("Unequal 2P Battle recording lengths");
    } else if(!second.empty())throw FormatError("Unexpected second recording");
    RideLog log;
    auto& p=log.plan;
    const auto course=std::find_if(book.course_ids.begin(),book.course_ids.end(),
        [&](const auto& kv){return kv.second==track;});
    if(course==book.course_ids.end())throw FormatError("Unknown TT course");
    p.track=course->first;
    p.laps=int(rd32(ram,m));
    p.opponents=int(race.count)-1;
    const auto cars=db.cars();
    for(unsigned i=0;i<race.count;++i) {
        const auto entry=ram.subspan(race.entry(ram,i),0x4844);
        const auto car=rd32(entry,0xfd8);
        auto bike=std::find_if(cars.begin(),cars.end(),[&](const auto& row){return row.id==car;});
        if(bike==cars.end())throw FormatError("Unknown recorded bike");
        p.plates[i]=int8_t(entry[0x1141]);
        if(i) {
            if(p.split()) {
                p.second=bike->model;
                p.second_paint=entry[0xff0];
                p.manual2=entry[0x1170]!=0;
                p.steering_type[1]=entry[0x1171];
                if(entry[0x1174])p.active_steering|=2;
                p.separate2=entry[0x1176]==1;
                p.auto_tuck2=entry[0x1176]==0;
                p.arcade.other=entry[0x1138];
            } else {
                p.grid.push_back(bike->model);
                p.paints[i-1]=entry[0xff0];
            }
            p.rider_gear[i-1]=outfit(entry,book);
        } else {
            p.model=bike->model;
            p.paint=entry[0xff0];
            p.gear=outfit(entry,book);
            p.manual=entry[0x1170]!=0;
            p.steering_type[0]=entry[0x1171];
            p.active_steering=entry[0x1174]!=0;
            p.separate=entry[0x1176]==1;
            p.auto_tuck=entry[0x1176]==0;
            p.strict_judgment=entry[0x117e]!=0;
            if(race.table==0x5d6548) {
                p.mode=Mode::License;
                p.school_ghost_slot=school_ghost;
                p.signs=entry[0x1178];
                for(const auto& key:book.licenses)if(book.event(key).data.id==id)p.event=key;
                if(p.event.empty() || race.count!=1 || book.event(p.event).grid.at(0).car!=bike->label)
                    throw FormatError("Unknown US lesson or wrong bike");
            } else if(race.table==Race::battle) {
                p.mode=Mode::Battle;
                p.standing=true;
                p.tire_damage=int(rd32(ram,m+0x14));
                p.handicap=int32_t(rd32(ram,m+0x18));
                p.boost=int(rd32(ram,m+0x1c));
                p.arcade.front=entry[0x1138];
                p.arcade.rear=entry[0x1139];
            } else if(race.table==Race::challenge) {
                // 114C34 plays the live ride. 114C48 registers the same
                // recording for MODE_SAVE_FULL_REPLAY. 114E10 only runs
                // an unrecorded background behind the Challenge menu.
                if(!personal)throw FormatError("Challenge is a personal replay");
                for(const auto& key:book.challenges)if(book.event(key).data.id==id)p.event=key;
                if(p.event.empty())throw FormatError("Unknown recorded Challenge");
                p.mode=Mode::Challenge;
            } else {
                if(!personal) {
                    if(rd32(ram,m+0xf0)!=1)throw FormatError("Expected title playback");
                    check_title_slot(ram);
                }
                if(personal && race.table==0x5c92a0 && id==book.photo_drive.id) {
                    // 113348 loads photo_drive even though the course
                    // picker called it freerun. This project has no ghost.
                    if(race.count!=1 || project_table(ram,m)!=0x5d2098)
                        throw FormatError("Unexpected Photo Ride project");
                    p.mode=Mode::Free;
                    p.photo=true;
                    p.tune=recorded_tune(entry,db,bike->label);
                } else if(race.table==0x5c92a0) {
                    for(const auto& series:book.series)for(const auto& key:series.rounds)
                        if(book.event(key).data.id==id)p.event=key;
                    if(!p.event.empty()) {
                        p.mode=Mode::Championship;
                        if(personal) {
                            const auto project=project_table(ram,m);
                            // 349C20 RaceChampionship, 36EB10 RaceGTmode.
                            if(project!=0x5cf078 && project!=0x5d2098)
                                throw FormatError("Unexpected TT Mode replay project");
                            p.championship=project==0x5cf078;
                            p.tune=recorded_tune(entry,db,bike->label);
                        }
                    } else {
                        const auto* row=book.arcade(bike->label);
                        if(!row || row->data.id!=id || race.count<2)
                            throw FormatError("Unknown Arcade recording");
                        p.mode=race.count==2?Mode::Duel:Mode::Single;
                        p.arcade_penalty=int(rd32(ram,m+4));
                        p.tire_damage=int(rd32(ram,m+8));
                        const int other=ram[race.entry(ram,1)+0x1138];
                        p.arcade=personal?quick_tune(entry,db,bike->label,other):
                                          tour::ArcadeTune{entry[0x1138],entry[0x1139],other};
                    }
                } else if(race.table==0x5d61b8) {
                    // 110E2C creates Free Race. 111904 creates the
                    // same class for qualifying on the scheduled round.
                    if(project_table(ram,m)!=0x5d15a8)
                        throw FormatError("Unexpected practice replay project");
                    if(id!=book.event("tt_arc_sample_2").data.id) {
                        if(personal)for(const auto& series:book.series)for(const auto& key:series.rounds)
                            if(book.event(key).data.id==id)p.qualifying_pool=key;
                        if(p.qualifying_pool.empty())throw FormatError("Unknown qualifying round");
                    } else if(race.count!=2)throw FormatError("Unexpected Free Race field");
                    p.mode=Mode::Practice;
                    if(personal)p.tune=recorded_tune(entry,db,bike->label);
                } else if(race.table==Race::free_run && race.count==1) {
                    // Both 10D5B0 and 10FF90 construct 36D500. The
                    // retained event ID determines who supplied the bike.
                    if(project_table(ram,m)!=0x5d1ab0)throw FormatError("Unexpected timed replay project");
                    p.solo_recording=solo;
                    if(id==book.free_run.id) {
                        p.mode=Mode::Free;
                        if(personal)p.tune=recorded_tune(entry,db,bike->label);
                    } else if(personal && id==book.time_trial.id) {
                        p.mode=Mode::TimeTrial;
                        p.arcade=quick_tune(entry,db,bike->label,entry[0x1138]);
                    } else throw FormatError("Unknown timed replay");
                } else throw FormatError("Unsupported TT replay conductor");
            }
        }
        if(p.mode==Mode::Challenge) {
            // 388088 uses the event rows in order. The two opponents in
            // a three-bike Challenge can have different tires.
            const auto& event=book.event(p.event);
            if(event.grid.empty() || race.count!=unsigned(event.data.grid) ||
               event.grid[std::min<size_t>(i,event.grid.size()-1)].car!=bike->label)
                throw FormatError("Wrong recorded Challenge field");
        } else if(p.mode==Mode::Championship || !p.qualifying_pool.empty()) {
            const auto& event=book.event(p.qualifying_pool.empty()?p.event:p.qualifying_pool);
            if(race.count!=unsigned(event.data.grid) || p.track!=event.data.course ||
               (i && std::none_of(event.grid.begin(),event.grid.end(),[&](const auto& row){
                   return row.car==bike->label;
               })))throw FormatError("Wrong recorded Race Events field");
        } else if(personal && i && (p.quick_tune() || p.split()) &&
                  (entry[0x1138]!=p.arcade.other || entry[0x1139]!=p.arcade.other))
            throw FormatError("Different Arcade grid compounds");
        const auto place=rd16(entry,0x117c);
        if(p.championship) {
            if(place>=race.count || std::find(p.places.begin(),p.places.end(),place)!=p.places.end())
                throw FormatError("Invalid recorded championship grid");
            p.places.push_back(place);
        } else if(place!=(p.split()?i:i?i-1:race.count-1))throw FormatError("Unexpected playback grid");
    }
    // The host file header requires a positive lap display value.
    // Free Run and Practice have no lap limit (RaceProjects::build_ride).
    if(p.timed() && !p.laps)p.laps=1;
    const auto seconds=rd32(ram,m+0xb8);
    if(seconds>10 || (seconds!=0)!=p.rules(book).standing)
        throw FormatError("Unexpected playback countdown");
    const bool instant=(personal || p.mode!=Mode::License) && !has_replay_header(ram,m,personal);
    const size_t hold=tt::race::start_hold_ticks(60*seconds);
    if(input.size()<=hold)throw FormatError("No frames after release");
    for(size_t i=0;i<input.size();++i) {
        RideLog::Step step;
        step.ports[0]=motion::PadFrame::from_bytes(input[i].bytes.data());
        if(p.split())step.ports[1]=motion::PadFrame::from_bytes(second[i].bytes.data());
        (i<hold?log.countdown:log.steps).push_back(step);
    }
    // Replay the portable file, including its validated equipment and
    // control fields. Verify no packet data were lost in the conversion.
    const auto data=log.file(book,false).encode();
    log=RideLog::decode(book,data);
    if(log.countdown.size()!=hold || log.steps.size()!=input.size()-hold)
        throw FormatError("Recording length changed");
    for(size_t i=0;i<input.size();++i) {
        const auto& step=i<hold?log.countdown[i]:log.steps[i-hold];
        for(unsigned slot=0;slot<(p.split()?2u:1u);++slot) {
            recording::PadRecord restored{};
            step.ports[slot].to_bytes(restored.bytes.data());
            if(restored!=(slot?second:input)[i])
                throw FormatError("Recording packet changed at "+std::to_string(i+1));
        }
    }
    if(best_start) {
        if(!personal || hold || !log.plan.allows_lap_ghost() || log.plan.solo_recording)
            throw FormatError("Unexpected best run in this replay");
        RideLog::GhostStart ghost{own_lap(ram,best_start,input)};
        const auto bike=ram.subspan(best_start+0x158,0x90c);
        for(size_t i=0;i<ghost.wheels.size();++i)ghost.wheels[i]=rd32(bike,ghost.offsets[i]);
        if(!ghost.valid())throw FormatError("Invalid wheel motion in the saved best run");
        log.replay_ghost=ghost;
    }
    if(instant) {
        auto add_record=[&](u32 at) {
            auto& lap=log.lap_records.emplace_back();
            for(size_t j=0;j<lap.elapsed.size();++j)lap.elapsed[j]=rd32(ram,at+j*4);
            lap.total=rd32(ram,at+64);
            if(lap.total>timing::no_time || std::any_of(lap.elapsed.begin(),lap.elapsed.end(),
               [](auto ms){return ms>timing::no_time;}))throw FormatError("Invalid instant replay times");
        };
        add_record(m+0x928);
        for(unsigned i=0;i<race.count;++i)add_record(race.entry(ram,i)+0x1220);
    }
    return log;
}
} // namespace tt
