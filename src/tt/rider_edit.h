#pragma once
#include "tt/tuning.h"
#include <functional>

namespace tt::tour {

// Each control describes one value on the current equipment sheet.
// Changing it yields the replacement Tune for this sheet alone.
struct SheetControl {
    enum class Unit { Level, Speed, Ratio, Part };
    std::string name;
    Unit unit;
    int value, low, high;
    std::function<Tune(int)> edit;
    std::vector<std::string> labels;
    Tune change(int next)const;
};
std::vector<SheetControl> sheet_controls(gt4r::db::SpecDb&,const std::string& label,const Tune&);

// One TT Mode presentation can include several rows of PresentData.
// A Challenge needs the winning color. Regular prizes use the disc rule.
struct PrizeOffer {
    std::string key, bike;
    int school=0;
    bool challenge=false, gear=false, ending=false, waiting=false;
    std::vector<int> rows;
};

// A detached working copy. The running game and the active rider marker
// never supply state to this document. Only Save publishes its changes.
class RiderEdit {
    Saves& library;
    std::string file, original, baseline;
    const Events& events() const {return library.book;}
    void result(const std::string& key,int place,int medal);
public:
    enum class Source { Slot, Backup, Import };
    Progress rider;
    explicit RiderEdit(Saves&,const std::string& name={},Source source=Source::Slot);
    RiderEdit(Saves&,Progress imported);
    const std::string& slot()const{return file;}
    bool changed()const{return rider.encode()!=baseline;}
    // Return the name of the exact pre-edit backup when replacing a slot.
    std::string save(bool copy=false);

    // Result edits never count attempts, advance a cup or deliver a bike.
    // Reopening a prize for TT Mode is an independent action.
    void lesson(const std::string& key,int medal);
    void promote(int medal,int level=0,bool open_only=false);
    void open_school(bool collect_gear);
    void license_time(const std::string& key,u32 ms);
    void race(const std::string& key,int place);
    std::vector<PrizeOffer> prizes() const;
    void offer(const std::string& key,int paint=-1);
    void remove_time(const std::string& course,size_t index);
    void arcade(const std::string& label,bool available);
    void grant(const std::string& label,int paint);
    void fill_garage();
    bool favorite(const std::string& label)const;
    void favorite(const std::string& label,bool enabled);
    void select(const std::string& label,int paint);
    void remove(const std::string& label,int paint);
    bool wearing(const std::string& model)const;
    void clothing(const std::string& model,bool owned);
    void kit();
    void height(int cm);
};
} // namespace tt::tour

