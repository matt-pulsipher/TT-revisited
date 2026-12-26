#pragma once

#include "tt_race.h"
#include "tt/bike_contact.h"

#include <iosfwd>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace tt {
// Independent interpreter copy. Only shared inputs come from the same
// initial snapshot and explicitly supplied controller samples.
struct NativeMotion {
    std::map<std::string,gt3r::u64> calls;
    void attach(gt3r::diff::Ee& ee);
    void attach_hull(gt3r::diff::Ee& ee);
    void attach_timing(gt3r::diff::Ee& ee);
    void attach_driver(gt3r::diff::Ee& ee);
};
int timing_cases(const char* path);
int motion_cases(const char* path);
motion::Penalty score_hit(gt3r::diff::Ee& e,gt3r::u32 bike,bool immediate,int kind,int part,motion::F strength);
motion::Input motion_input(gt3r::diff::Ee& ee, gt3r::u32 bike);

// Save native predictions on entry and compare at the dynamic return PC.
// No observations are copied into the predicted result.
class MotionCheck {
public:
    using u32 = gt3r::u32;
    using F = motion::F;
    using Ee = gt3r::diff::Ee;
    struct Count {
        gt3r::u64 calls = 0, compared = 0, mismatches = 0;
    };
    std::map<std::string, Count> counts;
    std::map<std::string, gt3r::u64> branches;
    void attach(Ee& ee);
    void chain(Ee& ee,u32 bike);
    void finish(Ee& ee);
    bool report(std::ostream& out) const;

private:
    struct Value {
        u32 address, bits, width;
    };
    struct Prediction {
        u32 caller, frame, sp;
        std::string name;
        std::vector<Value> values;
        void put(u32 offset,F value) {values.push_back({frame+offset,value.bits,4});}
        void byte(u32 offset,int value) {values.push_back({frame+offset,u32(value)&255,1});}
        void half(u32 offset,int value) {values.push_back({frame+offset,u32(value)&65535,2});}
        void result(F value) {values.push_back({0,value.bits,0});}
    };
    std::vector<Prediction> pending;
    std::map<u32,Prediction> chains;
    std::set<u32> returns;
    void begin(Ee& ee, const char* phase);
};
} // namespace tt
