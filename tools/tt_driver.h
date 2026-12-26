#pragma once

#include "tt_race.h"
#include <iosfwd>
#include <map>
#include <string>

namespace tt {
int driver_cases(const char* path);
class DriverCheck {
public:
    void attach(gt3r::diff::Ee& e,Race race);
    bool report(std::ostream& out) const;
private:
    std::map<std::string,gt3r::u64> counts;
};
} // namespace tt
