#pragma once

#include "base/config.h"
#include "gt4r/formats/db/specdb.h"
#include <string>
#include <string_view>

namespace tt {

// These codes have distinct uses on the disc. In particular, Europe has
// uk license and sound paths, EU scripts, and five sets of language files.
struct Release {
    std::string serial, version, video, key, card, name, region, zone, language;

    std::string branch() const { return "TT_" + zone; }
    std::string database() const { return "specdb/" + branch() + "2630/"; }
    std::string movies() const { return video == "PAL" ? "tt_pal" : "tt"; }

    bool supports(std::string_view code) const {
        return code == language || (zone == "EU" && (code == "FR" || code == "DE" || code == "ES" || code == "IT"));
    }
};

inline const Release releases[] = {
    {"SCUS_975.02", "1.00", "NTSC", "SCUS-97502", "BASCUS-97502", "United States", "us", "US", "US"},
    {"SCES_533.72", "1.00", "PAL",  "SCES-53372", "BESCES-53372", "Europe",        "uk", "EU", "GB"},
    {"SCPS_151.05", "1.02", "NTSC", "SCPS-15105", "BISCPS-15105", "Japan",         "jp", "JP", "JP"},
};

inline const Release& identify(const gt3r::IniDocument& cnf) {
    for (const auto& disc : releases)
        if (cnf.get("", "BOOT2") == "cdrom0:\\" + disc.serial + ";1" &&
            cnf.get("", "VER") == disc.version && cnf.get("", "VMODE") == disc.video)
            return disc;
    throw gt3r::FormatError("Expected Tourist Trophy US or Europe v1.00, or Japan v1.02");
}

inline const Release* release_for_product(std::string_view product) {
    for (const auto& disc : releases)
        if (product == disc.key) return &disc;
    return nullptr;
}

inline const Release& release_for_database(const gt4r::db::SpecDb& db) {
    for (const auto& disc : releases)
        if (db.folder() == disc.database()) return disc;
    throw gt3r::FormatError("Unknown Tourist Trophy database " + db.folder());
}

inline std::string menu_language(const gt4r::db::SpecDb& db) {
    const auto& disc = release_for_database(db);
    for (const auto* code : {"GB", "FR", "DE", "ES", "IT"})
        if (disc.supports(code) && db.language() == gt4r::db::names_language(code)) return code;
    return disc.language;
}

} // namespace tt
