// Read-only compatibility checks against the pinned GT4 and GT3 libraries.
#include "tt/assets.h"
#include "base/file.h"
#include "base/log.h"
#include "disc/iso9660.h"
#include "formats/tex1.h"
#include "gt4r/audio/car_sound.h"
#include "gt4r/disc/archive_index.h"
#include "gt4r/disc/disc.h"
#include "gt4r/formats/course/ai_line.h"
#include "gt4r/formats/course/course_file.h"
#include "gt4r/formats/course/runway.h"
#include "gt4r/formats/db/specdb.h"
#include "gt4r/formats/model/car_model.h"
#include "gt4r/formats/model/mdls_skin.h"
#include "gt4r/formats/sound/inst_bank.h"
#include "gt4r/formats/sound/sound_index.h"
#include "gt4r/formats/sound/sqt.h"
#include "gt4r/menu/font.h"
#include "gt4r/menu/image_pack.h"
#include "gt4r/menu/kanji_font.h"
#include "gt4r/menu/model_motion.h"
#include "gt4r/menu/project.h"
#include "gt4r/menu/runtime.h"
#include "gt4r/race/driver_figure.h"
#include "gt4r/race/gadgets.h"
#include "gt4r/race/strobe.h"
#include "gt4r/script/adc.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <string>

namespace {
using namespace gt4r;
using gt3r::Volume;
using std::string;
using Counts = std::map<string, size_t>;

std::optional<Bytes> read(const Volume& volume, const string& path) {
    if (auto e = volume.find(path)) return volume.read(*e);
    return std::nullopt;
}

db::SpecDb database(const Volume& volume) {
    return db::SpecDb([&volume](const string& path) { return read(volume, path); },
                      [&volume](const string& path) { return volume.list_dir(path); });
}

void tables(const Volume& volume, Disc* gt4, Counts& out) {
    auto tt = tt::database(volume);
    std::optional<db::SpecDb> ref;
    if (gt4) ref.emplace(database(gt4->volume()));
    for (const auto& name : tt.table_names()) {
        auto t = tt.table(name);
        if (!t) throw FormatError("Missing table " + name);
        ++out["db.tables"];
        out["db.rows"] += t->size();
        if (!ref) continue;
        auto other = ref->table(name);
        if (!other) {
            ++out["compare.db.only_tt"];
            std::cerr << "TT only  " << name << '\n';
        } else if (t->row_size() == other->row_size()) {
            ++out["compare.db.same_width"];
        } else {
            ++out["compare.db.different_width"];
            std::cerr << name << " row bytes  GT4 " << other->row_size() << "  TT " << t->row_size() << '\n';
        }
    }
    for (const auto& b : tt.cars()) {
        ++out["db.bikes"];
        out["db.bikes_named"] += !b.name.empty();
        out["db.bikes_with_three_models"] += volume.find("car/lod/" + b.model) &&
            volume.find("car/menu/" + b.model) && volume.find("car/open/" + b.model);
    }
    if (const auto* ch = tt.table("CHASSIS"); ch && ch->row_size() >= 0x56) {
        for (size_t i = 0; i < ch->size(); ++i) {
            const u16 wb = rd16(ch->row_at(i), 0x54);
            out["db.chassis_shifted_wheelbase"] += wb >= 1000 && wb <= 2000;
        }
    }
    if (const auto* eq = tt.table("RIDER_EQUIPMENT" + tt.language()); eq && eq->row_size() >= 8) {
        out["db.rider_equipment"] = eq->size();
        const auto* pool = tt.strings(tt.language() + "_StrDB");
        for (size_t i = 0; i < eq->size(); ++i) {
            const string& model = pool ? pool->at(rd32(eq->row_at(i), 4)) : string{};
            out["db.rider_equipment_models"] += !model.empty() && volume.find("rider/lod/" + model) && volume.find("rider/menu/" + model);
        }
    }
    if (const auto* rs = tt.table("RIDER_SET")) out["db.rider_sets"] = rs->size();
    if (const auto* rsa = tt.table("RIDER_SET_ASSIGN")) out["db.rider_set_assigns"] = rsa->size();
    const auto names = read(volume, "rtext/TTcourse" + tt::menu_language(tt) + ".rt2");
    if (!names) throw FormatError("TT course text missing");
    const auto titles = menu::TextTable::parse(*names);
    for (const auto& c : tt.courses()) {
        ++out["db.courses"];
        out["db.course_files"] += volume.find("crs/" + c.label) != nullptr;
        out["db.course_names"] += !c.name.empty();
        const auto label = c.label.starts_with("tt_") ? c.label.substr(3) : c.label;
        for (const auto& key : {label, c.label}) {
            if (const auto* title = titles.find("CourseNameTitle", key); title && !title->empty()) {
                ++out["menu.course_titles"];
                break;
            }
        }
    }
}

void road(const string& path, const Bytes& bytes, Disc* gt4, Counts& out) {
    const auto file = course::CourseFile::parse(bytes);
    auto section = [&](int slot) { return file.section(bytes, slot); };
    const auto r = course::Runway::parse(section(course::kSlotRunway));
    ++out["roads.parsed"];
    out["roads.static_scenes"] += !course::build_course_model(bytes).meshes.empty();
    out["roads.triangles"] += r.triangles.size();
    out["roads.mot1_slots"] += gt3r::has_magic(section(52), "Mot1") && gt3r::has_magic(section(53), "Mot1");
    for (const auto& start : r.grid) {
        float y;
        ++out["roads.grid_positions"];
        out["roads.grid_near_surface"] += r.height_at(start.pos.x, start.pos.z, start.pos.y + 2.f, y)
                                           && std::abs(y - start.pos.y) < 1.f;
        out["roads.grid_over_surface"] += r.height_at(start.pos.x, start.pos.z, 1000.f, y);
    }
    if (!gt4) return;
    const string base = "crs/" + path.substr(string("crs/tt_").size());
    auto gt = read(gt4->volume(), base);
    if (!gt) {
        std::cerr << "No matching GT4 course filename  " << path << '\n';
        return;
    }
    ++out["compare.courses.by_name"];
    const auto other = course::CourseFile::parse(*gt);
    auto same = [&](int slot) {
        const auto tt = section(slot);
        return !tt.empty() && std::ranges::equal(tt, other.section(*gt, slot));
    };
    out["compare.courses.identical_world"] += same(course::kSlotWorld);
    out["compare.courses.identical_runway"] += same(course::kSlotRunway);
    out["compare.courses.identical_file"] += bytes == *gt;
    const auto ref = course::Runway::parse(other.section(*gt, course::kSlotRunway));
    out["compare.courses.same_length_1m"] += std::abs(ref.length - r.length) < 1.f;
    out["compare.courses.same_vertex_positions"] += std::ranges::equal(
        r.vertices, ref.vertices, [](const auto& a, const auto& b) {
            return a.pos.x == b.pos.x && a.pos.y == b.pos.y && a.pos.z == b.pos.z;
        });
    out["compare.courses.same_triangle_indices"] += std::ranges::equal(
        r.triangles, ref.triangles, [](const auto& a, const auto& b) { return a.v == b.v; });
}

void models(const Volume& volume, const string& path, ByteSpan data, Counts& out) {
    if (path.starts_with("car/") && car::CarFile::is_car(data)) {
        const auto folder = path.substr(4, path.find('/', 4) - 4);
        const auto key = "bikes." + folder;
        ++out[key + ".containers"];
        out[key + ".absent_body"] += rd32(data, 0x18) == 0;
        std::optional<car::CarFile> parts;
        try {
            parts = car::CarFile::parse(data);
            ++out[key + ".gt4_parsed"];
        } catch (const FormatError& e) {
            if (++out[key + ".gt4_rejected"] == 1) std::cerr << path << "  " << e.what() << '\n';
        }
        if (parts) {
            const auto external = read(volume, path + ".pat");
            ByteSpan paint;
            if (external) paint = *external;
            if (parts->body_paint && parts->body_paint < data.size()) paint = data.subspan(parts->body_paint);
            const auto n = car::paint_count(paint);
            out[key + ".paints"] += n;
            for (u32 i = 0; i < n; ++i) {
                car::Options options;
                options.paint = i;
                options.wheels = false;
                const auto body = car::build_car(data, paint, nullptr, options);
                out[key + ".painted_bodies"] += !body.meshes.empty();
            }
            if (folder == "open") {
                out["bikes.open.info_ext60"] += parts->info + 0x64 <= data.size() && rd32(data, parts->info + 0x60) != 0;
                const auto body_set = data.subspan(parts->body);
                out["bikes.open.scripts"] += mdls::read_header(body_set).script;
                const auto rr = mdls::register_reads(body_set, 0, true);
                out["bikes.open.cb_fork_swingarm_wheels"] += rr.callbacks.count(20) && rr.callbacks.count(21) &&
                    rr.callbacks.count(22) && rr.callbacks.count(48) && rr.callbacks.count(49);
                out["bikes.open.cb66"] += rr.callbacks.count(66) != 0;
                if (auto lod = read(volume, "car/lod/" + path.substr(9))) {
                    auto slice = [](ByteSpan d, u32 a, u32 b) {
                        return (a && b > a && b <= d.size()) ? d.subspan(a, b - a) : ByteSpan{};
                    };
                    auto mslice = [](ByteSpan d, u32 a) {
                        if (!a || a + 0x20 > d.size()) return ByteSpan{};
                        const auto h = mdls::read_header(d.subspan(a));
                        return d.subspan(a, std::min<size_t>(h.size, d.size() - a));
                    };
                    const ByteSpan ld = *lod;
                    const bool same = std::ranges::equal(slice(data, parts->info, parts->collision), slice(ld, rd32(ld, 0x10), rd32(ld, 0x14))) &&
                        std::ranges::equal(slice(data, parts->collision, parts->body), slice(ld, rd32(ld, 0x14), rd32(ld, 0x20))) &&
                        std::ranges::equal(mslice(data, parts->wheel), mslice(ld, rd32(ld, 0x20))) &&
                        std::ranges::equal(slice(data, parts->wheel_paint, parts->tire[0]), slice(ld, rd32(ld, 0x24), rd32(ld, 0x2C))) &&
                        std::ranges::equal(mslice(data, parts->tire[0]), mslice(ld, rd32(ld, 0x2C))) &&
                        std::ranges::equal(mslice(data, parts->tire[1]), mslice(ld, rd32(ld, 0x30)));
                    out["bikes.lod_matches_open_nonbody"] += same;
                }
            }
        }
    }
    if (path.starts_with("rider/")) {
        const auto folder = path.substr(6, path.find('/', 6) - 6);
        const auto key = "riders." + folder;
        ++out[key + ".files"];
        try {
            (void)race::driver_skeleton(data);
            ++out[key + ".skeleton_ok"];
        } catch (const FormatError&) {}
        try {
            out[key + ".parts_ok"] += !race::driver_parts(data).empty();
        } catch (const FormatError&) {}
    }
    for (size_t off : mdls::find_model_sets(data)) {
        const auto set = data.subspan(off);
        const auto model = mdls::build_model(set);
        ++out["models.decoded"];
        out["models.textures"] += model.textures.size();
        out["models.meshes"] += model.meshes.size();
        if (path.starts_with("car/")) ++out["models.bike_sets"];
        if (path.starts_with("rider/")) {
            ++out["models.rider_sets"];
            if (!mdls::read_bones(set).empty()) {
                ++out["models.rider_sets_with_bones"];
                out["models.rider_sets_with_weights"] += !mdls::SkinTable::of(set).empty();
            }
        }
    }
}

void widget(menu::Project& project, const string& page, const menu::Widget& w, Counts& out) {
    ++out["menu.widgets"];
    for (const auto& prop : w.properties) {
        if (!prop.values.empty() && !prop.values.front().empty()) {
            const string& value = prop.values.front();
            if (prop.name.ends_with("image_path")) {
                ++out["menu.picture_refs"];
                out["menu.pictures_found"] += project.image(page, value) != nullptr;
            } else if (prop.name == "key") {
                ++out["menu.text_refs"];
                out["menu.text_found"] += project.text().find(project.module_name() + "::" + page, value) != nullptr;
            }
        }
        for (const auto& child : prop.widgets) widget(project, page, child, out);
    }
}

void count_code(const script::Code& code, Counts& out) {
    ++out["scripts.blocks"];
    out["scripts.instructions"] += code.instructions.size();
    for (const auto& in : code.instructions) {
        if (in.body) count_code(*in.body, out);
        if (in.op == script::Op::VariableEval || in.op == script::Op::AttributeEval || in.op == script::Op::SourceFile)
            ++out["scripts." + string(script::op_name(in.op))];
    }
}

// A fresh VM per file, with native calls represented by stand-ins as in gt4tool run.
void top_level(const Volume& volume, const string& path, Counts& out) {
    script::Vm vm([&](string name) {
        if (name.starts_with('/')) name.erase(0, 1);
        return read(volume, name + ".adc");
    });
    vm.stub_natives = true;
    vm.budget = 5'000'000;
    try {
        vm.require("/" + path.substr(0, path.size() - 4));
        ++out["scripts.top_level_completed"];
        out["scripts.completed_using_stubs"] += !vm.stub_uses.empty();
    } catch (const script::ScriptError& error) {
        std::cerr << "Stopped at top level  " << path << "  " << error.what() << '\n';
        ++out["scripts.top_level_errors"];
    }
}

void menus(const Volume& volume, const tt::Release& disc, Counts& out) {
    auto path = [](const string& p) { return p.starts_with("projects/") ? "projects-tt/" + p.substr(9) : p; };
    auto list = [&](const string& dir) { return volume.list_dir(path(dir)); };
    auto reader = [&](const string& file) { return read(volume, path(file)); };
    for (const auto& name : menu::list_projects(list)) {
        menu::Project project(reader, name, disc.language);
        ++out["menu.projects"];
        out["menu.pages"] += project.pages().size();
        for (const auto& page : project.pages()) widget(project, page.name(), page, out);
        if (auto script = reader("projects/" + name + "/" + name + ".adc"))
            ++out["menu.main_v" + std::to_string(script::Script::version_of(*script))];
    }
    // A project can open with parts missing. Observe that separately from layout decoding.
    for (const string name : {"boot", "arcade", "ttmode"}) {
        menu::Runtime::Config cfg;
        cfg.product = disc.key;
        cfg.region = disc.region;
        cfg.language = disc.language;
        cfg.list = list;
        cfg.console_card = true;
        menu::Runtime runtime(reader, cfg);
        try {
            runtime.boot();
            runtime.start_project(name);
            runtime.settle(180);
        } catch (const script::ScriptError&) {
            ++out["runtime." + name + ".exceptions"];
        }
        const string prefix = "runtime." + name;
        out[prefix + ".open_pages"] = runtime.open_pages().size();
        out[prefix + ".stub_names"] = runtime.vm().stub_uses.size();
        for (const auto& line : runtime.log()) {
            if (line.starts_with("script error")) ++out[prefix + ".script_errors"];
            if (line.starts_with("page ") || line.starts_with("script error"))
                std::cerr << name << "  " << line << '\n';
        }
    }
}

void survey(const Volume& volume, const tt::Release& disc, Disc* gt4, Counts& out) {
    script::stub_mode = script::StubMode::Record;
    tables(volume, gt4, out);
    menus(volume, disc, out);
    const string lessons = disc.zone == "EU" ? "replayTT/uk/license/" : "replayTT/license/";
    for (const auto& e : volume.entries()) {
        const string& path = e.path;
        // Same scan limit as gt4tool model-survey. Large movie streams stay on disc.
        if (e.size > (64u << 20)) {
            ++out["scan.skipped_large"];
            continue;
        }
        const Bytes data = volume.read(e);
        ++out["scan.files"];
        models(volume, path, data, out);
        if (path.starts_with("crs/tt_")) {
            if (path.ends_with(".ad")) {
                const auto ai = course::AiData::parse(data);
                ++out["ai.files"];
                out["ai.adln"] += ai.format == course::AiData::Format::Floats;
                for (const auto& line : ai.lines) out["ai.points"] += line.size();
                if (gt4) {
                    auto ref = read(gt4->volume(), "crs/" + path.substr(7));
                    out["compare.ai.by_name"] += ref.has_value();
                    out["compare.ai.identical"] += ref && *ref == data;
                }
            } else {
                road(path, data, gt4, out);
            }
        }
        if (path.ends_with(".adc")) {
            const int version = script::Script::version_of(data);
            ++out["scripts.v" + std::to_string(version)];
            if (path.starts_with("projects-tt/")) ++out["scripts.projects_v" + std::to_string(version)];
            if (version == 5 || version == 7) {
                count_code(script::Script::parse(data).code, out);
                ++out["scripts.parsed"];
                top_level(volume, path, out);
            }
        }
        if (path.ends_with(".mproject")) ++out["menu.layout_files"];
        if (path.ends_with(".rt2")) {
            menu::TextTable::parse(data);
            ++out["menu.text_tables"];
        }
        if (path.starts_with("crs/bestline/") && mdls::is_mdls(data)) ++out["crs.bestline_mdls"];
        if (path.ends_with(".mot") && menu::SkeletonMotion::is_motion(data)) {
            std::map<string, menu::SkeletonMotion::Name> names;
            out["motions.menu_parsed"] += !menu::SkeletonMotion::parse_all(data, names).empty();
        }
        if (path.starts_with("pit/")) {
            for (size_t off = 0; off + 16 <= data.size(); off += 16) {
                if (!gt3r::has_magic(ByteSpan(data).subspan(off), "Mot1")) continue;
                std::map<string, menu::SkeletonMotion::Name> names;
                out["motions.pit_parsed"] += !menu::SkeletonMotion::parse_all(ByteSpan(data).subspan(off), names).empty();
            }
        }
        if (path.starts_with("motosound/") || path.starts_with("sound_tt/")) {
            if (gt3r::has_magic(data, "ENGN")) {
                out["sound.layers"] += audio::parse_engine_bank(data).layers.size();
                ++out["sound.engn"];
            } else if (gt3r::has_magic(data, "INST")) {
                sound::InstBank::parse(data);
                ++out["sound.inst"];
            } else if (path == "sound_tt/sound/se.inf") {
                out["sound.se_entries"] = sound::EffectIndex::parse(data).entries.size();
            } else if (path == "sound_tt/sound/sdvol.dat") {
                out["sound.sdvol_values"] = sound::VolumeTable::parse(data).values.size();
            } else if (path == "sound_tt/ads/" + disc.region + "/ads.inf") {
                out["sound.ads_records"] = sound::MusicIndex::parse(data).records();
            } else if (path == "sound_tt/spu/" + disc.region + "/mid.inf") {
                out["sound.mid_records"] = sound::MusicIndex::parse(data).records();
            } else if (path.ends_with(".adm")) {
                (void)sound::parse_markers(data);
                ++out["sound.adm"];
            } else if (path.ends_with(".ads") && data.size() >= 40 && gt3r::has_magic(data, "SShd")) {
                ++out["sound.ads"];
            } else if (path.ends_with(".sqt")) {
                (void)sound::SqtBank::parse(data);
                ++out["sound.sqt"];
            }
        }
        if (path.starts_with("decken/") || (path.starts_with("piece/") && path.ends_with(".img")) ||
            path.starts_with("advertise/") || (path.starts_with("race/") && path.ends_with(".img"))) {
            const auto t = gt3r::Tex1::parse(data);
            out["tex.parsed"] += !t.textures.empty();
            if (path.starts_with("decken/")) out["tex.decken"] += !t.textures.empty();
            else if (path.starts_with("piece/")) out["tex.piece"] += !t.textures.empty();
        }
        if (path.starts_with("font/")) {
            if (path.ends_with(".fnt")) { (void)menu::read_fonts(data); ++out["fonts.ft01"]; }
            else if (path.ends_with(".kf") || path.ends_with(".hf") || path.ends_with(".tf")) {
                (void)menu::KanjiFont::parse(data);
                ++out["fonts.knji"];
            }
        }
        if (path.ends_with(".strb")) { (void)race::StrobeMovie::parse(data); ++out["ui.strobe"]; }
        if (path.ends_with(".gpb")) {
            try { (void)menu::ImagePack::parse(data); ++out["ui.gpb_parsed"]; }
            catch (const FormatError& err) {
                std::cerr << "GPB2 rejected  " << path << "  " << err.what() << '\n';
                ++out["ui.gpb_failed"];
            }
        }
        if (path == "race/gadget_can.bin") out["race.gadgets_kinds"] = race::Gadgets::parse(data, {}).kinds.size();
        if (path.starts_with(lessons)) {
            ++out["replay.license_files"];
            if (path.starts_with(lessons + disc.region + "lt")) ++out["replay." + disc.region + "_license_files"];
            out["replay.license_header_64_v5"] += data.size() >= 64 && rd32(data, 0) == 64 && rd16(data, 10) == 5;
        }
        if (path.starts_with("replayTT/") && path.substr(path.rfind('/') + 1).starts_with("Rdemo"))
            ++out["replay.demo_files"];
    }
}
} // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: ttsurvey <Tourist Trophy.iso> [GT4 US, Online Test or Spec II image]\n";
        return 2;
    }
    try {
        gt3r::log_set_level(gt3r::LogLevel::Warn);
        Counts counts;
        auto file = gt3r::File::open(argv[1]);
        if (!file) throw FormatError("Cannot open TT image");
        tt::DiscLayout layout;
        auto image = tt::mount(*file, &layout);
        counts["iso.bytes"] = file->size();
        counts["volume.bytes"] = layout.size;
        counts["volume.index_offset"] = layout.index_offset;
        counts["volume.files"] = image.files().size();
        counts["volume.packed"] = layout.packed;
        std::cerr << "Tourist Trophy " << layout.release->key << " v" << layout.release->version
                  << " (" << layout.release->video << ", " << layout.release->language << ")\n";
        Volume volume(image, 0, image.size(), "TT.VOL");
        std::unique_ptr<Disc> gt4;
        if (argc == 3) {
            gt4 = Disc::open(argv[2]);
            const auto& info = gt4->info();
            const bool retail = info.serial == "SCUS_973.28" && info.version == "1.01";
            const bool online = info.serial == "SCUS_974.36" && info.version == "1.00";
            if (!info.verified || !(retail || online)) throw FormatError("Expected GT4 US 1.01, Online Test or Spec II 1.10");
            counts["compare.online"] = online;
            counts["compare.spec_ii"] = info.mod == DiscMod::SpecII;
            for (const auto& e : gt4->volume().entries()) {
                if (!e.path.ends_with(".adc")) continue;
                const int v = script::Script::version_of(gt4->volume().read(e));
                ++counts["compare.scripts.v" + std::to_string(v)];
            }
        }
        survey(volume, *layout.release, gt4.get(), counts);
        for (const auto& [name, n] : counts) std::cout << name << '=' << n << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Survey failed: " << e.what() << '\n';
        return 1;
    }
}
