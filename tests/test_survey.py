"""The image tests read the owner's discs in place. No game fixtures."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "build" / ("ttsurvey.exe" if sys.platform == "win32" else "ttsurvey")
TT = os.environ.get("TTR_DISC")
EU = os.environ.get("TTR_DISC_EU")
JP = os.environ.get("TTR_DISC_JP")
REFERENCE = os.environ.get("TTR_REFERENCE")


def run(*args):
    return subprocess.run([TOOL, *args], capture_output=True, text=True, timeout=180)


class SurveyTest(unittest.TestCase):
    @unittest.skipUnless(EU or JP, "Set TTR_DISC_EU or TTR_DISC_JP to an international ISO")
    def test_international_discs(self):
        for path, identity, region, files, bikes, gear, ads, pictures in (
            (EU, "SCES-53372 v1.00 (PAL, GB)", "uk", 7862, 135, 215, 56, 7907),
            (JP, "SCPS-15105 v1.02 (NTSC, JP)", "jp", 6832, 125, 202, 44, 7969),
        ):
            if not path:
                continue
            with self.subTest(disc=identity):
                result = run(path)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(identity, result.stderr)
                values = dict(line.split("=", 1) for line in result.stdout.splitlines())
                expected = {"volume.files": files, "db.bikes_named": bikes, "db.rider_equipment": gear,
                            "bikes.open.gt4_parsed": bikes, "menu.course_titles": 42, "roads.parsed": 42,
                            "menu.projects": 21, "menu.picture_refs": pictures, "menu.pictures_found": pictures,
                            "sound.ads_records": ads, "sound.mid_records": 28, "replay.license_header_64_v5": 40,
                            f"replay.{region}_license_files": 40}
                for key, count in expected.items():
                    self.assertEqual(int(values[key]), count, key)
                for project in ("boot", "arcade", "ttmode"):
                    self.assertGreater(int(values[f"runtime.{project}.open_pages"]), 0)

    def test_requires_image(self):
        self.assertEqual(run().returncode, 2)

    def test_missing_and_invalid_disc(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bad.iso"
            self.assertEqual(run(path).returncode, 1)
            path.write_bytes(bytes(65536))
            self.assertEqual(run(path).returncode, 1)

    @unittest.skipUnless(REFERENCE, "Set TTR_REFERENCE to a GT4 comparison image")
    def test_rejects_other_game(self):
        result = run(REFERENCE)
        self.assertEqual(result.returncode, 1)
        self.assertIn("Expected Tourist Trophy", result.stderr)

    @unittest.skipUnless(TT, "Set TTR_DISC to the TT US 1.00 ISO")
    def test_us_disc(self):
        result = run(TT, REFERENCE) if REFERENCE else run(TT)
        self.assertEqual(result.returncode, 0, result.stderr)
        values = dict(line.split("=", 1) for line in result.stdout.splitlines())
        expected = {
            "volume.files": 7088, "volume.packed": 6405, "scan.files": 7085,
            "db.tables": 55, "db.bikes_named": 132, "db.chassis_shifted_wheelbase": 127,
            "db.rider_equipment": 214, "db.rider_equipment_models": 205,
            "db.rider_sets": 33, "db.rider_set_assigns": 26,
            "menu.course_titles": 42,
            "roads.static_scenes": 42, "roads.parsed": 42, "roads.mot1_slots": 42,
            "roads.grid_positions": 228, "roads.grid_over_surface": 228,
            "crs.bestline_mdls": 211, "ai.adln": 42,
            "models.decoded": 5154, "models.rider_sets_with_weights": 202,
            "bikes.lod.absent_body": 132, "bikes.lod_matches_open_nonbody": 132,
            "bikes.open.painted_bodies": 251, "bikes.menu.painted_bodies": 251,
            "bikes.open.info_ext60": 132, "bikes.open.scripts": 127,
            "bikes.open.cb_fork_swingarm_wheels": 132, "bikes.open.cb66": 69,
            "riders.lod.skeleton_ok": 205, "riders.lod.parts_ok": 205,
            "riders.menu.skeleton_ok": 205, "riders.menu.parts_ok": 205,
            "motions.menu_parsed": 6, "motions.pit_parsed": 12,
            "menu.projects": 21, "menu.pages": 131, "menu.pictures_found": 7905,
            "menu.main_v7": 21, "scripts.parsed": 111, "scripts.v7": 65,
            "scripts.v5": 46, "scripts.instructions": 331211,
            "sound.engn": 295, "sound.inst": 34, "sound.se_entries": 81,
            "sound.sdvol_values": 48, "sound.ads_records": 51, "sound.mid_records": 28,
            "sound.adm": 67, "sound.ads": 68, "sound.sqt": 10,
            "replay.license_header_64_v5": 80, "replay.demo_files": 25,
            "tex.decken": 405, "tex.piece": 711, "tex.parsed": 1122,
            "fonts.ft01": 13, "fonts.knji": 16, "ui.strobe": 15,
            "ui.gpb_parsed": 355, "ui.gpb_failed": 1, "race.gadgets_kinds": 3,
        }
        if REFERENCE and values["compare.spec_ii"] == "0":
            expected.update({"compare.db.same_width": 46, "compare.db.different_width": 5,
                             "compare.db.only_tt": 4, "compare.courses.by_name": 38})
        for key, target in expected.items():
            with self.subTest(key=key):
                self.assertEqual(int(values[key]), target)
        self.assertEqual(values["menu.picture_refs"], values["menu.pictures_found"])
        self.assertGreaterEqual(int(values["scripts.top_level_completed"]), 109)
        for project in ("boot", "arcade", "ttmode"):
            self.assertGreater(int(values[f"runtime.{project}.open_pages"]), 0)


if __name__ == "__main__":
    unittest.main()
