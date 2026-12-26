"""Native TT setup against the owner's disc and optional original program."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from ram_fixture import ram_fixture


ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "build" / ("ttsetup.exe" if sys.platform == "win32" else "ttsetup")
DISC = os.environ.get("TTR_DISC")
EU = os.environ.get("TTR_DISC_EU")
JP = os.environ.get("TTR_DISC_JP")
STATES = os.environ.get("TTR_STATES")


def run(*args):
    return subprocess.run([TOOL, *args], text=True, capture_output=True, timeout=240)


class SetupTest(unittest.TestCase):
    def report(self, *args):
        result = run(*args)
        self.assertEqual(result.returncode, 0, result.stderr)
        lines = result.stdout.splitlines()
        fields = dict(line.split("=", 1) for line in lines)
        self.assertEqual(len(fields), len(lines))
        return fields

    def test_reject_incomplete_inputs(self):
        self.assertEqual(run().returncode, 2)
        self.assertEqual(run("--rebuild").returncode, 2)
        self.assertEqual(run("--rebuild", "--pcsx2", "race.ram").returncode, 2)
        self.assertEqual(run("disc", "--sweep").returncode, 2)
        self.assertEqual(run("disc", "--compare").returncode, 2)
        self.assertEqual(run("disc", "--model").returncode, 2)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "short.bin"
            path.write_bytes(bytes(512))
            self.assertEqual(run("--rebuild", path).returncode, 1)
            self.assertEqual(run(path).returncode, 1)

    @unittest.skipUnless(DISC, "Set TTR_DISC to the TT US 1.00 ISO")
    def test_catalog(self):
        r = self.report(DISC)
        self.assertEqual((r["bikes"], r["generated"], r["scooters"]), ("132", "55", "8"))
        self.assertEqual(r["stock_parameter_bytes"], "545612")
        self.assertEqual(r["specs_compared"], "0")
        self.assertEqual(r["parameter_bytes_compared"], "0")
        self.assertEqual(run(DISC, "--model", "missing").returncode, 1)

    @unittest.skipUnless(EU or JP, "Set TTR_DISC_EU or TTR_DISC_JP to an international ISO")
    def test_international_catalogs(self):
        for disc, bikes, generated, size in ((EU, 135, 57, 557928), (JP, 125, 52, 516756)):
            if not disc:
                continue
            with self.subTest(disc=disc):
                r = self.report(disc)
                self.assertEqual([int(r[k]) for k in ("bikes", "generated", "scooters", "stock_parameter_bytes")],
                                 [bikes, generated, 8, size])

    @unittest.skipUnless(EU, "Set TTR_DISC_EU for the adjustable five-speed bikes")
    def test_european_gearboxes(self):
        for model, words in (("ttka0020", [4318, 2862, 2053, 1557, 1249]),
                             ("ttyo0004", [3436, 2278, 1633, 1239, 994])):
            with self.subTest(model=model):
                r = self.report(EU, "--model", model)
                self.assertEqual(r["gearbox"], "generated")
                self.assertEqual([int(r[f"gear.{i}.word"]) for i in range(1, 6)], words)
                self.assertNotIn("gear.6.word", r)

    @unittest.skipUnless(DISC, "Set TTR_DISC to the TT US 1.00 ISO")
    def test_distinguishing_bikes(self):
        for model, kg in [("ttsu0016", 146), ("ttya0013", 210), ("ttho0026", 170)]:
            r = self.report(DISC, "--model", model)
            self.assertEqual(int(r["bike_kg"]), kg)
            self.assertEqual(int(r["mass_kg"]), kg + 70)
            self.assertGreater(float(r["wheelbase_m"]), 1)
        generated = self.report(DISC, "--model", "ttap0003")
        self.assertEqual(generated["gearbox"], "generated")
        self.assertEqual([int(generated[f"gear.{k}.word"]) for k in range(1, 7)],
                         [3238, 2182, 1593, 1220, 980, 825])
        factory = self.report(DISC, "--model", "ttap0002")
        self.assertEqual(factory["gearbox"], "fixed")
        self.assertAlmostEqual(float(factory["gear.3.value"]), 6.288747, delta=1e-6)
        self.assertAlmostEqual(float(factory["front_rate"]), 44032.2, delta=0.1)
        scooter = self.report(DISC, "--model", "ttho0032")
        self.assertEqual(scooter["gearbox"], "cvt")
        self.assertAlmostEqual(float(scooter["gear.2.value"]), 0.319231, delta=1e-6)
        self.assertAlmostEqual(float(scooter["lean_rad"]), 0.670064, delta=1e-6)

    @staticmethod
    def extract(folder, name):
        return ram_fixture(STATES, name, folder)

    @unittest.skipUnless(STATES, "Set TTR_STATES to the private Fuji captures")
    def test_original_player_builder(self):
        with tempfile.TemporaryDirectory() as folder:
            for name, car, changed, largest in [
                ("right0", 1158, 52, 5), ("hbrake0", 1152, 51, 11), ("scoot0", 1226, 79, 16)
            ]:
                with self.subTest(name=name):
                    path = self.extract(folder, name)
                    r = self.report("--rebuild", path)
                    self.assertEqual(int(r["car_id"]), car)
                    self.assertEqual(int(r["fills_equal"]), 1)
                    self.assertEqual(int(r["words"]), 0x1168 // 4)
                    self.assertLessEqual(int(r["changed_words"]), changed)
                    self.assertLessEqual(int(r["largest_word_distance"]), largest)

    @unittest.skipUnless(DISC and STATES, "Set TTR_DISC and TTR_STATES for original event equipment")
    def test_event_equipment(self):
        with tempfile.TemporaryDirectory() as folder:
            r = self.report(DISC, "--compare", self.extract(folder, "right0"), "--entrants")
        self.assertEqual(int(r["specs_compared"]), 132 + 208)
        self.assertEqual(int(r["parameter_bytes_compared"]), 340 * 0x1168)
        self.assertEqual(int(r["entrant.trials"]), 208)
        self.assertEqual(int(r["entrant.spec_changes"]), 37)
        self.assertEqual(int(r["entrant.param_changes"]), 37)

    @unittest.skipUnless(DISC and STATES, "Set TTR_DISC and TTR_STATES for original garage setup")
    def test_garage_parts_and_sound_banks(self):
        with tempfile.TemporaryDirectory() as folder:
            r = self.report(DISC, "--compare", self.extract(folder, "right0"), "--garage")
        self.assertEqual(int(r["specs_compared"]), 901)
        self.assertEqual(int(r["parameter_bytes_compared"]), 901 * 0x1168)
        self.assertEqual((int(r["sound_paths"]), int(r["sound_changes"])), (522, 70))
        for part, expected in (("front_tire", (320, 187)), ("rear_tire", (320, 188)), ("exhaust", (129, 70))):
            self.assertEqual(tuple(int(r[f"{part}.{k}"]) for k in ("trials", "spec_changes", "param_changes")),
                             (*expected, expected[1]), part)

    @unittest.skipUnless(DISC and STATES, "Set TTR_DISC and TTR_STATES for original Arcade setup")
    def test_arcade_equipment_and_quick_tune(self):
        with tempfile.TemporaryDirectory() as folder:
            r = self.report(DISC, "--compare", self.extract(folder, "right0"), "--arcade")
        self.assertEqual((int(r["menu_compared"]), int(r["menu_hidden"])), (264, 10))
        self.assertEqual(int(r["specs_compared"]), 132 * 20)
        self.assertEqual(int(r["parameter_bytes_compared"]), 132 * 20 * 0x1168)
        self.assertEqual(int(r["gear_words_compared"]), 17480)
        for mode in ("arcade", "time_trial", "battle", "quick"):
            self.assertEqual(tuple(int(r[f"{mode}.{k}"]) for k in ("trials", "spec_changes", "param_changes")),
                             (528, 528, 528) if mode == "quick" else (660, 188, 188), mode)

    @unittest.skipUnless(DISC and STATES, "Set TTR_DISC and TTR_STATES for the original setup sweep")
    def test_every_stock_bike_and_setting(self):
        with tempfile.TemporaryDirectory() as folder:
            r = self.report(DISC, "--compare", self.extract(folder, "right0"), "--sweep")
        self.assertEqual(int(r["specs_compared"]), 9997)
        self.assertEqual(int(r["gear_words_compared"]), 66437)
        self.assertEqual(int(r["parameter_bytes_compared"]), 9997 * 0x1168)
        self.assertEqual(int(r["parameter_bytes_assigned"]), 41331154)
        expected = {
            "front_preload": (1320, 1188, 0), "rear_preload": (1320, 1188, 0),
            "front_spring": (636, 504, 504), "rear_spring": (636, 504, 504),
            "front_compression": (1320, 1188, 1188), "front_rebound": (1320, 0, 0),
            "rear_compression": (1320, 1188, 1188), "rear_rebound": (1320, 1188, 1188),
            "auto_speed": (593, 538, 538), "roller": (80, 72, 72),
        }
        for name, counts in expected.items():
            self.assertEqual(tuple(int(r[f"{name}.{k}"]) for k in ("trials", "spec_changes", "param_changes")),
                             counts, name)


if __name__ == "__main__":
    unittest.main()
