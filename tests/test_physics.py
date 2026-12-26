"""Static physics checks. The catalog tests read the owner's disc in place."""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


BUILD = Path(__file__).resolve().parents[1] / "build"
SUFFIX = ".exe" if sys.platform == "win32" else ""
DISC = os.environ.get("TTR_DISC")
EU = os.environ.get("TTR_DISC_EU")
JP = os.environ.get("TTR_DISC_JP")
REFERENCE = os.environ.get("TTR_REFERENCE")


def physics(*args):
    return subprocess.run([BUILD / ("ttphysics" + SUFFIX), *args],
                          capture_output=True, text=True, timeout=60)


class PhysicsTest(unittest.TestCase):
    @unittest.skipUnless(EU or JP, "Set TTR_DISC_EU or TTR_DISC_JP for regional stock parts")
    def test_international_catalogs(self):
        for image, bikes, fixed, slider, points, missing in (
            (EU, 135, 70, 57, 2587, 6), (JP, 125, 65, 52, 2413, 5),
        ):
            if not image:
                continue
            with self.subTest(disc=image):
                result = physics(image)
                self.assertEqual(result.returncode, 0, result.stderr)
                fields = dict(line.split("=", 1) for line in result.stdout.splitlines())
                expected = {"bikes": bikes, "gear.fixed": fixed, "gear.slider": slider, "gear.scooter": 8,
                            "engine.points": points, "chassis.wheelbase_missing": missing, "steer.symmetric": bikes}
                for key, count in expected.items():
                    self.assertEqual(int(fields[key]), count, key)

    def test_synthetic_kinematics(self):
        subprocess.run([BUILD / ("tt_physics_test" + SUFFIX)], check=True, timeout=10)

    def test_bad_input(self):
        self.assertEqual(physics().returncode, 2)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "test.iso"
            self.assertEqual(physics(path).returncode, 1)
            path.write_bytes(bytes(65536))
            self.assertEqual(physics(path).returncode, 1)

    @unittest.skipUnless(REFERENCE, "Set TTR_REFERENCE to a GT4 image")
    def test_other_game(self):
        result = physics(REFERENCE)
        self.assertEqual(result.returncode, 1)
        self.assertIn("Expected Tourist Trophy", result.stderr)


@unittest.skipUnless(DISC, "Set TTR_DISC to the TT US 1.00 ISO")
class CatalogTest(unittest.TestCase):
    def report(self, *args):
        result = physics(DISC, *args)
        self.assertEqual(result.returncode, 0, result.stderr)
        lines = result.stdout.splitlines()
        fields = dict(line.split("=", 1) for line in lines)
        self.assertEqual(len(fields), len(lines), "Duplicate report keys")
        return fields

    def test_catalog(self):
        r = self.report()
        expected = {
            "bikes": 132, "gt4.zero_mass_and_wheelbase": 132, "chassis.wheelbase_missing": 5,
            "chassis.duplicate_mass_matches": 125, "steer.symmetric": 132,
            "brake.distinct_rows": 1, "steer.distinct_rows": 1,
            "engine.points": 2537, "engine.published": 127,
            "engine.within_1_ps": 120, "engine.within_0.1_kgfm": 127,
            "gear.fixed": 69, "gear.fixed_ratios": 396, "gear.slider": 55,
            "gear.scooter": 8, "gear.second_reduction": 127,
            "tire.tt_compounds": 5, "tire.distinct_tails": 1,
            "tire.stock_id_213": 76, "tire.stock_id_216": 56,
            "front.radius_match": 110, "rear.radius_match": 105,
            "front.width_match": 117, "rear.width_match": 114,
            "tire.disagreements": 31, "disagreement.rig_closer": 23,
            "disagreement.gt4_closer": 8, "rear.spring_third_outside": 132,
        }
        for key, n in expected.items():
            self.assertEqual(int(r[key]), n, key)
        for end in ("front", "rear"):
            self.assertEqual(int(r[end + ".gt4_at_max"]), 132)
            self.assertEqual(int(r[end + ".level_6_at_zero"]), 132)
            self.assertEqual(int(r[end + ".fixed_spring"]), 76)
        self.assertEqual(r["engine.error_ps.max_model"], "ttho0010")
        self.assertAlmostEqual(float(r["engine.error_ps.median"]), 0.124, delta=0.001)
        self.assertAlmostEqual(float(r["lean45.profile_delta_mm.median"]), 23.62, delta=0.01)
        self.assertGreater(float(r["trail_mm.min"]), 0)
        for control, slots in (("SpringRateFront", "18"), ("SpringRateRear", "19"),
                               ("PreLoadFront", "20"), ("PreLoadRear", "21"),
                               ("DamperBoundFront", "0,1"), ("DamperReboundFront", "2,3"),
                               ("DamperBoundRear", "4,5"), ("DamperReboundRear", "6,7")):
            self.assertEqual(r["settings.get" + control], slots.split(",")[0])
            self.assertEqual(r["settings.set" + control], slots)

    def test_aprilia(self):
        r = self.report("ttap0001")
        self.assertEqual(r["gear.layout"], "fixed")
        self.assertEqual(float(r["chassis.mass_kg"]), 189)
        self.assertEqual(int(r["chassis.wheelbase_mm"]), 1410)
        self.assertEqual([int(r["front." + key]) for key in ("range_min", "range_max", "level", "gt4_ride")],
                         [-20, 16, 6, 16])
        self.assertAlmostEqual(float(r["rake_deg"]), 26.48, delta=0.01)
        self.assertAlmostEqual(float(r["trail_mm"]), 119.71, delta=0.01)
        self.assertAlmostEqual(float(r["lean35.round_peg_mm"]), 221.43, delta=0.01)
        self.assertAlmostEqual(float(r["lean45.thin_peg_mm"]), 134.27, delta=0.01)
        # Independent power balance at 6000 rpm, using the stock curve sample.
        for i, ratio in enumerate([2.270, 1.630, 1.300, 1.091, 0.960, 0.880], 1):
            gear = f"gear.{i}."
            speed = float(r[gear + "rig_kmh_6000"]) / 3.6
            force = float(r[gear + "rig_thrust_n_6000"])
            self.assertAlmostEqual(speed, 100 * math.tau * 0.3109 / (ratio * 2.5 * 1.935), delta=0.001)
            self.assertAlmostEqual(speed * force, 100 * math.tau * 9.76 * 9.80665, delta=0.1)
            self.assertAlmostEqual(float(r[gear + "rig_kmh_limit"]), speed * 3.6 * 10500 / 6000, delta=0.001)

    def test_radius_control_and_no_second_reduction(self):
        honda = self.report("ttho0005")
        self.assertAlmostEqual(float(honda["gear.3.rig_kmh_6000"]), 95.47, delta=0.01)
        self.assertAlmostEqual(float(honda["gear.3.gt4_kmh_6000"]), 80.39, delta=0.01)
        bmw = self.report("ttbm0001")
        self.assertEqual(float(bmw["gear.second_multiplier"]), 1)
        self.assertAlmostEqual(float(bmw["gear.1.rig_kmh_6000"]), 63.48, delta=0.01)

    def test_no_invented_gears(self):
        for model, kind in (("ttap0003", "slider"), ("ttho0017", "scooter"), ("ttya0024", "scooter")):
            r = self.report(model)
            self.assertEqual(r["gear.layout"], kind)
            self.assertFalse(any("_kmh_" in key or "_thrust_" in key for key in r))
        self.assertEqual(physics(DISC, "unknown").returncode, 1)


if __name__ == "__main__":
    unittest.main()
