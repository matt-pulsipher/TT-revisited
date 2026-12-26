"""Check road queries against the US disc, with an optional race image for recovery."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from ram_fixture import has_ram, ram_fixture


ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "build" / ("ttground.exe" if sys.platform == "win32" else "ttground")
DISC = os.environ.get("TTR_DISC")
STATES = os.environ.get("TTR_STATES")


def run(*args):
    return subprocess.run([TOOL, *args], capture_output=True, text=True, timeout=300)


class GroundTest(unittest.TestCase):
    def program(self):
        # Static road queries only need the game program from the disc.
        if STATES and (image := Path(STATES) / "tt.img").is_file():
            return image
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        image = Path(folder.name) / "tt.img"
        unpack = TOOL.with_name("ttunpack" + TOOL.suffix)
        result = subprocess.run([unpack, "--program", DISC, image], capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        return image

    def test_bad_inputs(self):
        self.assertEqual(run().returncode, 2)
        self.assertEqual(run("wrong", "wrong", "--unknown").returncode, 2)
        with tempfile.TemporaryDirectory() as tmp:
            image = Path(tmp) / "wrong.bin"
            image.write_bytes(b"short")
            result = run("missing.iso", image)
            self.assertEqual(result.returncode, 1)
            self.assertIn("32 MiB", result.stderr)
            for size in (0x61B5FC - 0x100000, 32 << 20):
                with image.open("wb") as stream:
                    stream.truncate(size)
                result = run("missing.iso", image)
                self.assertEqual(result.returncode, 1)
                self.assertIn("program text", result.stderr)

    def check_queries(self, program, *options):
        result = run(DISC, program, *options)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        stats = {k: int(v) for k, v in (line.split("=") for line in result.stdout.splitlines())}
        self.assertEqual(stats["courses"], 42)
        self.assertEqual(stats["grid.within_1m"], 201)
        self.assertEqual(stats["grid.different_triangle"], 5)
        cases = {"grid_lift": (228, 222), "grid_high": (228, 228), "middle": (6055, 5632),
                 "edge": (12110, 628), "below": (42, 0)}
        if "--triangles" in options:
            cases["centroid"] = (708886, 708779)
            self.assertEqual(stats["materials"], 11)
        else:
            self.assertNotIn("centroid.calls", stats)
            self.assertEqual(stats["materials"], 9)
        if "--lines" in options:
            self.assertEqual(stats["lines.sets"], 168)
            self.assertEqual(stats["lines.raw_points"], 8219)
            self.assertEqual(stats["lines.retained_points"], 8097)
            self.assertEqual(stats["lines.pit_surfaces"], 354)
            self.assertEqual(stats["lines.dropped"], 4)
            self.assertEqual(stats["lines.retried"], 1)
            cases.update(test_grid=(223, 223), test_place=(223, 223),
                         lines=(336, 207), line_fields=(146082, 146082),
                         places=(8060, 8058), along=(7644, 7644), profile=(198240, 198240))
        for key, (calls, hits) in cases.items():
            self.assertEqual(stats[key + ".calls"], calls, key)
            self.assertEqual(stats[key + ".hits"], hits, key)
            self.assertEqual(stats[key + ".different"], 0, key)
        self.assertEqual(stats["crs/tt_apricot.missed"], 1)
        self.assertEqual(stats["crs/tt_newyork.missed"], 5)
        self.assertEqual(sum(v for k, v in stats.items() if k.endswith(".distant")), 21)

    @unittest.skipUnless(DISC and STATES and has_ram(STATES, "right0"),
                         "Set TTR_DISC and supply the right0 race image under TTR_STATES")
    def test_captured_program(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = ram_fixture(STATES, "right0", tmp)
            self.check_queries(dest, "--lines")
            result = run(DISC, dest, "--recovery")
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
            self.assertIn("recovery.calls=1438\n", result.stdout)
            self.assertIn("recovery.different=0\n", result.stdout)

    @unittest.skipUnless(DISC, "Set TTR_DISC to the US disc")
    def test_driving_lines(self):
        self.check_queries(self.program(), "--lines")

    @unittest.skipUnless(DISC, "Set TTR_DISC to the US disc")
    def test_all_course_objects(self):
        # Includes the Deep Forest moving cone whose placement cast misses.
        result = run(DISC, self.program(), "--objects")
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn("courses=42 layouts=77 common=380 section=562 fixed=341 off_road=57 "
                      "moving_off_road=1 states=80825 differences=0", result.stdout)

    @unittest.skipUnless(DISC, "Set TTR_DISC to the US disc")
    def test_all_triangle_centroids(self):
        self.check_queries(self.program(), "--triangles")


if __name__ == "__main__":
    unittest.main()
