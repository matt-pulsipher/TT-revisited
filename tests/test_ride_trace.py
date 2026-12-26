"""Synthetic HUD tests and optional TT capture comparisons. No video fixtures in Git."""
import csv
import io
import os
from pathlib import Path
from statistics import median
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ride_trace as hud

RUNS = os.environ.get("TTR_RUNS")


def glyph(rgb, centers, segments, dx=0, value=210):
    for name, (x, y) in zip("abcdefg", centers):
        if name in segments:
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    p = hud.pixel(x + dx + i, y + j)
                    rgb[p:p + 3] = bytes([value]) * 3


class HudTest(unittest.TestCase):
    def setUp(self):
        self.rgb = bytearray([60]) * (640 * 480 * 3)

    def test_readout(self):
        self.assertIsNone(hud.speed(self.rgb))
        glyph(self.rgb, hud.GEAR, "abcdg")
        glyph(self.rgb, hud.SPEED, "acdefg", -31)
        glyph(self.rgb, hud.SPEED, "abcdfg")
        self.assertEqual(hud.digit(self.rgb, hud.GEAR), "3")
        self.assertEqual(hud.speed(self.rgb), 69)
        glyph(self.rgb, hud.SPEED, "bc", -62)
        self.assertEqual(hud.speed(self.rgb), 169)
        glyph(self.rgb, hud.SPEED, "b", value=125)
        self.assertIsNone(hud.speed(self.rgb))

    def test_ticks(self):
        def light(n):
            for index in hud.tick_samples(n):
                self.rgb[index] = 190
        for n in range(1, 21):
            light(n)
        self.assertEqual(hud.tach(self.rgb), 19)
        light(22)
        self.assertIsNone(hud.tach(self.rgb))
        light(21)
        self.assertEqual(hud.tach(self.rgb), 22)

    def test_marker(self):
        self.assertIsNone(hud.tail_offset(self.rgb))
        for x in range(300, 340):
            for y in range(435, 447):
                p = hud.pixel(x, y)
                self.rgb[p:p + 3] = bytes(3)
        for x in range(340, 380):
            for y in range(310, 330):
                self.rgb[hud.pixel(x, y)] = 180
        self.assertEqual(hud.tail_offset(self.rgb), 40)


@unittest.skipUnless(RUNS, "Set TTR_RUNS to the private Fuji recordings")
class FujiTest(unittest.TestCase):
    def read(self, stem, marker=False):
        clip = Path(RUNS) / (stem + ".mp4")
        if not clip.exists():
            self.skipTest(f"Missing {clip.name}")
        command = [sys.executable, ROOT / "tools" / "ride_trace.py", clip]
        if marker:
            command.append("--aprilia")
        result = subprocess.run(command, capture_output=True, text=True, timeout=90)
        self.assertEqual(result.returncode, 0, result.stderr)
        return list(csv.DictReader(io.StringIO(result.stdout)))

    def test_coast(self):
        def aligned(stem):
            rows = self.read(stem)
            start = next(i for i, r in enumerate(rows) if r["gear"] == "1" and r["mph"] == "38")
            samples = rows[start:start + 438]
            self.assertEqual(len(samples), 438)
            self.assertTrue(all(r["gear"] == "1" for r in samples))
            return [int(r["mph"]) for r in samples]
        first = aligned("coast")
        self.assertEqual(first, aligned("coast2"))
        self.assertEqual([first.index(mph) for mph in (37, 30, 20, 10, 8)], [20, 82, 198, 382, 437])

    def test_third_gear(self):
        for stem, mph in (("aprilia", 69), ("aprilia2", 69), ("honda3", 58), ("honda4", 58)):
            with self.subTest(clip=stem):
                rows = self.read(stem)
                # Require three stable frames on each side of the same tachometer transition.
                i = next(i for i in range(3, len(rows) - 2)
                         if all(r["gear"] == "3" for r in rows[i-3:i+3])
                         and [r["last_minor_tick"] for r in rows[i-3:i+3]] == ["19"] * 3 + ["21"] * 3)
                self.assertEqual(int(rows[i]["mph"]), mph)

    def test_steering(self):
        for stem, expected in (("straight", 0), ("turn", 23), ("turn2", 42), ("turn3", 42)):
            with self.subTest(clip=stem):
                rows = self.read(stem, marker=True)
                x = [float(row["tail_minus_tire_px"]) for row in rows[360:452]]
                base = median(x[:21])
                peak = max(median(x[i-2:i+3]) for i in range(20, 90))
                self.assertAlmostEqual(peak - base, expected, delta=2)


if __name__ == "__main__":
    unittest.main()
