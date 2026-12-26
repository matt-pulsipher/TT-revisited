"""Single and continuous steps against the private instruction fixtures in docs/specs/physics.md."""
import csv
import io
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import zipfile

from ram_fixture import ram_fixture


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import compare_programs

DIFF = ROOT / "build" / ("ttdiff.exe" if sys.platform == "win32" else "ttdiff")
STATES = os.environ.get("TTR_STATES")


def run_diff(*args):
    return subprocess.run([DIFF, *args], capture_output=True, text=True, timeout=30)


class InputTest(unittest.TestCase):
    def test_profile_ranges(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "example.profile"
            path.write_text("instructions=5\ninstructions=4\npc,hits\n100004,2\n100008,4\n100010,3\n")
            hits = compare_programs.read_profiles([path, path])
            self.assertEqual(sum(hits.values()), 18)
            # 100004 is inside the first function. Its exclusive end 100008 is in a gap.
            ranges = {0x100000: 0x100008, 0x100010: 0x100020}
            self.assertEqual(compare_programs.executed_ranges(ranges, hits), {0x100000: 4, 0x100010: 6})
            for tail in ("", "100004,1", "100003,2", "100004,1\n100004,1", "57866c,2"):
                path.write_text("instructions=2\npc,hits\n" + tail)
                with self.assertRaises(ValueError):
                    compare_programs.read_profiles([path])

    def test_jump_relocation(self):
        def words(*values):
            return struct.pack("<" + "I" * len(values), *values)

        call = 3 << 26
        left = words(call | 4, 0)
        right = words(call | 8, 0)
        targets = {16: 32}
        changes = compare_programs.changed_jumps
        self.assertEqual(changes(left, left, targets), 0)
        self.assertEqual(changes(left, right, targets), 1)
        self.assertIsNone(changes(left, right, {}))
        self.assertIsNone(changes(left, words(call | 8, 1), targets))
        self.assertIsNone(changes(left, words((2 << 26) | 8, 0), targets))
        self.assertIsNone(changes(left, right[:4], targets))

    def test_archive_is_only_a_test_fixture(self):
        # The test loader can stage an old archived observation. Passing
        # that same archive to the tool must fail before program validation.
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            scratch = folder / "staged"
            scratch.mkdir()
            archive = folder / "trial.p2s"
            with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as out:
                out.writestr("eeMemory.bin", bytes(32 << 20))
            result = run_diff(archive)
            self.assertEqual(result.returncode, 1)
            self.assertIn("raw EE RAM", result.stderr)
            ram = ram_fixture(folder, "trial", scratch)
            self.assertEqual(ram.stat().st_size, 32 << 20)
            self.assertIn("program text", run_diff(ram).stderr)
            # A flat fixture always takes precedence over the archive.
            flat = folder / "trial.ram"
            flat.write_bytes(b"short")
            with self.assertRaisesRegex(ValueError, "Wrong fixture size"):
                ram_fixture(folder, "trial", scratch)

    def test_bad_inputs(self):
        self.assertEqual(run_diff().returncode, 2)
        self.assertEqual(run_diff("--series").returncode, 2)
        self.assertEqual(run_diff("--pcsx2", "before.ram").returncode, 2)
        self.assertEqual(run_diff("--series", "before").returncode, 2)
        self.assertEqual(run_diff("before", "next", "last").returncode, 2)
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "invalid"
            f.write_bytes(bytes(512))
            result = run_diff(f)
            self.assertEqual(result.returncode, 1)
            self.assertIn("32 MiB", result.stderr)
            with f.open("wb") as stream:
                stream.truncate(32 * 1024 * 1024)
            result = run_diff(f)
            self.assertEqual(result.returncode, 1)
            self.assertIn("program text", result.stderr)
            result = subprocess.run([sys.executable, "-I", ROOT / "tools/compare_programs.py",
                                     "us", f, f], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 2)
            self.assertIn("Wrong us code", result.stderr)


def extract(tmp, name):
    return ram_fixture(STATES, name, tmp)


@unittest.skipUnless(STATES, "Set TTR_STATES to the private Fuji state series")
class FrameTest(unittest.TestCase):
    def report(self, *args):
        result = run_diff(*args)
        self.assertEqual(result.returncode, 0, result.stderr)
        return self.parse(result.stdout)

    def parse(self, text):
        header, table = text.split("field,", 1)
        info = dict(line.split("=") for line in header.splitlines())
        rows = {r["field"]: r for r in csv.DictReader(io.StringIO("field," + table))}
        self.assertEqual(len(rows), 34)
        return {k: float(v) for k, v in info.items()}, rows

    def series(self, *frames, rider=False):
        options = ["--rider"] if rider else []
        result = run_diff("--series", *options, *frames)
        self.assertEqual(result.returncode, 0, result.stderr)
        blocks = result.stdout.split("step_index=")
        self.assertEqual(blocks[0], "")
        self.assertEqual(len(blocks), len(frames))
        return [self.parse("step_index=" + block) for block in blocks[1:]]

    def check_roll(self, h, rows):
        # Independent double-precision prediction from the *previous* PCSX2 state.
        # These series have constant request, no contact bias or special roll path.
        before = {k: float(v["before"]) for k, v in rows.items()}
        dt, u = h["dt_s"], before["lean_request"]
        angle, rate = before["roll_rad"], before["roll_rate"]
        relative = angle - before["ground_roll_rad"]
        target = -math.atan(u * h["lean_target_tan"])
        moment = before["roll_moment"]
        self.assertIn(h["flags"], (0, 2))
        self.assertEqual(h["special_roll"], 0)
        self.assertGreater(before["speed_mps"], 10 / 3.6)
        drive = moment / 1225 - (target - relative) * h["angle_gain"] + rate * h["rate_gain"] / math.tau
        drive = max(-1, min(1, drive))
        reduced = h["flags"] == 2
        torque = moment - 1225 * drive * (0.8 if reduced else 1)
        rate += dt * (h["roll_gain_a"] + h["roll_gain_b"]) * torque
        x, v = before["lean_follower"], h["follower_rate"]
        goal = (0.7 * u + 0.3 * drive) * (0.5 if reduced else 1)
        damping = 15 if (goal - x) * x < 0 and abs(relative) < math.radians(40) else 5
        v += dt * (30 * (goal - x) - damping * v)
        new_x = x + dt * max(-50, min(50, v))
        if (new_x - goal) * (x - goal) < 0:
            new_x = goal
        for field, value in (("roll_rate", rate), ("roll_rad", angle + rate * dt), ("lean_follower", new_x)):
            self.assertAlmostEqual(value, float(rows[field]["observed"]), delta=2e-7, msg=field)

    def check_front_and_rear(self, h, rows):
        # Local identities on PCSX2 values. The observed command, peaks and
        # fade are inputs here, so this isolates projection and camber.
        obs = {k: float(v["observed"]) for k, v in rows.items()}
        road = float(rows["ground_roll_rad"]["before"])
        bank = float(rows["roll_rad"]["before"]) - road
        c, b = obs["steer_command"], h["bank_cos"]
        self.assertAlmostEqual(b, math.cos(bank), delta=2e-7)
        steer = c * h["rake_cos"] * (b if c * bank > 0 else 3 - 2 * b)
        self.assertAlmostEqual(obs["front_steer"], steer, delta=1e-7)
        self.assertEqual(obs["rear_steer"], 0)
        for end in ("front", "rear"):
            angle = obs["roll_rad"] - road
            if end == "front":
                angle -= c * b * h["rake_sin"]
            speed = abs(float(rows[end + "_rim_mps"]["before"])) * 3.6
            fade = max(0, min(1, (speed - 10) / 50))
            camber = max(-1, min(1, -0.025 * math.degrees(angle))) * 0.6 * fade
            force = camber * h[end + "_observed_fade"] * h[end + "_observed_peak_n"]
            self.assertAlmostEqual(obs[end + "_camber_n"], force, delta=0.001)

    def test_three_bikes(self):
        for name, kg, radius in (("right", 185, .3129), ("left", 185, .3129), ("coast", 185, .3129),
                                 ("hbrake", 227, .331805), ("scoot", 174, .2414)):
            with self.subTest(series=name), tempfile.TemporaryDirectory() as tmp:
                frames = [extract(tmp, name + str(i)) for i in range(4)]
                for a, b in zip(frames, frames[1:]):
                    h, rows = self.report(a, b)
                    self.assertEqual((h["bike_kg"], h["mass_kg"], h["sprung_kg"]), (kg, kg+70, kg+32))
                    self.assertAlmostEqual(h["rear_radius_m"], radius, delta=1e-6)
                    self.assertEqual(h["player_cvt_calls"], int(name == "scoot"))
                    self.assertEqual(h["player_wheel_calls"], 2)
                    self.assertEqual(h["model_skips"], 2)
                    self.assertEqual(h["timer_calls"], 4)
                    self.check_roll(h, rows)
                    self.check_front_and_rear(h, rows)
                    for key, row in rows.items():
                        limit = 0.5 if key.endswith("_load_n") else 0.1 if key == "roll_moment" else 0.001
                        self.assertLess(float(row["abs_error"]), limit, key)
                    for key in ("lean_request", "ratio_factor", "throttle", "brake", "x_m", "z_m", "height_m"):
                        self.assertEqual(rows[key]["same_bits"], "1", key)
                    if name == "scoot":
                        self.assertLess(float(rows["ratio_factor"]["observed"]), float(rows["ratio_factor"]["before"]))
                if name == "left":
                    self.assertLess(float(rows["roll_rad"]["observed"]), -h["lean_target_limit_rad"])

    def test_continuous_steps(self):
        # The one-step tolerances above still apply when reloading each frame.
        # After several calls, camber force, load and moment can drift sooner
        # than position and speed. Bound each separately in the sustained run.
        limits = {"front_camber_n": 0.18, "rear_camber_n": 0.03, "roll_moment": 0.15,
                  "front_load_n": 0.51, "rear_load_n": 0.5, "speed_mps": 4e-6, "roll_rad": 1e-9}
        for name in ("right", "left", "coast", "hbrake", "scoot"):
            with self.subTest(series=name), tempfile.TemporaryDirectory() as tmp:
                frames = [extract(tmp, name + str(i)) for i in range(4)]
                reports = self.series(*frames)
                previous = None
                for n, (header, rows) in enumerate(reports, 1):
                    self.assertEqual(header["step_index"], n)
                    self.assertEqual(header["timer_calls"], 4)
                    self.assertEqual(header["model_skips"], 2)
                    self.assertEqual(header["player_cvt_calls"], int(name == "scoot"))
                    self.assertEqual(header["player_wheel_calls"], 2)
                    for key, row in rows.items():
                        if previous:
                            self.assertEqual(row["before"], previous[key]["step"], key)
                        self.assertLess(float(row["abs_error"]), limits.get(key, 0.001), key)
                    for key in ("x_m", "z_m", "height_m", "lean_request", "throttle", "brake"):
                        self.assertEqual(rows[key]["same_bits"], "1", key)
                    previous = rows
                if name == "right":
                    # A deliberately wrong observation may change the errors
                    # reported, but must have no effect on any later prediction.
                    altered = self.series(frames[0], frames[2], *frames[2:])
                    self.assertNotEqual(reports[0][1]["x_m"]["observed"], altered[0][1]["x_m"]["observed"])
                    self.assertEqual(reports[1:], altered[1:])

    def test_dynamic_rider(self):
        for name in ("right", "left", "coast", "hbrake", "scoot"):
            with self.subTest(series=name), tempfile.TemporaryDirectory() as tmp:
                frames = [extract(tmp, name + str(i)) for i in range(4)]
                observations = [self.report("--rider", a, b) for a, b in zip(frames, frames[1:])]
                continuous = self.series(*frames, rider=True)
                for reports in (observations, continuous):
                    for h, _ in reports:
                        self.assertEqual(h["model_skips"], 0)
                        self.assertEqual(h["timer_calls"], 4)
                        for i in (0, 1):
                            prefix = f"rider.{i}."
                            self.assertEqual(h[prefix + "mode"], i)
                            self.assertEqual(h[prefix + "solved"], 1)
                            self.assertEqual(h[prefix + "falling"], 0)
                            self.assertEqual(h[prefix + "compared"], 56)
                            self.assertEqual(h[prefix + "mismatches"], 0)
                            self.assertEqual(h[prefix + "bone_words"], 140)
                            self.assertEqual(h[prefix + "bone_mismatches"], 0)
                            self.assertEqual(h[prefix + "grip_mismatches"], 0)
                            self.assertLess(h[prefix + "max_m"], 0.00014 if i else 0.00009)
                            self.assertLess(h[prefix + "max_rad"], 0.00032 if i else 0.00027)
                    for a, b in zip(reports, reports[1:]):
                        self.assertNotEqual(a[0]["rider.0.buffer"], b[0]["rider.0.buffer"])
                if name == "right":
                    # A hardware program is needed here in addition to the EE code.
                    with frames[0].open("r+b") as stream:
                        stream.seek(0x618580)
                        stream.write(bytes(8))
                    self.assertIn("rotation programs", run_diff("--rider", frames[0]).stderr)

    def test_rider_fall_dispatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            for i, mode in enumerate((0, 2, 2, 0), 1):
                h, _ = self.report("--rider", extract(tmp, "fall" + str(i)))
                self.assertEqual(h["rider.0.mode"], mode)
                self.assertEqual(h["rider.0.solved"], int(mode == 0))
                self.assertEqual(h["rider.0.falling"], int(mode == 2))
                self.assertEqual(h["rider.0.segment_steps"], 33 if mode == 2 else 0)
                self.assertEqual(h["rider.0.fall_mismatches"], 0)
                self.assertEqual(h["rider.0.mismatches"], 0)
                self.assertEqual(h["rider.0.bone_words"], 140 if mode == 0 else 0)
                self.assertEqual(h["rider.0.bone_mismatches"], 0)

    def test_different_bike(self):
        with tempfile.TemporaryDirectory() as tmp:
            first, second, wrong = (extract(tmp, name) for name in ("left0", "left1", "hbrake0"))
            result = run_diff(first, wrong)
            self.assertEqual(result.returncode, 1)
            self.assertIn("same run", result.stderr)
            result = run_diff("--series", first, second, wrong)
            self.assertEqual(result.returncode, 1)
            self.assertIn("same run", result.stderr)

    def test_profile_keeps_player_probes(self):
        with tempfile.TemporaryDirectory() as tmp:
            frames = [extract(tmp, "right" + str(i)) for i in range(3)]
            regular = run_diff("--series", *frames)
            traced = run_diff("--series", "--profile", *frames)
            self.assertEqual(regular.returncode, 0, regular.stderr)
            self.assertEqual(traced.returncode, 0, traced.stderr)
            self.assertEqual(traced.stdout.partition("pc,hits\n")[0], regular.stdout)
            path = Path(tmp) / "right.profile"
            path.write_text(traced.stdout)
            hits = compare_programs.read_profiles([path])
            self.assertEqual(hits[0x2F2140], 2)
            self.assertGreaterEqual(hits[0x2FDF60], 2)
            for substituted in (0x504A80, 0x32EF68):
                self.assertNotIn(substituted, hits)

    def test_recovery(self):
        # Time-separated observations. No comparison between nonadjacent frames.
        with tempfile.TemporaryDirectory() as tmp:
            for i, flags, ticks in ((1, 0, 0), (2, 0x25, 71), (3, 5, 35), (4, 0, 0)):
                h, _ = self.report(extract(tmp, "fall" + str(i)))
                self.assertEqual((h["flags"], h["fall_timer"]), (flags, ticks))


if __name__ == "__main__":
    unittest.main()
