"""Uninterrupted original steps with the external inputs left in the capture."""
import csv
import io
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_diff import extract, STATES

ROOT = Path(__file__).resolve().parents[1]
TRACE = ROOT / "build" / ("tttrace.exe" if sys.platform == "win32" else "tttrace")


# Sweep calls and number of checked outputs per entry, including nested calls.
PHASES = {
    "antilock": (10650, 9), "attitude": (6144, 22), "auto_tuck": (16384, 1), "axle": (16384, 21),
    "balance": (12288, 5), "bars": (11072, 3), "body_pass": (2048, 588), "brake": (12800, 4),
    "bump": (2048, 20), "cap": (12288, 8), "control_to_force": (4096, 581), "cue_setup": (543, 447),
    "draw": (12288, 1), "drift": (8704, 4), "engage": (12800, 5), "engine": (16384, 22),
    "export_pose": (4096, 26), "flaps": (2048, 5), "follow": (6144, 7), "force_pass": (8192, 579),
    "forward": (12288, 3), "gauges": (16384, 2), "grip": (12800, 4), "ground": (6144, 15),
    "heat": (2048, 2), "history": (2048, 33), "hit_clear": (2048, 1), "hubs": (6144, 6),
    "impact": (4096, 3), "import_pose": (4096, 26), "indicators": (12288, 4), "lateral": (12800, 13),
    "longitudinal": (12800, 8), "movement": (12288, 11), "moving_part": (4096, 4), "pad": (6144, 2),
    "pedals": (16384, 12), "pose": (6144, 27), "prepare": (4096, 23), "projection": (22144, 1),
    "recovery": (2048, 2), "rims": (16384, 2), "road_probe": (4096, 17), "rolling": (8192, 3),
    "scooter_gear": (6144, 2), "service": (2048, 2), "shift": (22528, 4), "slide": (6144, 9),
    "slip": (8704, 8), "sound": (6144, 4), "speeds": (6144, 22), "steering": (19264, 6),
    "suspension": (6144, 18), "sway": (6144, 2), "tach": (16384, 2), "terrain": (6144, 6),
    "torques": (16384, 2), "traction": (10650, 3), "traffic": (4096, 42), "vectoring": (16384, 2),
    "wear": (4096, 6), "wheel_steer": (8192, 10), "yaw": (12288, 8),
}


FALLS = {"right0": 2, "left0": 1, "coast0": 0, "hbrake0": 0, "scoot0": 1, "fall1": 1}
IMPACTS = {"right0": 9, "left0": 167, "scoot0": 20, "fall1": 247}


def run(*args):
    return subprocess.run([TRACE, *args], capture_output=True, text=True, timeout=120)


class Arguments(unittest.TestCase):
    def test_bad_count(self):
        self.assertEqual(run().returncode, 2)
        for args in (("--pcsx2", "--csv", "before.ram", "1"), ("--recording", "before.ram", "after.ram")):
            result = run(*args)
            self.assertEqual(result.returncode, 2)
            self.assertNotIn(args[0], result.stderr)
        for count in ("0", "-2", "1a", "1000001"):
            result = run("missing", count)
            self.assertEqual(result.returncode, 1)
            self.assertIn("steps", result.stderr)


@unittest.skipUnless(STATES, "Set TTR_STATES to the Fuji captures")
class Runs(unittest.TestCase):
    def test_synthetic_modes(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = run("--sweep", extract(tmp, "right0"))
            self.assertEqual(r.returncode, 0, r.stderr)
            data = {k: int(v) for k, v in (line.split("=") for line in r.stdout.splitlines())}
            for k, (calls, fields) in PHASES.items():
                self.assertEqual(data[f"phase.{k}.calls"], calls, k)
                self.assertEqual(data[f"phase.{k}.compared"], fields * calls, k)
                self.assertEqual(data[f"phase.{k}.mismatches"], 0, k)
            self.assertEqual(data["branch.hit_bias"], 312)
            for k in ("angle", "velocity", "scalar", "vector", "zero_fade", "speed_slip", "ratio_slip",
                      "dynamic", "lock", "tuck", "same_sign", "counter", "hit_bias", "alternate", "special",
                      "reduced_balance", "fallen", "stop", "no_terrain", "bottomed", "clipped",
                      "lift", "landing", "free", "grid_align", "pitch_return", "reverse", "odometer",
                      "change_probe", "notify_player", "free_roll", "snap_bank", "front_air", "rear_air",
                      "draft", "condition", "tread", "secondary", "no_gear", "air", "low_latch", "stopped",
                      "clutch_0", "clutch_1", "clutch_2", "clutch_3", "scooter", "clutch_change", "upshift", "downshift",
                      "handicap", "hill_hold", "engage", "nudge", "recheck", "rumble", "smoke",
                      "view_0", "view_1", "view_2", "draw_0", "draw_2", "draw_3", "draw_4",
                      "compliance", "speed_cap", "cap_brake", "corner_hold", "drive_latch", "drive_cut", "drive_blip",
                      "brake_latch", "brake_fast", "brake_slow", "stability", "rear_brake", "analog_clutch",
                      "pedal_change", "back_axis", "tuck_set", "tuck_clear", "max_heat", "tire_alert",
                      "request_service", "impact_0", "impact_1", "impact_2"):
                self.assertGreater(data[f"branch.{k}"], 0)

    def test_bike_contacts_and_penalties(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = run("--contacts", extract(tmp, "right0"))
            self.assertEqual(r.returncode, 0, r.stderr)
            values = {k: int(v) for k, v in (line.split("=") for line in r.stdout.splitlines())}
            self.assertEqual(values["collision.bodies"], 8192)
            self.assertEqual(values["collision.compared"], 386566)
            self.assertEqual(values["collision.pair_hits"], 2402)
            self.assertEqual(values["collision.holds"], 158)
            self.assertEqual(values["collision.wall_hits"], 0)
            self.assertEqual(values["penalty.compared"], 65536)
            for k in ("timed", "flagged", "invalid", "objects"):
                self.assertGreater(values["penalty." + k], 0)
            for k in ("collision", "penalty", "phase.impact", "phase.import_pose", "phase.export_pose"):
                self.assertEqual(values[k + ".mismatches"], 0)

    def test_ports_and_recorder(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = extract(tmp, "right0")
            for mode, checks in (("ports", {"calibration.cases": 65536, "calibration.compared": 2293760,
                                             "calibration.mismatches": 0, "port.cases": 86016, "port.compared": 1376256,
                                             "port.drive": 76188, "port.watch": 9828, "port.wheels": 52224,
                                             "port.wheel_drive": 50382, "port.wheel_watch": 1842,
                                             "port.wheel_compared": 835584, "port.mismatches": 0}),
                                 ("replay", {"replay.frames": 16384, "replay.bytes": 216091, "replay.fields": 524288,
                                             "replay.short": 1548, "replay.mismatches": 0})):
                result = run("--" + mode, base)
                self.assertEqual(result.returncode, 0, result.stderr)
                values = dict(line.split("=") for line in result.stdout.splitlines())
                for key, expected in checks.items():
                    self.assertEqual(int(values[key]), expected)
            path = Path(tmp) / "frames.pad"
            path.write_bytes((bytes([0, 0, 0, 6]) + bytes(12)) * 3)
            self.assertNotEqual(run("--inputs", path, "--csv", base, "2").returncode, 0)
            ok = run("--inputs", path, "--paired", base, "3")
            self.assertEqual(ok.returncode, 0, ok.stderr)

    def test_timing(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = run("--timing", extract(tmp, "right0"))
            self.assertEqual(r.returncode, 0, r.stderr)
            values = dict(line.split("=") for line in r.stdout.splitlines())
            for key, total in dict(compared=411613, mismatches=0, group=6552, pair=9832, anchored=2142,
                                   cross=8192, multiple=499, split=733, start=345, lap=974, section=374, goal=861,
                                   finishes=1109, split_fields=81920, result_fields=40960).items():
                self.assertEqual(int(values["timing." + key]), total, key)

    def test_rider_decisions(self):
        for name in ("right0", "scoot0"):
            with self.subTest(start=name), tempfile.TemporaryDirectory() as tmp:
                result = run("--drivers", extract(tmp, name))
                self.assertEqual(result.returncode, 0, result.stderr)
                h = dict(line.split("=") for line in result.stdout.splitlines())
                for stage in ("decision", "apply", "launch", "suggest"):
                    self.assertEqual(int(h["driver." + stage]), 4096)
                for branch in ("avoid", "station", "following_input", "bank", "reverse", "stop", "pit"):
                    self.assertGreater(int(h["driver." + branch]), 0)
                self.assertEqual(int(h["driver.follow_limit"]), 373)
                self.assertEqual(int(h["driver.compared"]), 10469376)
                self.assertEqual(int(h["driver.mismatches"]), 0)

    def test_paired_machines(self):
        for name, falls in FALLS.items():
            with self.subTest(start=name), tempfile.TemporaryDirectory() as tmp:
                result = run("--paired", extract(tmp, name), "600")
                self.assertEqual(result.returncode, 0, result.stderr)
                data = dict(line.split("=") for line in result.stdout.splitlines())
                self.assertEqual(data["mode"], "FreeRun")
                self.assertEqual(int(data["conductor_bytes"]), 600 * 0x241D0)
                self.assertLess(int(data["remaining_instructions"]), int(data["original_instructions"]))
                for counter in ("clock", "order", "gaps", "station"):
                    self.assertEqual(int(data["native." + counter]), 1200 if counter == "station" else 600)
                extra = dict(controls=600, tuck=600, driver=600, apply=600, suggest=1200,
                             history=1200 + falls, recovery=1200 - falls, traffic=600,
                             export_pose=600+falls, import_pose=600, impact=1200+IMPACTS.get(name, 0))
                self.assertEqual(int(data.get("native.relocate_original", 0)), falls)
                self.assertEqual(int(data.get("native.penalty", 0)), IMPACTS.get(name, 0))
                for phase in ("controls", "tuck", "gauges", "prepare", "steering", "slip", "assists", "force",
                              "body", "wear", "history", "recovery", "traffic", "export_pose", "import_pose",
                              "impact", "flaps", "heat", "driver", "apply", "suggest", "moving_part", "service", "hit_clear", "hull"):
                    calls = extra.get(phase, 1200)
                    self.assertEqual(int(data["native." + phase]), calls, phase)

    def test_held_inputs(self):
        for name, falls in FALLS.items():
            with self.subTest(start=name), tempfile.TemporaryDirectory() as tmp:
                r = run("--csv", extract(tmp, name), "600")
                self.assertEqual(r.returncode, 0, r.stderr)
                h = dict(line.split("=") for line in r.stderr.splitlines())
                self.assertEqual(h["mode"], "FreeRun")
                self.assertEqual(int(h["driver.calls"]), 600)
                self.assertEqual(int(h["driver.compared"]), 383400)
                self.assertEqual(int(h["driver.relay_words"]), 1150200)
                self.assertEqual(int(h["driver.mismatches"]), 0)
                self.assertEqual(int(h["collision.bodies"]), 1200)
                self.assertEqual(int(h["collision.wall_hits"]), IMPACTS.get(name, 0))
                self.assertEqual(int(h["collision.pair_hits"]), 0)
                self.assertEqual(int(h["collision.compared"]), 84126 + 4 * IMPACTS.get(name, 0))
                self.assertEqual(int(h["collision.mismatches"]), 0)
                self.assertEqual(int(h["hull.transforms"]), 1200)
                self.assertEqual(int(h["hull.sweeps"]), 700 * falls)
                self.assertEqual(int(h["hull.crossings"])+int(h["hull.downward"]), 700 * falls)
                hull = {"right0": (84, 56), "left0": (84, 59), "scoot0": (79, 48), "fall1": (83, 56)}
                self.assertEqual((int(h["hull.crossings"]), int(h["hull.impulses"])), hull.get(name, (0, 0)))
                extra = dict(steering=600, pedals=600, auto_tuck=600, projection=2400, draw=2400, ground=1200 + falls,
                             pose=1200 + falls, hubs=1200 + 2 * falls, traffic=600, history=1200 + falls,
                             export_pose=600 + falls, import_pose=600, impact=1200 + IMPACTS.get(name, 0))
                skip = {"cue_setup", "shift" if name == "scoot0" else "scooter_gear"}
                for k, (_, fields) in PHASES.items():
                    if k in skip:
                        self.assertNotIn(f"phase.{k}.calls", h)
                        continue
                    calls = extra.get(k, 1200)
                    self.assertEqual(int(h[f"phase.{k}.calls"]), calls, k)
                    self.assertEqual(int(h[f"phase.{k}.compared"]), fields * calls, k)
                    self.assertEqual(int(h[f"phase.{k}.mismatches"]), 0, k)
                rows = list(csv.DictReader(io.StringIO(r.stdout)))
                self.assertEqual(len(rows), 1200)
                for i in range(2):
                    section = {k.split(".")[-1]: int(v) for k, v in h.items() if k.startswith(f"slot.{i}.")}
                    events = falls if i == 0 else 0
                    self.assertEqual(section["falls"], events)
                    self.assertEqual(section["recoveries"], events)
                    self.assertEqual(section["separated"], 72 * events)
                    self.assertEqual(section["fall_setups"], events)
                    self.assertEqual(section["segment_steps"], 33 * section["separated"])
                    self.assertEqual(section["grip_words"], 12 * 600)
                    self.assertEqual(section["grip_mismatches"], 0)
                    self.assertEqual(section["shift_words"], 29 * (600 - section["separated"]))
                    self.assertEqual(section["shift_mismatches"], 0)
                    self.assertEqual(section["fall_mismatches"], 0)
                    counts = {"right0": (378, 769, 233, 527089), "left0": (292, 429, 136, 284968),
                              "scoot0": (198, 431, 118, 248588), "fall1": (210, 424, 140, 281741)}
                    self.assertEqual(tuple(section[k] for k in ("support_points", "impact_points", "penetrations",
                                                               "fall_words")), counts[name] if events else (0,)*4)
                    self.assertEqual(section["solves"], 600 - 70 * events)
                    self.assertEqual(section["target_words"], 56 * section["solves"])
                    self.assertEqual(section["bone_words"], 140 * section["solves"])
                    self.assertEqual(section["target_mismatches"] + section["bone_mismatches"], 0)
                    self.assertEqual(section["forces"], 600)
                    self.assertEqual(section["wheels"], 1200)
                    samples = rows[i::2]
                    self.assertEqual([int(s["step"]) for s in samples], list(range(1, 601)))
                    self.assertTrue(all(int(s["slot"]) == i for s in samples))
                    self.assertEqual(sum(bool(int(s["flags"]) & 4) for s in samples), section["fall_steps"])


if __name__ == "__main__":
    unittest.main()
