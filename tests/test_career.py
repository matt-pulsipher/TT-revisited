"""Owner-disc integration tests. Use fresh TT rider slots, no display or reference dumps."""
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


class ReleaseTest(unittest.TestCase):
    def test_disc_identification(self):
        subprocess.run([BUILD / ("tt_tour_test" + SUFFIX), "--releases"], check=True, timeout=30)


class CareerChecks:
    def check_disc(self, target, *args, slot=False, timeout=600):
        with tempfile.TemporaryDirectory() as folder:
            command = [BUILD / ("tt_" + target + "_test" + SUFFIX), self.disc]
            if slot:
                command.append(folder)
            stubs = Path(folder) / "unresolved.log"
            env = dict(os.environ, GT4R_STUB_LOG=str(stubs)) if target == "menu" else None
            result = subprocess.run([*command, *args], capture_output=True, text=True, env=env, timeout=timeout)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            if stubs.exists():
                self.assertEqual(stubs.read_text()[:1500], "", "Unresolved menu calls")
            return result.stdout

    def test_rules_and_rider_files(self):
        self.check_disc("tour", slot=True)

    def test_player_devices(self):
        self.check_disc("device")

    def test_garage_and_riders(self):
        self.check_disc("menu", slot=True)

    def test_pad_options(self):
        self.check_disc("menu", "--pads", slot=True)

    def test_garage_history(self):
        self.check_disc("menu", "--history", slot=True)

    def test_course_rankings(self):
        self.check_disc("menu", "--ranks", slot=True)

    def test_reward_scripts(self):
        self.check_disc("menu", "--awards", slot=True)

    def test_driven_championship(self):
        self.check_disc("menu", "--cup", slot=True)

    def test_movie_audio(self):
        self.check_disc("movie")

    def test_sound_banks_and_listener(self):
        self.check_disc("audio")

    def test_starts_and_machines(self):
        for scenario in ("starts", "bikes"):
            with self.subTest(scenario=scenario):
                self.check_disc("ride", scenario)

    def test_challenge_starts(self):
        self.assertIn(self.grids, self.check_disc("ride", "challenges"))
        self.check_disc("ride", "tz250")

    def test_challenge_wins(self):
        for mode in ("pursuit", "pursuit_line"):
            with self.subTest(mode=mode):
                self.check_disc("ride", mode)

    def test_fixed_tmax_controls(self):
        self.check_disc("ride", "tmax_challenge")

    def test_replays(self):
        self.check_disc("ride", "replay")

    def test_school_guides(self):
        result = self.check_disc("ride", "school")
        self.assertEqual(result.count(" ms, medal "), 40)

    def test_four_bike_circuits(self):
        result = self.check_disc("ride", "all", timeout=1800)
        self.assertEqual(result.count(" count=4 "), 37)

    def test_card_copies(self):
        variable = f"TTR_{self.zone}_CARD"
        if not os.environ.get(variable):
            self.skipTest(f"Set {variable} to a matching PS2 card image")
        source = Path(os.environ[variable])
        original = source.read_bytes()
        program = BUILD / ("tt_tour_test" + SUFFIX)

        def copies(card):
            with tempfile.TemporaryDirectory() as out:
                run = subprocess.run([program, self.disc, "--card", card, out], capture_output=True,
                                     text=True, timeout=120)
                self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
                self.assertEqual((Path(out) / f"TT-{self.zone}-1.ps2").read_bytes(), card.read_bytes())
                self.assertEqual(len(list(Path(out).glob("*.ps2"))), 5)

        copies(source)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            if len(original) == 16384 * 528:
                flat = root / "rider.mcd"
                flat.write_bytes(b"".join(original[i:i+512] for i in range(0, len(original), 528)))
                copies(flat)
            for i, bad in enumerate((original[:4096], bytes(len(original)), original[:-1])):
                path = root / f"short{i}.ps2"
                path.write_bytes(bad)
                run = subprocess.run([program, self.disc, "--import-card", path, root], capture_output=True,
                                     text=True, timeout=90)
                self.assertEqual(run.returncode, 1, run.stdout + run.stderr)
                self.assertEqual(list(root.rglob("*.ttr")), [])
        self.assertEqual(source.read_bytes(), original)


@unittest.skipUnless(DISC, "Set TTR_DISC to the TT US 1.00 ISO")
class CareerTest(CareerChecks, unittest.TestCase):
    disc = DISC
    zone = "US"
    grids = "solo=8 one=68 two=16"

    @unittest.skipUnless(os.environ.get("TTR_TMAX_CARD"), "requires the suspended US TMAX .ps2 card")
    def test_suspended_card(self):
        card = Path(os.environ["TTR_TMAX_CARD"])
        original = card.read_bytes()
        program = BUILD / ("tt_tour_test" + SUFFIX)
        with tempfile.TemporaryDirectory() as out:
            run = subprocess.run([program, DISC, "--card", card, out], capture_output=True, text=True, timeout=120)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            if os.environ.get("TTR_US_CARD"):
                # An intact garage from a different save revision must
                # be rejected before any profile is created.
                with tempfile.TemporaryDirectory() as other:
                    subprocess.run([program, DISC, "--card", os.environ["TTR_US_CARD"], other],
                                   check=True, timeout=120)
                    name = "BASCUS-97502GAMEDATA"
                    mixed = Path(other) / "mixed" / name
                    mixed.mkdir(parents=True)
                    (mixed / name).write_bytes((Path(out) / "extracted" / name / name).read_bytes())
                    (mixed / "garage").write_bytes((Path(other) / "extracted" / name / "garage").read_bytes())
                    run = subprocess.run([program, DISC, "--import-card", mixed, other], capture_output=True,
                                         text=True, timeout=90)
                    self.assertEqual(run.returncode, 1, run.stdout + run.stderr)
                    self.assertIn("garage does not belong", run.stderr)
                    self.assertEqual(list(Path(other).rglob("*.ttr")), [])
            subprocess.run([program, DISC, "--import-card", card, out], check=True, timeout=90)
            rider = (Path(out) / "riders/rider-1.ttr").read_bytes()
            self.assertIn(b"[series]\nid = tt_tmax\nround = 1\n", rider)
        self.assertEqual(card.read_bytes(), original)


@unittest.skipUnless(EU, "Set TTR_DISC_EU to the TT Europe 1.00 ISO")
class EuropeanCareerTest(CareerChecks, unittest.TestCase):
    disc = EU
    zone = "EU"
    grids = "solo=8 one=69 two=16"


@unittest.skipUnless(JP, "Set TTR_DISC_JP to the TT Japan 1.02 ISO")
class JapaneseCareerTest(CareerChecks, unittest.TestCase):
    disc = JP
    zone = "JP"
    grids = "solo=8 one=65 two=13"


if __name__ == "__main__":
    unittest.main()
