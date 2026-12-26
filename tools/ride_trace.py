"""Read the US TT chase HUD from 640x480 gameplay video. See docs/REFERENCE.md."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median
import subprocess
import sys


# Seven-segment centers clockwise from the top, then the middle. The glyphs slant.
SPEED = ((586, 384), (593, 391), (590, 409), (581, 417), (573, 408), (576, 391), (584, 400))
GEAR = ((590, 290), (596, 296), (594, 310), (585, 316), (580, 310), (581, 296), (589, 303))
DIGITS = {s: str(i) for i, s in enumerate((
    "abcdef", "bc", "abdeg", "abcdg", "bcfg", "acdfg", "acdefg", "abc", "abcdefg", "abcdfg"
))}
DIGITS[""] = ""  # Leading blank or transition between gears.
WIDTH, HEIGHT = 640, 480


def pixel(x, y):
    return 3 * (y * WIDTH + x)


def digit(rgb, centers, dx=0):
    # Sample green in the white readout. Leave ambiguous or invalid glyphs unknown.
    lit = ""
    for letter, (x, y) in zip("abcdefg", centers):
        level = sum(rgb[pixel(x + dx + i, y + j) + 1] for i in (-1, 0, 1) for j in (-1, 0, 1)) / 9
        if 110 < level < 148:
            return None
        if level >= 148:
            lit += letter
    return DIGITS.get(lit)


def speed(rgb):
    digits = [digit(rgb, SPEED, dx) for dx in (-62, -31, 0)]
    if None in digits or not digits[-1] or (digits[0] and not digits[1]):
        return None
    return int("".join(digits))


# Fixed major marks at 0, 3, 6, 9 and 12 are always visible. Only count minor
# marks and reject discontinuous bars. Tick 21 is the first minor past the 6.
def tick_samples(tick):
    angle = math.radians(135 + 4.5 * tick)
    return [pixel(round(537.5 + r * math.cos(angle)), round(395 + r * math.sin(angle))) + 1
            for r in range(51, 58)]


TICKS = {i: tick_samples(i) for i in range(1, 40) if i % 10}


def tach(rgb):
    last = None
    gap = False
    for i, indices in TICKS.items():
        lit = sum(rgb[k] for k in indices) >= 130 * len(indices)
        if not lit:
            gap = True
        elif gap:
            return None
        else:
            last = i
    return last


def tail_offset(rgb):
    """Screen-space marker for the red RSV1000R Factory and first suit at Fuji."""
    tail, tire = [], []
    for y in range(304, 340, 2):
        for x in range(248, 393, 2):
            pos = pixel(x, y)
            r, g, b = rgb[pos:pos + 3]
            if r >= 120 and r >= g + 60 and r >= b + 45:
                tail.append(x)
    for y in range(435, 447, 2):
        for x in range(248, 393, 2):
            pos = pixel(x, y)
            if max(rgb[pos:pos + 3]) < 28:
                tire.append(x)
    if 70 <= len(tail) <= 310 and 60 <= len(tire) <= 170:
        return median(tail) - median(tire)
    return None


def frames(path):
    path = str(path.resolve(strict=True))
    meta = json.loads(subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
        "stream=width,height:frame=best_effort_timestamp_time", "-of", "json", path
    ]))
    if not meta.get("streams") or not meta.get("frames"):
        raise ValueError("No video frames")
    stream = meta["streams"][0]
    if (stream["width"], stream["height"]) != (WIDTH, HEIGHT):
        raise ValueError("Expected a 640x480 capture")
    command = ["ffmpeg", "-v", "error", "-nostdin", "-i", path, "-map", "0:v:0",
               "-fps_mode", "passthrough", "-pix_fmt", "rgb24", "-f", "rawvideo", "-"]
    size = WIDTH * HEIGHT * 3
    with subprocess.Popen(command, stdout=subprocess.PIPE) as proc:
        for i, frame in enumerate(meta["frames"]):
            rgb = proc.stdout.read(size)
            if len(rgb) != size or "best_effort_timestamp_time" not in frame:
                raise ValueError(f"Missing pixels or timestamp at frame {i}")
            yield i, frame["best_effort_timestamp_time"], rgb
        if proc.stdout.read(1) or proc.wait():
            raise ValueError("Decoded video disagrees with frame list")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("--aprilia", action="store_true", help="track the red Factory tail in pixels")
    args = parser.parse_args()
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(["frame", "pts_s", "gear", "mph", "last_minor_tick", "tail_minus_tire_px"])
    try:
        for i, pts, rgb in frames(args.clip):
            gear = digit(rgb, GEAR)
            valid = gear in ("1", "2", "3", "4", "5", "6")
            out.writerow([i, pts, gear if valid else None, speed(rgb) if valid else None,
                          tach(rgb) if valid else None, tail_offset(rgb) if args.aprilia else None])
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
