"""Compare two TT race traces by exact step and slot.

Never shift the time axis or interpolate missing observations. A crossing
can be compared exactly only when both adjacent rows are present.
"""
import argparse
import csv
import json
import math
import struct
from pathlib import Path
from statistics import median

FIELDS = {
    "flags": "B", "timer": "H",
    "x_m": "f", "z_m": "f", "height_m": "f",
    "speed_mps": "f", "side_mps": "f", "roll_rad": "f",
    "heading_rad": "f", "steer": "f", "lean": "f",
    "follower": "f", "throttle": "f", "brake": "f",
    "rear_brake": "f", "engine_rad_s": "f", "ratio": "f",
    "front_load_n": "f", "rear_load_n": "f",
    "front_camber_n": "f", "rear_camber_n": "f",
    "station_m": "f", "lap": "h", "gear": "B",
    "source": "B", "driver": "B", "applied": "f",
    "front_pressure": "f", "rear_pressure": "f",
    "odometer_m": "f", "speed_display": "f",
}
# Optional race timing and the four little-endian controller words for slot 0.
RACE = {"race_ticks": "I", "sim_ticks": "I", "pace": "f", "station_mps": "f",
        "sector": "B", "place": "B", "reverse_count": "B", "race_flags": "B",
        "finished": "B", "invalid_lap": "B", "base_ms": "I", "best_ms": "I",
        "last_split_ms": "I", "penalty_ticks": "H"}
PAD = [f"pad{i}" for i in range(4)]
BONES = 20
POSE = ["rider_mode", "rider_buffer", *(f"bone{i}_{k}" for i in range(BONES)
                                      for k in ("x", "y", "z", "qx", "qy", "qz", "qw"))]


def binary32(text):
    # tttrace prints at least nine significant digits. Parse back at the
    # stored precision instead of measuring the shortening of decimal text.
    x = float(text)
    if not math.isfinite(x) or abs(x) > 3.40282347e38:
        raise ValueError("Sample outside the finite binary32 range")
    return struct.unpack("<f", struct.pack("<f", x))[0]


def read_rows(stream):
    rows = {}
    reader = csv.DictReader(stream)
    required = {"step", "slot", *FIELDS}
    if not required.issubset(reader.fieldnames or ()):
        raise ValueError("Expected TT race CSV columns")
    timing = set([*RACE, *PAD]).intersection(reader.fieldnames)
    if timing and len(timing) != len(RACE) + len(PAD):
        raise ValueError("Incomplete TT race columns")
    poses = set(POSE).intersection(reader.fieldnames)
    if poses and len(poses) != len(POSE):
        raise ValueError("Incomplete TT rider columns")
    for row in reader:
        i, n = int(row["slot"]), int(row["step"])
        if not 0 <= i < 6 or n < 1:
            raise ValueError("Invalid slot or step")
        entry = {key: (binary32(row[key]) if fmt == "f" else int(row[key])) for key, fmt in FIELDS.items()}
        if timing:
            entry.update((k, binary32(row[k]) if fmt == "f" else int(row[k])) for k, fmt in RACE.items())
            for k in PAD:
                entry[k] = int(row[k])
                if not 0 <= entry[k] < 2**32:
                    raise ValueError("Invalid pad word")
        if poses:
            entry.update((key, binary32(row[key]) if key.startswith("bone") else int(row[key])) for key in POSE)
            if entry["rider_buffer"] not in (0, 1):
                raise ValueError("Invalid rider buffer")
        if not all(map(math.isfinite, entry.values())):
            raise ValueError("Nonfinite sample")
        if "stable_reads" in row:
            entry["stable_reads"] = int(row["stable_reads"])
            if not 0 < entry["stable_reads"] <= int(row["reads"]):
                raise ValueError("Invalid read count")
        slot = rows.setdefault(i, {})
        if n in slot:
            raise ValueError("Repeated step for one slot")
        slot[n] = entry
    if not rows or set(rows) != set(range(len(rows))):
        raise ValueError("Missing slots")
    return rows


def distribution(values):
    data = sorted(values)
    return dict(median=median(data), p95=data[math.ceil(.95 * len(data)) - 1], maximum=data[-1])


def crossings(rows):
    return [n for n in sorted(rows) if n-1 in rows and rows[n]["lap"] == rows[n-1]["lap"] + 1]


def intervals(times, rows):
    return [b-a for a, b in zip(times, times[1:]) if rows[b]["lap"] == rows[a]["lap"] + 1]


def pose_error(a, b):
    worst_position, worst_angle = 0.0, 0.0
    for index in range(BONES):
        key = f"bone{index}_"
        distance = math.hypot(*(a[key+k] - b[key+k] for k in ("x", "y", "z")))
        worst_position = max(worst_position, distance)
        u, v = ([m[key+k] for k in ("qx", "qy", "qz", "qw")] for m in (a, b))
        length = math.hypot(*u) * math.hypot(*v)
        if not 0.95 < length < 1.05:
            raise ValueError("Invalid bone rotation")
        if u != v and u != [-x for x in v]:
            cosine = abs(sum(x*y for x, y in zip(u, v))) / length
            worst_angle = max(worst_angle, 2*math.acos(min(1.0, cosine)))
    return worst_position, worst_angle


def rider_report(a, b, samples):
    errors = {n: pose_error(a[n], b[n]) for n in samples}
    summary = dict(mode_disagreements=sum(a[n]["rider_mode"] != b[n]["rider_mode"] for n in samples),
                   buffer_disagreements=sum(a[n]["rider_buffer"] != b[n]["rider_buffer"] for n in samples))
    for name, detached in (("attached", False), ("detached", True)):
        frames = [n for n in samples if (a[n]["rider_mode"] == 2) == detached and
                  (b[n]["rider_mode"] == 2) == detached]
        if not frames:
            continue
        pos, turn = zip(*(errors[n] for n in frames))
        mismatches = sum(struct.pack("<f", a[n][k]) != struct.pack("<f", b[n][k]) for n in frames for k in POSE[2:])
        summary[name] = dict(frames=len(frames), transform_mismatches=mismatches,
                             worst_bone_m=distribution(pos), worst_bone_rad=distribution(turn),
                             maximum_m_at=frames[pos.index(max(pos))], maximum_rad_at=frames[turn.index(max(turn))])
    return summary


def report(observed, computed):
    if observed.keys() != computed.keys():
        raise ValueError("Different numbers of slots")
    last = max(computed[0])
    ticks = set(range(1, last + 1))
    result = {"steps": last, "slots": []}
    for i in sorted(computed):
        a, b = observed[i], computed[i]
        if b.keys() != ticks or not a.keys() <= ticks:
            raise ValueError("Incomplete simulation or observation outside simulation")
        samples = sorted(a)
        if not samples:
            raise ValueError("No matching samples")
        def error(n, field):
            return abs(a[n][field] - b[n][field])

        pos = [math.hypot(error(n, "x_m"), error(n, "z_m")) for n in samples]
        first, second = crossings(a), crossings(b)
        item = dict(slot=i, samples=len(a), missing=last-len(a),
                    single_read=sum(a[n].get("stable_reads") == 1 for n in samples),
                    position_m=distribution(pos), maximum_at=samples[pos.index(max(pos))],
                    observed_crossings=first, simulated_crossings=second,
                    observed_lap_steps=intervals(first, a), simulated_lap_steps=intervals(second, b),
                    gear_disagreements=sum(error(n, "gear") != 0 for n in samples),
                    lap_disagreements=sum(error(n, "lap") != 0 for n in samples),
                    falls_observed=sum(bool(a[n]["flags"] & 4) for n in samples),
                    falls_simulated=sum(bool(b[n]["flags"] & 4) for n in samples))
        for k in ("speed_mps", "roll_rad", "lean", "throttle", "brake", "applied", "engine_rad_s",
                  "front_load_n", "rear_load_n", "front_pressure", "rear_pressure", "odometer_m"):
            item[k] = distribution(error(n, k) for n in samples)
        item["timer_disagreements"] = sum(a[n]["timer"] != b[n]["timer"] for n in samples)
        counts = {}
        for field, fmt in FIELDS.items():
            unequal = sum(struct.pack("<"+fmt, a[n][field]) != struct.pack("<"+fmt, b[n][field])
                          for n in samples)
            if unequal:
                counts[field] = unequal
        item["value_count"] = len(samples) * len(FIELDS)
        item["mismatches"] = sum(counts.values())
        item["mismatch_fields"] = counts
        if ("race_ticks" in a[samples[0]]) != ("race_ticks" in b[samples[0]]):
            raise ValueError("Both measurements need race columns for a timing comparison")
        if "race_ticks" in a[samples[0]]:
            timing = {}
            for key, fmt in RACE.items():
                delta = [n for n in samples if struct.pack("<"+fmt, a[n][key]) != struct.pack("<"+fmt, b[n][key])]
                if delta:
                    timing[key] = dict(count=len(delta), first=delta[0])
            item["race"] = dict(values=len(RACE)*len(samples), mismatch_fields=timing,
                                mismatches=sum(v["count"] for v in timing.values()),
                                finish=next((n for n in samples if a[n]["finished"]), None),
                                place=a[samples[-1]]["place"], best_ms=a[samples[-1]]["best_ms"])
            if i == 0:
                item["pad_mismatches"] = sum(any(a[n][k] != b[n][k] for k in PAD) for n in samples)
        if ("rider_mode" in a[samples[0]]) != ("rider_mode" in b[samples[0]]):
            raise ValueError("Both measurements need rider columns for a pose comparison")
        if "rider_mode" in a[samples[0]]:
            item["rider"] = rider_report(a, b, samples)
        result["slots"].append(item)
    return result


def inputs(observed):
    rows = observed[0]
    if not rows or set(rows) != set(range(1, len(rows) + 1)):
        raise ValueError("Need a contiguous slot 0 recording from step 1")
    if any(PAD[0] not in r for r in rows.values()):
        raise ValueError("Expected controller columns pad0 through pad3 in the race CSV")
    return b"".join(struct.pack("<4I", *(rows[n][key] for key in PAD)) for n in sorted(rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observed", type=Path)
    parser.add_argument("simulation", type=Path, nargs="?")
    parser.add_argument("--export-pad", type=Path, help="write a new file of slot 0 controller prefixes")
    args = parser.parse_args()
    if not (args.simulation or args.export_pad):
        parser.error("provide a simulation or --export-pad")
    with args.observed.open(newline="") as a:
        observed = read_rows(a)
    if args.export_pad:
        data = inputs(observed)
        with args.export_pad.open("xb") as out:
            out.write(data)
    if args.simulation:
        with args.simulation.open(newline="") as b:
            print(json.dumps(report(observed, read_rows(b)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
