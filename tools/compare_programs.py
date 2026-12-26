"""Compare loaded GT4 and Tourist Trophy US programs with the pinned GT3 matcher."""
import argparse
from bisect import bisect_right
from collections import Counter
from pathlib import Path
import struct
import sys
from unittest.mock import patch
import zlib


RE = Path(__file__).resolve().parents[1] / "engine/gt3r/tools/re"
LOAD = 0x100000
# Exclusive ends of code and flat image, followed by the CRC32 of code only.
IMAGES = {
    "us": (0x617A14, 0x6D5DFC, 0x64E98704),
    "beta": (0x65FBBC, 0x7341FC, 0x2F0B145A),
    "tt": (0x57866C, 0x61B5FC, 0xED1AF58F),
}
WINDOW = (0x2E4C20, 0x3172B0)


def read_image(path, tag):
    text_end, end, crc = IMAGES[tag]
    size = path.stat().st_size
    with path.open("rb") as stream:
        if size == 32 * 1024 * 1024:
            stream.seek(LOAD)
        elif size != end - LOAD:
            raise ValueError(f"Expected {tag} flat image or 32 MiB EE RAM in {path}")
        data = stream.read(end - LOAD)
    if len(data) != end - LOAD or zlib.crc32(data[:text_end - LOAD]) != crc:
        raise ValueError(f"Wrong {tag} code or revision in {path}")
    return data


def build(mapper, data, tag):
    # Build only accepts a path. Supply the already checked bytes in memory
    # and override the GT3 end heuristic, which stops early on these builds.
    image = mapper.vm.image
    program = image.Program(data, source=tag)
    with patch.object(image, "load", return_value=(program, [])), \
            patch.object(mapper.vm.analysis.Analysis, "_find_text_end", return_value=IMAGES[tag][0]):
        return mapper.Build(tag, tag)


def body(program, address):
    return program.data[address - LOAD:program.funcs[address] - LOAD]


def changed_jumps(left, right, matches):
    """Count relocated J/JAL words, or return None for any other difference."""
    if len(left) != len(right) or len(left) % 4:
        return None
    changed = 0
    for (x,), (y,) in zip(struct.iter_unpack("<I", left), struct.iter_unpack("<I", right)):
        if x == y:
            continue
        if x >> 26 not in (2, 3) or x >> 26 != y >> 26:
            return None
        # All three programs are in the low 256 MiB jump region.
        if matches.get((x & 0x03FFFFFF) << 2) != (y & 0x03FFFFFF) << 2:
            return None
        changed += 1
    return changed


def read_profiles(paths):
    """Combine complete ttdiff reports. Truncated reports must not count as sparse execution."""
    hits = Counter()
    for path in paths:
        header, marker, table = path.read_text().partition("pc,hits\n")
        total = sum(int(line.split("=")[1]) for line in header.splitlines() if line.startswith("instructions="))
        if not marker or total <= 0:
            raise ValueError(f"Expected ttdiff --profile output in {path}")
        last = 0
        for line in table.splitlines():
            address, count = line.split(",")
            pc, count = int(address, 16), int(count)
            if not LOAD <= pc < IMAGES["tt"][0] or pc % 4 or pc <= last or count <= 0:
                raise ValueError(f"Invalid instruction count in {path}")
            hits[pc] += count
            total -= count
            last = pc
        if total:
            raise ValueError(f"Instruction total mismatch in {path}")
    return hits


def executed_ranges(funcs, hits):
    # A recovered range may be entered in the middle. Charge only executed
    # addresses inside its bounds, keeping any gaps out of candidate counts.
    starts = sorted(funcs)
    active = Counter()
    for pc, count in hits.items():
        idx = bisect_right(starts, pc) - 1
        if idx >= 0 and pc < funcs[starts[idx]]:
            active[starts[idx]] += count
    return active


def compare(mapper, ref, tt, pairs, hits=None):
    step = mapper.Step(ref, tt)
    matches = step.fmap
    jumps = {a: changed_jumps(body(ref, a), body(tt, b), matches) for a, b in matches.items()}
    exact = {a for a, count in jumps.items() if count == 0}
    aligned = {a for a, count in jumps.items() if count is not None}
    r, t = ({c.name for c in p.rtti.classes.values()} for p in (ref, tt))
    print(f"reference={ref.name} functions={len(ref.funcs)} types={len(r)}")
    print(f"tt_functions={len(tt.funcs)} tt_types={len(t)} shared_types={len(r & t)}")
    covered = sum(ref.funcs[a] - a for a in matches)
    total = sum(end - a for a, end in ref.funcs.items())
    print(f"candidates={len(matches)} reference_coverage={100 * covered / total:.1f}%")
    print(f"exact={len(exact)} exact_bytes={sum(ref.funcs[a] - a for a in exact)}")
    print(f"exact_or_jumps={len(aligned)} aligned_bytes={sum(ref.funcs[a] - a for a in aligned)}")
    starts = {a for a in tt.funcs if WINDOW[0] <= a < WINDOW[1]}
    window = {a for a, b in matches.items() if b in starts}
    print(f"window_starts={len(starts)} window_candidates={len(window)} window_exact={len(window & exact)} "
          f"window_exact_or_jumps={len(window & aligned)}")
    if hits:
        active = executed_ranges(tt.funcs, hits)
        print(f"executed={sum(hits.values())} distinct_pcs={len(hits)} "
              f"outside_ranges={sum(hits.values()) - sum(active.values())}")
        categories = {"all": set(active), "candidates": set(matches.values()),
                      "exact": {matches[a] for a in exact}, "exact_or_jumps": {matches[a] for a in aligned}}
        for label, region in (("step", set(active)), ("window", set(active) & starts)):
            for name, entries in categories.items():
                selected = region & entries
                print(f"{label}.{name}.ranges={len(selected)} "
                      f"{label}.{name}.instructions={sum(active[a] for a in selected)}")
    if pairs:
        print("reference\ttt\tref_size\ttt_size\tidentical\tchanged_jumps")
        for a, b in sorted(matches.items()):
            count = jumps[a] if a in aligned else "-"
            print(f"{a:06X}\t{b:06X}\t{ref.funcs[a]-a}\t{tt.funcs[b]-b}\t{int(a in exact)}\t{count}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision", choices=["us", "beta"])
    parser.add_argument("reference", type=Path)
    parser.add_argument("tt", type=Path)
    parser.add_argument("--pairs", action="store_true", help="also print candidate addresses and sizes")
    parser.add_argument("--profile", type=Path, nargs="+", default=[], metavar="REPORT",
                        help="count executed TT ranges in one or more ttdiff --profile reports")
    args = parser.parse_args()
    try:
        ref = read_image(args.reference, args.revision)
        tt = read_image(args.tt, "tt")
        hits = read_profiles(args.profile)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(RE))
    import build_map
    compare(build_map, build(build_map, ref, args.revision), build(build_map, tt, "tt"), args.pairs, hits)


if __name__ == "__main__":
    main()
