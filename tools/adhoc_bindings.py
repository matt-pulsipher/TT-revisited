"""Locate direct registrations with literal Adhoc keys in the two US programs.

The EE passes the name in a2, the callback in a3 and the second accessor
in t0. Read the call delay slot, including when a callback is zero. The two
non-function forms pass data, which we deliberately leave out of the report.
This is a local straight-line decoder for these registrars only.
"""
from collections import Counter, defaultdict
from dataclasses import dataclass
import struct

from compare_programs import IMAGES, LOAD

# The ten adjacent C string overloads have the same spacing in the two
# revisions. Four have no direct callers in either text. Earlier overloads
# taking VM symbols (including constructor hooks) are outside this inventory.
FORMS = {0x000: "global", 0x1E0: "function", 0x3C0: "constant",
         0x4B0: "attribute", 0x6A0: "method", 0x790: "property"}
START = {"beta": 0x4F0470, "tt": 0x2A5388}
STRLEN = {"beta": 0x511040, "tt": 0x4A8368}
# Descriptive scope labels where the registration does not intern the
# class name in the same function. The last two use pre-interned symbols.
SCOPES = {
    "beta": {0x3727D8: "project globals", 0x3DB630: "menu globals", 0x4DEEB8: "array", 0x4F3428: "object"},
    "tt": {0x1CC598: "project globals", 0x212C08: "menu globals", 0x293DD0: "array", 0x2A8340: "object"},
}


@dataclass(frozen=True)
class Binding:
    start: int
    pc: int
    callbacks: tuple


def calls(image, start, end):
    """Recognize literal arguments, moves and saved registers across calls."""
    regs = [0] + [None] * 31
    call = None
    for pc in range(start, end, 4):
        word, = struct.unpack_from("<I", image, pc - LOAD)
        op, s, t, d = word >> 26, (word >> 21) & 31, (word >> 16) & 31, (word >> 11) & 31
        imm = word & 65535
        src = regs[s]
        if op == 15:  # LUI
            regs[t] = imm << 16
        elif op in (9, 25) and src is not None:  # ADDIU, DADDIU
            regs[t] = (src + (imm ^ 32768) - 32768) & 0xFFFFFFFF
        elif op == 13 and src is not None:
            regs[t] = src | imm
        elif op == 0:
            if word & 63 in (33, 45, 37) and src is not None and regs[t] is not None:
                regs[d] = src | regs[t] if word & 63 == 37 else (src + regs[t]) & 0xFFFFFFFF
            else:
                regs[d] = None
        elif 8 <= op <= 15 or op in (24, 25, 26, 27, 30, 55) or 32 <= op < 40:
            regs[t] = None
        regs[0] = 0
        if call is not None:
            if call:
                yield pc - 4, call, tuple(regs[4:9])
            regs[1:16] = [None] * 15
            regs[24:26] = [None] * 2
            call = None
        if op == 3:
            call = (word & 0x3FFFFFF) << 2
        elif op == 0 and word & 63 == 9:
            call = 0  # JALR also clobbers volatile arguments


def literal(image, addr):
    if not addr or not LOAD <= addr < LOAD + len(image):
        return ""
    i = addr - LOAD
    end = image.find(b"\0", i, i + 128)
    if end <= i or any(not 32 <= b < 127 for b in image[i:end]):
        return ""
    return image[i:end].decode("ascii")


def registrations(image, functions, tag):
    targets = {START[tag] + offset: form for offset, form in FORMS.items()}
    callers = defaultdict(set)
    names = SCOPES[tag].copy()
    records = []
    text_end = IMAGES[tag][0]
    for a, f in sorted(functions.items()):
        for b in f.calls:
            callers[b].add(a)
        if not f.calls & targets.keys():
            continue
        for pc, target, args in calls(image, a, f.end):
            if target == STRLEN[tag]:
                owner = literal(image, args[0])
                if owner:
                    names.setdefault(a, owner)
            if target not in targets:
                continue
            form = targets[target]
            member = literal(image, args[2])
            callbacks = ()
            if form in ("function", "method"):
                callbacks = args[3:4]
            elif form in ("attribute", "property"):
                callbacks = args[3:5]
            if (not member or (callbacks and not any(callbacks))
                    or any(v is None or v and (v % 4 or not LOAD <= v < text_end) for v in callbacks)):
                raise ValueError(f"Unresolved {tag} registration at {pc:06X}")
            records.append((a, member, form, Binding(a, pc, callbacks)))
    # Guard against missing call sites in an incomplete analyzer database.
    counts = Counter(form for _, _, form, _ in records)
    for target, form in targets.items():
        jal = struct.pack("<I", 0x0C000000 | (target >> 2))
        pos, total = 0, 0
        while True:
            pos = image.find(jal, pos, text_end - LOAD)
            if pos == -1:
                break
            total += pos % 4 == 0
            pos += 1
        if counts[form] != total:
            raise ValueError(f"Incomplete {tag} {form} registrations")
    result = {}
    ordinals = Counter()
    for a, member, form, record in records:
        owner = names.get(a)
        if not owner and len(callers[a]) == 1:
            owner = names.get(next(iter(callers[a])))  # MOption, MCarGarage split initializers
        if not owner:
            raise ValueError(f"Unresolved {tag} scope at {a:06X}")
        key = owner, member, form
        ordinals[key] += 1
        result[(*key, ordinals[key])] = record
    return result

