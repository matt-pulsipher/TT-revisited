"""Scratch PS2 instructions and offline checks for the native float tests."""
from collections import Counter
import itertools
import random
import struct

# All addresses here are inside the scratch program, never inside Tourist Trophy.
ENTRY, READY, SOURCE, RESULTS = 0x100000, 0x180000, 0x200000, 0x800000
MAGIC = 0x54545246
ROW = struct.Struct("<III")
SITE = struct.Struct("<6I")
ANSWER = struct.Struct("<8I")
OUTPUT = struct.Struct("<21I")
LIMIT = 262144
OPS = ("add", "sub", "mul", "div", "sqrt", "rsqrt", "madd", "msub")
COLUMNS = tuple(unit + op for unit in ("ee.", "vu0.") for op in OPS) + (
    "ee.sqrt_alias", "ee.sqrt_negative", "ee.div_alias", "ee.mul_alias", "ee.sqrt_negative_alias")
NATIVE = tuple(range(8)) * 2 + (4, 4, 3, 2, 4)
# Keep the original 21-word report stable. The additional programs
# reuse the same scratch addresses and each fits within its result page.
CONVERSIONS = ("ee.cvt.w.s", "ee.cvt.s.w") + tuple(
    f"vu0.{op}{bits}" for op in ("itof", "ftoi") for bits in (0, 4, 12, 15))
BINARY = (0, 1, 2, 3, 5, 6, 7)
SCALAR = (0, 1, 2, 3, 4, 0x16, 0x1c, 0x1d)
PROBES = {
    "arithmetic": (COLUMNS, NATIVE, ((16, 4), (18, 3), (19, 2), (20, 17))),
    "conversions": (CONVERSIONS + tuple(c + "_alias" for c in CONVERSIONS),
                    tuple(range(10)) * 2, tuple((i + 10, i) for i in range(10))),
    "overlap": (tuple("ee." + OPS[i] + suffix for suffix in ("", "_left", "_right") for i in BINARY),
                BINARY * 3, tuple((i, i % 7) for i in range(7, 21))),
    "same": (tuple("ee." + OPS[i] + suffix for suffix in ("", "_same") for i in BINARY),
             BINARY * 2, tuple((i + 7, i) for i in range(7))),
}
# The original log has no ACC field. Only the product of MADD etc. is a
# recorded operation. ACC tests using a third operand are separate probes.
LOGGED = {1: 2, 2: 2, 3: 3, 4: 4, 5: 5, 6: 2, 7: 2, 8: 2, 9: 2,
          11: 10, 13: 11, 14: 12, 15: 13}


def pack(*values):
    return struct.pack("<%dI" % len(values), *values)


def immediate(op, rt, rs, value):
    return op << 26 | rs << 21 | rt << 16 | (value & 0xffff)


def load(reg, value):
    return [immediate(15, reg, 0, value >> 16), immediate(13, reg, reg, value)]


def scalar(op, dest, left, right):
    return 0x46000000 | right << 16 | left << 11 | dest << 6 | op


def special(op, mask=0, fs=0, ft=0):
    return 0x4a00003c | mask << 21 | ft << 16 | fs << 11 | (op & 0x7c) << 4 | op & 3


def conversion_code():
    # Every conversion reads the same raw word, as a signed integer
    # or as a float. Repeat in place without carrying over the result.
    code = []
    for base, alias in ((0, False), (10, True)):
        for i, instruction in enumerate((0x46000024, 0x46800020)):
            src = 5 if alias else 0
            code += [immediate(0x31, src, 8, 0)] + [0]*5
            code += [instruction | src << 11 | 5 << 6] + [0]*6
            code += [immediate(0x39, 5, 9, 4*(base+i))]
        for i in range(8):
            src = 3 if alias else 1
            code += [immediate(0x36, src, 8, 0)] + [0]*6
            code += [special(0x10+i, 8, src, 3)] + [0]*6
            code += [0x482d1801, 0, 0, immediate(0x2b, 13, 9, 4*(base+i+2))]
    return code


def overlap_code(same=False):
    # The result may overwrite either input. Reload both before each
    # test. Keep ACC from the independent third word for MADD and MSUB.
    code = []
    # In the same-register program the baseline still uses two
    # registers with equal values. The second form uses only f0.
    pairs = ((5, 1), (0, 0)) if same else ((5, 1), (0, 1), (1, 1))
    for group, (dest, right) in enumerate(pairs):
        for j, i in enumerate(BINARY):
            offset = (group*len(BINARY)+j)*4
            code += [immediate(0x31, 0, 8, 0), immediate(0x31, 1, 8, 4)] + [0]*5
            code += [scalar(SCALAR[i], dest, 0, right)] + [0]*15 + [immediate(0x39, dest, 9, offset)]
    return code


def arithmetic_code():
    code = []
    for j, op in enumerate(SCALAR):
        # sqrt.s has one input in ft. The destination is distinct here.
        code += [scalar(op, 5+j, 0, 1)] + [0]*14 + [immediate(0x39, 5+j, 9, 4*j)]
    return code + vector_and_control_code()


def program(count, probe="arithmetic"):
    if not 0 < count <= LIMIT:
        raise ValueError("Wrong batch size")
    # $8 source, $9 output, $10 rows left, $11 status. f4 = 1.0.
    code = load(8, SOURCE) + load(9, RESULTS) + load(10, count) + load(11, READY)
    code += load(12, 0x3f800000) + [0x448c2000, 0]  # mtc1 $12, f4
    loop = len(code)
    code += [immediate(0x31, i, 8, 4*i) for i in range(3)] + [0]*4
    code += [scalar(0x1a, 0, 2, 4)] + [0]*4  # mula.s c, 1
    emitter = {"arithmetic": arithmetic_code, "conversions": conversion_code,
               "overlap": overlap_code, "same": lambda: overlap_code(same=True)}
    code += emitter[probe]()
    width = len(PROBES[probe][0])*4
    code += [immediate(9, 8, 8, 16), immediate(9, 10, 10, -1)]
    code += [immediate(5, 0, 10, loop-len(code)-1), immediate(9, 9, 9, width)]
    code += load(12, MAGIC) + [immediate(43, 12, 11, 0), immediate(4, 0, 0, -1), 0]
    return pack(*code)


def vector_and_control_code():
    code = []
    # lqc2 vf1 = (a,b,c,1). qmtc2 loads c into vf2.x. vmulaw.x
    # sets ACC.x to c * vf0.w. Use x and broadcast y for the five
    # arithmetic operations. Division and roots read Q via cfc2.
    code += [immediate(0x36, 1, 8, 0), immediate(0x23, 13, 8, 8), 0, 0x48ad1001] + [0]*6
    code += [special(0x1b, 8, 2, 0)] + [0]*6
    for j, op in enumerate((1, 5, 0x19, 0x38, 0x39, 0x3a, 9, 0xd)):
        if op >= 0x38:
            code += [special(op, 4, 0 if op == 0x39 else 1, 1), special(0x3b)] + [0]*12 + [0x484db001]
        else:
            code += [0x4b0108c0 | op] + [0]*6 + [0x482d1801]  # qmfc2 $13, vf3
        code += [0]*2 + [immediate(0x2b, 13, 9, 32+4*j)]

    # The same square root in place, then on -abs(b) into a new
    # register. TT 30789C and 3A4D48 use an in-place square root.
    code += [immediate(0x31, 13, 8, 4)] + [0]*5
    code += [scalar(4, 13, 0, 13)] + [0]*15 + [immediate(0x39, 13, 9, 64)]
    code += [scalar(5, 14, 1, 0)] + [0]*5 + [scalar(7, 14, 14, 0)] + [0]*5
    code += [scalar(4, 15, 0, 14)] + [0]*15 + [immediate(0x39, 15, 9, 68)]
    for offset, op in ((72, 3), (76, 2)):
        code += [immediate(0x31, 16, 8, 0)] + [0]*5
        code += [scalar(op, 16, 16, 1)] + [0]*15 + [immediate(0x39, 16, 9, offset)]

    # f14 still holds -abs(b). Check the same in-place operation
    # used by the separate interpreter control against this f15.
    code += [scalar(4, 14, 0, 14)] + [0]*15 + [immediate(0x39, 14, 9, 80)]
    return code


def write_elf(path, samples, probe="arithmetic"):
    code = program(len(samples), probe)
    size = SOURCE - ENTRY + 16*len(samples)
    header = struct.pack("<16sHHIIIIIHHHHHH", b"\x7fELF\x01\x01\x01", 2, 8, 1, ENTRY,
                         52, 0, 0x20924001, 52, 32, 1, 40, 0, 0)
    segment = pack(1, 4096, ENTRY, ENTRY, size, size, 7, 4096)
    with path.open("wb") as out:
        out.write(header + segment)
        out.seek(4096)
        out.write(code)
        out.seek(4096 + SOURCE - ENTRY)
        out.writelines(struct.pack("<4I", x, y, z, 0x3f800000) for _, x, y, z in samples)


def site_samples(path, probe="arithmetic"):
    """Read samples taken before each selected instruction in ttsession."""
    seen = 0
    with path.open("rb") as stream:
        while block := stream.read(SITE.size * 16384):
            if len(block) % SITE.size:
                raise ValueError(f"Truncated operand sample {path}")
            for pc, tag, visit, x, y, acc in SITE.iter_unpack(block):
                op = tag & 15
                if not 0x100000 <= pc < 0x57866c or pc & 3 or not visit:
                    raise ValueError(f"Invalid operand sample at row {seen} in {path}")
                if probe == "conversions":
                    if (tag & ~127 != 512 or op >= 10 or (op < 2 and tag & 48) or y or acc):
                        raise ValueError(f"Invalid conversion sample at row {seen} in {path}")
                    yield (pc, tag, visit, op + (10 if tag & 64 else 0)), x, 0, 0
                    seen += 1
                    continue
                if tag >= 512 or (op < 8 and tag & 48) or (tag & 256 and tag & 192):
                    raise ValueError(f"Invalid operand sample at row {seen} in {path}")
                if probe in ("overlap", "same"):
                    overlap = tag & 192
                    if op in BINARY and overlap == 192 and x != y:
                        raise ValueError(f"Inconsistent aliased operands at row {seen} in {path}")
                    if op in BINARY and overlap and (overlap == 192) == (probe == "same"):
                        group = 1 if tag & 64 else 2
                        yield (pc, tag, visit, group*len(BINARY)+BINARY.index(op)), x, y, acc
                    seen += 1
                    continue
                # Only the corresponding in-place probes use the same
                # overlap as the real scalar instruction. All other
                # comparisons use an independent destination.
                if op == 4 and tag & 128:
                    op = 16
                elif op == 3 and tag & 64:
                    op = 18
                elif op == 2 and tag & 64:
                    op = 19
                yield (pc, tag, visit, op), x, y, acc
                seen += 1
    if not seen:
        raise ValueError(f"Empty operand sample {path}")


def samples(args):
    probe = getattr(args, "probe", "arithmetic")
    for kind, x, y, acc in input_rows(args, probe):
        # Both operands are f0 in this control. For site logs the
        # reader has already required x == y, including signed zero.
        yield kind, x, x if probe == "same" else y, acc


def input_rows(args, probe):
    if probe == "conversions":
        # Around 24 bits int-to-float starts dropping bits. Around
        # signed 2^31, float-to-int reaches its saturation boundary.
        values = (0, 1, 0x7fffff, 0x800000, 0xffffff, 0x1000000, 0x1000001,
                  0x1000003, 0x3f7fffff, 0x3f800000, 0x3f800001, 0x4effffff,
                  0x4f000000, 0x4f000001, 0x7f7fffff, 0x7f800000, 0x7fffffff)
        for value in values:
            yield 0, value, 0, 0
            yield 0, value | 0x80000000, 0, 0
            yield 0, (-value) & 0xffffffff, 0, 0
        if args.edges:
            for exponent in range(256):
                for m in (0, 1, 0x3fffff, 0x7ffffe, 0x7fffff):
                    for sign in (0, 0x80000000):
                        yield 0, sign | (exponent << 23) | m, 0, 0
        rng = random.Random(args.seed)
        for _ in range(args.random):
            yield 0, rng.getrandbits(32), 0, 0
        for path in args.sites:
            yield from site_samples(path, probe)
        return
    # A known in-place sqrt and Booth product, even for an empty log.
    yield 0, 0x3f800000, 0x40000000, 0x40400000
    yield 0, 0x3f800000, 0x43e1e615, 0xbf800000
    yield 0, 0x40000000, 0x40400000, 0xc0000000
    yield 0, 0x3f777777, 0xbf8fdaf5, 0x3f8e5a88
    if args.edges:
        edges = (0, 1, 0x7fffff, 0x800000, 0x800001, 0x3f7fffff, 0x3f800000,
                 0x3f800001, 0x40000000, 0x7f7fffff, 0x7f800000, 0x7fffffff)
        for x, y, z in itertools.product(edges + tuple(v | 0x80000000 for v in edges), repeat=3):
            yield 0, x, y, z
    rng = random.Random(args.seed)
    for _ in range(args.random):
        yield 0, rng.getrandbits(32), rng.getrandbits(32), rng.getrandbits(32)
    for path in getattr(args, "sites", ()):
        yield from site_samples(path, probe)
    for log in args.ops:
        seen = 0
        previous = 0x3f800000
        with log.open("rb") as stream:
            while block := stream.read(ROW.size * 16384):
                if len(block) % ROW.size:
                    raise ValueError(f"Truncated GT3R_OPLOG file {log}")
                for kind, x, y in ROW.iter_unpack(block):
                    if kind not in LOGGED:
                        raise ValueError(f"Unknown GT3R_OPLOG kind {kind}")
                    if kind in (4, 14):  # log stores sqrt's argument as x
                        x, y = previous, x
                    yield kind, x, y, previous
                    previous = x if kind not in (4, 14) else y
                    seen += 1
        if not seen:
            raise ValueError(f"Empty log {log}")

class Report:
    def __init__(self, probe="arithmetic"):
        self.probe = probe
        self.columns, self.mapping, self.pairs = PROBES[probe]
        self.answer = struct.Struct("<10I") if probe == "conversions" else ANSWER
        self.output = struct.Struct(f"<{len(self.columns)}I")
        self.rows = 0
        self.logged = Counter()
        self.logged_bad = Counter()
        self.different = Counter()
        self.examples = {}
        self.register_dependency = Counter()
        self.diagnostics = Counter()
        self.unresolved = Counter()
        self.pcs = set()
        self.pc_errors = Counter()
        self.first_logged = {}
        self.first_unresolved = {}

    def compare(self, batch, host, result):
        if len(host) != self.answer.size*len(batch) or len(result) != self.output.size*len(batch):
            raise ValueError("Incorrect number of results")
        for sample, native, actual in zip(batch, self.answer.iter_unpack(host), self.output.iter_unpack(result)):
            kind, a, b, c = sample
            if kind:
                site = isinstance(kind, tuple)
                if site:
                    pc, tag, visit, op = kind
                    self.pcs.add(pc)
                else:
                    op = LOGGED[kind]
                self.logged[self.columns[op]] += 1
                if native[self.mapping[op]] != actual[op]:
                    name = self.columns[op]
                    self.logged_bad[name] += 1
                    if site:
                        self.pc_errors[f"{pc:06X} {name}"] += 1
                        if name not in self.first_logged:
                            self.first_logged[name] = dict(pc=f"{pc:06X}", lane=(tag >> 4) & 3,
                                                          visit=visit, inputs=[f"{x:08x}" for x in (a, b, c)],
                                                          native=f"{native[self.mapping[op]]:08x}",
                                                          emulator=f"{actual[op]:08x}")
                    # Keep every raw disagreement. Classify the root
                    # only when the vector and both negative-operand
                    # evaluations of sqrt(|b|) agree with the host.
                    root_agrees = (self.probe == "arithmetic" and
                                   native[4] == actual[12] == actual[17] == actual[20])
                    if (op == 16 and b >> 31 == 0 and actual[16] != actual[4]
                            and root_agrees):
                        self.diagnostics["positive_sqrt_alias"] += 1
                    elif (op in (4, 16) and actual[op] == actual[4] and b >> 31 == 0 and
                            root_agrees):
                        self.diagnostics["positive_sqrt_only"] += 1
                    elif (self.probe == "arithmetic" and op in (3, 18) and b & 0x7fffffff == 0 and
                          native[3] == actual[11] and
                          actual[op] == (native[3] & 0xff7fffff) and
                          native[3] & 0x7fffffff == 0x7fffffff):
                        self.diagnostics["ee_div_zero_saturation"] += 1
                    else:
                        self.unresolved[name] += 1
                        if name not in self.first_unresolved:
                            self.first_unresolved[name] = dict(
                                row=self.rows, kind=kind, inputs=[f"{x:08x}" for x in (a, b, c)],
                                native=f"{native[self.mapping[op]]:08x}", emulator=f"{actual[op]:08x}",
                            )
                            if self.probe == "arithmetic":
                                self.first_unresolved[name].update(
                                    scalar_root=f"{actual[4]:08x}", vector_root=f"{actual[12]:08x}",
                                    negative_root=f"{actual[17]:08x}", negative_in_place=f"{actual[20]:08x}")
            for new, old in self.pairs:
                if actual[new] != actual[old]:
                    self.register_dependency[self.columns[new]] += 1
            for i, j in enumerate(self.mapping):
                if actual[i] == native[j]:
                    continue
                key = self.columns[i]
                self.different[key] += 1
                if key not in self.examples:
                    self.examples[key] = dict(row=self.rows, kind=kind,
                                              inputs=["%08x" % x for x in (a, b, c)],
                                              native="%08x" % native[j], emulator="%08x" % actual[i])
            self.rows += 1

    def summary(self):
        return dict(probe=self.probe, rows=self.rows, checks=self.rows*len(self.columns), mismatches=self.different,
                    register_dependency=self.register_dependency, first=self.examples,
                    logged=self.logged, logged_mismatches=self.logged_bad,
                    instruction_count=len(self.pcs), instruction_errors=self.pc_errors,
                    first_instruction_errors=self.first_logged, first_unclassified=self.first_unresolved,
                    logged_diagnostics=self.diagnostics, unclassified_logged=self.unresolved)
