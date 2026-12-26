"""Private program data is unnecessary for the coverage tool's regression tests."""
from pathlib import Path
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import engine_map as em
from adhoc_bindings import Binding, calls, literal, registrations

LOAD = em.programs.LOAD


def graph(edges):
    return {a: em.Function(a, a + 4, str(a), frozenset(callees)) for a, callees in edges.items()}


class Programs(unittest.TestCase):
    def test_frontier_cycles_and_unpaired_edges(self):
        source = graph({1: [2], 2: [1, 3], 3: [], 4: [5], 5: [4], 6: [7], 7: [], 8: [6, 3], 9: []})
        dest = graph({11: [12], 12: [11, 13], 13: [], 14: [15], 15: [14], 16: [17], 17: [], 18: [16, 13],
                      19: [13]})
        pairs = {a: em.Pair(a, a + 10, None if a == 3 else 0) for a in source if a != 7}
        distance = em.dependencies(source, dest, pairs)
        self.assertEqual(distance, {1: 2, 2: 1, 3: 0, 6: 1, 8: 1, 9: 1})
        rows = list(em.function_rows(source, dest, pairs, distance))
        self.assertEqual(len(rows), 10)
        self.assertEqual([r[2] for r in rows if not r[0] or not r[1]], ["Online-only", "TT-only"])
        self.assertEqual(em.comparison(4, 14, pairs, distance), "closed")
        self.assertEqual(em.comparison(4, 15, pairs, distance), "unresolved")
        self.assertEqual(em.comparison(2, 12, pairs, distance), "exposed")

    def test_type_slots_and_bases(self):
        old = {"A": em.Type(("Base",), ((101, 1, 2), (102, 1))), "B": em.Type((), ())}
        new = {"A": em.Type(("Other",), ((103, 11, 12), (104, 11))), "C": em.Type((), ((105, 99),))}
        pairs = {1: em.Pair(1, 11, 0), 2: em.Pair(2, 12, None)}
        rows = list(em.type_rows(old, new, pairs, {2: 0}))
        self.assertEqual([r[1] for r in rows], ["layout", "Online-only", "TT-only"])
        self.assertEqual(rows[0][2], {"closed": 2, "changed": 1})
        self.assertEqual(rows[2][2], {"TT-only": 1})
        self.assertEqual(rows[0][-1][3][-1], "type")

    def test_validate_pairs_against_both_images(self):
        src = graph({LOAD: [], LOAD + 4: []})
        left = struct.pack("<II", 0x0C040001, 0)
        right = struct.pack("<II", 0, 0x0C040000)
        report = ("reference=beta functions=2 tt_functions=2 candidates=2 exact=1 exact_bytes=4 "
                  "exact_or_jumps=2 aligned_bytes=8\n"
                  "reference\ttt\tref_size\ttt_size\tidentical\tchanged_jumps\n"
                  "100000\t100004\t4\t4\t0\t1\n100004\t100000\t4\t4\t1\t0\n")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "map"
            path.write_text(report)
            self.assertEqual(em.read_pairs(path, src, src, (left, right))[LOAD].change, "relocated")
            with self.assertRaises(ValueError):
                em.read_pairs(path, src, src, (left, left))
            for bad in (report.replace("beta", "other"), report.replace("aligned_bytes=8", "aligned_bytes=4"),
                        report.removesuffix("100004\t100000\t4\t4\t1\t0\n"), report.replace("100004\t100000", "100004\t100004")):
                path.write_text(bad)
                with self.assertRaises(ValueError):
                    em.read_pairs(path, src, src, (left, right))


class Bindings(unittest.TestCase):
    def test_call_delay_and_saved_registers(self):
        words = [0x3C100012, 0x3C060022, 0x0C040000, 0x24C6FFFF, 0x0C040000, 0x0200382D]
        image = struct.pack("<6I", *words)
        first, second = calls(image, LOAD, LOAD + len(image))
        self.assertEqual(first, (LOAD + 8, LOAD, (None, None, 0x21FFFF, None, None)))
        self.assertEqual(second[2], (None, None, None, 0x120000, None))
        self.assertFalse(literal(b"unterminated", LOAD))
        self.assertFalse(literal(b"\x01\0", LOAD))

    def test_registration_order_and_count_guard(self):
        # Two registrations with the same scope and key but distinct handlers.
        target = 0x2A5A28
        jal = 0x0C000000 | (target >> 2)
        words = [0x3C040010, 0x0C000000 | (0x4A8368 >> 2), 0x24840040]
        for offset in (0x100, 0x200):
            words += [0x3C060010, 0x24C60048, 0x3C070010, jal, 0x24E70000 + offset]
        image = struct.pack("<13I", *words).ljust(64, b"\0") + b"Group\0\0\0run\0"
        fs = {LOAD: em.Function(LOAD, LOAD + 52, "init", frozenset([target]))}
        data = registrations(image, fs, "tt")
        self.assertEqual(data["Group", "run", "method", 2].callbacks, (LOAD + 0x200,))
        with self.assertRaises(ValueError):
            registrations(image, {}, "tt")

    def test_matching_scope_and_key_does_not_override_the_mapper(self):
        old = {("A", name, "method", 1): Binding(0, 0, (LOAD + i * 4,)) for i, name in enumerate("abcd")}
        new = {key: Binding(0, 0, row.callbacks) for key, row in old.items()}
        pairs = {LOAD: em.Pair(LOAD, LOAD + 4, None)}
        functions = graph({LOAD: [], LOAD + 4: [], LOAD + 8: []})
        rows = list(em.callback_rows(old, new, functions, functions, (bytes(12), bytes(12)), pairs))
        self.assertEqual([row[2] for row in rows], ["conflict", "conflict", "additional", "no start"])
        self.assertEqual(rows[2][3], "exact")
        self.assertEqual(pairs, {LOAD: em.Pair(LOAD, LOAD + 4, None)})

    def test_accessors_and_unresolved_targets(self):
        old = {("a", "x", "attribute", 1): Binding(1, 2, (0, 6)), ("a", "y", "method", 1): Binding(1, 3, (7,))}
        new = {("a", "x", "attribute", 1): Binding(2, 5, (5, 16)), ("a", "y", "method", 1): Binding(2, 6, (27,))}
        pairs = {6: em.Pair(6, 16, 1), 7: em.Pair(7, 17, None)}
        rows = list(em.binding_rows(old, new, pairs, {}))
        self.assertEqual([r[6] for r in rows], ["access", "unresolved"])
        self.assertEqual(rows[0][-1], "TT-only,closed")
        self.assertEqual(rows[0][-3], "000000,000006")


if __name__ == "__main__":
    unittest.main()
