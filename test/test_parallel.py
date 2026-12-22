"""Software contract for parallel pin instructions and bus images."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from check_isa import DECODE, PROGRAMS, Engine, assemble, run


class ParallelTests(unittest.TestCase):
    def test_decode(self):
        added = {w: op for w, op in enumerate(DECODE) if op in ("WRITE", "SAMPLE")}
        self.assertEqual(added, {0x4001: "SAMPLE", **{0x1400+m: "WRITE" for m in range(256)}})
        self.assertEqual(DECODE.count(None), 53275)
        for word in (0x1300, 0x1500, 0x4002, 0x4101):
            self.assertIsNone(DECODE[word])
            self.assertEqual(run([word]).stop, "ILLEGAL")

    def test_operands(self):
        for source in ("WRITE", "WRITE 256", "WRITE -1", "WRITE 1,2", "SAMPLE 0"):
            with self.assertRaises(ValueError):
                assemble(source)
        self.assertEqual(assemble("WRITE 5\nSAMPLE", pins={0: 7, 2: 1}),
                         [0x1482, 0x4001])

    def test_all_masks(self):
        for mask in range(256):
            words = assemble(f"WRITE {mask}\nSAMPLE")
            self.assertEqual(words, [0x1400 | mask, 0x4001])
            for data in (0, 0x5a, 0xa5, 255):
                e = Engine(words, allow=0x7e, od=0x33)
                e.p, e.d, e.reg = data ^ 255, 0xdb, [data, 0xcc, 9, 8]
                e.tick(0)
                self.assertEqual(e.p, data ^ (mask ^ 255))
                self.assertEqual(e.reg, [data, 0xcc, 9, 8])
                self.assertEqual(e.oe, 0x7e & 0xdb & ~(0x33 & e.p))
                before = e.p, e.d, e.oe
                e.tick(mask)
                self.assertEqual(e.reg, [data, mask, 9, 8])
                self.assertEqual((e.p, e.d, e.oe), before)
                self.assertEqual((e.t, e.pc), (2, 2))

    def test_bus(self):
        # A two-stage pin synchronizer separates the pad drive from SAMPLE/IN.
        tx = bytes.fromhex("a5 5a f0 0f c3 3c e1 1e")
        for atomic, name in ((False, "bus_legacy"), (True, "bus")):
            words = assemble(PROGRAMS[name])
            for count in range(9):
                e = Engine(words, tx=tx[:count], allow=15, od=0)
                pipe = [255, 255]
                for _ in range(140):
                    request = e.p & 15
                    reply = (request+1) % 16
                    pipe.append((reply << 4 | request) if e.oe else 255)
                    e.tick(pipe.pop(0))
                    if e.stop:
                        break
                self.assertEqual(e.stop, "HALT" if count else "TX_EMPTY")
                self.assertEqual(e.oe, 0)
                self.assertEqual(e.rx, [((b+1) % 16 << 4) | (b & 15) for b in tx[:count]])
                if count:
                    self.assertEqual(e.t+1, 2 + count * (7 if atomic else 17))


if __name__ == "__main__":
    unittest.main()
