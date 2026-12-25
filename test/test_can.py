"""Run the assembled CAN profile against an independent digital receiver."""
import sys
import unittest
from pathlib import Path
from random import Random
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from check_isa import Engine, profile_words
from pf_profiles import _can_bits, profile
from can_peer import CanPeer


def simulate(mhz, identifier, data, **options):
    config = profile("CAN", clock_mhz=mhz, identifier=identifier, data=data)
    words = profile_words(config)
    assert config["allow"] == 1 and config["od"] == 0 and len(words) <= 128
    engine = Engine(words, allow=1, od=0)
    peer = CanPeer(mhz*2, **options)
    pipe = [255, 255]
    while not engine.stop:
        assert engine.t < 20000
        engine.tick(pipe.pop(0))
        assert engine.oe in (0, 1)
        rx = peer.step(engine.p & 1) if engine.oe else 1
        pipe.append(0xfd | (rx << 1))
    assert engine.stop == "HALT" and not engine.oe and not engine.rx
    if not options.get("fault"):
        peer.check(identifier, data)
        assert len(peer.wire) == config["settings"]["frame_bits"]
    elif options["fault"] == "form":
        assert peer.frame == (identifier, data) and peer.tail == 3
    return engine, peer


class CanTest(unittest.TestCase):
    def test_all_identifiers(self):
        # Exercise every ID with an eight-byte payload and check the wire
        # encoding independently of the instruction timing tests below.
        for identifier in range(2048):
            data = bytes([identifier & 255])*8
            wire = _can_bits(identifier, data)
            self.assertLessEqual(len(wire), 122)
            peer = CanPeer(1)
            for value in wire + [1]*13:
                peer._receive(value)
            self.assertEqual(peer.frame, (identifier, data))
            self.assertEqual(peer.tail, 13)

    def test_image_bound(self):
        # At most 98 raw bits. The first insertion needs five raw bits and
        # each later one needs at least four, giving at most 24 extra bits.
        # Exercise the conservative upper bound even if no CRC attains it.
        with patch("pf_profiles._can_bits", return_value=[0, 1]*61):
            for mhz in (40, 60):
                image = profile("CAN", identifier=0, data=bytes(8), clock_mhz=mhz)["image"]
                self.assertLessEqual(len(image)//2, 120)

    def test_frames(self):
        rng = Random(500000)
        for mhz in (40, 60):
            for length in range(9):
                for identifier, value in ((0, 0), (0x7ff, 255), (0x123, 0x55), (9, 0xaa),
                                          (rng.randrange(2048), None)):
                    data = rng.randbytes(length) if value is None else bytes([value])*length
                    engine, peer = simulate(mhz, identifier, data)
                    self.assertFalse(engine.user or engine.trace)
                    if identifier == 9 and length == 0:
                        # Five equal bits end this CRC. A final stuff bit is mandatory.
                        self.assertEqual(peer.wire[-19:-13], [0, 0, 0, 0, 0, 1])

    def test_faults(self):
        for mhz in (40, 60):
            for opts, tag in [({"fault": "busy"}, 0xe7), ({"fault": "echo"}, 0xe8),
                              ({"fault": "form"}, 0xe9), ({"ack": False}, 0xea)]:
                engine, peer = simulate(mhz, 0x321, b"\xab\xcd", **opts)
                self.assertTrue(engine.user)
                self.assertEqual([r[2] for r in engine.trace], [tag])
                if tag == 0xe7:
                    self.assertFalse(peer.wire)

    def test_receiver_rejects_corruption(self):
        # Empty ID-zero frame has all-zero unstuffed fields, including its CRC.
        for bits, failure in [("000000", "stuff"), ("000001"*6 + "0001", "CRC")]:
            peer = CanPeer(1)
            with self.assertRaisesRegex(AssertionError, failure):
                for b in bits:
                    peer._receive(int(b))

    def test_invalid(self):
        for identifier in (None, -1, 0x800, True, 1.5):
            with self.assertRaises(ValueError):
                profile("CAN", identifier=identifier)
        for options in (dict(data=bytes(9)), dict(data=3), dict(bitrate=1000000),
                        dict(pins=(7, 7)), dict(pins=(1,))):
            with self.assertRaises(ValueError):
                profile("CAN", identifier=1, **options)


if __name__ == "__main__":
    unittest.main()
