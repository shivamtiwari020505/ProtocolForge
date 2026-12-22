"""Coverage and failure-path tests for the seeded RTL comparison."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import check_programs as programs
from check_isa import CONDITIONS, DECODE, Engine, assemble


class ProgramTests(unittest.TestCase):
    def test_default_coverage(self):
        ops, branches, waits, stops, results = set(), set(), set(), set(), set()
        masks = set()
        for index in range(256):
            case = programs.generate(19, index)
            for pc, state in programs.reference(case):
                results.add(programs.RESULTS[state["result"]])
                if pc < len(case.words):
                    word = case.words[pc]
                    ops.add(DECODE[word])
                    if DECODE[word] == "JMP":
                        branches.add(CONDITIONS[(word >> 7) & 31])
                    if DECODE[word] == "WAIT":
                        waits.add((word >> 10) & 3)
                    if DECODE[word] == "WRITE":
                        masks.add(word & 255)
            self.assertFalse(state["running"])
            stops.add(programs.CAUSES[state["cause"]])
        self.assertEqual(ops, set(DECODE) - {None})
        self.assertEqual(branches, set(CONDITIONS) - {"-"})
        self.assertEqual(waits, set(range(4)))
        self.assertEqual(masks, set(range(256)))
        self.assertEqual(results, set(programs.RESULTS))
        self.assertEqual(stops, set(programs.CAUSES) - {None, "ABORTED", "ILLEGAL"})

    def test_rebase(self):
        words = assemble("JMP AL,4\nCALL 5\nLOOP X,3\nSET 1,1\nIRQ\nRET")
        self.assertEqual(programs.remove_words(words, 3, 2),
                         assemble("JMP AL,3\nCALL 3\nLOOP X,3\nRET"))

    def test_reduce_and_replay(self):
        # Introduce a single bad flag in the model, leaving all RTL untouched.
        original_tick = Engine.tick

        def wrong_compare(engine, sample):
            pc = engine.pc
            original_tick(engine, sample)
            if pc < len(engine.words) and DECODE[engine.words[pc]] == "CMP":
                engine.z = not engine.z

        words = assemble("JMP AL,next\nIRQ\nnext: DELAY 3\nCMP X,0\nHALT")
        case = replace(programs.generate(19, 0), words=words)
        with TemporaryDirectory() as temp:
            work = Path(temp)
            programs.build_pin_tb(work)
            with patch.object(Engine, "tick", wrong_compare):
                _, error = programs.compare(work, [case])
                self.assertEqual((error["cycle"], error["pc"], error["field"]), (4, 3, "z"))
                small, error = programs.reduce_failure(work, case, error)
                self.assertEqual(small.words, assemble("CMP X,0"))
                path = work / "reduced.json"
                programs.save(path, small, error)
                saved = programs.Program(**json.loads(path.read_text())["program"])
                self.assertEqual(programs.compare(work, [saved]), (small, error))
            self.assertIsNone(programs.compare(work, [saved]))


if __name__ == "__main__":
    unittest.main()
