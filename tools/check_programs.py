"""Compare seeded firmware runs against RTL after every execution clock."""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass, replace
from itertools import islice
import json
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory

if __package__:
    from .check_isa import CONDITIONS, DECODE, Engine, assemble
    from .run_rtl import build_pin_tb
    from .synth import ROOT
else:
    from check_isa import CONDITIONS, DECODE, Engine, assemble
    from run_rtl import build_pin_tb
    from synth import ROOT


CAUSES = (None, "HALT", "ABORTED", "FETCH_OOB", "ILLEGAL", "WAIT_TIMEOUT",
          "TX_EMPTY", "RX_FULL", "LINK_ERR", "ARM_BUSY")
RESULTS = ("IDLE", "BUSY", "EARLY", "PASS", "LATE", "MISS", "CANCEL")
MAX_CLOCKS = 512


@dataclass
class Program:
    seed: int
    index: int
    words: list[int]
    tx: list[int]
    allow: int
    od: int
    window: list[int]
    limit: int
    initial: int
    peers: list[int]  # external levels between successive execution edges


def generate(seed, index):
    """Mix straight-line code, forward branches, counted loops and a subroutine."""
    rng = random.Random(f"{seed}/{index}")
    pick = rng.choice

    def pin():
        return rng.randrange(8)

    def byte():
        return rng.randrange(256)

    def reg():
        return pick("OIXY")

    def order():
        return pick(("LSB", "MSB"))

    def arm():
        qualifier = f",{pin()},{rng.randrange(2)}" if rng.randrange(2) else ""
        return f"ARM {pin()},{pick(('RISE', 'FALL'))}{qualifier}"

    def simple():
        return pick((f"LDI {reg()},{byte()}", f"MOV {reg()},{reg()}",
                     f"CMP {reg()},{pick((0, byte()))}", f"CAP {rng.randint(1,255)}",
                     f"WATCH {byte()}", f"DELAY {rng.randint(1,9)}", "IRQ",
                     f"IN {pin()},{order()}", f"OUT {pin()},{order()}",
                     f"SET {byte()},{rng.randrange(2)}", f"DIR {byte()},{rng.randrange(2)}"))

    # Some runs allow early faults anywhere. Others keep the body non-faulting
    # so full/empty queues and the less common stop causes are reached reliably.
    tail = ("mix", "mix", "mix", "mix", "halt", "halt", "tx", "rx", "timeout",
            "busy", "link", "fetch")[index % 12]
    tx = [byte() for _ in range(rng.randrange(9))]
    lines = [f"WATCH {byte()}", f"DIR {byte()},1", f"SET {byte()},1", arm()]
    rng.shuffle(lines)
    blocks = ["op"] * 5 + ["branch", "loop"]
    # A 256-program batch covers every mask, even if the body later faults.
    lines += [f"LDI O,{byte()}", f"WRITE {index & 255}", "SAMPLE"]
    blocks += ["write", "sample"]
    if tail != "fetch":
        blocks.append("call")
    if tail == "mix":
        blocks += ["wait", "fifo", "arm"]
    for _ in range(rng.randint(8, 24)):
        block = pick(blocks)
        if block == "branch":
            cond = pick([c for c in CONDITIONS if c != "-"])
            skip = rng.randint(1, 3)
            lines.append(f"JMP {cond},{len(lines)+1+skip}")
            lines.extend(simple() for _ in range(skip))
        elif block == "loop":
            counter = pick("XY")
            lines += [f"LDI {counter},{rng.randint(1,5)}", f"IN {pin()},{order()}",
                      f"OUT {pin()},{order()}", f"LOOP {counter},{len(lines)+1}"]
        elif block == "call":
            lines.append("CALL sub")
        elif block == "wait":
            lines.append(f"WAIT {pin()},{pick(('LOW','HIGH','RISE','FALL'))}")
        elif block == "fifo":
            lines.append(pick(("PUSH", "PULL")))
        elif block == "arm":
            lines.append(arm())
        elif block == "write":
            lines.append(f"WRITE {byte()}")
        elif block == "sample":
            lines.append("SAMPLE")
        else:
            lines.append(simple())

    allow, od = byte(), byte()
    mask = 255
    if tail == "tx":
        lines += ["drain: PULL", "MOV I,O", "JMP TXDATA,drain", "PULL"]
    elif tail == "rx":
        lines += [f"fill: IN {pin()},{order()}", "PUSH", "JMP RXSPACE,fill", "PUSH"]
    elif tail == "timeout":
        stuck = pin()
        mask ^= 1 << stuck
        allow &= mask
        lines.append(f"WAIT {stuck},HIGH")
    elif tail == "busy":
        lines += [arm(), arm()]
    elif tail == "link":
        lines.append("RET")
    if tail == "fetch":
        lines.append(simple())
    else:
        lines += ["HALT", "sub: " + simple(), simple(), "RET"]

    words = assemble("\n".join(lines))
    return Program(seed, index, words, tx, allow, od, sorted(rng.sample(range(1, 25), 3)),
                   rng.randint(1, 16), byte() & mask, [byte() & mask for _ in range(MAX_CLOCKS-1)])


def reference(case):
    """Rows match snapshot() in test/program_checks.svh, after nonblocking updates."""
    e = Engine(case.words, tx=case.tx, allow=case.allow, od=case.od, window=case.window,
               limit=case.limit, initial=case.initial)
    pipeline = [case.initial, case.initial]
    for peer in [case.initial, *case.peers]:
        pc = e.pc
        pipeline.append((peer & ~e.oe) | (e.p & e.oe))
        sample = pipeline.pop(0)
        e.tick(sample)
        # RTL counts elapsed stall clocks. The model counts remaining DELAY
        # clocks and includes the faulting sample in its failed WAIT count.
        held = e.failed - int(e.stop == "WAIT_TIMEOUT")
        if e.hold:
            held = (case.words[pc] & 4095) + 1 - e.hold
        trace = sum((t | pins << 24 | tag << 32) << (40*i)
                    for i, (t, pins, tag) in enumerate(e.trace))
        yield pc, dict(sampled=sample, pads=(peer & ~e.oe) | (e.p & e.oe),
                       out=e.p & ~e.od, oe=e.oe, running=e.stop is None,
                       cause=CAUSES.index(e.stop), pc=e.pc, stamp=e.t,
                       o=e.reg[0], i=e.reg[1], x=e.reg[2], y=e.reg[3], z=e.z, irq=e.user,
                       p=e.p, d=e.d, link_valid=e.link is not None, link=e.link or 0, held=held,
                       tx_count=len(e.tx), tx=int.from_bytes(e.tx, "little"),
                       rx_count=len(e.rx), rx=int.from_bytes(e.rx, "little"),
                       result=RESULTS.index(e.result), age=e.t-e.arm[0] if e.result == "BUSY" else 0,
                       dt=e.dt, sample=e.sample, watch=e.watch, overflow=e.ovf,
                       trace_level=len(e.trace), trace=trace)
        if e.stop:
            break


def compare(work, cases, *, require_stop=False):
    """Use one simulator process per batch. Return the first divergence."""
    expected = []
    with (work / "programs.in").open("w", encoding="ascii") as stream:
        print(len(cases), file=stream)
        for case in cases:
            rows = list(reference(case))
            if require_stop and rows[-1][1]["running"]:
                raise AssertionError(f"case {case.index} exceeded {MAX_CLOCKS} clocks")
            expected.append(rows)
            values = [case.allow, case.od, case.limit, *case.window, case.initial,
                      *case.words, *case.tx, *case.peers[:len(rows)-1]]
            print(len(case.words), len(case.tx), len(rows), *(f"{x:x}" for x in values), file=stream)
    sim = subprocess.run(["vvp", "pins.vvp", "+programs"], cwd=work, timeout=120,
                         stdout=subprocess.PIPE, text=True)
    if sim.returncode:
        raise RuntimeError(sim.stdout)
    with (work / "programs.out").open(encoding="ascii") as stream:
        for case, rows in zip(cases, expected):
            for cycle, (pc, row) in enumerate(rows):
                fields = stream.readline().lower().split()
                for (name, want), actual in zip(row.items(), fields, strict=True):
                    if "x" in actual or "z" in actual or int(actual, 16) != want:
                        return case, dict(cycle=cycle, pc=pc, field=name,
                                          expected=f"{want:x}", actual=actual)
        if stream.read().strip():
            raise AssertionError("unexpected trailing RTL snapshots")
    if require_stop:
        stops = Counter(CAUSES[rows[-1][1]["cause"]] for rows in expected)
        ops = {DECODE[c.words[pc]] for c, rows in zip(cases, expected)
               for pc, _ in rows if pc < len(c.words)}
        print(f"PASS {len(cases)} programs ({cases[0].index}..{cases[-1].index}), "
              f"{sum(map(len, expected))} clocks, {len(ops)} opcodes, stops {dict(stops)}",
              flush=True)


def remove_words(words, start, count):
    """Rebase branches and calls, redirecting deleted targets to the next word."""
    result = words[:start] + words[start+count:]
    for i, word in enumerate(result):
        if DECODE[word] in ("JMP", "LOOP", "CALL") and (word & 127) >= start:
            target = max(start, (word & 127) - count)
            result[i] = (word & ~127) | min(target, len(result)-1)
    return result


def reduce_failure(work, case, error):
    """Remove chunks, then individual words, while preserving the failing field."""
    case = replace(case, peers=case.peers[:error["cycle"]])
    size = len(case.words) // 2
    while size:
        for pos in range(len(case.words)-size+1):
            candidate = replace(case, words=remove_words(case.words, pos, size))
            mismatch = compare(work, [candidate])
            if mismatch and mismatch[1]["field"] == error["field"]:
                error = mismatch[1]
                case = replace(candidate, peers=candidate.peers[:error["cycle"]])
                size = min(size, len(case.words)//2)
                break
        else:
            size //= 2
    return case, error


def save(path, case, error):
    case = replace(case, peers=case.peers[:error["cycle"]])
    path.write_text(json.dumps(dict(program=asdict(case), mismatch=error), indent=2) + "\n",
                    encoding="ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=19)
    parser.add_argument("--count", type=int, default=256)
    parser.add_argument("--replay", type=Path, help="replay a saved input through its failing cycle")
    args = parser.parse_args()
    if args.replay:
        record = json.loads(args.replay.read_text(encoding="ascii"))["program"]
        record.pop("parallel", None)  # older replay files recorded the ISA selection
        cases = iter([Program(**record)])
    else:
        if args.count < 1:
            parser.error("--count must be positive")
        print(f"Program seed {args.seed}", flush=True)
        cases = (generate(args.seed, i) for i in range(args.count))
    output = ROOT / "build" / "programs"
    output.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=output) as temp:
        work = Path(temp)
        build_pin_tb(work)
        # Bound both the number of snapshots in memory and the work per vvp run.
        while batch := list(islice(cases, 128)):
            mismatch = compare(work, batch, require_stop=not args.replay)
            if not mismatch:
                continue
            case, error = mismatch
            print(f"FAIL seed {case.seed}, program {case.index}, {error}", flush=True)
            if not args.replay:
                save(output / "first.json", case, error)
                reduced = output / "reduced.json"
                save(reduced, *reduce_failure(work, case, error))
                print(f'Replay with python tools/check_programs.py --replay "{reduced}"')
            raise SystemExit(1)
        if args.replay:
            print("PASS saved program through the recorded cycle")


if __name__ == "__main__":
    main()
