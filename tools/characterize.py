"""Sweep the retry window and compare two real ProtocolForge firmware images."""
import argparse
import csv
import json
import re
import subprocess
import sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from statistics import mean, median
from tempfile import TemporaryDirectory

if __package__:
    from .check_isa import Engine, PROGRAMS, address_probe, assemble
    from .run_rtl import build_pin_tb, vectors
    from .synth import ROOT
else:
    from check_isa import Engine, PROGRAMS, address_probe, assemble
    from run_rtl import build_pin_tb, vectors
    from synth import ROOT


WINDOW = (200, 800, 1200)
PROGRAM = {"checker": "retry", "polling": "retry_poll"}
VERDICTS = {2: "EARLY", 3: "PASS", 4: "LATE", 5: "MISS"}
PULSE_WIDTHS = (1, 2, 3, 4, 8)
BOUNDARIES = (1, 4, 197, 198, 199, 200, 201, 203, 236, 237, 240, 241, 242,
              400, 799, 800, 801, 804, 1199, 1200, 1201)


@dataclass(frozen=True)
class Case:
    scenario: str
    retry: int
    phase: int = 0
    width: int = 0
    address: int = 0xa6

    @property
    def first(self):
        # The independent stimulus schedule determines the first qualified edge.
        age = self.phase if self.width > 0 else self.retry
        return age if 1 <= age <= WINDOW[2] else None

    @property
    def expected(self):
        if self.first is None:
            return "MISS"
        if self.first < WINDOW[0]:
            return "EARLY"
        return "PASS" if self.first <= WINDOW[1] else "LATE"

    @property
    def accept(self):
        return self.expected == "PASS" and self.address == 0xa6


def stimuli(quick=False):
    ages = BOUNDARIES if quick else range(1, WINDOW[2]+2)
    cases = [Case("retry", age) for age in ages]
    # Deliberately short, non-protocol pulses are a separate stress workload.
    # Follow each pulse with an ordinary attempt that would otherwise be valid.
    phases = (1, 2, 3, 4, 5, 198, 199) if quick else range(1, WINDOW[0])
    cases += [Case("pulse", 400, phase, width) for width in PULSE_WIDTHS for phase in phases]
    # Keep these rows together in every simulator shard. No reset or image
    # reload between each fault and its recovery probe.
    cases += [Case("missing", -1), Case("recovery", 400),
              Case("wrong_address", 400, address=0xa8), Case("recovery", 400),
              Case("scl_low", 400, 30, -1)]
    return cases


@dataclass(frozen=True)
class Observation:
    verdict: str
    age: int | None
    ack: bool
    ack_delay: int | None
    marker: int


def pin_trials(cases, work, jobs, images=tuple(PROGRAM), netlist=None):
    """Compile once, then give each vvp worker its own files and fresh reset."""
    build_pin_tb(work, netlist=netlist)
    controls = next(i for i, c in enumerate(cases) if c.scenario == "missing")
    count = min(controls, max(1, jobs // len(images)))
    bounds = [n * controls // count for n in range(count)] + [len(cases)]

    def simulate(task):
        name, part = task
        directory = work / f"{name}-{part}"
        directory.mkdir(exist_ok=True)
        vectors(directory)
        first, stop = bounds[part:part+2]
        with (directory / "response.in").open("w", encoding="ascii") as stream:
            for i in range(first, stop):
                c = cases[i]
                print(i, c.retry, c.phase, c.width, c.address, file=stream)
        flags = ["+poll"] if name == "polling" else []
        cmd = ["vvp", str(work / "pins.vvp"), "+measure", *flags]
        proc = subprocess.run(cmd, cwd=directory, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, timeout=3600)
        if proc.returncode:
            raise RuntimeError(f"{name}, shard {part}: {proc.stdout}")
        observed = {}
        for line in (directory / "response.out").read_text().splitlines():
            i, verdict, age, ack, delay, width = map(int, line.split())
            if i != first + len(observed) or ack not in (0, 1):
                raise ValueError(f"invalid pin result: {line}")
            observed[i] = Observation(VERDICTS[verdict], None if age == -1 else age,
                                      bool(ack), None if delay == -1 else delay, width)
        if len(observed) != stop-first:
            raise RuntimeError(f"incomplete {name} simulation: {proc.stdout}")
        print(f"{name} pin trials {first+1}..{stop} complete", flush=True)
        return name, observed

    results = {name: {} for name in images}
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        for name, rows in pool.map(simulate, [(n, i) for n in images for i in range(count)]):
            results[name].update(rows)
    return results


def issue(engine, pins):
    # Count each WAIT or DELAY once. A taken loop branch is a fresh issue.
    issued = not (engine.hold or engine.failed)
    engine.tick(pins)
    return int(issued)


def first_probe(words):
    """Save a checkpoint before age zero. The first probe is identical in every trial."""
    engine = Engine(words, allow=5, od=3, window=WINDOW)
    events = {}
    _, stop = address_probe(events, 20, 0xa6, data_offset=50)
    bus, issues = 3, 0
    for tick in range(stop+1):
        bus = events.get(tick, bus)
        issues += issue(engine, bus)
        if engine.oe & 1 or engine.p & engine.oe & 4 or engine.stop:
            raise AssertionError("unexpected first ACK, marker or halt")
    return engine, issues


def model_trial(name, case, checkpoint):
    """Use the same controller at the synchronized input boundary of the ISA model."""
    engine, issues = deepcopy(checkpoint)
    origin = engine.t
    events = {}
    if case.width > 0:
        events.update({case.phase: 2, case.phase+case.width: 3})
    elif case.width < 0:
        events.update({20: 1, 30: 0, 40: 1, 50: 3})
    if case.retry >= 0:
        address_probe(events, case.retry, case.address, data_offset=50)
    bus, marker, driven, timed_issues = 3, 0, [], 0
    while engine.stop is None:
        age = engine.t-origin
        if age > 6000:
            raise AssertionError(f"missing HALT for {name} {case}")
        bus = events.get(age, bus)
        issued = issue(engine, bus & ~engine.oe)
        issues += issued
        if 1 <= age <= 240:
            timed_issues += issued
        high = bool(engine.oe & engine.p & 4)
        if high != (1 <= age <= 240) or engine.oe & 0xfa or engine.oe & engine.p & 1:
            raise AssertionError(f"marker or open-drain violation at age {age}")
        marker += high
        if engine.oe & 1:
            driven.append(age)

    # Physical START reaches the synchronized instruction input after three
    # clock edges. Measure ACK onset relative to that external START.
    ack = bool(driven)
    delay = driven[0]+3-case.retry if ack else None
    if ack and not (3400 <= delay <= 3600 and 3799 <= driven[-1]+3-case.retry <= 3810
                    and len(driven) == driven[-1]-driven[0]+1):
        raise AssertionError("ACK did not cover the ninth high phase")
    if (engine.stop != "HALT" or engine.user == ack or engine.ovf or
            engine.rx != [0xa6]*(1+ack) or marker != 240):
        raise AssertionError(f"unexpected completion for {name} {case}")
    if name == "checker":
        verdict = engine.result
        observed = None if verdict == "MISS" else engine.dt
        if engine.arm[0] != origin or (observed is None and engine.dt != WINDOW[2]):
            raise AssertionError("incorrect ARM origin or expiry")
    else:
        if engine.arm or len(engine.trace) != 4 or engine.trace[1][0] != origin:
            raise AssertionError("polling must operate without ARM, with a trace origin")
        sample, _, tag = engine.trace[2]
        verdict = VERDICTS[tag-0x30]
        observed = None if verdict == "MISS" else sample-origin-2
    return Observation(verdict, observed, ack, delay, marker), issues, timed_issues


def characterize(cases, pins=None):
    """Score actual events against the stimulus, independently of both programs."""
    rows = []
    for name, program in PROGRAM.items():
        words = assemble(PROGRAMS[program])
        checkpoint = first_probe(words)
        for i, c in enumerate(cases):
            model, issues, busy = model_trial(name, c, checkpoint)
            seen = pins[name][i] if pins is not None else model
            if seen != model:
                raise AssertionError(f"{name} {c}: pins {seen}, reference {model}")
            # A later retry must not be counted as detection of the injected
            # edge. Exclude misses and expiry from the timestamp error stats.
            hit = (seen.age is not None and c.first is not None and seen.age >= c.first
                   and (c.width <= 0 or seen.age < c.phase+c.width))
            missed = c.first is not None and not hit
            error = seen.age-c.first if hit and c.first is not None else None
            correct = seen.verdict == c.expected and seen.ack == c.accept
            if (name == "checker" and (missed or error not in (0, None))) or (
                    (name == "checker" or c.scenario != "pulse") and not correct):
                raise AssertionError(f"{name} {c}: unexpected result {seen}")
            rows.append(dict(trial=i, method=name, scenario=c.scenario,
                             retry_age=c.retry if c.retry >= 0 else None,
                             pulse_age=c.phase or None, pulse_width=c.width if c.width > 0 else None,
                             address=f"0x{c.address:02X}" if c.retry >= 0 else None,
                             expected_age=c.first, expected=c.expected, expected_ack=int(c.accept),
                             observed_age=seen.age, observed=seen.verdict, ack=int(seen.ack),
                             missed_first=int(missed), error_cycles=error, correct=int(correct),
                             ack_delay_cycles=seen.ack_delay, marker_cycles=seen.marker,
                             issued_model=issues, marker_issues_model=busy, words=len(words),
                             source="rtl" if pins is not None else "model"))
    return rows


def distribution(values, histogram=True):
    values = sorted(v for v in values if v is not None)
    if not values:
        return {"count": 0}
    result = dict(count=len(values), minimum=values[0], median=median(values),
                  mean=round(mean(values), 6), maximum=values[-1])
    if histogram:
        result["histogram"] = dict(sorted(Counter(values).items()))
    return result


def blind_runs(pulse, width):
    """Return inclusive runs of consecutive tested phases that went undetected."""
    spans = []
    for row in pulse:
        if row["pulse_width"] == width and row["missed_first"]:
            phase = row["pulse_age"]
            if spans and spans[-1][1]+1 == phase:
                spans[-1][1] = phase
            else:
                spans.append([phase, phase])
    return spans


def summarize(rows):
    summary = {}
    for name in PROGRAM:
        subset = [r for r in rows if r["method"] == name]
        normal = [r for r in subset if r["scenario"] == "retry"]
        pulse = [r for r in subset if r["scenario"] == "pulse"]
        recovery = [r for r in subset if r["scenario"] == "recovery"]
        accepted = [r["retry_age"] for r in normal if r["ack"]]
        blob = b"".join(w.to_bytes(2, "little") for w in assemble(PROGRAMS[PROGRAM[name]]))
        summary[name] = dict(
            words=len(blob)//2, bytes=len(blob), sha256=sha256(blob).hexdigest(),
            normal_cases=len(normal), correct=sum(r["correct"] for r in normal),
            accepted=len(accepted), first_ack=min(accepted), last_ack=max(accepted),
            missed_normal=sum(r["missed_first"] for r in normal),
            decisions=dict(Counter(r["observed"] for r in normal)),
            error_cycles=distribution(r["error_cycles"] for r in normal),
            ack_delay_cycles=distribution(r["ack_delay_cycles"] for r in normal),
            issue_count_model=distribution([r["issued_model"] for r in normal], histogram=False),
            marker_issues_model=distribution([r["marker_issues_model"] for r in normal], histogram=False),
            pulses=len(pulse), missed_pulses=sum(r["missed_first"] for r in pulse),
            false_acks=sum(r["ack"] for r in pulse),
            pulse_misses_by_width={w: sum(r["missed_first"] for r in pulse if r["pulse_width"] == w)
                                   for w in sorted({r["pulse_width"] for r in pulse})},
            blind_phase_ranges={w: blind_runs(pulse, w) for w in PULSE_WIDTHS},
            recoveries=sum(r["correct"] for r in recovery), recovery_trials=len(recovery),
            marker_widths=sorted({r["marker_cycles"] for r in subset}))
    return summary


def area_study(cases, pins, work):
    """Rebuild matched mappings and compare a directed subset at zero delay."""
    build = ROOT / "build"
    variants = {}
    for variant in ("full", "no_checker", "no_trace"):
        subprocess.run([sys.executable, str(ROOT / "tools/synth.py"), "--study", variant],
                       cwd=ROOT, check=True)
        log = (build / f"typ_{variant}.log").read_text(errors="replace")
        area = re.search(r"Chip area for module [^\n]+:\s*([\d.]+)", log)
        delay = re.search(r"ABC: .*Delay =\s*([\d.]+) ps", log)
        if not area:
            raise RuntimeError(f"missing mapped area for {variant}")
        variants[variant] = dict(area_um2=float(area[1]), abc_delay_ps=float(delay[1]) if delay else None)
    selected = [i for i, c in enumerate(cases)
                if (c.scenario == "retry" and c.retry in (199, 200, 800, 801))
                or (c.width == 1 and c.phase in (1, 4)) or c.scenario not in ("retry", "pulse")]
    subset = [cases[i] for i in selected]
    # Both images read trace records, so the trace-disabled study is area only.
    for name, variant in (("checker", "full"), ("polling", "no_checker")):
        results = pin_trials(subset, work / variant, 1, (name,), build / f"typ_{variant}.v")
        for j, i in enumerate(selected):
            if results[name][j] != pins[name][i]:
                raise AssertionError(f"{variant}: mapped vs RTL disagreement at {cases[i]}")
        variants[variant].update(image=PROGRAM[name], matched_gate_trials=len(selected))
    full = variants["full"]["area_um2"]
    delta = full - variants["no_checker"]["area_um2"]
    return dict(variants=variants, checker_delta_um2=round(delta, 6),
                checker_pct_of_full=round(100*delta/full, 4), gate_trial_ids=selected)


def write_report(output, rows, summary):
    with (output / "trials.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    # Keep file:// viewing offline. Include only the small subset needed for
    # drill-downs, and index both methods by the same stimulus ID.
    samples = {name: [dict(age=r["retry_age"], observed=r["observed_age"], result=r["observed"],
                           ack=r["ack"], issues=r["marker_issues_model"])
                      for r in rows if r["method"] == name and r["scenario"] == "retry"]
               for name in PROGRAM}
    data = json.dumps(dict(summary=summary, samples=samples), separators=(",", ":"))
    template = Path(__file__).with_name("response_report.html").read_text(encoding="utf-8")
    html = template.replace("__DATA__", data.replace("<", "\\u003c"))
    (output / "report.html").write_text(html, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true", help="sample boundaries and seven pulse phases")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--model-only", action="store_true", help="run just the Python instruction model")
    group.add_argument("--area", action="store_true", help="also map three variants and test two gate netlists")
    parser.add_argument("--jobs", type=int, default=4, help="maximum concurrent Icarus workers")
    parser.add_argument("--output", type=Path, help="report directory (default under build/)")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    suffix = ("_quick" if args.quick else "") + ("_model" if args.model_only else "")
    output = (args.output or ROOT / "build" / ("characterization" + suffix)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    cases = stimuli(args.quick)
    print(f"40 MHz, {len(cases)} cases per image, {'model only' if args.model_only else 'RTL and model'}",
          flush=True)
    with TemporaryDirectory(dir=output) as directory:
        work = Path(directory)
        pins = None if args.model_only else pin_trials(cases, work, args.jobs)
        rows = characterize(cases, pins)
        summary = dict(schema=1, clock_hz=40_000_000, quick=args.quick, source=rows[0]["source"],
                       trials=len(rows), timing_origin="one clock after sampled STOP",
                       window_min=WINDOW[0], window_max=WINDOW[1], expiry=WINDOW[2],
                       polling_capture_offset_clocks=2, marker_clocks=240, host_transfers_during_run=0,
                       pulse_phases=sorted({c.phase for c in cases if c.width > 0}),
                       methods=summarize(rows))
        for name, s in summary["methods"].items():
            print(f"[PASS] {name}: {s['words']} words, {s['correct']}/{s['normal_cases']} retry decisions, "
                  f"ACK ages {s['first_ack']}..{s['last_ack']}, max timestamp error "
                  f"{s['error_cycles']['maximum']} clocks, {s['missed_pulses']}/{s['pulses']} pulses missed",
                  flush=True)
        if args.area:
            summary["mapping"] = area_study(cases, pins, work)
            study = summary["mapping"]
            print(f"[PASS] {2*len(study['gate_trial_ids'])} gate cases, "
                  f"checker delta {study['checker_delta_um2']:.2f} um^2 "
                  f"({study['checker_pct_of_full']:.2f}% of full mapping)")
        write_report(output, rows, summary)
    print(f"[DONE] {output / 'report.html'}")


if __name__ == "__main__":
    main()
