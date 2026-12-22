"""Run ProtocolForge through just the eight host and eight protocol pins."""
from pathlib import Path
import argparse
import random
import subprocess
import re
if __package__:
    from .check_isa import PROGRAMS, DECODE, assemble, profile_words, run
    from .pf_profiles import profile
    from .synth import ROOT, sources
else:
    from check_isa import PROGRAMS, DECODE, assemble, profile_words, run
    from pf_profiles import profile
    from synth import ROOT, sources


def spi_source(mode, lsb):
    text = PROGRAMS[f"spi{mode % 2}"]
    if mode >= 2:
        text = re.sub(r"SET 0x01,([01])", lambda m: f"SET 0x01,{1-int(m[1])}", text)
    return text.replace("MSB", "LSB") if lsb else text


def window_vectors(work, seed):
    """Compare real pin activity with the instruction model, including input latency."""
    rng = random.Random(seed)
    codes = {"EARLY": 2, "PASS": 3, "LATE": 4, "MISS": 5, "CANCEL": 6}
    seen = set()
    with (work / "windows.txt").open("w", encoding="ascii") as f:
        for i in range(256):
            p, q = rng.sample(range(8), 2)
            falling, level = rng.randrange(2), rng.randrange(2)
            edge = "FALL" if falling else "RISE"
            qualifier = f",{q},{level}" if i%3 else ""
            mask = rng.choice((0, 1 << p, 255))
            lo, hi, end = sorted(rng.sample(range(3, 60), 3))
            # ARM at cycle 4. A few images deliberately halt before timeout.
            delay = 1 if i%16 == 12 else 60
            words = assemble(f"WATCH {mask}\nDELAY 3\nARM {p},{edge}{qualifier}\nDELAY {delay}\nHALT")
            age = (lo-1, lo, hi, hi+1, end, end+1, 1, None)[i%8]
            drive = [rng.getrandbits(8) for _ in range(64)]
            # Each drive follows edge n and reaches the sampled bus at n+3.
            # Leave one eighth of cases fully random. In the others, hide
            # earlier edges with the qualifier or hold the sense pin idle.
            if age is not None:
                for t in range(1, age+1):
                    if qualifier and t < age:
                        drive[t] = (drive[t] & ~(1 << q)) | ((1-level) << q)
                    else:
                        drive[t] = (drive[t] & ~(1 << p)) | (falling << p)
                drive[age+1] = ((drive[age+1] & ~((1 << p) | (1 << q))) |
                                ((1-falling) << p) | (level << q))
            e = run(words, lambda e: drive[e.t-3] if e.t >= 3 else 0,
                    initial=0, window=(lo, hi, end))
            assert e.stop == "HALT"
            if age is not None:
                expected = ("CANCEL" if delay == 1 and age > 2 else
                            "EARLY" if age < lo else "PASS" if age <= hi else
                            "LATE" if age <= end else "MISS")
                assert e.result == expected, (seed, i, e.result, expected)
            seen.add(e.result)
            # Five program words, three window registers, 64 pin bytes and expected state.
            values = [*words, lo, hi, end, int.from_bytes(bytes(drive), "little"),
                      codes[e.result], e.dt, e.sample, len(e.trace), int(e.ovf)]
            print(*(f"{v:x}" for v in values), file=f)
    assert seen == set(codes), seen


def vectors(work, clock_mhz=40):
    images = {name: assemble(text, clock_mhz=clock_mhz) for name, text in PROGRAMS.items()}
    images["uart_rx_p7"] = profile_words(
        profile("UART", direction="rx", pins=(7,), clock_mhz=clock_mhz))
    images["masks"] = assemble("""SET 0xa5,1
DIR 0xff,1
LDI O,0x5a
WRITE 0x0f
WRITE 0
WRITE 0xf0
WRITE 0xff
LDI O,0xa5
WRITE 0xff
HALT""")
    images["samples"] = assemble(
        "LDI I,0xcc\nDELAY 2\nSAMPLE\nPUSH\nSAMPLE\nPUSH\nHALT")
    for mode in range(4):
        for lsb in range(2):
            images[f"spi_{mode}_{lsb}"] = assemble(spi_source(mode, lsb), clock_mhz=clock_mhz)
    images["control"] = assemble("""LDI Y,3
loop: MOV I,Y
PUSH
LOOP Y,loop
LDI X,0
repeat: LOOP X,repeat
CMP X,0
JMP NE,bad
CALL sub
HALT
bad: IRQ
HALT
sub: LDI I,0x55
PUSH
RET""")
    images["trace"] = assemble("WATCH 1\nARM 1,RISE\nDELAY 100\nCAP 9\nHALT")
    images["stream"] = assemble("""JMP TXEMPTY,0
PULL
MOV I,O
JMP RXFULL,3
PUSH
JMP AL,0""")
    for name, words in images.items():
        (work / (name + ".hex")).write_text("".join(f"{x:04x}\n" for x in
            [len(words)] + words + [0] * (128-len(words))), encoding="ascii")
    (work / "legal.mem").write_text("".join("1\n" if op else "0\n" for op in DECODE))


def functional_cells(work):
    """Create a local zero-delay copy. Icarus does not drive delayed timing-check nets."""
    src = (ROOT / "build/sg13cmos5l_stdcell.v").read_text(encoding="utf-8")
    src = re.sub(r"\bspecify\b.*?\bendspecify\b", "", src, flags=re.S)
    # Keep the actual UDP state tables and combinational logic unmodified.
    def connect(match):
        pins = re.findall(r"\bdelayed_(\w+)", match[0])
        return match[0] + "".join(f"\n    assign delayed_{pin} = {pin};" for pin in pins)
    if not re.search(r"\bassign\s+delayed_", src):
        src = re.sub(r"\bwire\s+delayed_[^;]+;", connect, src)
    dest = work / "cells_functional.v"
    dest.write_text("// Adapted for Icarus functional simulation only.\n" + src, encoding="utf-8")
    return str(dest)


def build_pin_tb(work, mhz=40, netlist=None):
    """Compile the pin-level testbench for either verification or measurement."""
    work.mkdir(exist_ok=True, parents=True)
    flags = ["iverilog", "-g2012", "-Wall", "-Itest", "-s", "pf_pin_tb",
             f"-Ppf_pin_tb.MHZ={mhz}", "-o", str(work / "pins.vvp")]
    if netlist:
        flags += ["-DMAPPED", "-DFUNCTIONAL", "build/sg13cmos5l_udp.v",
                  functional_cells(work), str(netlist.resolve(strict=True))]
    else:
        flags += sources()
    subprocess.run(flags + ["test/adxl345_i2c_model.sv", "test/pf_pin_tb.sv"], cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--netlist", type=Path, help="use a mapped netlist and the two IHP cell models in build")
    parser.add_argument("--sweep", action="store_true", help="run all retry ages 1..1201")
    parser.add_argument("--waves", action="store_true", help="write pins.vcd")
    parser.add_argument("--seed", type=int, default=19, help="seed for differential pin tests")
    parser.add_argument("--bus-only", action="store_true", help="run just the parallel bus benchmark and checks")
    parser.add_argument("--simulate-60", action="store_true",
                        help="simulate all protocol examples at 60 MHz (RTL only, no timing signoff)")
    args = parser.parse_args()
    if args.bus_only and args.sweep:
        parser.error("--bus-only cannot be combined with --sweep")
    if args.simulate_60 and (args.sweep or args.netlist):
        parser.error("--simulate-60 is a separate RTL regression, incompatible with --sweep or --netlist")
    mhz = 60 if args.simulate_60 else 40
    run_name = args.netlist.stem + "_pins" if args.netlist else "rtl_pins"
    if args.bus_only:
        run_name += "_bus"
    work = ROOT / "build" / (run_name + ("_60" if args.simulate_60 else ""))
    work.mkdir(exist_ok=True, parents=True)
    vectors(work, mhz)
    if not args.bus_only:
        window_vectors(work, args.seed)
        print(f"Response-window seed {args.seed}, {mhz} MHz", flush=True)
    build_pin_tb(work, mhz, args.netlist)
    switches = (["+sweep"] if args.sweep else []) + (["+waves"] if args.waves else [])
    if args.bus_only:
        switches.append("+bus")
    subprocess.run(["vvp", "pins.vvp", *switches], cwd=work, check=True)


if __name__ == "__main__":
    main()
