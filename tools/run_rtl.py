"""Run ProtocolForge through just the eight host and eight protocol pins."""
from pathlib import Path
import argparse
import subprocess
import re
from check_isa import PROGRAMS, DECODE, assemble
from synth import ROOT, sources


def spi_source(mode, lsb):
    text = PROGRAMS[f"spi{mode % 2}"]
    if mode >= 2:
        text = re.sub(r"SET 0x01,([01])", lambda m: f"SET 0x01,{1-int(m[1])}", text)
    return text.replace("MSB", "LSB") if lsb else text


def vectors(work):
    images = {name: assemble(text) for name, text in PROGRAMS.items()}
    for mode in range(4):
        for lsb in range(2):
            images[f"spi_{mode}_{lsb}"] = assemble(spi_source(mode, lsb))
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--netlist", type=Path, help="use a mapped netlist and the two IHP cell models in build")
    parser.add_argument("--sweep", action="store_true", help="run all retry ages 1..1201")
    parser.add_argument("--waves", action="store_true", help="write pins.vcd")
    args = parser.parse_args()
    work = ROOT / "build" / (args.netlist.stem + "_pins" if args.netlist else "rtl_pins")
    work.mkdir(exist_ok=True, parents=True)
    vectors(work)
    flags = ["iverilog", "-g2012", "-Wall", "-s", "pf_pin_tb", "-o", str(work / "pins.vvp")]
    if args.netlist:
        flags += ["-DMAPPED", "-DFUNCTIONAL", "build/sg13cmos5l_udp.v",
                  functional_cells(work), str(args.netlist.resolve(strict=True))]
    else:
        flags += sources()
    subprocess.run(flags + ["test/adxl345_i2c_model.sv", "test/pf_pin_tb.sv"], cwd=ROOT, check=True)
    switches = (["+sweep"] if args.sweep else []) + (["+waves"] if args.waves else [])
    subprocess.run(["vvp", "pins.vvp", *switches], cwd=work, check=True)


if __name__ == "__main__":
    main()
