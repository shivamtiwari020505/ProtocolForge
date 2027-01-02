"""Fail the hybrid build on incomplete or unsafe final physical reports."""
import csv
import math
from pathlib import Path
import re

import klayout.db as db

RUN = Path("runs/wokwi")
FINAL = RUN / "final"
RAM = "RM_IHPSG13_1P_64x16_c2"


def one(pattern):
    files = list(RUN.glob(pattern))
    if len(files) != 1:
        raise ValueError(f"Expected one {pattern}, found {files}")
    return files[0]


def check(condition, message):
    if not condition:
        raise ValueError(message)


def power():
    report = one("*-openroad-irdropreport/irdrop.rpt").read_text()
    for net in ("VPWR", "VGND"):
        check(f"All shapes on net {net} are connected" in report, f"Unverified {net}")
    pnl = one("final/pnl/*.v").read_text()
    macros = re.findall(r"\b" + RAM + r"\s+\\?(\S+)\s*\((.*?)\);", pnl, re.S)
    expected = {f"store_{b}.stripe[{n}].ram" for b in "ab" for n in range(4)}
    check(len(macros) == 8 and {name for name, _ in macros} == expected, "SRAM instance mismatch")
    for name, ports in macros:
        for pin, net in (("VDD!", "VPWR"), ("VDDARRAY!", "VPWR"), ("VSS!", "VGND")):
            check(re.search(r"\.\\" + pin + r"\s+\(\s*" + net + r"\s*\)", ports),
                  f"{name} {pin} missing {net}")
    print("Verified both power grids and 24 SRAM supply connections")


def geometry(count):
    layout = db.Layout()
    layout.read(str(one("final/gds/*.gds")))
    top, ram = layout.top_cell(), layout.cell(RAM)
    check(ram is not None and abs(layout.dbu - 0.001) < 1e-10, "Unexpected GDS or units")
    instances = [i for i in top.each_inst() if i.cell_index == ram.cell_index()]
    check(len(instances) == 8, "Expected eight SRAMs in GDS")
    if not count:
        return
    # Magic's LEF obstruction covers empty space between SRAM Metal4 columns.
    # Accept only markers on exported supply stripes with no actual macro metal.
    m4 = layout.layer(50, 0)
    metal = db.Region(ram.begin_shapes_rec(m4))
    rails = db.Region()
    lef = one("final/lef/*.lef").read_text()
    for net in ("VPWR", "VGND"):
        pin = lef.split(f"  PIN {net}\n")[1].split(f"  END {net}")[0]
        check(set(re.findall(r"LAYER (\w+)", pin)) == {"Metal4"}, "Unexpected rail layer")
        for coords in re.findall(r"RECT\s+([^;]+);", pin):
            rails.insert(db.Box(*(round(float(x) / layout.dbu) for x in coords.split())))
    check((rails - db.Region(top.shapes(m4))).is_empty(), "Supply LEF mismatch")
    feedback = one("*-magic-spiceextraction/feedback.txt").read_text()
    markers = re.findall(r'box (\d+) (\d+) (\d+) (\d+)\s+feedback add "Illegal overlap '
                         r'between (?:obsm4 and metal4|metal4 and obsm4) ', feedback)
    check(len(markers) == count, "Unexpected extraction marker type or count")
    for coords in markers:
        # The CMOS5L Magic feedback grid is 5 nm.
        box = db.Box(*(5 * int(x) for x in coords))
        inst, = [i for i in instances if i.bbox().contains(box.center())]
        check((db.Region(box) - rails.sized(5)).is_empty(), f"Off-rail marker {box}")
        check((db.Region(inst.trans.inverted() * box) & metal).is_empty(),
              f"Overlap with physical SRAM metal at {box}")
    print(f"Checked {count} abstract obstruction markers against SRAM GDS")


def main():
    with (FINAL / "metrics.csv").open(newline="") as report:
        metrics = {row["Metric"]: row["Value"] for row in csv.DictReader(report)}

    def value(key):
        number = float(metrics[key])
        check(math.isfinite(number), f"Invalid {key}")
        print(key, number)
        return number

    failures = []
    for key in ("route__antenna_violation__count", "route__drc_errors",
                "design__lvs_error__count", "design__max_fanout_violation__count",
                "design__max_slew_violation__count", "design__max_cap_violation__count",
                "timing__setup_vio__count", "timing__hold_vio__count"):
        if value(key) != 0:
            failures.append(key)
    for kind in ("setup", "hold"):
        base = f"timing__{kind}__ws__corner:"
        corners = [key for key in metrics if key.startswith(base)]
        for speed in ("fast", "slow", "typ"):
            check(any(f"_{speed}_" in key for key in corners), f"Missing {speed} {kind}")
        for key in corners:
            if value(key) < 0:
                failures.append(key)
    check(value("design__instance__count__macros") == 8, "Missing SRAMs")
    check(value("ir__drop__worst") >= 0, "Invalid IR drop")
    power()
    geometry(int(metrics["magic__illegal_overlap__count"]))
    check(not failures, f"Physical violations in {failures}")


if __name__ == "__main__":
    main()
