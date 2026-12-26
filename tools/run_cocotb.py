"""Run the template smoke test without needing make on Windows."""
import argparse
import os
import sys
from pathlib import Path
from synth import ROOT, sources


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--netlist", type=Path, help="use a locally mapped netlist")
    args = parser.parse_args()
    local = ROOT / "build" / "pf_sim" / "Lib" / "site-packages"
    if os.name == "nt" and local.is_dir():
        sys.path.insert(0, str(local))
        os.environ["PATH"] = str(local / "cocotb" / "libs") + os.pathsep + os.environ["PATH"]
    sys.path.insert(0, str(ROOT / "test"))
    from cocotb_tools.runner import get_runner, get_results
    runner = get_runner("icarus")
    work = ROOT / "build" / ("cosim_" + args.netlist.stem if args.netlist else "cosim")
    if args.netlist:
        from run_rtl import functional_cells
        work.mkdir(exist_ok=True, parents=True)
        files = [ROOT / "build/sg13cmos5l_udp.v", Path(functional_cells(work)),
                 args.netlist.resolve(strict=True)]
    else:
        files = [ROOT / f for f in sources()]
    files.append(ROOT / "test" / "tb.v")
    runner.build(sources=files, hdl_toplevel="tb", build_dir=work, always=True,
                 defines={"GL_TEST": 1} if args.netlist else {})
    report = runner.test(hdl_toplevel="tb", test_module=["test_pair", "test"], build_dir=work, seed=19)
    if get_results(report) != (2, 0):
        raise SystemExit(f"Unexpected test result, see {report}")


if __name__ == "__main__":
    main()
