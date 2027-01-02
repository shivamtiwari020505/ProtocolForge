"""Run from the repository root in WSL. Load only the public RTL and tests."""
import os
from pathlib import Path
from shutil import copyfile
import site
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT / "build/hybrid"
MODELS = ["RM_IHPSG13_1P_core_behavioral.v", "RM_IHPSG13_1P_64x16_c2.v"]
RTL = [ROOT / "src" / name for name in ("sync_fifo.v", "pf_link.v", "pf_decode.v", "pf_observer.v")]
RTL += [HERE / name for name in ("pf_engine.v", "pf_store.v", "project.v")]


def pins():
    sys.path.insert(0, str(ROOT))
    from tools.run_rtl import vectors, window_vectors
    vectors(OUT)
    window_vectors(OUT, 19)
    subprocess.run(["iverilog", "-g2012", "-Itest", "-s", "pf_pin_tb", "-DFUNCTIONAL",
                    "-o", OUT / "pins.vvp", *(OUT / name for name in MODELS), *RTL,
                    "test/adxl345_i2c_model.sv", "test/pf_pin_tb.sv"], cwd=ROOT, check=True)
    subprocess.run(["vvp", "pins.vvp"], cwd=OUT, check=True)


def run(modules, mapped, netlist=None):
    with TemporaryDirectory() as tmp:
        work = Path(tmp)
        src = work / "src"
        src.mkdir()
        test = work / "test"
        test.mkdir()
        files = [OUT / name for name in MODELS]
        args = "-DFUNCTIONAL"
        if mapped:
            sys.path.insert(0, str(ROOT))
            from tools.run_rtl import functional_cells
            files += [ROOT / "build/sg13cmos5l_udp.v", Path(functional_cells(work)),
                      netlist if netlist is not None else OUT / "hybrid.v"]
            args += " -DGL_TEST"
        else:
            files += RTL
        for path in files:
            copyfile(path, src / path.name)
        for path in [*ROOT.joinpath("test").glob("*.py"), ROOT / "test/tb.v",
                     ROOT / "test/Makefile", HERE / "test_hybrid.py", HERE / "hybrid.py",
                     HERE / "dynamic_can.py", HERE / "test_dynamic_can.py"]:
            copyfile(path, test / path.name)
        env = dict(os.environ)
        # The test Makefile uses $(PWD) for both tb.v and ../src.
        # subprocess cwd changes directories without updating this variable.
        env["PWD"] = str(test)
        env["PATH"] += os.pathsep + str(Path(site.getuserbase()) / "bin")
        env["PYTHONPATH"] = str(ROOT / "tools") + os.pathsep + env.get("PYTHONPATH", "")
        subprocess.run(["make", "COCOTB_TEST_MODULES=" + modules, "COMPILE_ARGS=" + args,
                        "PROJECT_SOURCES=" + " ".join(f.name for f in files)],
                       cwd=test, env=env, check=True)
        subprocess.run([sys.executable, "-m", "cocotb_tools.check_results", "results.xml"],
                       cwd=test, env=env, check=True)


if __name__ == "__main__":
    if "pins" in sys.argv:
        pins()
    else:
        routed = "routed" in sys.argv
        netlist = OUT / "physical/routed.v" if routed else None
        run("test_hybrid" if "quick" in sys.argv else "test_hybrid,test_pair,test_dynamic_can",
            routed or "mapped" in sys.argv, netlist)
