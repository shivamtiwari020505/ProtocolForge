"""Map at the 25 ns target with a local IHP Liberty file and Yosys/ABC."""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
TOP = "tt_um_protocolforge"


def sources():
    # One source manifest for simulation and synthesis, no PyYAML dependency.
    files = re.findall(r'^\s+- "([a-zA-Z0-9_]+\.v)"', (ROOT / "info.yaml").read_text(), re.M)
    if not files:
        raise ValueError("Missing Verilog manifest in info.yaml")
    return ["src/" + name for name in files]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--liberty", type=Path,
                        default=Path("build/sg13cmos5l_stdcell_typ_1p20V_25C.lib"))
    parser.add_argument("--name", choices=("typ", "slow"), default="typ")
    parser.add_argument("--study", choices=("full", "no_checker", "no_trace"),
                        help="use matched preliminary passes for an area comparison")
    args = parser.parse_args()
    lib = args.liberty.resolve(strict=True)
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    if lib.parent != build:
        shutil.copyfile(lib, build / lib.name)
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", lib.name):
        parser.error("use a plain filename for the Liberty file")
    lib = "build/" + lib.name
    prefix = "build/" + args.name + ("_" + args.study if args.study else "")
    experiment = ""
    if args.study:
        disabled = {"full": (), "no_checker": ("result", "dt", "sample"),
                    "no_trace": ("trace_byte", "trace_level", "overflow")}[args.study]
        experiment = "proc\ncd pf_observer\n" + "".join(
            f"connect -nomap -set {port} 0\n" for port in disabled) + "cd ..\nopt_clean\n"
    script = f"""read_verilog {' '.join(sources())}
hierarchy -check -top {TOP}
{experiment}synth -top {TOP} -flatten -noabc
check -assert
dfflibmap -liberty {lib}
abc -D 25000 -liberty {lib} -constr build/load.constr
clean
read_liberty -lib -ignore_miss_func {lib}
check -assert
stat -liberty {lib}
write_verilog -noattr -noexpr -nodec -simple-lhs {prefix}.v
"""
    (build / "load.constr").write_text("set_driving_cell sg13cmos5l_buf_2\nset_load 10\n")
    (ROOT / (prefix + ".ys")).write_text(script)
    env = os.environ.copy()
    if env.get("OSS_CAD_SUITE"):
        suite = Path(env["OSS_CAD_SUITE"])
        env["PATH"] = os.pathsep.join([str(suite / "bin"), str(suite / "lib"), env["PATH"]])
    yosys = shutil.which("yosys", path=env["PATH"])
    if not yosys:
        parser.error("Yosys missing. Set OSS_CAD_SUITE to the suite directory or add Yosys to PATH.")
    log = ROOT / (prefix + ".log")
    with log.open("w") as stream:
        result = subprocess.run([yosys, "-Q", "-s", prefix + ".ys"], cwd=ROOT, env=env,
                                stdout=stream, stderr=subprocess.STDOUT)
    output = log.read_text(errors="replace").splitlines()
    if result.returncode:
        print("\n".join(output[-30:]))
        raise SystemExit(result.returncode)
    mapped = sum(int(match[1]) for line in output
                 if (match := re.match(r"^\s+(\d+)\s+[0-9.E+]+\s+sg13cmos5l_", line)))
    print(f"Mapped standard cells: {mapped}")
    print("\n".join(line for line in output
                    if re.search(r"Chip area|sequential elements|ABC: .*Delay =|Found and reported|^\s+\d+\s+\S+\s+cells$", line)))
    print(f"Netlist and log: {prefix}.v, {prefix}.log")


if __name__ == "__main__":
    main()
