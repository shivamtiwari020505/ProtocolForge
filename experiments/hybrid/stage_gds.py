"""Prepare a disposable checkout for the Tiny Tapeout hybrid GDS job."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SRC = ROOT / "src"
SRAM = "RM_IHPSG13_1P_64x16_c2"


def stage(example):
    # Pin the three upstream files independently of the checkout action.
    for path, digest in {
        "librelane_plugin_sram_pdn.py": "522d22b39c02f935ad49409d701904254a04a582",
        "odb_stripes.py": "5f3e2a301a1c842197433def12a87bff42ae0cfa",
        "src/pdn_cfg.tcl": "1e2a5f7e26b1999cb87bf0603cc9fe26d05d088d",
    }.items():
        data = (example / path).read_bytes()
        if hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest() != digest:
            raise ValueError(f"Unexpected Tiny Tapeout SRAM support file {path}")
        (ROOT / path).write_bytes(data)

    config = json.loads((SRC / "config.json").read_text())
    config.pop("//", None)
    instances = {}
    for bank, columns in (("a", (5, 12)), ("b", (21, 28))):
        for lane in range(4):
            x = round(3.36 + 44.96 * columns[lane % 2], 3)
            y, orient = (37.8, "FS") if lane < 2 else (608.48, "N")
            instances[f"store_{bank}.stripe[{lane}].ram"] = {
                "location": [x, y], "orientation": orient}
    views = "pdk_dir::libs.ref/sg13cmos5l_sram"
    corners = {"typ": "1p20V_25C", "fast": "1p32V_m55C", "slow": "1p08V_125C"}
    config.update(
        meta={"flow": "Classic", "substituting_steps": {
            "+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes"}},
        MACROS={SRAM: {
            "instances": instances,
            "gds": [f"{views}/gds/{SRAM}.gds"],
            "lef": [f"{views}/lef/{SRAM}.lef"],
            "lib": {f"*_{c}_*": [f"{views}/lib/{SRAM}_{c}_{v}.lib"]
                    for c, v in corners.items()}}},
        PDN_CFG="dir::pdn_cfg.tcl", EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER=True,
        PDN_VPITCH=44.96, PDN_VSPACING=3.52, PDN_VOFFSET=6.15,
        PDN_MACRO_CONNECTIONS=["store_.*ram VPWR VGND VDD! VSS!",
                               "store_.*ram VPWR VGND VDDARRAY! VSS!"],
        # Follow the TT SRAM example. Check connectivity after stripe extension,
        # extraction markers against GDS, and finished layout with TT precheck.
        ERROR_ON_PDN_VIOLATIONS=0, RUN_MAGIC_DRC=0, ERROR_ON_ILLEGAL_OVERLAPS=0,
        DECAP_CELLS=[], FILL_CELLS=[f"sg13cmos5l_fill_{n}" for n in (8, 4, 2, 1)],
        GRT_ADJUSTMENT=0.20, RT_MAX_LAYER="Metal4")
    (SRC / "config.json").write_text(json.dumps(config, indent=2) + "\n")
    for name in ("pf_store.v", "pf_engine.v", "project.v", "sram_bb.v"):
        shutil.copyfile(HERE / name, SRC / name)
    manifest = ROOT / "info.yaml"
    text = manifest.read_text()
    start = text.index("  source_files:\n")
    end = text.index("\npinout:", start)
    files = ("sram_bb", "sync_fifo", "pf_link", "pf_decode", "pf_observer",
             "pf_store", "pf_engine", "project")
    manifest.write_text(text[:start] + "  source_files:\n" +
                        "".join(f'    - "{name}.v"\n' for name in files) + text[end:])
    for name in files:
        path = SRC / (name + ".v")
        print(hashlib.sha256(path.read_bytes()).hexdigest(), path.name)


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[1] != "--disposable-checkout":
        sys.exit("Use --disposable-checkout PATH_TO_TT_SRAM_EXAMPLE in a scratch checkout")
    stage(Path(sys.argv[2]))
