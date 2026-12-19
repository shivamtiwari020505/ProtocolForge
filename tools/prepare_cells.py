"""Stage the four pinned IHP files used for the local synthesis and gate experiments."""
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

COMMIT = "e73adb4045731ddec21634146d536380057f6a26"
BASE = (f"https://raw.githubusercontent.com/IHP-GmbH/IHP-Open-PDK/{COMMIT}/"
        "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell")
FILES = {
    "lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib": "34163f3e7de9f854afac57332ba06f1739b78e7ac35660a8a5ddd39c570124ad",
    "lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib": "3ee222c580ba33acb2131ac2bf224ff8ee9700751835b73aaec72b670bb31d3c",
    "verilog/sg13cmos5l_stdcell.v": "485945f1b167daa68354548f46c95bdbff7d931516fc5b4edd47f2e2cd555735",
    "verilog/sg13cmos5l_udp.v": "5491a3edf7468792b5222e7abe057e0583a407c01b2086d4fd44a55b6cf88055",
}


def main():
    build = Path(__file__).resolve().parents[1] / "build"
    build.mkdir(exist_ok=True)
    for path, digest in FILES.items():
        dest = build / Path(path).name
        if dest.exists():
            data = dest.read_bytes()
        else:
            with urlopen(f"{BASE}/{path}", timeout=45) as response:
                data = response.read()
        if sha256(data).hexdigest() != digest:
            raise SystemExit(f"Unexpected file contents for {dest}. Check the PDK revision.")
        if not dest.exists():
            dest.write_bytes(data)
        print(f"Verified {dest.name}")


if __name__ == "__main__":
    main()
