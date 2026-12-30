#!/usr/bin/env bash
# Download only the public macro views needed by this experiment.
set -euo pipefail
ref=e73adb4045731ddec21634146d536380057f6a26
base="https://raw.githubusercontent.com/IHP-GmbH/IHP-Open-PDK/$ref"
out=build/hybrid
mkdir -p "$out"
name=RM_IHPSG13_1P_64x16_c2
for file in verilog/RM_IHPSG13_1P_core_behavioral.v "verilog/$name.v" "lef/$name.lef" \
    "lib/${name}_typ_1p20V_25C.lib" "lib/${name}_slow_1p08V_125C.lib" "lib/${name}_fast_1p32V_m55C.lib"; do
    curl -fLsS --retry 2 "$base/ihp-sg13g2/libs.ref/sg13g2_sram/$file" -o "$out/${file##*/}"
done
fast=sg13cmos5l_stdcell_fast_1p32V_m40C.lib
curl -fLsS --retry 2 "$base/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/$fast" -o "$out/$fast"
