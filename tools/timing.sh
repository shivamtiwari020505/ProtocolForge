#!/usr/bin/env bash
# Run from the repository root after python tools/synth.py.
set -euo pipefail
export PF_NETLIST="build/typ.v"
test -s "$PF_NETLIST"
for corner in typ_1p20V_25C slow_1p08V_125C; do
    export PF_LIB="build/sg13cmos5l_stdcell_${corner}.lib"
    test -s "$PF_LIB"
    log="build/typ_${corner}.sta"
    "${STA:-sta}" -no_init -exit tools/timing.tcl > "$log" 2>&1
    echo "$PF_NETLIST at $corner"
    # OpenSTA may report reset recovery/removal as an extra path group.
    awk '
        /Error:/ {print; failed=1}
        /Clocked registers/ {print}
        /Path Group:/ {group=$3}
        /Path Type:/ {kind=$3}
        /slack \(/ {
            print group, kind, $0
            if (group=="clk") found[kind]=1
            if ($1 < 0) failed=1
        }
        END {exit (failed || !found["min"] || !found["max"])}
    ' "$log"
done
