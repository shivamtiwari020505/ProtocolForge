# Hybrid SRAM RTL simulation

This experiment uses eight IHP 64×16 SRAM macros and supports instructions
spanning one, two or four 16-bit words. The default build still uses `src/`.

Run from the repository root on Linux with Icarus Verilog, GNU Make, curl
and a Python environment containing the packages in `test/requirements.txt`.

```sh
bash experiments/hybrid/views.sh
python3 experiments/hybrid/check.py pins
python3 experiments/hybrid/check.py
```

The first command downloads pinned public IHP views into `build/hybrid/`.
The second runs the pin-level testbench. The third runs the mixed-width
and paired-engine cocotb tests. Use `check.py quick` for the mixed-width test alone.

These commands cover RTL simulation only. The optional mapped and routed
checks require separately generated netlists and standard-cell models.
