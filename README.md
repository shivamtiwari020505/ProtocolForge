# ProtocolForge

[![RTL tests](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml)
[![Tiny Tapeout](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml)

ProtocolForge is a programmable serial I/O ASIC for Tiny Tapeout. A 16-bit instruction engine drives eight bidirectional pins. An independent circuit measures the first qualifying input edge, even while the engine is executing a delay. Firmware can use the result to change the next transaction without waiting for the host.

**Target** · IHP 130 nm CMOS5L · 8 × 4 tiles · 40 MHz · [Pinout](info.yaml) · [Board test](docs/info.md)

## Run the I²C retry test

Use Python 3.10 or later and Icarus Verilog with `iverilog` and `vvp` on your path. Run these commands from the repository root.

```sh
python tools/assemble.py --example retry -o build/retry.bin --listing
python tools/check_isa.py
python tools/run_rtl.py --waves
```

The [76-byte program](examples/retry.pfasm) withholds the first ACK for address byte `0xA6`. After STOP, it arms the checker and raises a marker on P2 for 240 clocks. The [testbench](test/pf_pin_tb.sv) retries while the marker is high. At 199 clocks after `ARM` the device withholds ACK. At 200 clocks it acknowledges the matching address. The two trials differ by 25 ns at the target clock.

The configured window includes ages 200 through 800. The checker times out at 1,200 clocks. Run `python tools/run_rtl.py --sweep` to exercise all 1,201 retry ages. Open `build/rtl_pins/pins.vcd` to inspect the directed run.

## Programming model

The host loads up to 128 words through the dedicated input and output pins. The [engine](src/pf_engine.v) has four byte registers, separate eight-byte TX and RX queues and a single return address. Ordinary instructions and taken branches cost one clock. `WAIT` and `DELAY` hold the program counter while the [response checker and trace recorder](src/pf_observer.v) keep sampling.

| Instructions | Function |
|---|---|
| `SET`, `DIR`, `OUT`, `IN` | Set pin levels and directions or shift one bit at a time |
| `DELAY`, `WAIT` | Count 1–4,096 clocks or wait for a level or edge with a timeout |
| `LDI`, `MOV`, `CMP`, `LOOP`, `JMP`, `CALL`, `RET` | Move data, compare registers and control execution |
| `PULL`, `PUSH`, `IRQ`, `HALT` | Transfer bytes, signal the host or stop and release the pins |
| `ARM`, `WATCH`, `CAP` | Classify a response, trace pin changes or record a timestamped sample |

The [assembler](tools/assemble.py) writes each word low byte first. Use `--source examples/uart_tx.pfasm` in place of `--example retry` to assemble a file. The [examples](examples) cover UART, SPI, I²C and pulse-width classification. The [reference model](tools/check_isa.py) defines the bit encodings and checks for overlap.

## Verification

The pin regression loads and reads back programs over the host link, checks all 65,536 instruction encodings, and exercises UART, all four SPI modes, I²C clock stretching, bus faults and trace overflow. The [cocotb test](test/test.py) runs at RTL and on the gate-level netlist. Run `yosys -s formal/prove.ys` to check pin safety and a bounded response window. [GitHub Actions](https://github.com/shivamtiwari020505/ProtocolForge/actions) reports the layout build, precheck and gate-level test results.

## License

[Apache-2.0](LICENSE). Based on the [Tiny Tapeout IHP template](https://github.com/TinyTapeout/ttihp-verilog-template). The [FIFO](src/sync_fifo.v) adapts the [I²C IP core](https://github.com/shivamtiwari020505/i2c-ip-core-ttsky26c/blob/main/src/sync_fifo.v). The I²C testbench uses the [MotorSentinel ADXL345 model](https://github.com/shivamtiwari020505/MotorSentinel-RV/blob/main/tb/adxl345_i2c_model.sv).
