# ProtocolForge

[![RTL tests](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml)
[![Tiny Tapeout](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml)

ProtocolForge is a programmable serial I/O ASIC for Tiny Tapeout. A 16-bit instruction engine drives eight bidirectional pins. An independent circuit measures the first qualifying input edge, even while the engine is executing a delay. Firmware can use the result to change the next transaction without waiting for the host.

**Target** · IHP 130 nm CMOS5L · 8 × 4 tiles · 40 MHz · [Pinout](info.yaml) · [Board test](docs/info.md)

The [40 MHz layout](https://github.com/shivamtiwari020505/ProtocolForge/actions/runs/50622004961) passed GDS, precheck and gate-level simulation. At a 25 ns period, the worst extracted setup and hold slacks were +6.559 ns and +0.098 ns. The slow-corner estimate was 54.23 MHz. The [demo board](https://tinytapeout.com/competitions/jane-street-tt-protocol-emulator/) can generate 60 MHz. Use 40 MHz for this layout.

## Firmware

Each example uses the same silicon. Load one image at a time. The masks below are hexadecimal. ALLOW enables drive permission and OD selects open drain.

| Program | Pins | ALLOW / OD | Operation |
|---|---|---|---|
| [UART TX](examples/uart_tx.pfasm) / [RX](examples/uart_rx.pfasm) | P0 TX or P1 RX | 01 / 00 or 00 / FF | One byte, 115200 baud, 8N1 |
| [SPI mode 0](examples/spi0.pfasm) / [mode 1](examples/spi1.pfasm) | P0 SCK, P1 MOSI, P2 CS, P3 MISO | 07 / 00 | Exchange one byte at 1 MHz. The regression also generates modes 2 and 3 and both bit orders. |
| [I²C controller](examples/i2c_read.pfasm) | P0 SDA, P1 SCL | 03 / 03 | Read ADXL345 register 0 with repeated START and clock stretching |
| [I²C target](examples/retry.pfasm) | P0 SDA, P1 SCL, P2 marker | 05 / 03 | Reject the first probe and time the retry |
| [JTAG IDCODE](examples/jtag_idcode.pfasm) | P0 TCK, P1 TMS, P2 TDI, P3 TDO | 07 / 00 | Reset one TAP that selects IDCODE by default. Return four bytes, least significant first. |
| [PS/2 receiver](examples/ps2_rx.pfasm) | P0 data, P1 clock | 00 / FF | Receive one frame. Reject bad start, parity or stop bits. A missing clock can trigger WAIT timeout. |
| [1-Wire Read ROM](examples/onewire_rom.pfasm) | P0 DQ with pull-up | 01 / 01 | Check presence during reset recovery, then read eight raw bytes from a single device. Verify the checksum separately. |
| [Pulse classifier](examples/pulse.pfasm) | P4 pulse | 00 / FF | Classify the sampled width using the response window |

### Load a program from the board

Assemble on the host with `python tools/assemble.py --example onewire_rom -o build/rom.bin`. Copy the binary and [protocolforge.py](tools/protocolforge.py) to the [Tiny Tapeout MicroPython board](https://tinytapeout.com/guides/get-started-demoboard-etr/). Select the project, configure the 40 MHz clock and follow the [reset and wiring instructions](docs/info.md). With the board's `tt` object available, run this example.

```python
import asyncio
from protocolforge import ProtocolForge

async def read_rom(tt):
    chip = ProtocolForge(tt)
    with open("rom.bin", "rb") as f:
        await chip.load(f.read(), allow=1, od=1)
    await chip.window(599, 2399, 3999)
    await chip.start()
    return await chip.wait()

print(asyncio.run(read_rom(tt)))
```

The loader checks each word before enabling drive permissions. The 1-Wire program arms one clock after the sampled rising edge. Its 15–60 µs presence window uses limits of `15 × MHz − 1` and `60 × MHz − 1` clocks, with expiry at `100 × MHz − 1`. Expect cause 1 (HALT), result 3 (in window), USER clear (status bit 3) and eight RX bytes. The driver drains RX on completion. Hardware testing on a physical board is pending.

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

The [assembler](tools/assemble.py) writes each word low byte first. Use `--source examples/uart_tx.pfasm` in place of `--example retry` to assemble a file. The [reference model](tools/check_isa.py) defines the bit encodings and checks for overlap.

`DELAY_US duration[,overhead]` rounds decimal microseconds to the nearest clock, subtracts the specified instruction overhead and emits one ordinary `DELAY` word. The result must fit 1–4,096 clocks. For example, `DELAY_US 6,1` emits 239 clocks at 40 MHz and 359 at 60 MHz. The preceding pin write supplies the remaining clock. Set `--clock-mhz` when assembling for a different simulation frequency. Raw `DELAY`, window registers and retry ages stay in clocks.

## Verification

The RTL regression checks all 65,536 instruction encodings, loads and reads back programs over the host link, then exercises the six protocols and pulse classifier through the external pins. Each run compares 256 seeded input streams with the reference model, checking the first qualifying edge, response age, sampled pins, trace occupancy and overflow. Use `--seed` to reproduce a run.

Run `python tools/run_rtl.py --simulate-60 --seed 60` for the experimental 60 MHz RTL test. It checks firmware timing in digital simulation only. The [cocotb test](test/test.py) exercises the Python driver at RTL and on the gate netlist. Run `yosys -s formal/prove.ys` to check pin safety and a bounded response window. [GitHub Actions](https://github.com/shivamtiwari020505/ProtocolForge/actions) reports build results.

## License

[Apache-2.0](LICENSE). Based on the [Tiny Tapeout IHP template](https://github.com/TinyTapeout/ttihp-verilog-template). The [FIFO](src/sync_fifo.v) adapts the [I²C IP core](https://github.com/shivamtiwari020505/i2c-ip-core-ttsky26c/blob/main/src/sync_fifo.v). The I²C testbench uses the [MotorSentinel ADXL345 model](https://github.com/shivamtiwari020505/MotorSentinel-RV/blob/main/tb/adxl345_i2c_model.sv).
