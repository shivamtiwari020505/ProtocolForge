# ProtocolForge

[![RTL tests](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/test.yaml)
[![Tiny Tapeout](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml/badge.svg?branch=main)](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml)

ProtocolForge is a programmable serial and parallel I/O ASIC for Tiny Tapeout. Run one 128-word program or [two independent 64-word programs](#run-two-programs-together) across eight bidirectional pins. Each 16-bit engine can measure a response while executing a delay and use the result to change the next transaction without waiting for the host.

**Target** · IHP 130 nm CMOS5L · 8 × 4 tiles · 40 MHz · [Pinout](info.yaml) · [Board test](docs/info.md)

The [previous 40 MHz layout](https://github.com/shivamtiwari020505/ProtocolForge/actions/runs/50622004961) passed GDS, precheck and gate-level simulation before the parallel instructions were added. Its worst extracted setup and hold slacks were +6.559 ns and +0.098 ns. Check the [GDS workflow](https://github.com/shivamtiwari020505/ProtocolForge/actions/workflows/gds.yaml) for results on the revision you are using. The hardware target is 40 MHz. The 60 MHz tests exercise firmware in simulation.

## Firmware

Each example uses the same silicon. Load one image at a time. The masks below are hexadecimal. ALLOW enables drive permission and OD selects open drain.

| Program | Pins | ALLOW / OD | Operation |
|---|---|---|---|
| [UART TX](examples/uart_tx.pfasm) / [RX](examples/uart_rx.pfasm) | P0 TX or P1 RX | 01 / 00 or 00 / FF | One byte, 115200 baud, 8N1 |
| [SPI mode 0](examples/spi0.pfasm) / [mode 1](examples/spi1.pfasm) | P0 SCK, P1 MOSI, P2 CS, P3 MISO | 07 / 00 | Exchange one byte at 1 MHz. The regression also generates modes 2 and 3 and both bit orders. |
| [Classical CAN TX](#send-a-classical-can-test-frame) | P0 TXD, P1 RXD | 01 / 00 | Send one standard data frame at 500 kbit/s on an isolated digital test link. |
| [I²C controller](examples/i2c_controller.pfasm) | P0 SDA, P1 SCL | 03 / 03 | Write 1–6 bytes or read 1–8 bytes from a register. The [standalone ID demo](examples/i2c_read.pfasm) reads ADXL345 register 0. |
| [I²C register target](examples/i2c_target.pfasm) | P0 SDA, P1 SCL | 03 / 03 | Emulate one register, inject a NACK, hold SCL low, alter the reply or time a retry |
| [I²C retry probe](examples/retry.pfasm) | P0 SDA, P1 SCL, P2 marker | 05 / 03 | Reject the first probe and time the retry while driving a marker |
| [JTAG IDCODE](examples/jtag_idcode.pfasm) | P0 TCK, P1 TMS, P2 TDI, P3 TDO | 07 / 00 | Reset one TAP that selects IDCODE by default. Return four bytes, least significant first. |
| [PS/2 receiver](examples/ps2_rx.pfasm) | P0 data, P1 clock | 00 / FF | Receive one frame. Reject bad start, parity or stop bits. A missing clock during a frame triggers WAIT timeout. |
| [1-Wire Read ROM](examples/onewire_rom.pfasm) | P0 DQ with pull-up | 01 / 01 | Check presence during reset recovery, then read eight raw bytes from a single device. Verify the checksum separately. |
| [Pulse classifier](examples/pulse.pfasm) | P4 pulse | 00 / FF | Classify the sampled width using the response window |
| [Parallel bus](examples/bus.pfasm) | P0–P3 request, P4–P7 reply | 0F / 00 | Send 1–8 nibbles and capture all eight pins for each reply |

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

### Switch protocols without a reset

Copy [protocolforge.py](tools/protocolforge.py), [pfasm.py](tools/pfasm.py) and [pf_profiles.py](tools/pf_profiles.py) to the board root, with the [examples](examples/) directory alongside them. After the same 40 MHz setup and reset, use one driver for all transactions. This example assigns separate pins to three peripherals.

```python
import asyncio
from protocolforge import ProtocolForge

async def demo(tt):
    chip = ProtocolForge(tt)
    await chip.select("UART", baudrate=115200, pins=(6,))
    await chip.exchange(b"OK")

    await chip.select("SPI", mode=0, frequency=1_000_000, pins=(0, 1, 2, 3))
    device_id = await chip.tcan_read32(0)

    await chip.select("I2C", frequency=100_000, pins=(4, 5))
    sensor_id = await chip.i2c_read_register(0x53, 0)
    return device_id, sensor_id

print(asyncio.run(demo(tt)))
```

`select()` loads a single profile. It checks the options and pin assignments, refuses to interrupt a running program and reads back the new image. Each pin tuple follows the signal order in the firmware table. Pins are released on HALT. Provide pull-ups on I²C, 1-Wire and active-low SPI chip select, and keep UART TX idle high between runs.

| Profile | Host operation |
|---|---|
| `UART` | Send 1–8 bytes with `exchange(data)`. For 8N1 reception, select `direction="rx"` and set `rx_count` to 1–8 bytes (default 1), then call `exchange()`. |
| `SPI` | `exchange(data)` returns 1–8 bytes with CS held low throughout. Modes 0–3 support both bit orders. Set `lsb_first=True` for LSB first. The maximum clock is 2 MHz at 40 MHz. |
| `CAN` | Select an 11-bit `identifier` and 0–8 `data` bytes. Call `exchange()` to send the selected frame once. |
| `I2C` | Use a non-reserved 7-bit address and an 8-bit register index. Choose 100,000 or 400,000 Hz nominal. Synchronization, instruction timing and clock stretching can lower the bus rate. |
| `I2C_TARGET` | Select an address and register, then call `arm_i2c_target(value)` before the controller starts. Read the outcome with `wait()`. |
| `JTAG`, `PS/2`, `1-Wire`, `RETRY`, `PULSE` | Call `exchange()` to run the corresponding example once with its drive masks and timing window. |

Each high-level exchange clears the queues and trace before starting. Inspect `chip.last_report` after a completed run, including an I²C NACK or UART framing error that raises `OSError`. Read any trace records before starting another exchange.

To receive four UART bytes on P2 in one run, arm the receiver before the sender starts.

```python
await chip.select("UART", direction="rx", pins=(2,), baudrate=115200, rx_count=4)
packet = await chip.exchange()
```

The receiver accepts consecutive frames or idle gaps and stops after the requested count. A bad start or stop bit ends the run with trace tag `0xE1`. Earlier valid bytes remain available in `chip.last_report["rx"]`. If the sender stops early and the host poll limit expires, the receiver keeps waiting for the remaining bytes.

UART RX and PS/2 can listen indefinitely before a frame. Each needs to sample its input high before the first falling edge counts. For UART this is RX, and for PS/2 it is the clock. Arm before the sender starts. If `exchange()` reaches its host poll limit, use `await chip.wait()` to continue waiting for the same frame. To cancel, check that `await chip.read(2) & 0x10` is set, then issue `await chip.write(1, 3)`. A stopped PS/2 receiver with cause 5 timed out waiting for a clock **within** a frame.

The SPI test uses a simulated [TCAN4550-Q1](https://www.ti.com/lit/ds/symlink/tcan4550-q1.pdf) that responds to a mode 0, MSB-first register read. The eight-byte transaction reads `DEVICE_ID1` at address zero. CAN and CAN FD communication require additional controller setup and are outside this test.

### Send a Classical CAN test frame

Use an isolated digital peer that returns the bus level on RXD and drives a dominant ACK after a valid frame. TXD is a push-pull logic output. Keep TXD pulled high while the pins are released. Never connect GPIO directly to CANH or CANL. A physical bench setup requires a compatible CAN transceiver and a separate acknowledging node.

```python
info = await chip.select("CAN", identifier=0x123, data=b"\xa5\x5a", pins=(0, 1))
await chip.exchange()
```

The [profile compiler](tools/pf_profiles.py) computes CRC-15 and inserts stuff bits through the end of the CRC sequence. It packs the result into the program as immediate values. Select again to change the frame. Repeated calls to `exchange()` reuse the image and return empty bytes on success. The returned settings include `words` and `frame_bits` (SOF through the three intermission bits).

An eight-byte frame has 98 bits from SOF through the CRC before stuffing. At most 24 stuff bits bring this to 122 bits. Sixteen groups of up to eight bits need five instructions each. With 40 fixed instructions the upper bound is 120 of the 128 available 16-bit words. No TX FIFO refill is needed.

At 40 MHz each bit lasts 80 clocks. The engine checks for 11 recessive bit times before starting, samples synchronized RXD at 80% of each bit and compares the echo in groups of up to eight bits. It releases TXD on exit. On `OSError`, check `chip.last_report` and call `await chip.read_trace()` before retrying.

| Trace tag | Meaning |
|---|---|
| `0xE7` | RXD was dominant during the idle check |
| `0xE8` | Sampled RXD differed from the transmitted bits |
| `0xE9` | Dominant bit during a delimiter, end of frame or intermission |
| `0xEA` | No dominant ACK |

This experimental transmitter is for single-sender tests. It has no frame reception, arbitration, resynchronization, error frames, automatic retry or error confinement. Keep it off shared networks. CAN FD and extended identifiers are unsupported.

Run `python test/test_can.py` for the 40 and 60 MHz instruction simulations. The [independent receiver](test/can_peer.py) decodes the actual TXD waveform, checks stuffing and the CRC remainder, and supplies ACK. The cocotb regression repeats the pin checks against the RTL at 40 MHz.

### Read and write I²C registers

Select the controller once. The same image handles both directions. For a target at `0x29` with a writable register at `0x10` and a six-byte data block at `0x20`, use the following calls.

```python
await chip.select("I2C", frequency=400_000, pins=(4, 5))  # SDA, SCL
await chip.i2c_write_register(0x29, 0x10, 0x01)
value = await chip.i2c_read_register(0x29, 0x10)       # int
block = await chip.i2c_read_registers(0x29, 0x20, 6)  # bytes
```

Writes take one integer byte or 1–6 bytes in a `bytes` or `bytearray` object. The address and register occupy the other two TX slots. Reads use a repeated START and return 1–8 bytes in wire order. The controller ACKs each intermediate byte, NACKs the last and sends STOP. The target determines whether its register index advances.

A target NACK ends the transaction with STOP, records trace tag `0xE0` and raises `OSError`. Earlier write bytes may already have taken effect. Inspect `chip.last_report` and `await chip.read_trace()` before retrying. Update the board's driver, profile compiler and examples together so the TX command format matches the firmware.

### Emulate an I²C sensor register

Use an idle bus with pull-ups and a separate controller. The [93-word target](examples/i2c_target.pfasm) handles a write address, one register index, repeated START, read address, one reply byte, controller NACK and STOP. It serves one request per arm. It waits for the initial START until aborted. A mismatched address or register ends the run with the pins released and USER set. This profile is intended for a controlled test bus.

```python
await chip.select("I2C_TARGET", address=0x53, register=0, pins=(0, 1))
await chip.arm_i2c_target(0xE5, stretch_us=18, xor_mask=0x01)
# Have the controller read register 0. It should receive 0xE4.
report = await chip.wait(polls=40000)
trace = await chip.read_trace()
```

Re-arm with new options to vary the fault without reloading firmware. The three TX bytes are the NACK policy, SCL hold in microseconds and final reply byte. The driver applies the XOR mask before queuing the reply. The 0–255 µs hold overlaps the controller's low phase, so the added bus delay can be shorter. At 40 MHz the two hold trace tags for 18 µs are 720 clocks apart.

| `nack` | Policy byte | Target behavior |
|---|---|---|
| `None` | 0 | Serve the read normally |
| `"address"`, `"register"`, `"read_address"` | 1, 2, 3 | Withhold ACK on that byte and wait for STOP |
| `"retry"` | 4 | Reject the first address. After STOP, serve one matching retry only if START falls inside the configured window. |

Pass `retry_window=(minimum, maximum, expiry)` to `select()` in clocks. The default is `(200, 800, 1200)`. Age zero is one clock after sampled STOP. The checker classifies the first SDA falling edge with SCL high. Results 2, 3, 4 and 5 mean early, in-window, late and missing. Inspect `report["result"]`, `report["age"]` and `report["rx"]` for the decision, delay and received bytes. A successful retry at the default address returns `A6 A6 00 A7` in RX.

`read_trace()` drains records with `timestamp` (24-bit clocks), `pins` and `tag`. Hex tags 41, 42, 43, 44, 45, 46 and E6 mark intentional NACK, SCL hold start, hold end, STOP, rejected or missing retry, accepted retry and unexpected input. A host poll timeout leaves a running target armed. To abort while RUN is set, use `await chip.write(1, 3)`.

## Run the I²C retry test

Use Python 3.10 or later and Icarus Verilog with `iverilog` and `vvp` on your path. Run these commands from the repository root.

```sh
python tools/assemble.py --example retry -o build/retry.bin --listing
python tools/check_isa.py
python tools/run_rtl.py --waves
```

The [76-byte program](examples/retry.pfasm) withholds the first ACK for address byte `0xA6`. After STOP, it arms the checker and raises a marker on P2 for 240 clocks. The [testbench](test/pf_pin_tb.sv) retries while the marker is high. At 199 clocks after `ARM` the device withholds ACK. At 200 clocks it acknowledges the matching address. The two trials differ by 25 ns at the target clock.

The configured window includes ages 200 through 800. The checker times out at 1,200 clocks. Run `python tools/run_rtl.py --sweep` to exercise all 1,201 retry ages. Open `build/rtl_pins/pins.vcd` to inspect the directed run.

### Characterize response timing and compare polling

Run `python tools/characterize.py` for a matched 40 MHz simulation. Open `build/characterization/report.html` for the retry inspector and pulse heatmaps. The same directory contains `trials.csv` with every observation and `summary.json` with distributions, blind intervals and firmware hashes. Use `--quick` for selected boundaries, `--model-only` for a Python-only run or `--jobs 2` to limit Icarus workers. Quick and model-only runs use separate output directories.

The independent controller sends identical probes to the [checker](examples/retry.pfasm) and [polling](examples/retry_poll.pfasm) programs. Neither needs host transfers during execution. Polling tests SDA about every three clocks, including during the 240-clock marker, then checks SCL. Its fixed loops are tuned for the 200–800 window and 1,200-clock expiry. A trace tag two clocks after each hit lets the test reconstruct the SDA sample time. The checker measures the edge directly. Each run compares the observed pins and register results with the instruction model.

| Full digital sweep | Checker | Polling |
|---|---:|---:|
| Firmware size | 38 words | 75 words |
| Correct decisions across retry ages 1–1,201 | 1,201 | 1,201 |
| Exact timestamps before expiry | 1,200 / 1,200 | 398 / 1,200 |
| Maximum timestamp error | 0 clocks | 5 clocks (125 ns) |
| START to ACK drive on accepted retries | 3,409 clocks | 3,409 clocks |
| Missed early pulses in the separate stress test | 0 / 995 | 201 / 995 |

The stress test injects SDA lows of 1, 2, 3, 4 and 8 clocks at each age from 1 to 199 with SCL high. A complete retry follows at age 400. Under the first-edge policy, missing the pulse allows the later retry through. These synthetic pulses characterize digital sampling only. Five additional probes per image check a missing retry, a wrong address, recovery after each and rejection of SDA activity while SCL is low.

For an optional area comparison, install Yosys with ABC, run `python tools/prepare_cells.py` and add `--area` to the characterization command. This maps the complete, checker-disabled and trace-disabled variants under the same constraints. It repeats 11 directed cases on the complete gate netlist and 11 with the checker removed. The trace-disabled build supplies an area estimate only. The report separates pre-layout estimates and zero-delay gate checks from physical timing.

## Run two programs together

Copy [pair.py](tools/pair.py) alongside the driver modules. With the 40 MHz setup above, this example transmits eight UART bytes on P0 while exchanging eight SPI bytes on P2–P5.

```python
from pair import Pair
from pf_profiles import profile

pair = Pair(chip)
uart = profile("UART", baudrate=1_000_000, pins=(0,))
spi = profile("SPI", frequency=500_000, mode=0, pins=(2, 3, 4, 5))
await pair.load(uart, spi)
await pair.start(b"UARTtest", b"SPI-test")
a, b = await pair.wait()
for report in (a, b):
    if report["cause"] != 1 or report["status"] & 8:
        raise OSError(report)
print(b["rx"])
```

Each program addresses words 0–63 and has its own registers, eight-byte TX and RX queues, response checker and trace. Both start on the same clock and execute at the full clock rate. Both can sample any input. The driver and hardware reject overlapping drive masks. Use single mode for larger images.

`pair.wait()` returns both reports, including the stop cause, PC, elapsed clocks and trace. A fault stops only its owner. A poll timeout leaves active engines running. Use `await pair.abort(0)` or `await pair.abort(1)` for one active engine, or `await pair.abort()` for both. Wait for both to stop before reloading.

The [pin test](test/test_pair.py) checks UART transmission and reception alongside SPI modes 0–3, independent faults and simultaneous timing measurements. Run `yosys -s formal/pair.ys` to prove pin ownership and host interlocks with arbitrary instruction inputs.

## Programming model

The host loads up to 128 words through the dedicated input and output pins. The [engine](src/pf_engine.v) has four byte registers, separate eight-byte TX and RX queues and a single return address. Ordinary instructions and taken branches cost one clock. `WAIT` and `DELAY` hold the program counter while the [response checker and trace recorder](src/pf_observer.v) keep sampling.

| Instructions | Function |
|---|---|
| `SET`, `DIR`, `OUT`, `IN` | Set pin levels and directions or shift one bit at a time |
| `WRITE`, `SAMPLE` | Update masked outputs together or read all eight synchronized pins in one clock |
| `DELAY`, `WAIT` | Count 1–4,096 clocks or wait for a level or edge with a timeout |
| `LDI`, `MOV`, `CMP`, `LOOP`, `JMP`, `CALL`, `RET` | Move data, compare registers and control execution |
| `PULL`, `PUSH`, `IRQ`, `HALT` | Transfer bytes, signal the host or stop and release the pins |
| `ARM`, `WATCH`, `CAP` | Classify a response, trace pin changes or record a timestamped sample |

The [assembler](tools/assemble.py) writes each word low byte first. Use `--source examples/uart_tx.pfasm` in place of `--example retry` to assemble a file. The board and desktop share the [instruction encodings](tools/pfasm.py). The [reference model](tools/check_isa.py) checks for overlap and exercises the generated profiles.

`DELAY_US duration[,overhead]` rounds decimal microseconds to the nearest clock, subtracts the specified instruction overhead and emits one ordinary `DELAY` word. The result must fit 1–4,096 clocks. For example, `DELAY_US 6,1` emits 239 clocks at 40 MHz and 359 at 60 MHz. The preceding pin write supplies the remaining clock. Set `--clock-mhz` when assembling for a different simulation frequency. Raw `DELAY`, window registers and retry ages stay in clocks.

## Verification

Run `python tools/check_isa.py --sweep` to cover all 256 reply values with and without stretching at both I²C rates and both clock settings. With the packages in `test/requirements.txt`, `python tools/run_cocotb.py` connects two simulated chips as controller and target. An independent controller also verifies the target through its external pins at RTL and gate level, including retries at ages 199, 200, 800 and 801.

The RTL regression checks all 65,536 instruction encodings, loads and reads back programs over the host link, then exercises the serial protocols, parallel bus and pulse classifier through the external pins. Each run compares 256 seeded input streams with the reference model, checking the first qualifying edge, response age, sampled pins, trace occupancy and overflow. Use `--seed` to reproduce a run.

Run `python tools/run_rtl.py --simulate-60 --seed 60` for the experimental 60 MHz RTL test. Both clock settings exercise 3 ms of idle before reception, startup with the line low, error handling and recovery after abort. These are digital simulations. The [cocotb test](test/test.py) exercises the Python driver at RTL and on the gate netlist.

Run `python tools/check_programs.py --seed 19 --count 256` to load randomized programs covering all 22 instructions and 256 WRITE masks over the host pins. The [RTL testbench](test/program_checks.svh) samples the engine, synchronizers, queues and response checker each execution clock. The [runner](tools/check_programs.py) compares them with the instruction model. On a mismatch it writes the original case and a reduced program to `build/programs/first.json` and `build/programs/reduced.json`. Run `python tools/check_programs.py --replay build/programs/reduced.json` to repeat the comparison through the failing clock.

Run `yosys -s formal/prove.ys` to prove pin safety and the parallel operations by induction and check the response window over 12 steps. Run `yosys -s formal/legacy.ys` to compare engine outputs and next state for every word accepted by the previous decoder. [CI](.github/workflows/test.yaml) uses [OSS CAD Suite 2026-07-20](https://github.com/YosysHQ/oss-cad-suite-build/releases/tag/2026-07-20) for these proofs.

## Parallel I/O

The engine executes each of these instructions in one clock. The host interface still reports version `0x10`. The [previous 40 MHz design](https://github.com/shivamtiwari020505/ProtocolForge/tree/d6dfc958b81c5b00329922b9b8ca6df2fb25e2a3) treats both encodings as illegal. Use the legacy image on that design.

| Instruction | Word | Effect |
|---|---|---|
| `WRITE mask` | `0x1400` through `0x14FF` | Each set bit in the mask copies the corresponding bit of O to the pin latch. Other bits keep their levels. O and the directions stay unchanged. ALLOW and open drain still control drive enables. |
| `SAMPLE` | `0x4001` | Replace I with all eight synchronized pin levels. Use `PUSH` to enqueue the byte. |

Bit 0 of O and I corresponds to physical P0. Pin remapping changes the WRITE mask only. The synchronizers sample pins individually. A peer must meet setup and hold requirements across all lanes for a coherent byte.

The [four-bit bus example](examples/bus.pfasm) drives P0–P3 from each TX byte and reads the response on P4–P7. The [test peer](test/parallel_checks.svh) returns the request plus one modulo 16. The first two requests switch from `0101` to `1010` on one edge. The program leaves two intervening clocks between changing the bus and sampling it. Each RX byte contains the reply above the request.

| Eight transfers at 40 MHz | [Legacy image](examples/bus_legacy.pfasm) | [Parallel image](examples/bus.pfasm) |
|---|---:|---:|
| Firmware words | 25 | 12 |
| Execution clocks including HALT | 138 | 58 |
| Time excluding host transfers | 3.45 µs | 1.45 µs |
| Clocks per subsequent transfer | 17 | 7 |

Run the following from the repository root. Omit `--bus-only` for the full protocol suite.

```sh
python tools/assemble.py --example bus -o build/bus.bin
python test/test_parallel.py
python tools/run_rtl.py --bus-only
```

### Local synthesis and timing

These commands map the design with Yosys and ABC, check register paths with an ideal 25 ns clock at typical and slow corners, and simulate the mapped bus in Icarus. Set `STA` if the OpenSTA executable is outside your PATH. Use the GDS workflow for routing and extracted timing.

```sh
python tools/prepare_cells.py
python tools/synth.py
bash tools/timing.sh
python tools/run_rtl.py --bus-only --netlist build/typ.v
```

## License

[Apache-2.0](LICENSE). Based on the [Tiny Tapeout IHP template](https://github.com/TinyTapeout/ttihp-verilog-template). The [FIFO](src/sync_fifo.v) adapts the [I²C IP core](https://github.com/shivamtiwari020505/i2c-ip-core-ttsky26c/blob/main/src/sync_fifo.v). The I²C testbench uses the [MotorSentinel ADXL345 model](https://github.com/shivamtiwari020505/MotorSentinel-RV/blob/main/tb/adxl345_i2c_model.sv).
