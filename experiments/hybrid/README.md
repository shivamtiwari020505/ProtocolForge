# Hybrid SRAM simulation and physical checks

This experiment uses eight IHP 64×16 SRAM macros and supports instructions
spanning one, two or four 16-bit words. The unmodified local manifest selects
the legacy RTL. The GDS workflow stages the hybrid RTL before hardening.

## Physical build

On this branch, the `gds` workflow builds the 8×4 hybrid design at 40 MHz.
It checks out the pinned [Tiny Tapeout SRAM example](https://github.com/TinyTapeout/ttihp-cmos5l-sram-example/tree/15ac9bc8560384d1ca7b24e5df0b7b82357d98db)
and verifies the three power-grid support files. Run `stage_gds.py` only
in a disposable checkout. It replaces the manifest, configuration and RTL
there. The workflow logs the hashes of the synthesis inputs.

The initial PDN check precedes stripe extension. The final audit requires
both grids connected, all eight macros and all 24 supply connections.
Any Magic obstruction markers must match exported supply stripes over
empty SRAM Metal4 in GDS. The audit also checks routed DRC, LVS, antenna,
electrical limits and setup/hold across fast, typical and slow corners.
Require the GDS audit, Tiny Tapeout precheck, gate simulation and hybrid
RTL jobs to pass on the same commit before treating it as qualified.

## RTL simulation

Run from the repository root on Linux with Icarus Verilog, GNU Make, curl
and a Python environment containing the packages in `test/requirements.txt`.

```sh
bash experiments/hybrid/views.sh
python3 experiments/hybrid/check.py pins
python3 experiments/hybrid/check.py
```

The first command downloads pinned public IHP views into `build/hybrid/`.
The second runs the pin-level testbench. The third runs the mixed-width,
CRC, stuffing, paired-engine and dynamic CAN cocotb tests. Use `check.py quick`
to run only the tests in `test_hybrid.py`.

These commands cover RTL simulation only. The optional mapped and routed
checks require separately generated netlists and standard-cell models.

## Control flow

The hybrid assembler uses absolute 16-bit word offsets in each 256-word
bank. Labels must point to instruction starts. Raw images must also avoid
branching into extension words.

| Instruction | Words | Target range |
| --- | ---: | --- |
| `JMP condition,target` | 1 | 0–127 |
| `JMPF condition,target` | 2 | 0–255 |
| `CALL target` | 1 | 0–255 |
| `LOOP X,target` or `LOOP Y,target` | 1 | 0–255 |

`JMPF` retires in one clock and leaves the pin levels and enables unchanged
on both paths. A false condition skips the extension word. In hybrid mode,
`CALL` and `LOOP` use bit 7 for the high address bit. Their encodings for
targets below 128 are unchanged. Legacy mode still rejects the extended
encodings. Falling through word 255 stops at PC 256 with cause 3.

Run `yosys -s experiments/hybrid/control.ys` from the repository root for
a one-step proof of pin and FIFO preservation on far jumps and target
decoding on jumps, calls and loops. The cocotb tests check the resulting
branch decisions and pin behaviour over multiple clocks.

## Dynamic Classical CAN

Use a 40 MHz hybrid design and an isolated digital TXD/RXD test link with
one sender and an acknowledging peer. The default pins are P0 for TXD and
P1 for RXD. Both directions need the TXD pin because the receiver drives ACK.
Keep TXD pulled high when idle. Never connect GPIO directly to CANH or CANL.
Use a compatible CAN transceiver for physical testing.

Add `tools/` and `experiments/hybrid/` to the Python module path. With a
reset board and a `ProtocolForge` link, load a direction once and change
identifiers and payloads on each run.

```python
from dynamic_can import DynamicCAN

can = DynamicCAN(link)
await can.load("tx", bitrate=500_000, pins=(0, 1))
await can.send(0x123, b"\xa5\x5a")
await can.send(9)
await can.send(0x456, bytes(range(8)))

await can.load("rx", bitrate=500_000, pins=(0, 1))
identifier, data = await can.receive()
```

The 104-word sender and 101-word receiver each occupy one engine. Select
`500_000` or `1_000_000` bit/s, giving 80 or 40 clocks per bit. The programs
sample the synchronized bus at 80% of the bit period. Both use the hardware
CRC-15 and stuffing operations. The sender checks the bus echo and ACK.
The receiver validates the base data header, length, stuffing, CRC and CRC
delimiter before driving a one-bit ACK. It checks the ACK echo, delimiter,
EOF and intermission before reporting success. On failure the driver raises
`OSError`. Inspect `can.last_report` for diagnostic details. Discard partial
FIFO data from failed frames.

Each run handles one 11-bit identifier and 0–8 data bytes. Arm the receiver
while idle, before the start of frame. Its default wait limit is 65,535
clocks (about 1.64 ms). A timeout releases TXD. This bench profile assumes
matched bit timing. It does not implement arbitration, resynchronization,
automatic retries, error frames, error confinement, extended or remote frames,
or CAN FD. Keep it off shared networks.

### Using the second engine

`DynamicCAN.load` puts a HALT in bank B. To run another program at the
same time, load `can_image("tx")` and the other image with `HybridPair.load`.
Start with `await pair.start(data, other_data, args_a=tx_args(identifier, data))`.
Do not refill the CAN FIFO mid-frame. Check the first report with
`can_result(report, "tx")`. For reception, use `can_image("rx")`, leave
its arguments and TX queue empty and use `can_result(report, "rx")`.

### Hybrid interface additions

While both engines are stopped, writes to addresses 2 and 3 preload the
selected engine's O and I registers for one run. Reads still return status and
cause. Unwritten registers start at zero. The sender takes SOF and ID bits
10–4 in O, then ID bits 3–0 and the four-bit DLC in I. The receiver records
the two parts of the identifier as trace tags, leaving the entire RX FIFO
available for data. All three new instructions use one word and one clock.

| Instruction | Effect |
| --- | --- |
| `SHL O` | Shift O left by one, filling with zero and leaving pins unchanged. |
| `CAPREG I` | Capture the timestamp, pins and I as a trace tag, including zero. |
| `CHECK 0,1` | Compare the P0 output latch with synchronized P1. A mismatch stops that engine with cause 11 and releases its pins. |

## CRC instructions

Each engine has an independent serial CRC accumulator. All four instructions
occupy one 16-bit word and are available only in hybrid mode.

| Instruction | Clocks | Effect |
| --- | ---: | --- |
| `CRCINIT CAN`, `CRCINIT USB5`, `CRCINIT USB16` | 1 | Select a preset and reset its accumulator |
| `CRCBYTE O` or `CRCBYTE I` | 8 | Feed a byte, MSB first for CAN and LSB first for USB |
| `CRCBIT I,0` | 1 | Feed one bit from I or O at index 0 through 7, with bit 0 the LSB |
| `CRCREAD LO` or `CRCREAD HI` | 1 | Copy the specified result byte to I, leaving the accumulator intact |

Initialize before the first feed or read on each run. Uninitialized access
and reserved encodings stop with cause 4. Feeds leave both registers intact.
The result is right-aligned and zero-extended to 16 bits. USB results include
the final complement. Supply the original bits before stuffing on transmit,
or the destuffed bits on receive.

| Preset | Polynomial | Initial value | CRC of ASCII `123456789` |
| --- | --- | --- | --- |
| CAN | 0x4599 | 0 | 0x059e |
| USB5 | 0x05 | 0x1f | 0x19 |
| USB16 | 0x8005 | 0xffff | 0xb4c8 |

This example consumes two TX bytes containing an 11-bit USB token field,
low byte first. The five high bits of the second byte are ignored.

```text
CRCINIT USB5
PULL
CRCBYTE O
PULL
CRCBIT O,0
CRCBIT O,1
CRCBIT O,2
CRCREAD LO
PUSH
HALT
```

## Bit stuffing and destuffing

Each engine tracks one stream. Initialize it once per stuffed field. Use
separate engines for simultaneous transmit and receive. The instructions
below each take one word and one clock. The program schedules the bit times.

| Instruction | Effect |
| --- | --- |
| `STUFFINIT CAN` | Start a new run. Insert the opposite bit after five equal bits, counting the inserted bit toward the next run. |
| `STUFFINIT USB` | Start a new run. Insert zero after six ones. Feed the logical SYNC bits so the final one counts. |
| `STUFFOUT 0` | Drive one logical bit on pin 0 through the normal output permissions. Shift O only on a data slot. |
| `STUFFIN 7` | Sample synchronized pin 7. Shift data into I, or validate and discard an expected stuff bit. |
| `STUFFDUE` | Set Z if the next slot must be a stuff bit. Leave the stream unchanged. |
| `STUFFEND` | Check that no required slot remains and close the stream. |

Both pin instructions accept pins 0 through 7. CAN shifts MSB first and USB
shifts LSB first. After either slot, `JMP EQ` branches if that slot carried a
stuff bit. CRC updates are explicit. Only include data bits covered by the CRC.
For Classical CAN, continue stuffing through the CRC sequence. For USB, place
this operation before NRZI encoding on transmit and after NRZI decoding on
receive. NRZI, packet framing and line timing are separate from these operations.

A wrong stuff bit or a pending bit at `STUFFEND`, `HALT` or reinitialization
stops that engine with cause 10. A slot, query or end before initialization
stops with cause 4. Start and image reload reset the stream.

This example sends eight CAN data bits from the TX FIFO, then emits a final
stuff bit if needed. It illustrates slot handling without bus timing or framing.

```text
DIR 1,1
STUFFINIT CAN
PULL
LDI X,8
bit: STUFFOUT 0
JMP EQ,bit
LOOP X,bit
STUFFDUE
JMP NE,done
STUFFOUT 0
done: STUFFEND
HALT
```
