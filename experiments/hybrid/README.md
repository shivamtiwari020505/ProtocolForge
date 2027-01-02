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
The second runs the pin-level testbench. The third runs the mixed-width,
CRC, stuffing and paired-engine cocotb tests. Use `check.py quick` to skip the legacy pair suite.

These commands cover RTL simulation only. The optional mapped and routed
checks require separately generated netlists and standard-cell models.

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
