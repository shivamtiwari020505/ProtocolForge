## How it works

ProtocolForge executes a host-loaded 128-word program to drive and sample eight bidirectional pins. Each instruction is 16 bits. At 40 MHz a clock lasts 25 ns. An independent checker measures the first selected input edge during a programmed interval. Firmware can branch on an early, on-time, late or missing response. The chip also stores up to eight timestamped trace records.

## How to test

Select the project and apply a 40 MHz clock. Keep the host's bidirectional pin drivers disabled. Hold the dedicated inputs at zero, pulse reset low for at least four clocks and wait at least six clocks after releasing reset. All firmware must be reloaded after reset or deselection.

Use the dedicated inputs to issue transfers. Bit 7 is the REQ toggle. Bits 6 and 5 specify the operation. Bits 4 through 0 carry the payload. Hold the operation and payload for at least two project clocks before toggling REQ. Wait until output bit 7 matches REQ, then hold the inputs for one more clock. Output bit 6 indicates a rejected transfer, bit 5 is RUN, bit 4 is interrupt and bits 3 through 0 carry read data.

Each operation below is a seven-bit value in hex. Toggle REQ for each transfer.

- Select a register by sending its address from 00 through 1F.
- Write a byte with 20 OR the low nibble, then 40 OR the high nibble.
- Read a byte with 60 for the low nibble followed by 61 for the high nibble.

Read register 00 and expect 10 hex. To transmit A6 as an 8N1 UART frame on pin P0, follow these steps. All addresses and data are hexadecimal.

1. Write 01 to register 01 to clear the image. Write 01 to 09 and 00 to 0A to allow push-pull drive on P0 only.
2. For each word below, write the low byte to register 06 then the high byte to 07. Read register 05 and expect 0D.
3. Write A6 to 0D. Arm a logic analyzer on the falling edge of P0. Write 02 to register 01 to start.
4. Expect A6 least significant bit first at approximately 115200 baud. After completion read 03 and expect 01 for HALT. Pins release at HALT.

```
1801 2801 0001 8808 5157 1001 5159 3800 5158 9007 1801 5159 0000
```

## External hardware

Use a host capable of driving the eight dedicated inputs and reading the eight dedicated outputs. The UART example needs an idle pull-up on P0 and a logic analyzer or UART receiver with compatible logic levels. I²C examples need SDA and SCL pull-ups on P0 and P1. Use a common ground. The retry demonstration also uses P2 as a marker output.

For JTAG connect P0 through P3 to TCK, TMS, TDI and TDO respectively. For PS/2 use P0 for data and P1 for clock. Leave both pins as inputs. For 1-Wire use a single externally powered device on P0 with a pull-up. Match I/O voltages to the board and use level shifting where needed.
