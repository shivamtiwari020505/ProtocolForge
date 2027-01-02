"""Black-box verification using only the host link and the eight protocol pins."""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer
from hybrid import HybridPair, assemble
from protocolforge import ProtocolForge
from test_pair import rejected, image
from pair import Pair


async def reset_host(dut):
    dut.ui_in.value = dut.rst_n.value = 0
    dut.uio_in.value = 255
    dut.ena.value = 1
    cocotb.start_soon(Clock(dut.clk, 25, unit="ns").start())

    async def tick():
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

    for level in (0, 1):
        dut.rst_n.value = level
        for _ in range(8):
            await tick()
    return ProtocolForge(dut, tick=tick), tick


@cocotb.test()
async def mixed(dut):
    h, tick = await reset_host(dut)
    pair = HybridPair(h)
    a = ("DIR 1,1\nLDI X,8\nDELAY 2\nloop: PULSE_IN 1,1,0,5,3,7,4\n"
         "LOOP X,loop\nPUSH\nHALT")
    b = "DIR 2,1\nLDI X,8\nDRIVE 2,0,2\nloop: PULSE_IN 2,2,0,4,3,6,3\nLOOP X,loop\nPUSH\nHALT"
    old = ("DIR 1,1\nLDI X,8\nDELAY 2\nloop: SET 1,1\nDELAY 2\nIN 7,MSB\n"
           "DELAY 1\nSET 1,0\nDELAY 2\nLOOP X,loop\nPUSH\nHALT")
    for bad in ("JMP AL,2\nDRIVE 1,1,2", "JMPF AL,1", "DRIVE 256,0,1",
                "PULSE_IN 1,1,0,1,1,0,3", "DRIVE 1,1,0", "HALT\n"*257):
        try:
            assemble(bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    async def observe(p, dual):
        await p.start()
        wave = []
        for t in range(78):
            # RUN ACK completes the DIR. Drive isolated single-clock input
            # bits two edges before each sample to account for both flops.
            da, db = divmod(t-4, 9), divmod(t-4, 8)
            expected = int(t >= 4 and t < 76 and da[1] < 5)
            expected |= 2 * int(dual and 4 <= t < 68 and db[1] < 4)
            oe = int(t < 77) | 2 * int(dual and t < 69)
            assert int(dut.uio_oe.value) == oe, (t, dut.uio_oe.value, oe)
            val = int(dut.uio_out.value) & oe
            assert val == expected, (t, val, expected)
            wave.append(val & 1)
            # At the next edge t+1 the synchronizer takes the input for t+3.
            bus = 0
            for bit, stride, offset, data in [(7, 9, 7, 0xa5), (6, 8, 6, 0x69)]:
                idx, rem = divmod(t+3-offset, stride)
                if 0 <= idx < 8 and not rem:
                    bus |= ((data >> (7-idx)) & 1) << bit
            dut.uio_in.value = bus
            await tick()
        ra, rb = await p.wait()
        assert (ra["clocks"], ra["cause"], ra["rx"]) == (77, 1, b"\xa5"), ra
        if dual:
            assert (rb["clocks"], rb["cause"], rb["rx"]) == (69, 1, b"\x69"), rb
        return wave

    baseline = Pair(h)
    await baseline.load(image(old, 1), image("HALT"))
    expected = await observe(baseline, False)
    await pair.load((assemble(a), 1, 0), (assemble(b), 2, 0))
    assert await observe(pair, True) == expected
    dut._log.info("PASS identical 78-clock wave and RX with loops, %d -> %d words, concurrent B finished in 70 clocks",
                  len(assemble(old)), len(assemble(a)))

    # Reach the last four words via a far jump. A falls through to 256,
    # B returns from a subroutine to a PC above 127 and halts at 255.
    far = "JMPF AL,last\n" + "HALT\n"*250 + "last: PULSE_IN 1,1,0,256,256,7,512"
    ret = "JMPF AL,last\nsub: RET\n" + "HALT\n"*249 + "last: CALL sub\nDRIVE 2,2,1\nHALT"
    await pair.load((assemble(far), 1, 0), (assemble(ret), 2, 0))
    for bank in (0, 1):
        await pair.bank(bank)
        await rejected(h.write(6, 0))
    await pair.start()
    ra, rb = await pair.wait()
    assert (ra["pc"], ra["cause"], ra["clocks"]) == (256, 3, 513), ra
    assert (rb["pc"], rb["cause"], rb["clocks"]) == (255, 1, 4), rb
    dut._log.info("PASS dual 256-word readback, boundary, far jump, CALL/RET and no wraparound")

    for words, cause in [([0x1101], 3), ([0x1201, 1, 1], 3), ([0x1300], 3),
                         ([0x1201, 1, 0, 2], 4), ([0x1201, 1, 0, 0x1000], 4),
                         ([0x1307, 0], 4), ([0x1300, 256], 4)]:
        await pair.load((words, 1, 0), ([0], 2, 0))
        await rejected(h.write(1, 9))
        await pair.start()
        ra, rb = await pair.wait()
        assert (ra["cause"], ra["clocks"], ra["pc"], rb["cause"]) == (cause, 0, 0, 1)
        assert int(dut.uio_oe.value) == 0

    # Independent abort, maximum DRIVE length and open-drain release.
    await pair.load((assemble("DIR 1,1\nDRIVE 1,1,256\nHALT"), 1, 1),
                    (assemble("DIR 2,1\nDRIVE 2,2,256\nHALT"), 2, 0))
    await pair.start()
    await tick()
    assert int(dut.uio_oe.value) == 2
    await pair.abort(0)
    assert int(dut.uio_oe.value) == 2
    ra, rb = await pair.wait()
    assert (ra["cause"], rb["cause"], rb["clocks"]) == (2, 1, 257)
    await h.write(1, 1)
    assert await h.read(1) == 0xd0
    await rejected(h.read(13))
    await h.write(6, 1)
    await rejected(h.write(1, 9))
    await h.write(7, 0x11)
    await h.start()
    assert await h.read(3) == 4
    dut._log.info("PASS truncated and illegal instructions, abort isolation, legacy mode restoration")


@cocotb.test()
async def jmpf_pins(dut):
    """Check every legal far condition, both branch paths and pin side effects."""
    h, tick = await reset_host(dut)
    pair = HybridPair(h)
    names = ("AL EQ NE TXDATA TXEMPTY RXSPACE RXFULL " +
             " ".join(f"{level}{pin}" for level in ("LO", "HI") for pin in range(8)) +
             " BUSY EARLY PASS LATE MISS").split()
    outcomes = {name: set() for name in names}
    # State, response window, time of rising input, open-drain mask, FIFO fill.
    for state, window, edge, od, full in (
        ("BUSY", (1, 50, 100), None, 0, False),
        ("PASS", (1, 2, 10), 0, 255, True),
        ("EARLY", (2, 4, 10), 0, 0x55, False),
        ("LATE", (1, 1, 10), 2, 0xaa, True),
        ("MISS", (1, 1, 2), None, 255, False),
    ):
        bus = 0x55 if edge is None else 0xaa
        taken = {"AL", state, "NE" if full else "EQ", "TXDATA" if full else "TXEMPTY",
                 "RXFULL" if full else "RXSPACE"}
        taken.update(("HI" if bus & (1 << pin) else "LO") + str(pin) for pin in range(8))
        code = ["SET 255,1", "DIR 255,1", "ARM 7,RISE", "DELAY 4", f"CMP X,{int(full)}"]
        if full:
            code += ["PUSH"] * 8
        for name in names:
            outcomes[name].add(name in taken)
            # A bad decision stops at a distinct PC. Correct paths never retire
            # a HALT until the final success address.
            if name in taken:
                code += [f"JMPF {name},ok_{name}", "HALT", f"ok_{name}:"]
            else:
                code.append(f"JMPF {name},fault")
        words = assemble("\n".join(code + ["HALT", "fault: HALT"]))
        dut.uio_in.value = bus & 127
        await pair.load((words, 255, od), ([0], 0, 0))
        await h.window(*window)
        await pair.start(b"\x81" if full else b"")
        clocks = 8 + 8*int(full) + len(names)
        for t in range(clocks + 1):
            if t == edge:
                dut.uio_in.value = bus
            expected = 255 ^ od
            assert int(dut.uio_out.value) == expected, (state, t, dut.uio_out.value)
            assert int(dut.uio_oe.value) == (expected if 1 <= t < clocks else 0), (
                state, t, dut.uio_oe.value)
            await tick()
        a, b = await pair.wait()
        assert (a["cause"], a["pc"], a["clocks"]) == (1, len(words)-2, clocks), a
        assert a["rx"] == bytes(8 if full else 0) and not a["trace"] and b["cause"] == 1
    assert outcomes.pop("AL") == {True}
    assert all(paths == {False, True} for paths in outcomes.values())


@cocotb.test()
async def control_targets(dut):
    h, tick = await reset_host(dut)
    pair = HybridPair(h)
    for op, base in (("CALL ", 0xc000), ("LOOP X,", 0x9000), ("LOOP Y,", 0x9800)):
        for addr in (0, 127, 128, 255):
            words = assemble(f"{op}{addr}\n" + "HALT\n"*255)
            assert len(words) == 256 and words[0] == base | addr
    for bad in ("CALL 2\nPULSE_IN 1,1,0,1,1,0,1\nHALT",
                "LOOP X,2\nDRIVE 1,0,1", "CALL 256", "LOOP Y,256",
                "CALL 0,0", "LOOP O,0", "JMP EQ,128\n" + "HALT\n"*128):
        try:
            assemble(bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    # A calls the last word from both sides of 127, loops at 128 and returns
    # to 130. B calls 127 and exhausts Y at 255 without wrapping to word 0.
    a = ("SET 1,1\nDIR 1,1\nLDI X,3\nCALL last\nJMPF AL,high\n" + "HALT\n"*122 +
         "high: LOOP X,high\nCALL last\nHALT\n" + "HALT\n"*124 + "last: RET")
    b = ("LDI Y,3\nCALL sub\nLOOP Y,top\n" + "HALT\n"*124 +
         "sub: RET\n" + "HALT\n"*127 + "top: LOOP Y,top")
    await pair.load((assemble(a), 1, 0), (assemble(b), 0, 0))
    await pair.start()
    for t in range(12):
        assert int(dut.uio_out.value) == 1 and int(dut.uio_oe.value) == int(1 <= t < 11)
        await tick()
    ra, rb = await pair.wait()
    assert (ra["cause"], ra["pc"], ra["clocks"]) == (1, 130, 11), ra
    assert (rb["cause"], rb["pc"], rb["clocks"]) == (3, 256, 6), rb

    # The low bit of the JMP condition is not a high address bit.
    short = assemble("CMP X,0\nJMP EQ,ok\nHALT\nok: HALT")
    await pair.load((short, 0, 0), ([0xc0ff], 0, 0))
    await pair.start()
    ra, rb = await pair.wait()
    assert (ra["cause"], ra["pc"]) == (1, 3)
    assert (rb["cause"], rb["pc"]) == (3, 255)

    for invalid in (0x9100, 0x9900, 0xc100, 0x131d, 0x131e, 0x131f):
        await pair.load(([invalid, 0], 0, 0), ([0], 0, 0))
        await pair.start()
        ra, _ = await pair.wait()
        assert (ra["cause"], ra["clocks"]) == (4, 0), ra
    for word in (0x9080, 0x9880, 0xc080):
        await h.load(word.to_bytes(2, "little"))
        await h.start()
        assert (await h.wait())["cause"] == 4


def reference_crc(mode, bits):
    """Divide the complete input polynomial, independent of the RTL shift loop."""
    width, generator = {"CAN": (15, 0xc599), "USB5": (5, 0x25),
                        "USB16": (16, 0x18005)}[mode]
    mask = (1 << width) - 1
    value = int("0" + bits, 2) << width
    if mode != "CAN":
        value ^= mask << len(bits)
    while value.bit_length() > width:
        value ^= generator << (value.bit_length() - width - 1)
    if mode == "CAN":
        return value
    return int(f"{value ^ mask:0{width}b}"[::-1], 2)


@cocotb.test()
async def crc_engines(dut):
    h, _ = await reset_host(dut)
    pair = HybridPair(h)
    read = "CRCREAD LO\nPUSH\nCRCREAD HI\nPUSH\n"

    def program(code):
        return assemble(code + "HALT"), 0, 0

    def check(report, value, clocks):
        assert (report["cause"], report["rx"], report["clocks"]) == (
            1, value.to_bytes(2, "little"), clocks), report

    for bad in ("CRCINIT USB", "CRCBYTE X", "CRCBIT I,8", "CRCBIT O,-1",
                "CRCREAD MID", "CRCINIT CAN,0"):
        try:
            assemble(bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    # Catalogue check values for ASCII 123456789. Load eight bytes at runtime.
    def digits(mode, reg):
        copy = "MOV I,O\n" if reg == "I" else ""
        return program(f"CRCINIT {mode}\nLDI {reg},49\nCRCBYTE {reg}\n" +
                       (f"PULL\n{copy}CRCBYTE {reg}\n" * 8) + read)

    await pair.load(digits("CAN", "O"), digits("USB16", "I"))
    await pair.start(b"23456789", b"23456789")
    a, b = await pair.wait()
    check(a, 0x059e, 86)
    check(b, 0xb4c8, 94)
    await pair.load(digits("USB5", "O"), program("CRCINIT USB16\n" + read))
    await pair.start(b"23456789")
    a, b = await pair.wait()
    check(a, 0x19, 86)
    check(b, 0, 5)

    # Non-byte-aligned CAN header plus payload and 11-bit USB token. Reuse
    # the same instructions with different host data on consecutive starts.
    can = "CRCINIT CAN\nPULL\nCRCBYTE O\nPULL\nCRCBYTE O\nPULL\n"
    can += "CRCBIT O,2\nCRCBIT O,1\nCRCBIT O,0\nPULL\nCRCBYTE O\n"
    usb = "CRCINIT USB5\nPULL\nCRCBYTE O\nPULL\nMOV I,O\n"
    usb += "CRCBIT I,0\nCRCBIT I,1\nCRCBIT I,2\n"
    await pair.load(program(can + read), program(usb + read))
    for identifier, data, token in [(0, 0, 0), (0x321, 0xa5, 0x64d), (2047, 255, 2047)]:
        header = f"0{identifier:011b}0000001"
        tx = bytes([int(header[:8], 2), int(header[8:16], 2), 0xf8 | int(header[16:], 2), data])
        await pair.start(tx, token.to_bytes(2, "little"))
        a, b = await pair.wait()
        check(a, reference_crc("CAN", header + f"{data:08b}"), 36)
        check(b, reference_crc("USB5", f"{token:011b}"[::-1]), 19)

    # Reads must not consume the accumulator. Reinitialization changes mode.
    await pair.load(program("CRCINIT CAN\nLDI O,165\nCRCBYTE O\n" + read +
                            "CRCBYTE O\n" + read + "CRCINIT USB5\n" + read),
                    program("CRCINIT USB16\nLDI I,165\nCRCBYTE I\nPUSH\n"))
    await pair.start()
    a, b = await pair.wait()
    assert a["cause"] == b["cause"] == 1 and b["rx"] == b"\xa5"
    assert a["rx"] == b"".join(reference_crc("CAN", "10100101"*n).to_bytes(2, "little")
                              for n in (1, 2)) + bytes(2)

    for invalid in (0x0103, 0x0108, 0x0104, 0x0106, 0x0110):
        await pair.load(([invalid, 0], 0, 0), program("CRCINIT CAN\n" + read))
        await pair.start()
        a, b = await pair.wait()
        assert (a["cause"], a["pc"], a["clocks"]) == (4, 0, 0), a
        check(b, 0, 5)
    await h.write(1, 1)
    await h.write(6, 0)
    await h.write(7, 1)
    await h.start()
    assert await h.read(3) == 4
    dut._log.info("PASS concurrent CAN CRC-15, USB CRC-5/16, bit feeds, timing and isolation")


def expected_slots(mode, data):
    """Model the wire history independently, including the last mandatory slot."""
    wire, slots = "", {}
    t = 13
    for index, byte in enumerate(data):
        bits = f"{byte:08b}"
        for position, bit in enumerate(bits if mode == "CAN" else bits[::-1]):
            slots[t] = int(bit)
            wire += bit
            t += 3
            if position == 7:
                # Branch, FIFO and CRC between bytes. At the end of the
                # field only the pending-bit query and branch remain.
                t += 11 if index+1 < len(data) else 3
            if mode == "CAN" and wire.endswith(("00000", "11111")):
                inserted = 1 - int(bit)
            elif mode == "USB" and wire.endswith("111111"):
                inserted = 0
            else:
                continue
            slots[t] = inserted
            wire += str(inserted)
            t += 3
    return slots


def stream_program(mode, tx):
    """Two bytes, with the same slot cadence on the transmitter and receiver."""
    crc = "CAN" if mode == "CAN" else "USB16"
    prefix = "DIR 1,1" if tx else "DELAY 4"
    code = f"{prefix}\nSTUFFINIT {mode}\nCRCINIT {crc}\n"
    slot = "STUFFOUT 0" if tx else "STUFFIN 7"
    for n in range(2):
        if tx:
            code += "PULL\nCRCBYTE O\n"
        else:
            code += "DELAY 9\n" if n == 0 else "CRCBYTE I\nPUSH\n"
        code += (f"LDI X,8\nbit{n}: {slot}\nJMP EQ,skip{n}\nLOOP X,bit{n}\n"
                 f"JMP AL,next{n}\nskip{n}: JMP AL,bit{n}\nnext{n}:\n")
    code += f"STUFFDUE\nJMP NE,end\n{slot}\nend: STUFFEND\n"
    if not tx:
        code += "CRCBYTE I\nPUSH\n"
    return assemble(code + "CRCREAD LO\nPUSH\nCRCREAD HI\nPUSH\nHALT"), int(tx), 0


@cocotb.test()
async def stuffing(dut):
    h, tick = await reset_host(dut)
    pair = HybridPair(h)
    for bad in ("STUFFINIT USB5", "STUFFIN 8", "STUFFOUT -1", "STUFFEND 0", "STUFFDUE 1"):
        try:
            assemble(bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    for mode in ("CAN", "USB"):
        await pair.load(stream_program(mode, True), stream_program(mode, False))
        # Cross-byte runs, opposite runs sharing a CAN stuff bit, USB SYNC,
        # long zero runs, alternating data and mandatory terminal stuffing.
        for data in (b"\x00\x00", b"\xff\xff", b"\x07\xff", b"\x80\x1f",
                     b"\xaa\x55", b"\xf8\x00", b"\x55\xc0", b"\x55\xfc", b"\x55\x1f"):
            slots = expected_slots(mode, data)
            await pair.start(data)
            for t in range(max(slots)+1):
                wire = int(dut.uio_out.value) & 1
                assert int(dut.uio_oe.value) == 1
                if t in slots:
                    assert wire == slots[t], (mode, data, t, wire, slots)
                # Two input flops plus the sample edge put RX three clocks behind.
                dut.uio_in.value = wire << 7
                await tick()
            a, b = await pair.wait()
            payload = "".join(f"{v:08b}" if mode == "CAN" else f"{v:08b}"[::-1] for v in data)
            crc = reference_crc("CAN" if mode == "CAN" else "USB16", payload).to_bytes(2, "little")
            assert (a["cause"], a["rx"]) == (1, crc), (mode, data, a)
            assert (b["cause"], b["rx"]) == (1, data + crc), (mode, data, b)

    for mode, run, bus in (("CAN", 5, 0), ("CAN", 5, 255), ("USB", 6, 255)):
        dut.uio_in.value = bus
        prefix = f"STUFFINIT {mode}\n" + "STUFFIN 7\n"*run
        for end in ("STUFFIN 7", "STUFFEND", "HALT", "STUFFINIT CAN"):
            await pair.load((assemble(prefix + end), 0, 0), (assemble("DELAY 20\nHALT"), 0, 0))
            await pair.start()
            a, b = await pair.wait()
            assert (a["cause"], a["pc"], b["cause"]) == (10, run+1, 1), (a, b)
    # Pin permissions and open-drain release still apply to inserted bits.
    ones = assemble("SET 1,1\nDIR 1,1\nSTUFFINIT CAN\nLDI O,255\n" + "STUFFOUT 0\n"*6 +
                    "STUFFEND\nHALT")
    await pair.load((ones, 1, 1), (ones, 0, 0))
    await pair.start()
    for t in range(12):
        assert int(dut.uio_oe.value) == int(t in (9, 10)), (t, dut.uio_oe.value)
        await tick()
    a, b = await pair.wait()
    assert a["cause"] == b["cause"] == 1
    for invalid in (0x0204, 0x0202, 0x0203, 0x0210, 0x0218):
        await pair.load(([invalid, 0], 1, 0), ([0], 0, 0))
        await pair.start()
        a, b = await pair.wait()
        assert (a["cause"], a["clocks"], b["cause"]) == (4, 0, 1)
    await h.write(1, 1)
    await h.write(6, 0)
    await h.write(7, 2)
    await h.start()
    assert await h.read(3) == 4
    dut._log.info("PASS CAN and USB stuffing, destuffing, CRC loopback and invalid streams")
