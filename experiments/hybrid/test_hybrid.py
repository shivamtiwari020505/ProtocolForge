"""Black-box verification using only the host link and the eight protocol pins."""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer
from hybrid import HybridPair, assemble
from protocolforge import ProtocolForge
from test_pair import rejected, image
from pair import Pair


@cocotb.test()
async def mixed(dut):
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
    h = ProtocolForge(dut, tick=tick)
    pair = HybridPair(h)
    a = "DIR 1,1\nDRIVE 1,0,3\n" + "PULSE_IN 1,1,0,5,4,7,4\n"*8 + "PUSH\nHALT"
    b = "DIR 2,1\nLDI X,8\nDRIVE 2,0,2\nloop: PULSE_IN 2,2,0,4,3,6,3\nLOOP X,loop\nPUSH\nHALT"
    old = "DIR 1,1\nDELAY 3\n" + "SET 1,1\nDELAY 2\nIN 7,MSB\nDELAY 1\nSET 1,0\nDELAY 3\n"*8 + "PUSH\nHALT"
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
    dut._log.info("PASS identical 78-clock wave and RX, %d -> %d words, concurrent B finished in 70 clocks",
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
