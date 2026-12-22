"""Tiny Tapeout RTL and gate smoke test. Only use the public pin interface."""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from check_isa import PROGRAMS, assemble
from protocolforge import ProtocolForge
from profile_checks import check_profiles
from target_checks import check_target


async def edge(dut):
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


def image(name):
    return b"".join(w.to_bytes(2, "little") for w in assemble(PROGRAMS[name]))


@cocotb.test()
async def loader_uart_and_checker(dut):
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.ena.value = 1
    dut.rst_n.value = 0
    cocotb.start_soon(Clock(dut.clk, 25, unit="ns").start())
    await ClockCycles(dut.clk, 8)
    assert int(dut.uio_oe.value) == 0
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)
    h = ProtocolForge(dut, tick=lambda: edge(dut))
    assert await h.read(0) == 0x10
    await h.load(image("uart_tx"), 1, 0)
    await h.write(13, 0xA6)
    await h.start()
    frame = [0] + [(0xA6 >> n) & 1 for n in range(8)] + [1]
    for t in range(3819):
        if t:
            await edge(dut)
        assert int(dut.uio_oe.value) == int(1 <= t < 3818), t
        if 348 <= t < 3818:
            assert int(dut.uio_out.value) == frame[(t - 348) // 347], t
    assert await h.read(3) == 1

    # The four driven bits must switch together. Return the next nibble
    # on P4..P7 and feed the driven levels back through the pin synchronizers.
    await h.load(image("bus"), allow=0x0F, od=0)
    await h.write(13, 0xA5)
    await h.write(13, 0x5A)
    dut.uio_in.value = 0xFF
    await h.start()
    for t in range(16):
        if t:
            await edge(dut)
        driving = 2 <= t < 15
        assert int(dut.uio_oe.value) == (0x0F if driving else 0), t
        if driving:
            request = int(dut.uio_out.value) & 15
            assert request == (5 if t < 9 else 10), t
            dut.uio_in.value = ((request + 1) << 4) | request
    report = await h.wait()
    assert report["cause"] == 1 and report["rx"] == bytes([0x65, 0xBA])
    dut.uio_in.value = 0

    # Same physical pins, new firmware, no reset. Boundaries 19 and 20
    # exercise adjacent outcomes of the response-window comparator.
    await h.load(image("pulse"))
    await h.window(19, 29, 60)
    for width, result in ((19, 2), (20, 3), (30, 3), (31, 4)):
        await h.start()
        await FallingEdge(dut.clk)
        dut.uio_in.value = 16
        await ClockCycles(dut.clk, width, rising=False)
        dut.uio_in.value = 0
        await ClockCycles(dut.clk, 20)
        report = await h.wait()
        assert report["cause"] == 1 and report["result"] == result
        assert report["age"] == width - 1 and report["pins"] == 0
        assert report["rx"] == bytes([int(result == 3)])

    # Invalid reads must report a link error without losing synchronization.
    try:
        await h.read(14)
    except OSError as error:
        assert "rejected" in str(error)
    else:
        raise AssertionError("empty RX read succeeded")
    assert await h.read(0) == 0x10

    # Check the full 16-bit window and measured delay, including high bytes.
    await h.window(300, 310, 500)
    await h.start()
    await FallingEdge(dut.clk)
    dut.uio_in.value = 16
    await ClockCycles(dut.clk, 301, rising=False)
    dut.uio_in.value = 0
    report = await h.wait()
    assert report["cause"] == 1 and report["result"] == 3
    assert report["age"] == 300 and report["rx"] == bytes([1])
    await check_profiles(dut, h)
    await check_target(dut, h)
