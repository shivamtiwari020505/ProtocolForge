"""Tiny Tapeout RTL and gate smoke test. Only use the public pin interface."""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from check_isa import PROGRAMS, assemble


async def edge(dut):
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


class Host:
    def __init__(self, dut):
        self.dut = dut
        self.req = 0

    async def transfer(self, payload):
        d = self.dut
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.ui_in.value = self.req | payload
        await ClockCycles(d.clk, 2, rising=False)
        self.req ^= 128
        d.ui_in.value = self.req | payload
        for _ in range(12):
            await edge(d)
            value = int(d.uo_out.value)
            if (value & 128) == self.req:
                assert not value & 64, f"host rejected {payload:02x}"
                return value & 15
        raise AssertionError("host ACK timed out")

    async def write(self, address, value):
        await self.transfer(address)
        await self.transfer(0x20 | (value & 15))
        await self.transfer(0x40 | (value >> 4))

    async def read(self, address):
        await self.transfer(address)
        lo = await self.transfer(0x60)
        hi = await self.transfer(0x61)
        return lo | hi << 4

    async def load(self, name, allow, od):
        words = assemble(PROGRAMS[name])
        await self.write(1, 1)
        await self.write(9, allow)
        await self.write(10, od)
        for w in words:
            await self.write(6, w & 255)
            await self.write(7, w >> 8)
        assert await self.read(5) == len(words)
        for index, w in enumerate(words):
            await self.write(8, index)
            assert await self.read(6) == w & 255
            assert await self.read(7) == w >> 8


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
    h = Host(dut)
    assert await h.read(0) == 0x10
    await h.load("uart_tx", 1, 0)
    await h.write(13, 0xA6)
    await h.write(1, 2)
    frame = [0] + [(0xA6 >> n) & 1 for n in range(8)] + [1]
    for t in range(3819):
        if t:
            await edge(dut)
        assert int(dut.uio_oe.value) == int(1 <= t < 3818), t
        if 348 <= t < 3818:
            assert int(dut.uio_out.value) == frame[(t - 348) // 347], t
    assert await h.read(3) == 1
    # Same physical pins, new firmware, no reset. Boundaries 19 and 20
    # exercise adjacent outcomes of the response-window comparator.
    await h.load("pulse", 0, 255)
    for addr, val in ((18, 19), (20, 29), (22, 60)):
        await h.write(addr, val)
        await h.write(addr + 1, 0)
    for width, result in ((19, 2), (20, 3), (30, 3), (31, 4)):
        await h.write(1, 2)
        await FallingEdge(dut.clk)
        dut.uio_in.value = 16
        await ClockCycles(dut.clk, width, rising=False)
        dut.uio_in.value = 0
        await ClockCycles(dut.clk, 20)
        assert await h.read(3) == 1
        assert await h.read(24) == result
        assert await h.read(25) == width - 1
        assert await h.read(14) == int(result == 3)
