"""Black-box two-engine checks. Run on RTL and a zero-delay mapped netlist."""
import sys
from pathlib import Path
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from pf_profiles import profile
from pfasm import assemble
from protocolforge import ProtocolForge
from profile_checks import spi_peer, uart_peer, send_uart
from pair import Pair


def image(program, mask=0, od=0):
    return dict(image=b"".join(w.to_bytes(2, "little") for w in assemble(program)),
                allow=mask, od=od)


class Pins:
    """Present one peer's subset of OE and merge simultaneous input changes."""
    def __init__(self, dut, mask, bus):
        self.clk, self.uo_out, self.uio_out = dut.clk, dut.uo_out, dut.uio_out
        self.mask, self.bus, self.dut = mask, bus, dut
        self.uio_in = self

    @property
    def uio_oe(self):
        return self

    @property
    def value(self):
        return int(self.dut.uio_oe.value) & self.mask

    @value.setter
    def value(self, incoming):
        self.bus[0] = (self.bus[0] & ~self.mask) | (incoming & self.mask)
        self.dut.uio_in.value = self.bus[0]


async def rejected(request):
    try:
        await request
    except OSError as err:
        assert "rejected" in str(err)
    else:
        raise AssertionError("unsafe operation accepted")


async def check_serial(dut, pair):
    # Each independent peer checks bit timing, byte order and the pin mask.
    tx = bytes.fromhex("00ff8111445ac369")
    reply = bytes.fromhex("a55af00f32764081")
    uart = bytes.fromhex("1032547698badcfe")
    for mode in range(4):
        receive = mode in (0, 3)
        conf = dict(direction="rx", rx_count=8) if receive else {}
        a = profile("UART", pins=(0,), baudrate=1000000, **conf)
        b = profile("SPI", pins=(2, 3, 4, 5), mode=mode, lsb_first=bool(mode & 1), frequency=500000)
        await pair.load(a, b)
        dut.uio_in.value = 255
        bus = [255]
        link = Pins(dut, 1, bus)
        spi = Pins(dut, 0x3c, bus)
        op = send_uart(link, 0, uart, 40) if receive else uart_peer(link, 0, uart, 40)
        serial = cocotb.start_soon(op)
        master = cocotb.start_soon(spi_peer(spi, (2,3,4,5), mode, bool(mode & 1), 40, tx, reply))
        await pair.start(b"" if receive else uart, tx)
        overlap = 0
        for _ in range(6000):
            await FallingEdge(dut.clk)
            if not int(dut.uo_out.value) & 32:
                break
            oe = int(dut.uio_oe.value)
            assert not oe & ~(0x1c if receive else 0x1d)
            if oe & 0x10 and not int(dut.uio_out.value) & 0x10:
                if (not receive and oe & 1) or (receive and not bus[0] & 1):
                    overlap += 1
        else:
            raise AssertionError("joint execution timed out")
        await serial
        await master
        ra, rb = await pair.wait(5)
        assert ra["cause"] == rb["cause"] == 1 and not (ra["status"] | rb["status"]) & 8
        assert ra["rx"] == (uart if receive else b"") and rb["rx"] == reply
        assert overlap >= 320 and int(dut.uio_oe.value) == 0
        dut._log.info("PASS concurrent UART %s + SPI mode %d, 8 bytes each, clocks %d and %d",
                      "RX" if receive else "TX", mode, ra["clocks"], rb["clocks"])


async def check_control(dut, pair):
    h = pair.link
    dut.uio_in.value = 255
    a = image("DIR 255,1\nJMP AL,1", 1)
    b = image("SET 255,1\nDIR 255,1\nDELAY 4096\nHALT", 2)
    try:
        await pair.load(a, a)
    except ValueError:
        pass
    else:
        raise AssertionError("driver allowed conflicting masks")
    await pair.load(a, b)
    await pair.bank(1)
    await h.write(9, 1)
    await rejected(h.start())
    assert int(dut.uio_oe.value) == 0
    await h.write(9, 2)
    await pair.start()
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 3 and int(dut.uio_out.value) & 3 == 2
    await rejected(h.write(9, 3))
    await rejected(h.write(1, 1))
    await rejected(h.write(6, 1))
    await rejected(h.read(6))
    await pair.abort(0)
    assert int(dut.uio_oe.value) == 2 and await h.read(1) == 0xda
    ra, rb = await pair.wait(500)
    assert (ra["cause"], rb["cause"], rb["clocks"]) == (2, 1, 4098)
    await pair.start()
    await pair.abort()
    ra, rb = await pair.wait(5)
    assert ra["cause"] == rb["cause"] == 2 and int(dut.uio_oe.value) == 0

    # An empty TX queue faults only its owner. The other core completes normally.
    for swap in (False, True):
        fail = image("DIR 255,1\nPULL\nHALT", 4)
        live = image("LDI I,0x96\nDELAY 100\nPUSH\nHALT")
        await pair.load(*((live, fail) if swap else (fail, live)))
        await pair.start()
        results = await pair.wait(25)
        failed, success = results[::(-1 if swap else 1)]
        assert failed["cause"] == 6 and success["cause"] == 1 and success["rx"] == b"\x96"
    # A malformed program cannot fetch across the bank boundary.
    await pair.load(image("DELAY 1\n"*64), image("LDI I,0x35\n"*62+"PUSH\nHALT"))
    for bank in (0, 1):
        await pair.bank(bank)
        await rejected(h.write(6, 0))
    await pair.start()
    ra, rb = await pair.wait(25)
    assert (ra["cause"], ra["pc"], rb["cause"], rb["rx"]) == (3, 64, 1, b"\x35")
    await h.load(image("DELAY 1\n"*127+"HALT")["image"])
    await rejected(h.write(1, 7))
    await h.start()
    assert (await h.wait())["cause"] == 1 and await h.read(4) == 127
    await h.write(1, 1)
    await h.write(6, 0)
    await rejected(h.write(1, 7))
    await h.write(7, 0)
    await h.write(1, 7)
    await rejected(h.start())
    dut._log.info("PASS bank boundaries, full 128-word mode, conflict, abort and fault isolation")


async def check_observe(dut, pair):
    # Independent windows see the same physical edge, yielding different decisions.
    a = image("ARM 6,RISE\nDELAY 160\nCAP 17\nHALT")
    b = image("ARM 6,RISE\nDELAY 160\nCAP 34\nHALT")
    a["window"], b["window"] = (20, 80, 120), (90, 110, 120)
    dut.uio_in.value = 0
    await pair.load(a, b)
    await pair.start()
    await ClockCycles(dut.clk, 40)
    await FallingEdge(dut.clk)
    dut.uio_in.value = 64
    ra, rb = await pair.wait(50)
    assert ra["result"] == 3 and [v["tag"] for v in ra["trace"]] == [17]
    assert rb["result"] == 2 and ra["age"] == rb["age"]
    assert [v["tag"] for v in rb["trace"]] == [34]
    dut._log.info("PASS independent checker and trace behavior")


@cocotb.test()
async def paired(dut):
    dut.ui_in.value = 0
    dut.uio_in.value = 255
    dut.ena.value = 1
    dut.rst_n.value = 0
    cocotb.start_soon(Clock(dut.clk, 25, unit="ns").start())
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)

    async def tick():
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

    pair = Pair(ProtocolForge(dut, tick=tick))
    await check_serial(dut, pair)
    await check_control(dut, pair)
    await check_observe(dut, pair)
    for signal in (dut.ena, dut.rst_n):
        await pair.load(image("DIR 255,1\nJMP AL,1", 1), image("DIR 255,1\nJMP AL,1", 2))
        await pair.start()
        await tick()
        assert int(dut.uio_oe.value) == 3
        signal.value = 0
        dut.ui_in.value = 0
        await Timer(1, unit="ns")
        assert int(dut.uio_oe.value) == 0
        await ClockCycles(dut.clk, 4)
        signal.value = 1
        await ClockCycles(dut.clk, 8)
        pair = Pair(ProtocolForge(dut, tick=tick))
        assert await pair.link.read(1) == 0xd0 and await pair.link.read(5) == 0
    dut._log.info("PASS asynchronous release and safe restart")
