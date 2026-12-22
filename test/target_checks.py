"""Exercise the I2C target through the pins with two independent controllers."""
from types import SimpleNamespace

from cocotb.triggers import ClockCycles, FallingEdge

from protocolforge import ProtocolForge


class Controller:
    """Clock an open-drain bus at 40 MHz / 100 with explicit STOP-to-START gaps."""

    def __init__(self, dut, pins):
        self.dut = dut
        self.sda, self.scl = (1 << p for p in pins)
        self.data = 1
        self.stalled = 0

    async def drive(self, data, clock, cycles):
        self.data = data
        self.dut.uio_in.value = 255 ^ (0 if data else self.sda) ^ (0 if clock else self.scl)
        await ClockCycles(self.dut.clk, cycles, rising=False)
        assert not int(self.dut.uio_oe.value) & ~(self.sda | self.scl)

    async def start(self):
        await self.drive(0, 1, 40)

    async def bit(self, value):
        await self.drive(self.data, 0, 6)
        await self.drive(value, 0, 50)
        await self.drive(value, 1, 1)
        while not int(self.dut.bus_pins.value) & self.scl:
            self.stalled += 1
            assert self.stalled < 11000, "SCL stuck low"
            await FallingEdge(self.dut.clk)
        await self.drive(value, 1, 43)
        return int(bool(int(self.dut.bus_pins.value) & self.sda))

    async def send(self, byte):
        for i in range(7, -1, -1):
            value = (byte >> i) & 1
            assert await self.bit(value) == value
        return await self.bit(1) == 0

    async def read(self, address, register, nack=None, gap=64):
        """Return the data byte or check the exact position of the NACK."""
        self.stalled = 0
        await self.start()
        for i, byte in enumerate((address << 1, register, (address << 1) | 1)):
            if i == 2:
                await self.drive(1, 0, 56)
                await self.drive(1, 1, 44)
                await self.start()
            ack = await self.send(byte)
            assert ack == (nack != i), (i, byte, ack)
            if not ack:
                data = None
                break
        else:
            data = 0
            for _ in range(8):
                data = (data << 1) | (await self.bit(1))
            assert await self.bit(1) == 1  # controller NACK
        await self.drive(1, 0, 6)
        await self.drive(0, 0, 50)
        await self.drive(0, 1, 44)
        await self.drive(1, 1, gap)
        return data


async def check_pair(dut, target):
    """Run the actual controller and target firmware on two copies of the RTL."""
    io = SimpleNamespace(ui_in=dut.peer_ui, uo_out=dut.peer_uo)
    master = ProtocolForge(io, tick=target.tick)
    await target.select("I2C_TARGET", retry_window=(1, 3000, 4000))
    for frequency in (100000, 400000):
        await master.select("I2C", frequency=frequency)
        for policy in ("address", "register", "read_address", "retry", None):
            await target.arm_i2c_target(0xe5, nack=policy, stretch_us=18, xor_mask=0x80)
            if policy:
                try:
                    await master.i2c_read_register(0x53, 0)
                except OSError:
                    assert master.last_report["status"] & 8
                else:
                    raise AssertionError("controller missed the requested NACK")
            if policy in (None, "retry"):
                assert await master.i2c_read_register(0x53, 0) == 0x65
            report = await target.wait()
            assert report["cause"] == 1 and not report["status"] & 0x88
            count = {"address": 1, "register": 2, "read_address": 3, None: 3}
            if policy == "retry":
                assert report["rx"] == b"\xa6\xa6\x00\xa7"
                assert report["result"] == 3 and 1 <= report["age"] <= 3000
            else:
                assert report["rx"] == b"\xa6\x00\xa7"[:count[policy]]
            assert int(dut.bus_pins.value) == 255
    dut._log.info("PASS two RTL engines at both nominal I2C rates, NACK, retry and corrupt data")


async def check_target(dut, chip):
    dut.uio_in.value = 255
    dut.i2c_bus.value = 1
    await ClockCycles(dut.clk, 8)
    # Gate simulation instantiates one netlist and uses the independent peer.
    if hasattr(dut, "peer_ui"):
        await check_pair(dut, chip)

    pins = (5, 2)
    bus = Controller(dut, pins)
    address, register, request = 0x29, 0x8a, b"\x52\x8a\x53"
    await chip.select("I2C_TARGET", pins=pins, address=address, register=register)
    for invalid in (chip.select("I2C_TARGET", address=0x78),
                    chip.select("I2C_TARGET", register=-1),
                    chip.select("I2C_TARGET", retry_window=(4, 2, 8)),
                    chip.arm_i2c_target(256), chip.arm_i2c_target(0, nack="unknown"),
                    chip.arm_i2c_target(0, stretch_us=-1), chip.arm_i2c_target(0, xor_mask=True),
                    chip.exchange()):
        try:
            await invalid
        except ValueError:
            pass
        else:
            raise AssertionError("invalid sensor command was accepted")
    assert await chip.read(9) == await chip.read(10) == 0x24
    for i, policy in enumerate(("address", "register", "read_address")):
        await chip.arm_i2c_target(0xe5, nack=policy)
        await bus.read(address, register, nack=i)
        report = await chip.wait()
        assert report["rx"] == request[:i+1] and report["cause"] == 1
        assert not report["status"] & 0x88
        assert [r["tag"] for r in await chip.read_trace()] == [0x41, 0x44]

    for hold, mask in ((0, 0), (18, 0xff)):
        await chip.arm_i2c_target(0xe5, stretch_us=hold, xor_mask=mask)
        assert await bus.read(address, register) == (0xe5 ^ mask)
        assert bool(bus.stalled) == bool(hold)
        report = await chip.wait()
        assert report["rx"] == request and report["cause"] == 1
        trace = await chip.read_trace()
        assert [r["tag"] for r in trace] == ([0x42, 0x43, 0x44] if hold else [0x44])
        if hold:
            assert trace[1]["timestamp"] - trace[0]["timestamp"] == hold * 40
        assert await chip.read_trace() == []

    for age, result in ((199, 2), (200, 3), (800, 3), (801, 4), (None, 5)):
        await chip.arm_i2c_target(0x96, nack="retry", stretch_us=18)
        # ARM executes one clock after sampled STOP. Drive the next START
        # at age + 1 clocks from STOP, independent of the DUT's internal state.
        await bus.read(address, register, nack=0, gap=age+1 if age else 1250)
        if age:
            value = await bus.read(address, register, nack=None if result == 3 else 0)
            assert value == (0x96 if result == 3 else None)
        report = await chip.wait()
        assert report["result"] == result and report["age"] == (age or 1200), report
        assert report["rx"] == request[:1] + (request if result == 3 else b"")
        assert report["cause"] == 1 and not report["status"] & 0x88
        tags = [r["tag"] for r in await chip.read_trace()]
        assert tags == ([0x41, 0x46, 0x42, 0x43, 0x44] if result == 3 else [0x41, 0x45])

    for a, reg, stage in ((address+1, register, 0), (address, register+1, 1)):
        await chip.arm_i2c_target(0xe5)
        await bus.read(a, reg, nack=stage)
        assert (await chip.wait())["status"] & 8
        assert [r["tag"] for r in await chip.read_trace()] == [0xe6]
    # A stalled transaction must time out and release both pins.
    await chip.write(11, 200)
    await chip.write(12, 0)
    await chip.arm_i2c_target(0xff)
    await bus.start()
    await bus.drive(0, 0, 230)
    assert (await chip.wait())["cause"] == 5
    assert int(dut.uio_oe.value) == 0
    dut.i2c_bus.value = 0
    dut.uio_in.value = 255
    dut._log.info("PASS I2C target pins, data, NACK stages, stretch, timed retries, mismatch and timeout")
