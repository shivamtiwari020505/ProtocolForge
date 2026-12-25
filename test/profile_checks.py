"""Pin-level checks for the public driver. Run without a reset between profiles."""
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from check_isa import RegisterPeer
from can_peer import CanPeer


async def can_peer(dut, pins, peer):
    txd, rxd = pins
    enabled = False
    for _ in range(15000):
        await FallingEdge(dut.clk)
        oe = int(dut.uio_oe.value)
        if not oe:
            if enabled:
                dut.uio_in.value = 255
                return
            continue
        enabled = True
        assert oe == 1 << txd
        rx = peer.step((int(dut.uio_out.value) >> txd) & 1)
        dut.uio_in.value = 255 if rx else 255 ^ (1 << rxd)
    raise AssertionError("CAN did not release TXD")


async def check_can(dut, chip):
    pins = (6, 3)
    dut.uio_in.value = 255
    for identifier, data in ((0, bytes(8)), (9, b""), (0x123, b"\xa5\x5a")):
        info = await chip.select("CAN", pins=pins, identifier=identifier, data=data)
        assert info["words"] <= 128 and info["bitrate"] == 500_000
        assert await chip.read(9) == 1 << pins[0] and await chip.read(10) == 0
        # Replay the same full-length image after each error, without a reset.
        cases = [({}, None)]
        if identifier == 0:
            cases = [({"fault": "busy"}, 0xe7), ({"fault": "echo"}, 0xe8),
                     ({"fault": "form"}, 0xe9), ({"ack": False}, 0xea)] + cases
        for options, tag in cases:
            peer = CanPeer(80, **options)
            task = cocotb.start_soon(can_peer(dut, pins, peer))
            try:
                result = await chip.exchange(polls=1000)
            except OSError:
                assert tag and chip.last_report["status"] & 8
                assert [r["tag"] for r in await chip.read_trace()] == [tag]
            else:
                assert tag is None and result == b""
                assert not await chip.read_trace()
            await task
            assert int(dut.uio_oe.value) == 0
            if tag in (None, 0xea):
                peer.check(identifier, data)
                assert info["frame_bits"] == len(peer.wire)
    dut._log.info("PASS Classical CAN TXD/RXD, stuffing, CRC, timing, ACK and fault recovery")


async def spi_peer(dut, pins, mode, lsb, half, expected, reply):
    sck, mosi, cs, miso = pins
    idle, phase = divmod(mode, 2)
    prev = idle
    count = 0
    last_edge = None
    active = False
    mask = (1 << sck) | (1 << mosi) | (1 << cs)

    def wire_bit(data):
        index = count % 8 if lsb else 7 - count % 8
        return (data[count//8] >> index) & 1

    for t in range(2000 + 18*len(expected)*half):
        await FallingEdge(dut.clk)
        oe, out = int(dut.uio_oe.value), int(dut.uio_out.value)
        if not oe:
            assert not active, "CS released before deassertion"
            continue
        assert oe == mask
        now = (out >> sck) & 1
        if out & (1 << cs):
            assert now == idle
            if active:
                assert count == len(expected)*8 and t-last_edge == half
                return
            continue
        if not active:
            active, last_edge = True, t
            assert now == idle
            if not phase:
                dut.uio_in.value = wire_bit(reply) << miso
        if now != prev:
            assert t-last_edge == half, (count, t-last_edge, half)
            last_edge, prev = t, now
            if (now != idle) != bool(phase):
                assert count < len(expected)*8
                assert (out >> mosi) & 1 == wire_bit(expected), (mode, count)
                count += 1
            elif count < len(reply)*8:
                dut.uio_in.value = wire_bit(reply) << miso
    raise AssertionError("SPI transfer never completed")


async def uart_peer(dut, pin, data, period):
    """Check every clock of consecutive 8N1 frames."""
    for _ in range(2000):
        await FallingEdge(dut.clk)
        if int(dut.uio_oe.value) == 1 << pin:
            break
    else:
        raise AssertionError("UART did not start")
    for _ in range(period):
        assert int(dut.uio_out.value) & (1 << pin)
        await FallingEdge(dut.clk)
    for byte in data:
        for value in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
            for _ in range(period):
                assert int(dut.uio_oe.value) == 1 << pin
                assert (int(dut.uio_out.value) >> pin) & 1 == value
                await FallingEdge(dut.clk)
    assert int(dut.uio_oe.value) == 0


async def send_uart(dut, pin, payload, period, *, bad_stop=None, gap=0):
    # Wait for the input program to start before driving the falling edge.
    for _ in range(2000):
        await FallingEdge(dut.clk)
        if int(dut.uo_out.value) & 0x20:
            break
    else:
        raise AssertionError("UART receiver did not start")
    for index, data in enumerate(payload):
        if index and gap:
            await ClockCycles(dut.clk, gap, rising=False)
        for value in [0] + [(data >> i) & 1 for i in range(8)] + [int(index != bad_stop)]:
            dut.uio_in.value = (255 & ~(1 << pin)) | (value << pin)
            await ClockCycles(dut.clk, period, rising=False)
    dut.uio_in.value = 255


async def check_idle_poll(chip):
    # Running out of host polls must leave the same receiver listening.
    try:
        await chip.exchange(polls=1)
    except OSError as error:
        assert "poll limit" in str(error)
    else:
        raise AssertionError("idle receiver returned a frame")
    assert chip.last_report is None
    assert await chip.read(2) & 0x10 and await chip.read(3) == 0


async def i2c_peer(dut, pins, **transaction):
    """Connect the independent target to remapped open-drain pads."""
    sda, scl = pins
    model = RegisterPeer(0x29, 0x8a, **transaction)
    mask = (1 << sda) | (1 << scl)
    for _ in range(55000):
        await FallingEdge(dut.clk)
        oe = int(dut.uio_oe.value)
        assert not oe & ~mask and not oe & int(dut.uio_out.value)
        bus = model.sample(((oe >> sda) & 1) | (((oe >> scl) & 1) << 1))
        dut.uio_in.value = (255 & ~mask) | ((bus & 1) << sda) | ((bus >> 1) << scl)
        if model.done:
            return
    raise AssertionError("I2C STOP missing")


async def check_i2c_controller(dut, chip):
    dut.uio_in.value = 255
    pins = (4, 6)
    payload = bytes.fromhex("00ff8055aa01fe69")
    for rate in (100_000, 400_000):
        await chip.select("I2C", pins=pins, frequency=rate)
        for count in (0, 9, True, 1.5):
            try:
                await chip.i2c_read_registers(0x29, 0, count)
            except ValueError:
                pass
            else:
                raise AssertionError("invalid read count accepted")
        for value in (b"", bytes(7), True, -1, 256, None):
            try:
                await chip.i2c_write_register(0x29, 0, value)
            except ValueError:
                pass
            else:
                raise AssertionError("invalid write accepted")
        assert await chip.read(15) == 0

        # Reject the address, register, first or last data byte. Every fault
        # must end with STOP and leave the same image usable on the next run.
        for nack in (0, 1, 2, 7, None):
            peer = cocotb.start_soon(i2c_peer(dut, pins, write=payload[:6], nack=nack, stretch=720))
            try:
                await chip.i2c_write_register(0x29, 0x8a, payload[:6])
            except OSError:
                assert nack is not None and chip.last_report["status"] & 8
                assert [r["tag"] for r in await chip.read_trace()] == [0xe0]
            else:
                assert nack is None
            await peer
            assert int(dut.uio_oe.value) == 0

        peer = cocotb.start_soon(i2c_peer(dut, pins, write=b"\xa5"))
        await chip.i2c_write_register(0x29, 0x8a, 0xa5)
        await peer
        peer = cocotb.start_soon(i2c_peer(dut, pins, reply=payload, stretch=720))
        assert await chip.i2c_read_registers(0x29, 0x8a, 8) == payload
        await peer
        peer = cocotb.start_soon(i2c_peer(dut, pins, reply=b"\xb7"))
        assert await chip.i2c_read_register(0x29, 0x8a) == 0xb7
        await peer
        assert int(dut.uio_oe.value) == 0
    dut._log.info("PASS I2C register writes, burst reads, stretching and NACK recovery at both rates")


async def check_profiles(dut, chip):
    # No intervening reset, including after a failed transaction.
    await chip.select("UART", baudrate=500000, pins=(6,))
    tx = b"\x81\x3c"
    peer = cocotb.start_soon(uart_peer(dut, 6, tx, 80))
    assert await chip.exchange(tx) == b""
    await peer

    pins = (5, 7, 0, 4)
    for mode in range(4):
        lsb = bool(mode & 1)
        info = await chip.select("SPI", pins=pins, frequency=1_000_000, mode=mode, lsb_first=lsb)
        assert info["pins"] == pins and info["frequency"] == 1_000_000
        tx = bytes.fromhex("4100000100000000")
        rx = bytes.fromhex("800000004e414354")
        peer = cocotb.start_soon(spi_peer(dut, pins, mode, lsb, 20, tx, rx))
        if mode == 0:
            assert await chip.tcan_read32(0) == 0x4e414354
        else:
            assert await chip.exchange(tx) == rx
        await peer
        assert int(dut.uio_oe.value) == 0

    # Reject invalid requests before changing the loaded image or queues.
    for request in (chip.exchange(b""), chip.exchange(bytes(9)),
                    chip.select("SPI", pins=(1, 1, 2, 3)), chip.select("CAN_FD"),
                    chip.select("USB"), chip.select("SPI", mode=4), chip.select("I2C", pins=(1, 8))):
        try:
            await request
        except ValueError:
            pass
        else:
            raise AssertionError("invalid request accepted")
    assert chip.selected == "SPI" and await chip.read(15) == 0
    peer = cocotb.start_soon(spi_peer(dut, pins, 3, True, 20, b"\x19", b"\xc2"))
    assert await chip.exchange(b"\x19") == b"\xc2"
    await peer

    await check_can(dut, chip)
    await check_i2c_controller(dut, chip)
    dut.uio_in.value = 255
    await chip.select("UART", direction="rx", pins=(2,))
    await check_idle_poll(chip)
    try:
        await chip.select("SPI")
    except RuntimeError:
        assert chip.selected == "UART" and await chip.read(2) & 16
    else:
        raise AssertionError("profile switch interrupted an active receiver")
    await send_uart(dut, 2, b"\x35", 347)
    report = await chip.wait()
    assert report["cause"] == 1 and report["rx"] == b"\x35"
    assert int(dut.uio_oe.value) == 0
    peer = cocotb.start_soon(send_uart(dut, 2, b"\xa6", 347))
    assert await chip.exchange() == b"\xa6"
    await peer

    info = await chip.select("UART", direction="rx", pins=(2,), baudrate=2_500_000, rx_count=8)
    assert info["rx_count"] == 8
    payload = bytes.fromhex("00ffaa558001f069")
    peer = cocotb.start_soon(send_uart(dut, 2, payload[:3], 16, bad_stop=2))
    try:
        await chip.exchange(polls=200)
    except OSError:
        assert chip.last_report["status"] & 8 and chip.last_report["rx"] == payload[:2]
        assert [entry["tag"] for entry in await chip.read_trace()] == [0xe1]
    else:
        raise AssertionError("UART accepted a bad third stop bit")
    await peer
    # Reuse the same image after the fault. Fill the FIFO without host service.
    for gap in (0, 137):
        peer = cocotb.start_soon(send_uart(dut, 2, payload, 16, gap=gap))
        assert await chip.exchange(polls=300) == payload
        await peer
        assert int(dut.uio_oe.value) == 0

    # A host timeout partway through a burst must leave the FIFO and run intact.
    peer = cocotb.start_soon(send_uart(dut, 2, payload[:2], 16))
    try:
        await chip.exchange(polls=40)
    except OSError as error:
        assert "poll limit" in str(error) and chip.last_report is None
    else:
        raise AssertionError("UART returned an incomplete burst")
    await peer
    assert await chip.read(2) & 0x10 and await chip.read(15) & 15 == 2
    await send_uart(dut, 2, payload[2:], 16)
    report = await chip.wait()
    assert report["cause"] == 1 and report["rx"] == payload

    await chip.select("JTAG", pins=(7, 6, 4, 3))
    assert await chip.read(9) == 0xd0 and await chip.read(10) == 0
    assert await chip.exchange() == b"\xff"*4
    await chip.select("PS/2", pins=(3, 2))
    assert await chip.read(9) == 0 and await chip.read(10) == 255
    await check_idle_poll(chip)
    await chip.write(1, 3)
    assert (await chip.wait())["cause"] == 2 and int(dut.uio_oe.value) == 0
    await chip.select("RETRY", pins=(7, 0, 1))
    assert await chip.read(9) == 0x82 and await chip.read(10) == 0x81
    await chip.select("PULSE", pins=(1,))
    assert await chip.read(9) == 0 and await chip.read(18) == 19
    await chip.select("1-Wire", pins=(7,))
    assert await chip.read(9) == 128 and await chip.read(10) == 128
    assert await chip.read(18) | ((await chip.read(19)) << 8) == 599
    assert int(dut.uio_oe.value) == 0
    await chip.write(9, 0)
    assert chip.selected is None
    dut._log.info("PASS live selection of six protocols, TCAN4550 mock, I2C recovery and busy guard")
