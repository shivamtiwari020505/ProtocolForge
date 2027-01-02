"""Independent pin-level peers for the hybrid Classical CAN programs."""
import cocotb
from cocotb.triggers import FallingEdge
from can_peer import CanPeer
from dynamic_can import DynamicCAN, can_image, can_result, tx_args
from hybrid import HybridPair, assemble
from profile_checks import can_peer
from test_hybrid import reset_host, reference_crc
from test_pair import rejected


def frame(identifier, data, fault=None):
    # Independent polynomial division and wire history. Neither the sender
    # nor receiver is given the other's CRC or stuff count.
    header = f"0{identifier:011b}000{len(data):04b}"
    if fault == "remote":
        header = header[:12] + "1" + header[13:]
    if fault == "dlc":
        header = header[:15] + "1001"
    body = header + "".join(f"{value:08b}" for value in data)
    check = reference_crc("CAN", body) ^ int(fault == "crc")
    bits = []
    for bit in body + f"{check:015b}":
        bits.append(int(bit))
        if len(bits) >= 5 and len(set(bits[-5:])) == 1:
            bits.append(1 - bits[-1])
    if fault == "stuff":
        assert bits[:6] == [0, 0, 0, 0, 0, 1]
        bits[5] = 0
    if fault == "terminal":
        assert bits[-6:] == [0, 0, 0, 0, 0, 1]
        bits[-1] = 0
    return bits + [int(fault != "delimiter"), 1, int(fault != "ackdelim")] + [1]*10


async def sender(dut, pins, period, bits, fault):
    """Supply the frame and feed the wired-AND of sender and DUT back to RXD."""
    tx, rx = pins
    mask = 1 << tx
    for _ in range(2000):
        await FallingEdge(dut.clk)
        if int(dut.uio_oe.value) == mask:
            break
    else:
        raise AssertionError("receiver never enabled TXD")
    ack = []
    idle = 11*period
    for tick in range(-idle, len(bits)*period+4):
        oe = int(dut.uio_oe.value)
        assert oe in (0, mask)
        level = 1 if not oe else (int(dut.uio_out.value) >> tx) & 1
        if not level:
            ack.append(tick)
        bit = bits[tick//period] if 0 <= tick < len(bits)*period else 1
        bus = bit if fault == "ackecho" else bit & level
        dut.uio_in.value = 255 if bus else 255 ^ (1 << rx)
        await FallingEdge(dut.clk)
    dut.uio_in.value = 255
    start = (len(bits)-12)*period
    expected = list(range(start, start+period)) if fault in (None, "ackdelim") else []
    if fault == "ackecho":
        assert ack and ack[0] == start and ack[-1] < start+period
    else:
        assert ack == expected, (fault, ack[:3], ack[-3:], expected[:3])


async def expect_error(request, message):
    try:
        await request
    except OSError as exc:
        assert message in str(exc), (message, exc)
    else:
        raise AssertionError(f"missing error: {message}")


@cocotb.test()
async def dynamic_can(dut):
    link, _ = await reset_host(dut)
    can = DynamicCAN(link)
    # ID 9 and zero bytes force a final stuff bit after the last CRC bit.
    vectors = [(9, b""), (0, bytes(8)), (0x7ff, b"\xff"*8), (0x123, b"\xa5\x5a")]
    vectors += [(0x400+n, bytes(range(n))) for n in (1, 3, 4, 5, 6, 7)]
    for rate, pins in ((500_000, (0, 1)), (1_000_000, (6, 3))):
        period = 40_000_000 // rate
        await can.load("tx", bitrate=rate, pins=pins)
        for identifier, data in vectors:
            peer = CanPeer(period)
            task = cocotb.start_soon(can_peer(dut, pins, peer))
            await can.send(identifier, data)
            await task
            peer.check(identifier, data)
            assert peer.wire == frame(identifier, data)
        dut._log.info("PASS dynamic TX at %d bit/s, %d frames from one image", rate, len(vectors))
        for options, reason in (({"fault": "busy"}, "busy bus"), ({"fault": "echo"}, "echo"),
                                ({"fault": "form"}, "form"), ({"ack": False}, "ACK")):
            peer = CanPeer(period, **options)
            task = cocotb.start_soon(can_peer(dut, pins, peer))
            await expect_error(can.send(0x321, b"\xab\xcd"), reason)
            await task
            assert not int(dut.uio_oe.value)
        await can.load("rx", bitrate=rate, pins=pins)
        for fault, reason in (("crc", "CRC"), ("stuff", "stuff"), ("terminal", "stuff"),
                              ("remote", "unsupported"), ("dlc", "unsupported"),
                              ("delimiter", "form"), ("ackdelim", "form"), ("ackecho", "echo")):
            bits = frame(9 if fault == "terminal" else 0, b"", fault)
            task = cocotb.start_soon(sender(dut, pins, period, bits, fault))
            await expect_error(can.receive(), reason)
            await task
            assert not int(dut.uio_oe.value)
        for identifier, data in vectors:
            task = cocotb.start_soon(sender(dut, pins, period, frame(identifier, data), None))
            assert await can.receive() == (identifier, data)
            await task
        dut._log.info("PASS dynamic RX at %d bit/s, ACK timing and fault recovery", rate)


@cocotb.test()
async def dual_can(dut):
    """Connect two engines to a common digital bus. Only the receiver may ACK."""
    link, tick = await reset_host(dut)
    pair = HybridPair(link)
    await pair.load(can_image("tx"), can_image("rx", pins=(2, 1)))
    for identifier, data in ((9, b""), (0x745, b"\xf8\x00\xff\x55\xaa\x12\x34\x56")):
        peer = CanPeer(80)
        await pair.start(data, args_a=tx_args(identifier, data))
        for _ in range(12000):
            oe = int(dut.uio_oe.value)
            if not oe and peer.clocks:
                break
            assert oe in (0, 5), oe
            if oe:
                pins = int(dut.uio_out.value)
                tx, ack = pins & 1, (pins >> 2) & 1
                # The reference receiver predicts ACK, but never drives the bus.
                assert (tx & ack) == peer.step(tx)
                assert ack == int(peer.tail != 2)
                dut.uio_in.value = 255 if tx & ack else 253
            await tick()
        else:
            raise AssertionError("dual CAN run did not finish")
        a, b = await pair.wait()
        peer.check(identifier, data)
        assert can_result(a, "tx") is None
        assert can_result(b, "rx") == (identifier, data)
    dut._log.info("PASS two-engine CAN bus with dynamic ID, length, payload and real peer ACK")


@cocotb.test()
async def can_guards(dut):
    link, _ = await reset_host(dut)
    for bad in (lambda: tx_args(2048, b""), lambda: tx_args(True, b""),
                lambda: tx_args(0, bytes(9)), lambda: tx_args(0, 3),
                lambda: can_image("rx", pins=(1, 1)), lambda: can_image("tx", bitrate=250000),
                lambda: can_image("test"), lambda: assemble("CHECK 0,8"),
                lambda: assemble("SHL I"), lambda: assemble("CAPREG O")):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("invalid CAN configuration accepted")
    await rejected(link.write(2, 1))
    await rejected(link.write(3, 1))
    for word in (0x0300, 0x0301, 0x0341):
        await link.load(word.to_bytes(2, "little"))
        await link.start()
        assert (await link.wait())["cause"] == 4

    pair = HybridPair(link)
    args = (assemble("DELAY 128\nCAPREG I\nMOV I,O\nPUSH\nHALT"), 0, 0)
    await pair.load(args, args)
    await pair.start(args_a=b"\x12\x34", args_b=b"\x56\x78")
    await rejected(link.write(2, 255))
    await rejected(link.write(3, 255))
    a, b = await pair.wait()
    assert (a["rx"], a["trace"][0]["tag"]) == (b"\x12", 0x34)
    assert (b["rx"], b["trace"][0]["tag"]) == (b"\x56", 0x78)
    await pair.start()
    for report in await pair.wait():
        assert report["rx"] == b"\x00" and report["trace"][0]["tag"] == 0

    can = DynamicCAN(link)
    await can.load("rx")
    await link.write(11, 128)
    await link.write(12, 0)
    await expect_error(can.receive(), "timeout")
    assert not int(dut.uio_oe.value)
