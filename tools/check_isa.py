"""Assemble and exercise the ProtocolForge example programs. Python 3.10+, no packages.

Instruction-level design check only. Pin inputs are synchronized samples unless a
fixture explicitly models the two sampling clocks. No host link or physical timing.
"""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

if __package__:
    from .pfasm import CONDITIONS, FORMATS, ROWS, assemble, encode
    from .pf_profiles import profile
else:
    from pfasm import CONDITIONS, FORMATS, ROWS, assemble, encode
    from pf_profiles import profile

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
PROGRAMS = {path.stem: path.read_text(encoding="utf-8")
            for path in sorted(EXAMPLES.glob("*.pfasm"))}


def decode_table():
    """Check bit-template overlap, reserved fields and independent decode counts."""
    assert len(FORMATS) == len(ROWS) == 22, ROWS
    table = [None] * 65536
    for op, bits in FORMATS.items():
        assert len(bits) == 16, (op, bits)
        mask = int("".join("1" if b.isdigit() else "0" for b in bits), 2)
        value = int("".join("1" if b == "1" else "0" for b in bits), 2)
        for w in range(65536):
            if (w & mask) != value:
                continue
            if op == "JMP" and ((w >> 7) & 31) in (7, 29, 30, 31):
                continue
            if op == "CAP" and (w & 255) == 0:
                continue
            if op == "ARM" and not (w & 128) and (w & 120):
                continue
            assert table[w] is None, f"overlapping formats at {w:04X}"
            table[w] = op
    expected = dict(HALT=1, PULL=1, PUSH=1, IRQ=1, RET=1, SET=512, DIR=512,
                    OUT=16, IN=16, DELAY=4096, WAIT=32, JMP=28*128,
                    LDI=1024, LOOP=256, CMP=1024, CAP=255, CALL=128,
                    MOV=16, WATCH=256, ARM=16*17, WRITE=256, SAMPLE=1)
    assert Counter(w for w in table if w) == expected
    return table


DECODE = decode_table()


def bit(val, p):
    return (val >> p) & 1


class Engine:
    """One step per rising edge. No host accesses between start and stop."""
    def __init__(self, words, *, tx=(), allow=0, od=255, window=(1, 65535, 65535),
                 limit=65535, initial=255):
        lo, hi, end = window
        if not (1 <= lo <= hi <= end <= 65535 and 1 <= limit <= 65535
                and 1 <= len(words) <= 128 and len(tx) <= 8):
            raise ValueError("invalid run configuration")
        self.words, self.tx, self.rx = words, list(tx), []
        self.allow, self.od, self.window, self.limit = allow, od, window, limit
        self.prev, self.reg = initial, [0] * 4
        self.pc = self.t = self.p = self.d = self.watch = self.hold = self.failed = 0
        self.z = self.user = self.ovf = False
        self.link = self.stop = self.arm = None
        self.result, self.dt, self.sample, self.trace = "IDLE", 0, 0, []

    @property
    def oe(self):
        return 0 if self.stop else self.allow & self.d & ~(self.od & self.p)

    def finish(self, cause):
        self.stop = cause
        if self.result == "BUSY":
            self.result = "CANCEL"

    def condition(self, c, s):
        if c <= 6:
            return [True, self.z, not self.z, bool(self.tx), not self.tx,
                    len(self.rx) < 8, len(self.rx) == 8][c]
        if c < 24:
            return bit(s, c % 8) == int(c >= 16)
        return self.result == CONDITIONS[c]

    def observe(self, s, tag, watch):
        if tag or ((s ^ self.prev) & watch):
            if len(self.trace) == 8:
                self.ovf = True
            else:
                self.trace.append((self.t & 0xFFFFFF, s, tag))
        if self.result != "BUSY":
            return
        start, word = self.arm
        age = self.t - start
        if age == 0:
            return
        lo, hi, end = self.window
        pin = (word >> 8) & 7
        qualified = not bit(word, 7) or bit(s, (word >> 3) & 7) == bit(word, 6)
        if qualified and bit(s ^ self.prev, pin) and bit(s, pin) != bit(word, 11):
            self.result = "EARLY" if age < lo else "PASS" if age <= hi else "LATE"
        elif age == end:
            self.result = "MISS"
        else:
            return
        self.dt, self.sample = age, s

    def tick(self, s):
        assert self.stop is None
        if self.pc >= len(self.words):
            return self.finish("FETCH_OOB")
        w = self.words[self.pc]
        op = DECODE[w]
        pin, reg, v, k, addr = (w >> 8) & 7, (w >> 10) & 3, bit(w, 11), w & 255, w & 127
        nxt, tag, watch = self.pc + 1, 0, self.watch
        if self.hold:
            self.hold -= 1
            if self.hold:
                nxt = self.pc
        elif op is None:
            return self.finish("ILLEGAL")
        elif op == "HALT":
            self.observe(s, 0, watch)
            return self.finish("HALT")
        elif op == "PULL":
            if not self.tx:
                return self.finish("TX_EMPTY")
            self.reg[0] = self.tx.pop(0)
        elif op == "PUSH":
            if len(self.rx) == 8:
                return self.finish("RX_FULL")
            self.rx.append(self.reg[1])
            self.reg[1] = 0
        elif op == "IRQ":
            self.user = True
        elif op == "RET":
            if self.link is None:
                return self.finish("LINK_ERR")
            nxt, self.link = self.link, None
        elif op == "SET":
            self.p = (self.p & ~k) | (k if v else 0)
        elif op == "WRITE":
            self.p ^= (self.p ^ self.reg[0]) & k
        elif op == "SAMPLE":
            self.reg[1] = s
        elif op == "DIR":
            self.d = (self.d & ~k) | (k if v else 0)
        elif op == "OUT":
            out = self.reg[0]
            self.p = (self.p & ~(1 << pin)) | (bit(out, 0 if v else 7) << pin)
            self.reg[0] = out >> 1 if v else (out << 1) & 255
        elif op == "IN":
            i, b = self.reg[1], bit(s, pin)
            self.reg[1] = (i >> 1) | (b << 7) if v else (2*i + b) & 255
        elif op == "DELAY":
            self.hold = w & 4095
            if self.hold:
                nxt = self.pc
        elif op == "WAIT":
            p = (w >> 7) & 7
            a, b = bit(self.prev, p), bit(s, p)
            if [not b, b, b > a, b < a][reg]:
                self.failed = 0
            else:
                self.failed += 1
                if self.failed == self.limit:
                    return self.finish("WAIT_TIMEOUT")
                nxt = self.pc
        elif op == "JMP":
            if self.condition((w >> 7) & 31, s):
                nxt = addr
        elif op == "LDI":
            self.reg[reg] = k
        elif op == "LOOP":
            self.reg[2+v] = (self.reg[2+v] - 1) & 255
            if self.reg[2+v]:
                nxt = addr
        elif op == "CMP":
            self.z = self.reg[reg] == k
        elif op == "CAP":
            tag = k
        elif op == "CALL":
            if self.link is not None:
                return self.finish("LINK_ERR")
            self.link, nxt = nxt, addr
        elif op == "MOV":
            self.reg[reg] = self.reg[(w >> 8) & 3]
        elif op == "WATCH":
            self.watch = k
        elif op == "ARM":
            if self.result == "BUSY":
                return self.finish("ARM_BUSY")
            self.arm, self.result, self.dt, self.sample = (self.t, w), "BUSY", 0, 0
        else:
            raise AssertionError(op)
        self.observe(s, tag, watch)
        self.pc, self.prev, self.t = nxt, s, self.t + 1


def run(code, sample=lambda e: 255, *, max_clocks=100_001, **options):
    words = assemble(code) if isinstance(code, str) else code
    engine = Engine(words, **options)
    while engine.stop is None:
        if engine.t >= max_clocks:
            raise AssertionError(f"unexpected hang at word {engine.pc}")
        engine.tick(sample(engine))
    assert engine.oe == 0
    return engine


def check_contract():
    for mhz in (40, 60):
        assert assemble("DELAY_US 6,1\nDELAY 40", clock_mhz=mhz) == [0x5000+6*mhz-2, 0x5027]
        assert assemble("DELAY_US 8.68", clock_mhz=mhz) == [0x5000 + (347 if mhz == 40 else 521) - 1]
        for src in PROGRAMS.values():
            assert len(assemble(src, clock_mhz=mhz)) <= 128
    expected = [0x1803, 0x3800, 0x5000, 0x5FFF, 0x6880, 0x8808, 0x9007, 0xF8C8]
    assert assemble("SET 0x03,1\nOUT 0,LSB\nDELAY 1\nDELAY 4096\nWAIT 1,RISE\n"
                    "LDI X,8\nLOOP X,7\nARM 0,FALL,1,1") == expected
    # Known UART image used by the Tiny Tapeout board test.
    assert assemble(PROGRAMS["uart_tx"]) == [
        0x1801, 0x2801, 0x0001, 0x8808, 0x5157, 0x1001, 0x5159,
        0x3800, 0x5158, 0x9007, 0x1801, 0x5159, 0x0000,
    ]
    for bad in ("DELAY_US 1,40", "DELAY_US 103", "DELAY_US 3,-1", "DELAY_US 1,2,3",
                "DELAY 0", "DELAY 4097", "HALT\n"*129, "CAP 0", "WAIT 8,LOW",
                "JMP AL,1", "CALL missing", "a: HALT\na: HALT", "DIR 256,1",
                "ARM 0,FALL,3,2", "LDI X,256", "LOOP I,0", "JMP -,0"):
        try:
            assemble(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted {bad}")
    for bad in (0x0005, 0x1101, 0xB000, 0xF008, 0xFFFF):
        assert run([bad]).stop == "ILLEGAL"
    for code, cause in [
        ("PULL", "TX_EMPTY"), ("PUSH\n"*9, "RX_FULL"), ("RET", "LINK_ERR"),
        ("CALL 0", "LINK_ERR"), ("ARM 1,RISE\nARM 2,RISE", "ARM_BUSY"),
        ("WAIT 4,LOW", "WAIT_TIMEOUT"), ("DELAY 1\n"*128, "FETCH_OOB"),
    ]:
        e = run(code, limit=4)
        assert e.stop == cause, (code, e.stop)
    assert e.pc == 128
    assert run("WAIT 4,LOW\nHALT", lambda e: int(e.t < 3) << 4, limit=4).t == 4
    assert run("WAIT 4,LOW", limit=4).t == 3
    assert run("ARM 0,FALL\nHALT").result == "CANCEL"
    assert run("LDI X,31\nMOV I,X\nPUSH\nHALT").rx == [31]
    assert run("LDI Y,0\nLOOP Y,1\nHALT").t == 257
    assert run("DELAY 4096\nHALT").t == 4096
    assert run("WATCH 1\nCAP 9\nHALT", lambda e: int(e.t != 1)).trace == [(1, 0, 9), (2, 1, 0)]
    # Input pin 0 chatters during a long hold. First qualified rise on pin 1 wins.
    for watch in (0, 1):
        e = run(f"WATCH {watch}\nARM 1,RISE\nDELAY 30\nHALT",
                lambda e: (e.t & 1) | (int(e.t in (14, 23)) << 1), window=(13, 13, 25))
        assert (e.result, e.dt, e.t, e.ovf) == ("PASS", 13, 32, bool(watch))
        assert len(e.trace) == watch * 8
    # Independent bit-level truth table for every combination of drive inputs.
    for state in range(16):
        allow, od, direction, val = (bit(state, j) for j in range(4))
        e = Engine([0], allow=allow, od=od)
        e.p, e.d = val, direction
        assert e.oe == int(allow and direction and (not od or not val))
        assert not (e.oe and od and val)
        e.tick(0)
        assert e.oe == 0


def check_uart():
    tx = assemble(PROGRAMS["uart_tx"])
    rx = assemble(PROGRAMS["uart_rx"])
    for data in (0, 1, 0x55, 0xA6, 0xFE, 0xFF):
        bits = [0] + [bit(data, i) for i in range(8)] + [1]
        e = Engine(tx, allow=1, od=0, tx=[data])
        while not e.stop:
            t = e.t
            assert t <= 3818
            e.tick(255)
            assert e.oe == int(1 <= t < 3818)
            assert e.p == (1 if t < 348 or t >= 3818 else bits[(t-348)//347])
        assert (e.t, e.stop) == (3818, "HALT")
        for period in (341, 347, 353):
            def peer(e):
                n = (e.t - 10) // period
                return 2 * (bits[n] if 0 <= n < 10 else 1)
            e = run(rx, peer)
            assert (e.rx, e.user, e.stop) == ([data], False, "HALT")
    for duration in (30, 3500):
        e = run(rx, lambda e: 2 * int(not 10 <= e.t < 10 + duration))
        assert e.user and not e.rx and e.trace[-1][-1] == 0xE1


def check_spi():
    for mode in range(4):
        polarity, phase = divmod(mode, 2)
        for lsb in range(2):
            code = PROGRAMS[f"spi{phase}"]
            if polarity:
                code = re.sub(r"SET 0x01,([01])", lambda m: f"SET 0x01,{1-int(m[1])}", code)
            if lsb:
                code = code.replace("MSB", "LSB")
            e = Engine(assemble(code), allow=7, od=0, tx=[0xA6])
            first = 35 if phase == 0 else 25
            sample0 = first + 20 * phase
            edges, sent = [], []
            last = polarity
            while not e.stop:
                t = e.t
                assert t < 500
                # Peer sets the next data bit half a period before each sample.
                i = min(7, max(0, (t-2-sample0+20)//40))
                e.tick(bit(0x9B, i if lsb else 7-i) << 3)
                if e.oe:
                    assert e.oe == 7
                    if bit(e.p, 0) != last:
                        assert not bit(e.p, 2)
                        edges.append(t)
                        last = bit(e.p, 0)
                        if last == (polarity ^ 1 ^ phase):
                            sent.append(bit(e.p, 1))
            assert edges == [first + i*20 for i in range(16)], (mode, edges)
            assert sent == [bit(0xA6, i if lsb else 7-i) for i in range(8)]
            assert e.stop == "HALT" and e.rx == [0x9B]


def profile_words(config):
    data = config["image"]
    return [lo | (hi << 8) for lo, hi in zip(data[::2], data[1::2])]


def check_profiles():
    for invalid in (0, 9, -1, True, 2.5, "2", None):
        try:
            profile("UART", direction="rx", rx_count=invalid)
        except ValueError:
            pass
        else:
            raise AssertionError(f"accepted UART rx_count={invalid!r}")
    try:
        profile("UART", direction="tx", rx_count=2)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted rx_count on UART TX")
    for mhz in (40, 60):
        clock = mhz * 1_000_000
        for name, example in (("JTAG", "jtag_idcode"), ("PS/2", "ps2_rx"),
                              ("1-Wire", "onewire_rom"), ("RETRY", "retry"), ("PULSE", "pulse")):
            assert profile_words(profile(name, clock_mhz=mhz)) == assemble(PROGRAMS[example], clock_mhz=mhz)
        # A slow UART bit spans more than one DELAY word. Start after a long
        # idle, using an explicit simulation bound separate from WAIT_LIMIT.
        period = (clock + 4800)//9600
        idle = 3000*mhz
        frame = [0] + [bit(0x96, i) for i in range(8)] + [1]
        config = profile("UART", clock_mhz=mhz, baudrate=9600, direction="rx", pins=(7,))

        def peer(e):
            n = (e.t - idle)//period
            return (frame[n] if 0 <= n < 10 else 1) << 7

        e = run(profile_words(config), peer, max_clocks=idle+10*period)
        assert e.stop == "HALT" and e.rx == [0x96] and not e.user
        # At minimum bit time the loop must re-arm before a consecutive start.
        for count in range(1, 9):
            payload = bytes([0x00, 0xff, 0xaa, 0x55, 0x80, 0x01, 0xf0, 0x69])[:count]
            config = profile("UART", clock_mhz=mhz, baudrate=clock//16,
                             direction="rx", pins=(7,), rx_count=count)
            bits = [1] * 3
            for value in payload:
                bits.extend([0] + [bit(value, i) for i in range(8)] + [1])
            e = run(profile_words(config), lambda e: bits[e.t//16] << 7,
                    max_clocks=len(bits)*16)
            assert e.stop == "HALT" and bytes(e.rx) == payload and not e.user
        for half in (10, mhz//2):
            for mode in range(4):
                for lsb in (False, True):
                    config = profile("SPI", clock_mhz=mhz, frequency=clock//(2*half),
                                     mode=mode, lsb_first=lsb)
                    for n in range(1, 9):
                        tx = b"\x96\x01\x3c\x00\x80\xa5\xff\x72"[:n]
                        e = Engine(profile_words(config), allow=config["allow"], od=config["od"], tx=tx)
                        idle, phase = divmod(mode, 2)
                        start = None
                        sent = []
                        # Loop MOSI back into MISO and check CS and every SCK level.
                        while not e.stop:
                            t = e.t
                            assert t < (16*n+4)*half
                            e.tick(bit(e.p, 1) << 3)
                            if not e.oe:
                                assert start is None or t-start == (16*n+2)*half
                                continue
                            assert e.oe == 7
                            if start is None:
                                if bit(e.p, 2):
                                    assert bit(e.p, 0) == idle
                                    continue
                                start = t
                            delta = t-start
                            assert bit(e.p, 2) == int(delta >= (16*n+1)*half)
                            edges = min(delta//half, 16*n)
                            assert bit(e.p, 0) == (idle ^ (edges & 1))
                            if 0 < delta <= 16*n*half and delta % (2*half) == (1-phase)*half:
                                sent.append(bit(e.p, 1))
                        assert sent == [bit(b, i if lsb else 7-i) for b in tx for i in range(8)]
                        assert e.stop == "HALT" and bytes(e.rx) == tx and not e.tx


class RegisterPeer:
    """Resolve SDA/SCL and check controller drive on every SCL rise, including ACKs."""
    def __init__(self, address, register, *, write=b"", reply=b"", nack=None, stretch=0):
        assert bool(write) != bool(reply)
        # Each segment is (controller bits, target bits), with 1 meaning release.
        # The last rising edge sets up either repeated START or STOP.
        self.segments = []
        self.prev = 3
        self.segment = -1
        self.index = 0
        self.done = False
        self.stretch = stretch
        prefix = bytes((address << 1, register)) + write
        if nack is not None and nack < len(prefix):
            prefix = prefix[:nack+1]
            reply = b""
        ctrl = "".join(f"{v:08b}1" for v in prefix)
        peer = "".join("11111111" + str(int(nack == i)) for i in range(len(prefix)))
        self.segments.append((ctrl + str(int(bool(reply))), peer + "1"))
        if reply:
            ctrl, peer = f"{address:07b}11", "11111111" + str(int(nack == 2))
            if nack is None:
                for i, value in enumerate(reply):
                    ctrl += "11111111" + str(int(i == len(reply)-1))
                    peer += f"{value:08b}1"
            self.segments.append((ctrl + "0", peer + "1"))

    def sample(self, oe):
        assert not oe & ~3
        scl = not (oe & 2)
        # Stretch the last byte's ninth clock, after the controller releases SCL.
        if self.segment == len(self.segments)-1 and not self.done:
            if scl and not self.prev & 2 and self.index == len(self.segments[-1][0])-2 and self.stretch:
                self.stretch -= 1
                scl = False
        sda = int(not (oe & 1))
        if self.segment >= 0 and not self.done:
            ctrl, peer = self.segments[self.segment]
            # The target changes data on falling edges and holds through SCL high.
            pos = self.index - int(bool(self.prev & 2) and scl)
            if 0 <= pos < len(peer):
                sda &= int(peer[pos])
            if not self.prev & 2 and scl:
                assert self.index < len(ctrl), "extra SCL pulse"
                assert int(not (oe & 1)) == int(ctrl[self.index]), (self.segment, self.index)
                self.index += 1
        bus = (int(scl) << 1) | sda
        if (self.prev, bus) == (3, 2):
            if self.segment >= 0:
                assert self.index == len(ctrl), "early repeated START"
            self.segment += 1
            assert self.segment < len(self.segments), "unexpected START"
            self.index = 0
        elif (self.prev, bus) == (2, 3):
            assert self.segment == len(self.segments)-1 and self.index == len(ctrl), "early STOP"
            assert not self.stretch
            self.done = True
        self.prev = bus
        return bus


def check_i2c_controller():
    data = bytes.fromhex("00ff8055aa01fe69")
    for mhz in (40, 60):
        for frequency in (100_000, 400_000):
            words = profile_words(profile("I2C", clock_mhz=mhz, frequency=frequency, register_io=True))
            # The old three-byte TX request must remain a read with a new compiler.
            legacy = profile_words(profile("I2C", clock_mhz=mhz, frequency=frequency))
            peer = RegisterPeer(0x29, 0x8a, reply=b"\xe5")
            old = run(legacy, lambda e: peer.sample(e.oe), tx=[0x52, 0x8a, 0x53], allow=3, od=3)
            assert peer.done and old.rx == [0xe5] and old.stop == "HALT" and not old.user
            for count in range(1, 9):
                for read in (True, False):
                    if not read and count > 6:
                        continue
                    payload = data[:count]
                    if read:
                        tx = [0, count, 0x52, 0x8a, 0x53]
                        peer = RegisterPeer(0x29, 0x8a, reply=payload, stretch=18*mhz)
                    else:
                        tx = [0x52, 0x8a, *payload]
                        peer = RegisterPeer(0x29, 0x8a, write=payload, stretch=18*mhz)
                    pipe = [3, 3]

                    def sample(e):
                        pipe.append(peer.sample(e.oe))
                        return pipe.pop(0)

                    e = run(words, sample, tx=tx, allow=3, od=3)
                    assert peer.done and e.stop == "HALT" and not e.user and not e.tx
                    assert bytes(e.rx) == (payload if read else b"")
    print("PASS: I2C 1-8 byte reads and 1-6 byte writes with stretching at both rates and clocks")


def check_i2c_target(sweep):
    """Connect two engines with independent programs and two input sampling clocks."""
    cases = 0
    request = [0xa6, 0, 0xa7]
    for mhz in (40, 60):
        config = profile("I2C_TARGET", clock_mhz=mhz)
        target = profile_words(config)
        assert target == assemble(PROGRAMS["i2c_target"], clock_mhz=mhz)
        replies = range(256) if sweep else (0, 0x80, 0xe5, 0xff)
        for frequency in (100_000, 400_000):
            ctrl = profile_words(profile("I2C", clock_mhz=mhz, frequency=frequency, register_io=True))
            tests = [(0, hold, data) for hold in (0, 18) for data in replies]
            tests += [(p, 0, 0xe5) for p in (1, 2, 3, 4)] + [(0, 1, 0), (0, 255, 0xff)]
            for policy, hold, reply in tests:
                a = Engine(ctrl, tx=[0, 1, *request], allow=3, od=3)
                b = Engine(target, tx=[policy, hold, reply], allow=config["allow"],
                           od=config["od"], window=config["window"])
                pipe = [255, 255]
                driven = 0
                for _ in range(50000):
                    assert not (a.oe & a.p or b.oe & b.p)
                    driven += bit(b.oe, 1)
                    pipe.append(255 & ~(a.oe | b.oe))
                    pins = pipe.pop(0)
                    if not a.stop:
                        a.tick(pins)
                    if not b.stop:
                        b.tick(pins)
                    if a.stop and b.stop:
                        break
                assert a.stop == b.stop == "HALT" and not a.oe and not b.oe
                assert a.user == bool(policy) and not b.user and not b.ovf
                assert a.rx == ([] if policy else [reply]), (frequency, hold, reply, a.rx)
                assert b.rx == request[:{0: 3, 1: 1, 2: 2, 3: 3, 4: 1}[policy]]
                assert b.result == ("MISS" if policy == 4 else "IDLE")
                assert driven == hold * mhz
                if hold:
                    assert b.trace[1][0] - b.trace[0][0] == driven
                cases += 1
    print(f"PASS: {cases} I2C target cases, NACK stages, retry expiry and exact SCL holds")


def check_read(stretch=0, nack=False, stuck=False, vectors=None):
    """Resolve an open-drain bus. A small external peer responds by wire position."""
    e = Engine(assemble(PROGRAMS["i2c_read"]), allow=3, od=3, limit=2000)
    bus = 1 if stuck else 3
    pipe, peer_low = [bus, bus], False
    parts, stop_count, remaining = [], 0, stretch
    while not e.stop:
        assert e.t < 50000
        # The pad value preceding this edge arrives at the core two clocks later.
        pipe.append(bus)
        e.tick(pipe.pop(0))
        assert not (e.oe & e.p)
        before = bus
        held = stuck
        # Stretch a low phase when the controller would otherwise release SCL.
        if (len(parts) == 1 and len(parts[0]) == 5 and not (before & 2)
                and not (e.oe & 2) and remaining):
            remaining -= 1
            held = True
        bus = 3 & ~(e.oe | int(peer_low) | (int(held) << 1))
        if (before, bus) == (3, 2):
            parts.append([])
        if (before, bus) == (2, 3):
            stop_count += 1
        if parts and (before & 2) and not (bus & 2):
            bits = parts[-1]
            n = len(bits)
            peer_low = not nack and (n == 8 or (len(parts) == 1 and n == 17))
            if len(parts) == 2 and 9 <= n < 17:
                peer_low = not bit(0xE5, 16-n)
            bus = (bus & 2) | int(not (e.oe & 1 or peer_low))
        if parts and not (before & 2) and (bus & 2):
            parts[-1].append(str(bus & 1))
        if vectors is not None:
            vectors.append(f"{e.oe:02b}{bus:02b}")
    if stuck:
        assert e.stop == "WAIT_TIMEOUT" and not e.rx and e.pc == 2
    else:
        assert (e.stop, stop_count, bus) == ("HALT", 1, 3)
        # Each segment includes one last SCL rise for constructing START or STOP.
        observed = ["".join(bits) for bits in parts]
        if nack:
            assert observed == ["10100110" + "1" + "0"], observed
            assert not e.rx and e.user and e.trace[0][2] == 0xE0
        else:
            assert observed == ["10100110" + "0" + "00000000" + "0" + "1",
                                "10100111" + "0" + "11100101" + "1" + "0"], observed
            assert not e.user and e.rx == [0xE5] and not remaining
    return e.t


def check_sensor_model(model):
    """Independently replay the controller's OE waveform into a user-supplied peer."""
    model = model.resolve(strict=True)
    with TemporaryDirectory() as tmp:
        for nack in (False, True):
            vectors = []
            check_read(nack=nack, vectors=vectors)
            Path(tmp, "vectors.mem").write_text("\n".join(vectors)+"\n", encoding="ascii")
            bench = f"""
`timescale 1ns/1ps
module replay;
  tri1 sda, scl;
  wire drdy;
  reg [1:0] oe = 0;
  reg [3:0] vectors [0:{len(vectors)-1}];
  integer i;
  assign sda = oe[0] ? 1'b0 : 1'bz;
  assign scl = oe[1] ? 1'b0 : 1'bz;
  adxl345_i2c_model peer(.sda(sda), .scl(scl), .drdy(drdy));
  initial begin
    $readmemb("vectors.mem", vectors);
    #10;
    peer.nack_address = {int(nack)};
    for (i=0; i<{len(vectors)}; i=i+1) begin
      oe = vectors[i][3:2];
      #1;
      if ({{scl, sda}} !== vectors[i][1:0]) $fatal(1, "Wire mismatch at cycle %d", i);
      #24;
    end
    if (peer.protocol_error || peer.starts != {1 if nack else 2} || peer.stops != 1)
      $fatal(1, "Unexpected bus framing");
    $display("PASS: external ADXL345 peer, nack={int(nack)}, {len(vectors)} wire samples");
    $finish;
  end
endmodule
"""
            Path(tmp, "replay.sv").write_text(bench, encoding="ascii")
            subprocess.run(["iverilog", "-g2012", "-s", "replay", "-o", "peer.vvp",
                            str(model), "replay.sv"], cwd=tmp, check=True, timeout=30)
            subprocess.run(["vvp", "peer.vvp"], cwd=tmp, check=True, timeout=30)


def address_probe(events, start, address, data_offset=0):
    # Inputs at the synchronized-sample boundary. Both wires idle high.
    events[start] = 2
    fall = start + 200
    for i in range(8):
        data = bit(address, 7-i)
        if data_offset:
            events[fall] = events[fall-200] & 1
        events[fall+data_offset] = data
        events[fall+200] = data | 2
        fall += 400
    if data_offset:
        events[fall] = address & 1
    events[fall+data_offset] = 1      # release SDA for ACK
    events[fall+200] = 3
    events[fall+400] = 1
    events[fall+450] = 0
    events[fall+600] = 2
    events[fall+800] = 3              # STOP
    return fall+200, fall+800


def check_retry(words, age, result, address=0xA6, glitch=False):
    events = {}
    ack1, stop = address_probe(events, 20, 0xA6)
    origin = stop + 1
    if glitch:
        events.update({origin+20: 1, origin+30: 0, origin+40: 1, origin+50: 3})
    ack2 = None
    if age is not None:
        ack2, _ = address_probe(events, origin + age, address)
    e = Engine(words, allow=5, od=3, window=(200, 800, 1200))
    marker, drives, peer = [], [], 3
    # Continue externally after a HALT, so missing ACKs are visible at the peer.
    for t in range(max(origin + 1300, (ack2 or 0) + 500)):
        peer = events.get(t, peer)
        if not e.stop:
            e.tick(peer & ~e.oe)
        if e.oe & e.p & 4:
            marker.append(t)
        assert not (e.oe & 2 or e.oe & e.p & 1)
        if e.oe & 1:
            drives.append(t)
    accept = result == "PASS" and address == 0xA6
    assert ack1 not in drives and (ack2 in drives) == accept
    assert bool(drives) == accept
    if accept:
        assert all(ack2-200 < t <= ack2+201 for t in drives)
        assert all(t in drives for t in range(ack2, ack2+200))
    assert marker == list(range(origin+1, origin+241))
    assert e.stop == "HALT" and e.arm[0] == origin
    assert (e.result, e.dt) == (result, 1200 if result == "MISS" else age)
    assert e.user != accept and e.rx == [0xA6] * (1 + accept)
    assert [tag for _, _, tag in e.trace] == [0x11, 0x13 if accept else 0xE2]


def check_pulses():
    for width in (2, 19, 20, 21, 29, 30, 31, 61, 62):
        e = run(PROGRAMS["pulse"], lambda e: int(10 <= e.t < 10+width) << 4,
                initial=0, window=(19, 29, 60))
        assert e.stop == "HALT" and e.rx == [int(20 <= width <= 30)]
        assert e.trace[:2] == [(10, 16, 0), (10 + width, 0, 0)]
        assert (e.trace[-1][-1] == 0x31) == (20 <= width <= 30)


def main():
    if not __debug__:
        raise SystemExit("Run without -O to enable checks.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adxl-model", type=Path, help="optional adxl345_i2c_model.sv for Icarus replay")
    parser.add_argument("--sweep", action="store_true", help="exercise every retry age and I2C reply byte")
    args = parser.parse_args()
    check_contract()
    reserved = DECODE.count(None)
    print(f"PASS: {65536-reserved:,} legal words, {reserved:,} reserved, no overlaps")
    for name, src in PROGRAMS.items():
        n = len(assemble(src))
        print(f"  {name:10} {n:3}/128 words  {n*2:3} bytes")
    check_uart()
    check_spi()
    print("PASS: UART TX/RX, framing errors, SPI modes 0-3 in both bit orders")
    check_profiles()
    print("PASS: profiles at 40/60 MHz, 9600 baud RX, 1-8 UART frames and 256 SPI timing cases")
    normal, stretched = check_read(), check_read(stretch=720)
    assert stretched - normal == 720
    check_read(nack=True)
    check_read(stuck=True)
    print(f"PASS: I2C read ID, HALT at T={normal}, stretch +720, NACK, stuck SCL")
    check_i2c_controller()
    check_i2c_target(args.sweep)
    words = assemble(PROGRAMS["retry"])
    digest = sha256(b"".join(w.to_bytes(2, "little") for w in words)).hexdigest()
    print("Retry binary SHA-256:", digest)
    for age, classification in [(199, "EARLY"), (200, "PASS"), (201, "PASS"),
                                (799, "PASS"), (800, "PASS"), (801, "LATE"),
                                (1199, "LATE"), (1200, "LATE"), (1201, "MISS"),
                                (None, "MISS")]:
        check_retry(words, age, classification)
    check_retry(words, 200, "PASS", address=0xA8)
    check_retry(words, 200, "PASS", glitch=True)
    print("PASS: 12 retry cases, same image, 240-clock marker, ACK policy checked on pins")
    if args.sweep:
        totals = Counter()
        for age in range(1, 1202):
            expected = ("EARLY" if age < 200 else "PASS" if age <= 800
                        else "LATE" if age <= 1200 else "MISS")
            check_retry(words, age, expected)
            totals[expected] += 1
        assert totals == {"EARLY": 199, "PASS": 601, "LATE": 400, "MISS": 1}
        print("PASS: exhaustive digital retry sweep at ages 1..1201", dict(totals))
    check_pulses()
    print("PASS: pulse classifier, trace overflow, branch, fault and timing checks")
    if args.adxl_model:
        check_sensor_model(args.adxl_model)


if __name__ == "__main__":
    main()
