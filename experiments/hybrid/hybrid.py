"""Assembler and host loader for the isolated mixed-width prototype."""
import pfasm
from pair import Pair


def number(arg, low=0, high=255):
    n = int(arg, 0)
    if not low <= n <= high:
        raise ValueError(f"{arg} outside {low}..{high}")
    return n


def assemble(source, clock_mhz=40):
    """Labels and branch operands use 16-bit word offsets. Tick operands start at 1."""
    labels, lines, starts = {}, [], set()
    size = 0
    for raw in source.splitlines():
        line = raw.split("#")[0].strip()
        if ":" in line:
            label, line = (s.strip() for s in line.split(":", 1))
            if (not label or label[0] not in pfasm.LABEL_HEAD or label in labels or
                    any(c not in pfasm.LABEL_CHARS for c in label)):
                raise ValueError(f"invalid or duplicate label {label}")
            labels[label] = size
        if line:
            op, *tail = line.split(None, 1)
            args = [a.strip() for a in tail[0].split(",")] if tail else []
            starts.add(size)
            lines.append((op, args, line))
            size += {"DRIVE": 2, "PULSE_IN": 4, "JMPF": 2}.get(op, 1)
    if not 1 <= size <= 256:
        raise ValueError("expected 1..256 words")
    words = []
    for op, args, line in lines:
        if op in ("JMP", "CALL", "LOOP", "JMPF"):
            if not args:
                raise ValueError("missing target")
            name = args[-1]
            target = labels[name] if name in labels else number(name)
            if target not in starts:
                raise ValueError(f"target {name} is not an instruction boundary")
        if op in ("SHL", "CAPREG"):
            if args != (["O"] if op == "SHL" else ["I"]):
                raise ValueError(f"invalid register for {op}")
            words.append(0x0300 if op == "SHL" else 0x0301)
        elif op == "CHECK":
            tx, rx = args
            words.append(0x0340 | number(tx, 0, 7) << 3 | number(rx, 0, 7))
        elif op == "STUFFINIT":
            mode, = args
            words.append(0x0200 | ("CAN", "USB").index(mode))
        elif op in ("STUFFDUE", "STUFFEND"):
            if args:
                raise ValueError(f"unexpected operands: {args}")
            words.append(0x0202 if op == "STUFFDUE" else 0x0203)
        elif op in ("STUFFOUT", "STUFFIN"):
            pin, = args
            words.append((0x0210 if op == "STUFFOUT" else 0x0218) | number(pin, 0, 7))
        elif op == "CRCINIT":
            mode, = args
            words.append(0x0100 | ("CAN", "USB5", "USB16").index(mode))
        elif op == "CRCREAD":
            part, = args
            words.append(0x0104 | ("LO", "HI").index(part))
        elif op == "CRCBYTE":
            reg, = args
            words.append(0x0106 | ("O", "I").index(reg))
        elif op == "CRCBIT":
            reg, bit = args
            words.append(0x0110 | ("O", "I").index(reg) << 3 | number(bit, 0, 7))
        elif op == "DRIVE":
            mask, value, ticks = args
            words.extend([0x1100 | number(mask), number(value) | (number(ticks, 1, 256)-1) << 8])
        elif op == "PULSE_IN":
            mask, first, second, a, b, pin, sample = args
            a, b = number(a, 1, 256), number(b, 1, 256)
            words.extend([0x1200 | number(mask), number(first) | number(second) << 8,
                          (a-1) | (b-1) << 8, number(pin, 0, 7) << 9 | (number(sample, 1, a+b)-1)])
        elif op == "JMPF":
            cond, _ = args
            if cond == "-":
                raise ValueError("reserved condition")
            words.extend([0x1300 | pfasm.CONDITIONS.index(cond), target])
        elif op == "CALL":
            if len(args) != 1:
                raise ValueError("CALL requires one target")
            words.append(0xc000 | target)
        elif op == "LOOP":
            counter, _ = args
            words.append(0x9000 | ("X", "Y").index(counter) << 11 | target)
        elif op == "DELAY_US":
            words.extend(pfasm.assemble(line, clock_mhz=clock_mhz))
        else:
            words.append(pfasm.encode(op, args, labels, size))
    return words


class HybridPair(Pair):
    async def load(self, a, b):
        """Each argument is a tuple of (word list, allow mask, open-drain mask)."""
        for words, allow, od in (a, b):
            if not 1 <= len(words) <= 256 or any(not 0 <= w <= 65535 for w in words):
                raise ValueError("expected 1..256 unsigned 16-bit words")
            if not 0 <= allow <= 255 or not 0 <= od <= 255:
                raise ValueError("invalid drive mask")
        if a[1] & b[1]:
            raise ValueError("overlapping drive masks")
        self.loaded = False
        h = self.link
        await h.write(1, 1)
        await h.write(1, 9)
        for index, (words, allow, od) in enumerate((a, b)):
            await self.bank(index)
            for w in words:
                await h.write(6, w & 255)
                await h.write(7, w >> 8)
            length = await h.read(5) | ((await h.read(13) & 1) << 8)
            if length != len(words):
                raise OSError("length mismatch")
            for addr, w in enumerate(words):
                await h.write(8, addr)
                if await h.read(6) | (await h.read(7) << 8) != w:
                    raise OSError(f"readback mismatch in bank {index} at {addr}")
            await h.write(10, od)
            await h.write(9, allow)
        await self.bank(0)
        self.loaded = True

    async def start(self, tx_a=b"", tx_b=b"", *, args_a=b"", args_b=b""):
        if not self.loaded or await self.link.read(1) & 0xfe != 0xe2:
            raise RuntimeError("load a stopped hybrid pair first")
        if any(not isinstance(tx, (bytes, bytearray)) or len(tx) > 8 for tx in (tx_a, tx_b)):
            raise ValueError("expected at most eight TX bytes per bank")
        if any(not isinstance(v, (bytes, bytearray)) or len(v) > 2 for v in (args_a, args_b)):
            raise ValueError("expected at most two argument bytes per bank")
        await self.link.write(1, 4)
        for index, tx, args in ((1, tx_b, args_b), (0, tx_a, args_a)):
            await self.bank(index)
            for addr, value in enumerate(args, 2):
                await self.link.write(addr, value)
            for value in tx:
                await self.link.write(13, value)
        await self.link.start()

    async def wait(self, polls=40000):
        reports = await super().wait(polls)
        for index, report in enumerate(reports):
            await self.bank(index)
            report["pc"] |= (await self.link.read(13) & 2) << 7
        await self.bank(0)
        return reports
