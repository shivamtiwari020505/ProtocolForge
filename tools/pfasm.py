"""Small ProtocolForge assembler shared by the desktop tools and board driver."""

# Instruction templates from bit 15 to bit 0. Letters mark operand fields.
ROWS = (
    ("HALT", "0000 0000 0000 0000"),
    ("PULL", "0000 0000 0000 0001"),
    ("PUSH", "0000 0000 0000 0010"),
    ("IRQ", "0000 0000 0000 0011"),
    ("RET", "0000 0000 0000 0100"),
    ("SET", "0001 v000 mmmmmmmm"),
    ("WRITE", "0001 0100 mmmmmmmm"),
    ("DIR", "0010 v000 mmmmmmmm"),
    ("OUT", "0011 bppp 00000000"),
    ("IN", "0100 bppp 00000000"),
    ("SAMPLE", "0100 0000 00000001"),
    ("DELAY", "0101 dddddddddddd"),
    ("WAIT", "0110 ssppp 0000000"),
    ("JMP", "0111 ccccc aaaaaaa"),
    ("LDI", "1000 rr00 kkkkkkkk"),
    ("LOOP", "1001 y0000 aaaaaaa"),
    ("CMP", "1010 rr00 kkkkkkkk"),
    ("CAP", "1011 0000 kkkkkkkk"),
    ("CALL", "1100 00000 aaaaaaa"),
    ("MOV", "1101 rrss 00000000"),
    ("WATCH", "1110 0000 mmmmmmmm"),
    ("ARM", "1111 fppp egqqq 000"),
)
FORMATS = {op: bits.replace(" ", "") for op, bits in ROWS}
LABEL_HEAD = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_"
LABEL_CHARS = LABEL_HEAD + "0123456789"
CONDITIONS = ("AL EQ NE TXDATA TXEMPTY RXSPACE RXFULL - " +
              " ".join(f"{v}{p}" for v in ("LO", "HI") for p in range(8)) +
              " BUSY PASS EARLY LATE MISS").split()


def remap_mask(mask, pins):
    if not 0 <= mask <= 255:
        raise ValueError("invalid pin mask")
    return sum(1 << pins[p] for p in range(8) if mask & (1 << p))


def encode(op, args, labels, size, pins=None):
    """Fill bit fields from the normative table. Reject truncation."""
    def target(arg):
        a = labels[arg] if arg in labels else int(arg, 0)
        if not 0 <= a < size:
            raise ValueError(f"target outside image: {arg}")
        return a

    def reg(arg):
        return ["O", "I", "X", "Y"].index(arg)

    def num(arg):
        return int(arg, 0)

    f = {}
    if op in ("HALT", "PULL", "PUSH", "IRQ", "RET", "SAMPLE"):
        if args:
            raise ValueError(f"unexpected operands: {args}")
    elif op in ("SET", "DIR"):
        mask, bit = args
        f.update(m=num(mask), v=num(bit))
    elif op in ("IN", "OUT"):
        pin, order = args
        f.update(p=num(pin), b=["MSB", "LSB"].index(order))
    elif op in ("DELAY", "WATCH", "WRITE", "CAP", "CALL"):
        (a,) = args
        if op == "DELAY":
            f["d"] = num(a) - 1
        elif op in ("WATCH", "WRITE"):
            f["m"] = num(a)
        elif op == "CAP":
            f["k"] = num(a)
            if not f["k"]:
                raise ValueError("zero CAP tag")
        else:
            f["a"] = target(a)
    elif op == "WAIT":
        pin, sense = args
        f.update(p=num(pin), s=["LOW", "HIGH", "RISE", "FALL"].index(sense))
    elif op == "JMP":
        cond, dest = args
        if cond == "-":
            raise ValueError("reserved condition")
        f.update(c=CONDITIONS.index(cond), a=target(dest))
    elif op in ("LDI", "CMP", "LOOP", "MOV"):
        dst, src = args
        if op == "LOOP":
            f.update(y=["X", "Y"].index(dst), a=target(src))
        elif op == "MOV":
            f.update(r=reg(dst), s=reg(src))
        else:
            f.update(r=reg(dst), k=num(src))
    elif op == "ARM":
        pin, edge, *qual = args
        q, g = map(num, qual) if qual else (0, 0)
        f.update(p=num(pin), f=["RISE", "FALL"].index(edge), e=int(bool(qual)), q=q, g=g)
    else:
        raise ValueError(f"unknown opcode {op}")

    if pins is not None:
        if "m" in f:
            f["m"] = remap_mask(f["m"], pins)
        if "p" in f:
            f["p"] = pins[f["p"]]
        if f.get("e"):
            f["q"] = pins[f["q"]]
        if op == "JMP" and 8 <= f["c"] < 24:
            f["c"] = (f["c"] & ~7) | pins[f["c"] & 7]

    bits = FORMATS[op]
    for key, value in f.items():
        width = bits.count(key)
        if not width or not 0 <= value < 1 << width:
            raise ValueError(f"{op} field {key} out of range: {value}")
        bits = bits.replace(key * width, bin((1 << width) | value)[3:])
    return int(bits, 2)


def assemble(src, *, clock_mhz=40, pins=None):
    """DELAY_US emits one DELAY. Numeric DELAY operands always count clocks."""
    if type(clock_mhz) is not int or clock_mhz <= 0:
        raise ValueError("clock_mhz must be a positive integer")
    labels, lines = {}, []
    for line in src.split("\n"):
        line = line.split("#")[0].strip()
        if ":" in line:
            label, line = (s.strip() for s in line.split(":", 1))
            if (not label or label[0] not in LABEL_HEAD or
                    any(ch not in LABEL_CHARS for ch in label) or label in labels):
                raise ValueError(f"bad or duplicate label {label}")
            labels[label] = len(lines)
        if line:
            lines.append(line)
    if not 1 <= len(lines) <= 128:
        raise ValueError("image must contain 1 to 128 words")
    result = []
    for line in lines:
        op, *rest = line.split(None, 1)
        args = [a.strip() for a in rest[0].split(",")] if rest else []
        if op == "DELAY_US":
            if len(args) not in (1, 2):
                raise ValueError("expected DELAY_US microseconds[,overhead_clocks]")
            overhead = int(args[1], 0) if len(args) == 2 else 0
            parts = args[0].split(".")
            if len(parts) > 2 or not all(p.isdigit() for p in parts):
                raise ValueError("DELAY_US expects a decimal duration in microseconds")
            # Use integer arithmetic on both CPython and MicroPython.
            scale = 10**len(parts[1]) if len(parts) == 2 else 1
            cycles = (int("".join(parts))*clock_mhz + scale//2)//scale - overhead
            if overhead < 0 or not 1 <= cycles <= 4096:
                raise ValueError(f"{line} must yield 1..4096 clocks with nonnegative overhead")
            op, args = "DELAY", [str(cycles)]
        result.append(encode(op, args, labels, len(lines), pins))
    return result
