"""Compile a single runtime profile without importing the desktop simulator."""

if "." in __name__:
    from .pfasm import assemble, remap_mask
else:
    from pfasm import assemble, remap_mask


def _example(name):
    # On the board copy tools/ and examples/ as siblings, or install the
    # three driver modules at the root with examples/ alongside them.
    path = __file__.replace("\\", "/")
    parent = path.rsplit("/", 1)[0] if "/" in path else "."
    if parent == "tools" or parent.endswith("/tools"):
        parent += "/.."
    with open(parent + "/examples/" + name + ".pfasm") as f:
        return f.read()


def _spi(clock, frequency=1_000_000, mode=0, lsb_first=False):
    if type(mode) is not int or not 0 <= mode <= 3 or type(lsb_first) is not bool:
        raise ValueError("SPI needs mode 0..3 and a boolean lsb_first")
    if type(frequency) is not int or not 0 < frequency <= clock//20:
        raise ValueError("SPI needs at least 10 clocks per half-period")
    half = (clock + 2*frequency - 1)//(2*frequency)
    if half > 4096:
        raise ValueError("SPI half-period exceeds 4096 clocks")
    idle, phase = divmod(mode, 2)
    order = "LSB" if lsb_first else "MSB"
    # LOOP + the continuation branch take exactly as long as PUSH, checking
    # TXEMPTY and reloading the next byte. SCK stays regular across bytes.
    if phase == 0:
        bit = f"""DELAY 6
bit: OUT 1,{order}
DELAY {half-8}
SET 1,{1-idle}
DELAY 1
IN 3,{order}
DELAY {half-3}
SET 1,{idle}"""
        finish = half-4
    else:
        bit = f"""DELAY 8
bit: DELAY {half-9}
SET 1,{1-idle}
OUT 1,{order}
DELAY {half-2}
SET 1,{idle}
DELAY 1
IN 3,{order}"""
        finish = half-6
    program = f"""SET 1,{idle}
SET 4,1
DIR 7,1
PULL
LDI X,8
SET 4,0
{bit}
LOOP X,more
PUSH
JMP TXEMPTY,done
PULL
LDI X,8
JMP AL,bit
more: DELAY 4
JMP AL,bit
done: DELAY {finish}
SET 4,1
DELAY {half-1}
HALT"""
    return program, clock//(2*half), mode, lsb_first


def _delay(ticks):
    # Low baud rates can require several 12-bit DELAY operands.
    return "\n".join("DELAY %d" % min(4096, left) for left in range(ticks, 0, -4096))


def _uart(clock, baudrate=115200, direction="tx", rx_count=1):
    if direction not in ("tx", "rx"):
        raise ValueError("UART direction must be tx or rx")
    if type(baudrate) is not int or not 1200 <= baudrate <= clock//16:
        raise ValueError("UART requires at least 1200 baud and 16 clocks per bit")
    period = (clock + baudrate//2)//baudrate
    if abs(clock - period*baudrate)*100 > 2*period*baudrate:
        raise ValueError("UART rounding error exceeds 2 percent")
    if direction == "rx":
        if type(rx_count) is not int or not 1 <= rx_count <= 8:
            raise ValueError("UART rx_count must be an integer from 1 to 8")
        # Qualify the first low with idle high, even when armed mid-low.
        # A valid stop bit qualifies the next start. X counts bits, Y frames.
        # Keep the original single-byte image and its timing.
        setup = f"LDI Y,{rx_count}" if rx_count > 1 else ""
        repeat = "LOOP Y,start" if rx_count > 1 else ""
        code = f"""idle: JMP LO1,idle
{setup}
start: JMP HI1,start
{_delay(period//2-1)}
JMP HI1,bad
LDI X,8
{_delay(period-2)}
bit: IN 1,LSB
{_delay(period-2)}
LOOP X,bit
JMP LO1,bad
PUSH
{repeat}
HALT
bad: CAP 0xE1
IRQ
HALT"""
    else:
        code = f"""SET 1,1
DIR 1,1
PULL
LDI X,8
{_delay(period-3)}
start: SET 1,0
{_delay(period-1)}
bit: OUT 0,LSB
{_delay(period-2)}
LOOP X,bit
SET 1,1
JMP TXEMPTY,done
PULL
LDI X,8
{_delay(period-5)}
JMP AL,start
done: {_delay(period-2)}
HALT"""
    return code, clock//period, direction


def _can_bits(identifier, data):
    """Classical base data frame, SOF through the last CRC stuff bit."""
    if type(identifier) is not int or not 0 <= identifier <= 0x7ff:
        raise ValueError("CAN needs an 11-bit identifier")
    if not isinstance(data, (bytes, bytearray)) or len(data) > 8:
        raise ValueError("CAN needs 0..8 data bytes")

    def bits(value, width):
        return [(value >> i) & 1 for i in range(width-1, -1, -1)]

    # SOF, identifier, RTR, IDE, r0, DLC and payload. CRC precedes stuffing.
    raw = [0] + bits(identifier, 11) + [0, 0, 0] + bits(len(data), 4)
    for byte in data:
        raw.extend(bits(byte, 8))
    crc = 0
    for value in raw:
        feedback = (crc >> 14) ^ value
        crc = (crc << 1) & 0x7fff
        if feedback:
            crc ^= 0x4599
    raw.extend(bits(crc, 15))
    wire = []
    run = 0
    for value in raw:
        run = run + 1 if wire and wire[-1] == value else 1
        wire.append(value)
        if run == 5:
            wire.append(1 - value)
            run = 1
    return wire


def _can(clock, identifier=None, data=b"", bitrate=500_000):
    """Compile one fixed frame for an isolated TXD/RXD test link."""
    if type(bitrate) is not int or bitrate != 500_000:
        raise ValueError("CAN supports 500000 bit/s")
    wire = _can_bits(identifier, data)
    period = clock // bitrate
    sample = period * 4 // 5
    # Poll for eleven recessive bit periods before SOF. TXD idles high.
    code = [f"""SET 1,1
DIR 1,1
LDI Y,11
idle: LDI X,{period//2-1}
poll: JMP LO1,busy
LOOP X,poll
LOOP Y,idle"""]
    # Put the short group first, while I is zero. Each subsequent group
    # shifts out all previous samples. Embedded literals avoid FIFO refills.
    pos = 0
    while pos < len(wire):
        width = (len(wire)-pos) % 8 or 8
        value = 0
        for b in wire[pos:pos+width]:
            value = (value << 1) | b
        code.extend((f"LDI O,{value << (8-width)}", f"LDI X,{width}",
                     "CALL emit", f"CMP I,{value}", "JMP NE,echo"))
        pos += width

    # Match the three setup clocks of another group, then stay recessive.
    # Sample the CRC delimiter, ACK slot, ACK delimiter, EOF and intermission.
    code.append(f"""LDI I,0
DELAY 2
SET 1,1
DELAY {sample-1}
JMP LO1,form
DELAY {period-1}
IN 1,MSB
LDI X,11
tail: DELAY {period-2}
JMP LO1,form
LOOP X,tail
DELAY {period-sample-4}
CMP I,1
JMP EQ,noack
HALT

# After LOOP, RET + CMP + JMP + LDI + LDI + CALL costs six clocks.
# The branch within a group consumes the same time.
emit: OUT 0,MSB
DELAY {sample-1}
IN 1,MSB
DELAY {period-sample-8}
LOOP X,more
RET
more: DELAY 5
JMP AL,emit

busy: CAP 0xE7
JMP AL,fault
echo: CAP 0xE8
JMP AL,fault
form: CAP 0xE9
JMP AL,fault
noack: DIR 1,0
CAP 0xEA
fault: IRQ
HALT""")
    return "\n".join(code), {"identifier": identifier, "data": bytes(data), "bitrate": bitrate,
                              "frame_bits": len(wire)+13}


def _i2c(frequency=100_000, *, register_io=False):
    if type(frequency) is not int or frequency not in (100_000, 400_000):
        raise ValueError("I2C supports 100000 or 400000 Hz nominal")
    # Older drivers queue [address W, register, address R]. Never interpret
    # that read request as a write when only the compiler has been updated.
    if register_io:
        lines = _example("i2c_controller").split("\n")
    else:
        lines = _example("i2c_read").split("\n")
        loads = [i for i, line in enumerate(lines) if line.startswith("LDI O,")]
        if len(loads) != 3:
            raise ValueError("unexpected I2C register-read program")
        for i in loads:
            lines[i] = "PULL"
    if frequency == 400_000:
        # Leave at least 1.3 us low. The SCL synchronizer and clock
        # stretching can extend each period beyond the nominal value.
        fast = {"5": "1.3", "4": "1", "2.5": "0.65"}
        for i, line in enumerate(lines):
            if "DELAY_US " in line:
                prefix, delay = line.split("DELAY_US ", 1)
                fields = delay.split(",")
                fields[0] = fast[fields[0].strip()]
                lines[i] = prefix + "DELAY_US " + ",".join(fields)
    return "\n".join(lines)


def _i2c_target(address=0x53, register=0, retry_window=(200, 800, 1200)):
    if type(address) is not int or not 8 <= address <= 0x77:
        raise ValueError("expected a non-reserved 7-bit I2C address")
    if type(register) is not int or not 0 <= register <= 255:
        raise ValueError("expected an 8-bit register index")
    if (not isinstance(retry_window, (tuple, list)) or len(retry_window) != 3 or
            any(type(t) is not int for t in retry_window) or
            not 1 <= retry_window[0] <= retry_window[1] <= retry_window[2] <= 65535):
        raise ValueError("expected 1 <= minimum <= maximum <= expiry <= 65535 clocks")
    # Specialize only the three named byte comparisons. The example is also
    # directly assemblable at its default address and register.
    match = {"match_write": address << 1, "match_register": register,
             "match_read": (address << 1) | 1}
    lines = _example("i2c_target").split("\n")
    for i, line in enumerate(lines):
        label = line.split(":", 1)[0]
        if label in match:
            lines[i] = "%s: CMP I,%d" % (label, match.pop(label))
    if match:
        raise ValueError("missing I2C target comparisons")
    return "\n".join(lines), {"address": address, "register": register,
                              "retry_window": tuple(retry_window)}


def profile(protocol, *, pins=None, clock_mhz=40, **options):
    """Compile before touching the bus. A pin tuple follows the signal order in README."""
    if type(clock_mhz) is not int or clock_mhz not in (40, 60):
        raise ValueError("profiles support 40 MHz or experimental 60 MHz")
    clock = clock_mhz * 1_000_000
    if not isinstance(protocol, str):
        raise ValueError("expected a protocol name")
    name = protocol.upper()
    name = {"1-WIRE": "1WIRE", "PS/2": "PS2"}.get(name, name)
    window = None
    accepts_tx = False
    settings = {}
    if name == "SPI":
        code, rate, mode, lsb = _spi(clock, **options)
        logical, allow, od = (0, 1, 2, 3), 7, 0
        settings = {"frequency": rate, "mode": mode, "lsb_first": lsb}
        accepts_tx = True
    elif name == "UART":
        if "rx_count" in options and options.get("direction") != "rx":
            raise ValueError("rx_count requires UART receive mode")
        code, rate, direction = _uart(clock, **options)
        accepts_tx = direction == "tx"
        logical, allow, od = ((0,), 1, 0) if accepts_tx else ((1,), 0, 255)
        settings = {"baudrate": rate, "direction": direction}
        if direction == "rx":
            settings["rx_count"] = options.get("rx_count", 1)
    elif name == "CAN":
        code, settings = _can(clock, **options)
        logical, allow, od = (0, 1), 1, 0
    elif name == "I2C":
        code = _i2c(**options)
        logical, allow, od = (0, 1), 3, 3
        settings = {"frequency": options.get("frequency", 100_000)}
    elif name == "I2C_TARGET":
        code, settings = _i2c_target(**options)
        logical, allow, od = (0, 1), 3, 3
        window = settings["retry_window"]
    else:
        fixed = {
            "JTAG": ("jtag_idcode", (0, 1, 2, 3), 7, 0, None),
            "PS2": ("ps2_rx", (0, 1), 0, 255, None),
            "1WIRE": ("onewire_rom", (0,), 1, 1, (15*clock_mhz-1, 60*clock_mhz-1, 100*clock_mhz-1)),
            "RETRY": ("retry", (0, 1, 2), 5, 3, (200, 800, 1200)),
            "PULSE": ("pulse", (4,), 0, 255, (19, 29, 60)),
        }
        if name not in fixed or options:
            raise ValueError("unsupported profile or option: " + name)
        example, logical, allow, od, window = fixed[name]
        code = _example(example)
    pins = logical if pins is None else tuple(pins)
    if (len(pins) != len(logical) or any(type(p) is not int or not 0 <= p <= 7 for p in pins)
            or len(set(pins)) != len(pins)):
        raise ValueError("expected %d distinct pin numbers in 0..7" % len(logical))
    mapping = dict(zip(logical, pins))
    words = assemble(code, pins=mapping, clock_mhz=clock_mhz)
    image = bytearray()
    for word in words:
        image.append(word & 255)
        image.append(word >> 8)
    return {"name": name, "pins": pins, "image": image, "allow": remap_mask(allow, mapping),
            "od": 255 if od == 255 else remap_mask(od, mapping), "window": window,
            "accepts_tx": accepts_tx, "settings": settings}
