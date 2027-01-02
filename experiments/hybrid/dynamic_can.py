"""One-shot Classical CAN programs for the 40 MHz hybrid engine.

For an isolated digital TXD/RXD link with a single sender, common bit timing
and an acknowledging peer. No arbitration, resynchronization or error frames.
"""
from hybrid import HybridPair, assemble


def tx_args(identifier, data):
    """Pack SOF and ID[10:4] in O, ID[3:0] and DLC in I. Keep all eight FIFO slots."""
    if type(identifier) is not int or not 0 <= identifier <= 0x7ff:
        raise ValueError("expected an 11-bit identifier")
    if not isinstance(data, (bytes, bytearray)) or len(data) > 8:
        raise ValueError("expected 0..8 data bytes")
    return bytes((identifier >> 4, (identifier & 15) << 4 | len(data)))


def _transmit(tx, rx, period, sample):
    mask = 1 << tx
    # A CALL to emit returns four clocks after the last data slot. Every
    # transition, including FIFO and CRC preparation, samples the echo at
    # 'sample' then issues the next STUFFOUT exactly one period later.
    def group(count, *prep, extra=0):
        return "\n".join((*prep, f"LDI X,{count}", f"DELAY {sample-5-len(prep)-extra}",
                          f"CHECK {tx},{rx}", f"DELAY {period-sample-3}", "CALL emit"))

    return f"""
SET {mask},1
DIR {mask},1
CRCINIT CAN
STUFFINIT CAN
LDI Y,11
idle: LDI X,{period//2-1}
poll: JMP LO{rx},busy
LOOP X,poll
LOOP Y,idle

# SOF + ID high, ID low, RTR/IDE/r0, DLC
LDI X,8
CALL emit
{group(4, 'MOV O,I')}
{group(3, 'LDI O,0')}
{group(4, 'MOV O,I', 'SHL O', 'SHL O', 'SHL O', 'SHL O')}
DELAY 1
payload: JMP TXEMPTY,checksum
{group(8, 'PULL', extra=2)}
JMP AL,payload

# Freeze both halves before feeding the CRC sequence through emit.
checksum: {group(7, 'CRCREAD LO', 'MOV Y,I', 'CRCREAD HI', 'MOV O,I', 'SHL O', extra=2)}
{group(8, 'MOV O,Y')}
STUFFDUE
JMP NE,finish
DELAY {sample-6}
CHECK {tx},{rx}
DELAY {period-sample-1}
STUFFOUT {tx}
DELAY 5
finish: STUFFEND
LDI I,0
DELAY {sample-8}
CHECK {tx},{rx}
DELAY {period-sample-1}

# CRC delimiter, ACK, ACK delimiter, EOF, intermission.
SET {mask},1
DELAY {sample-1}
JMP LO{rx},form
DELAY {period-1}
IN {rx},MSB
LDI X,11
tail: DELAY {period-2}
JMP LO{rx},form
LOOP X,tail
DELAY {period-sample-4}
CMP I,1
JMP EQ,noack
HALT

# CRC consumes the next original bit once, even if a pending stuff slot
# must precede it. The insert path retries without advancing CRC or X.
emit: CRCBIT O,7
slot: STUFFOUT {tx}
JMP EQ,insert
LOOP X,more
RET
insert: DELAY {sample-2}
CHECK {tx},{rx}
DELAY {period-sample-2}
JMP AL,slot
more: DELAY {sample-3}
CHECK {tx},{rx}
DELAY {period-sample-3}
JMP AL,emit

busy: CAP 0xe7
JMP AL,fault
form: CAP 0xe9
JMP AL,fault
noack: DIR {mask},0
CAP 0xea
fault: IRQ
HALT
"""


def _receive(tx, rx, period, sample):
    mask = 1 << tx
    # Each receive call returns five clocks after the final data sample.
    def group(count, *prep):
        return "\n".join((*prep, f"LDI X,{count}", f"DELAY {period-7-len(prep)}", "CALL get"))

    # All good DLCs take the same number of clocks. Do not acknowledge
    # extended/remote frames or accept lengths outside the FIFO capacity.
    reject = "\n".join(f"CMP I,{n}\nJMP EQ,unsupported" for n in range(9, 16))
    return f"""
SET {mask},1
DIR {mask},1
CRCINIT CAN
STUFFINIT CAN
LDI X,1
WAIT {rx},FALL
DELAY {sample-2}
CALL get
{group(3, 'CMP I,0', 'JMP NE,form')}
{group(8, 'CAPREG I')}
{group(3, 'CAPREG I', 'LDI I,0')}
{group(4, 'CMP I,0', 'JMP NE,unsupported')}
MOV Y,I
{reject}
CMP I,0
JMP EQ,empty
LDI X,8
DELAY {period-24}
payload: CALL get
PUSH
LOOP Y,nextbyte
DELAY 14
JMP AL,empty
nextbyte: LDI X,8
DELAY {period-10}
JMP AL,payload

# CRC-15/CAN has zero residue after all 15 check bits.
empty: LDI X,15
DELAY {period-24}
CALL get
STUFFDUE
JMP NE,finish
DELAY {period-7}
STUFFIN {rx}
DELAY 6
finish: STUFFEND
CRCREAD HI
CMP I,0
JMP NE,badcrc
CRCREAD LO
CMP I,0
JMP NE,badcrc
DELAY {period-14}
JMP LO{rx},form

# Compensate for the two input flops and the WAIT detection edge.
DELAY {period-sample-4}
SET {mask},0
DELAY {sample-1}
CHECK {tx},{rx}
DELAY {period-sample-1}
SET {mask},1
LDI X,11
DELAY {sample-2}
tail: JMP LO{rx},form
LOOP X,again
DELAY {period-sample-2}
HALT
again: DELAY {period-3}
JMP AL,tail

get: STUFFIN {rx}
JMP EQ,discard
CRCBIT I,0
LOOP X,more
RET
discard: DELAY {period-3}
JMP AL,get
more: DELAY {period-5}
JMP AL,get

unsupported: CAP 0xeb
JMP AL,fault
badcrc: CAP 0xec
JMP AL,fault
form: CAP 0xe9
fault: IRQ
HALT
"""


def can_image(direction, *, bitrate=500_000, pins=(0, 1)):
    """Return a HybridPair image. Pins are (TXD, RXD), including in receive mode."""
    if direction not in ("tx", "rx"):
        raise ValueError("direction must be tx or rx")
    if type(bitrate) is not int or bitrate not in (500_000, 1_000_000):
        raise ValueError("expected 500000 or 1000000 bit/s at 40 MHz")
    if (not isinstance(pins, (list, tuple)) or len(pins) != 2 or pins[0] == pins[1]
            or any(type(p) is not int or not 0 <= p <= 7 for p in pins)):
        raise ValueError("expected distinct TXD and RXD pins in 0..7")
    period = 40_000_000 // bitrate
    generate = _transmit if direction == "tx" else _receive
    return assemble(generate(*pins, period, period*4//5)), 1 << pins[0], 0


def can_result(report, direction):
    """Validate a completed bank report before returning any received data."""
    tags = [item["tag"] for item in report["trace"]]
    if report["status"] & 8 and tags:
        reason = {0xe7: "busy bus", 0xe9: "form error", 0xea: "missing ACK",
                  0xeb: "unsupported frame", 0xec: "CRC mismatch"}.get(tags[-1], "firmware fault")
        raise OSError(reason)
    if report["cause"] != 1 or report["status"] & 0xc8:
        raise OSError({5: "SOF timeout", 10: "stuff error", 11: "echo mismatch"}.get(
            report["cause"], "CAN stopped with cause %d" % report["cause"]))
    if direction == "rx" and len(tags) == 2 and tags[0] < 8:
        return (tags[0] << 8) | tags[1], bytes(report["rx"])
    if direction == "tx" and not tags and not report["rx"]:
        return None
    raise OSError("invalid CAN report")


class DynamicCAN:
    """Single-bank convenience driver. Use can_image for custom concurrent programs."""
    def __init__(self, link):
        if link.clock_mhz != 40:
            raise ValueError("dynamic CAN requires a 40 MHz engine clock")
        self.pair = HybridPair(link)
        self.direction = None
        self.last_report = None

    async def load(self, direction, **options):
        image = can_image(direction, **options)
        await self.pair.load(image, ([0], 0, 0))
        self.direction = direction
        self.last_report = None

    async def _run(self, direction, data=b"", args=b""):
        if direction != self.direction:
            raise RuntimeError("load the matching CAN direction first")
        self.last_report = None
        await self.pair.start(data, args_a=args)
        self.last_report, _ = await self.pair.wait()
        return can_result(self.last_report, direction)

    async def send(self, identifier, data=b""):
        await self._run("tx", data, tx_args(identifier, data))

    async def receive(self):
        return await self._run("rx")
