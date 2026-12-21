"""ProtocolForge host link for the Tiny Tapeout board and cocotb."""


async def _board_tick():
    from time import sleep_us
    sleep_us(1)


class ProtocolForge:
    """Use after resetting the chip with all dedicated inputs held low.

    Pass the board's tt object or a pin-compatible DUT. Awaiting tick()
    must wait at least one chip clock. Use one caller per link and reset both
    ends together after a timeout or deselection.
    """

    def __init__(self, io, tick=_board_tick):
        self.io = io
        self.tick = tick
        self.req = 0

    async def _transfer(self, payload):
        if self.req is None:
            raise RuntimeError("reset the chip and recreate the link after an ACK timeout")
        await self.tick()
        self.io.ui_in.value = self.req | payload
        await self.tick()
        await self.tick()
        self.req ^= 128
        self.io.ui_in.value = self.req | payload
        for _ in range(12):
            await self.tick()
            response = int(self.io.uo_out.value)
            if (response & 128) == self.req:
                if response & 64:
                    raise OSError("host transfer rejected: 0x%02x" % payload)
                return response & 15
        self.req = None
        raise OSError("host ACK timed out")

    async def write(self, address, value):
        if not 0 <= address < 32 or not 0 <= value <= 255:
            raise ValueError("invalid register or byte")
        await self._transfer(address)
        await self._transfer(0x20 | (value & 15))
        await self._transfer(0x40 | (value >> 4))

    async def read(self, address):
        if not 0 <= address < 32:
            raise ValueError("invalid register")
        await self._transfer(address)
        lo = await self._transfer(0x60)
        hi = await self._transfer(0x61)
        return lo | (hi << 4)

    async def window(self, minimum, maximum, end):
        """Set inclusive bounds and expiry in clocks while stopped."""
        if not 1 <= minimum <= maximum <= end <= 65535:
            raise ValueError("expected 1 <= minimum <= maximum <= end <= 65535")
        for address, value in ((18, minimum), (20, maximum), (22, end)):
            await self.write(address, value & 255)
            await self.write(address+1, value >> 8)

    async def load(self, image, allow=0, od=255):
        """Load and verify an assembler binary. All outputs default to disabled."""
        if not isinstance(image, (bytes, bytearray)) or not 2 <= len(image) <= 256 or len(image)%2:
            raise ValueError("expected 1..128 little-endian words")
        if not 0 <= allow <= 255 or not 0 <= od <= 255:
            raise ValueError("invalid pin mask")
        if await self.read(0) != 0x10:
            raise OSError("unexpected ProtocolForge version")
        await self.write(1, 1)
        for i in range(0, len(image), 2):
            await self.write(6, image[i])
            await self.write(7, image[i+1])
        if await self.read(5) != len(image)//2:
            raise OSError("program length mismatch")
        for i in range(0, len(image), 2):
            await self.write(8, i//2)
            if await self.read(6) != image[i] or await self.read(7) != image[i+1]:
                raise OSError("readback failed at word %d" % (i//2))
        await self.write(10, od)
        await self.write(9, allow)

    async def start(self):
        await self.write(1, 2)

    async def wait(self, polls=1000):
        """Return stopped state and consume the RX queue. Leave trace records intact."""
        for _ in range(polls):
            status = await self.read(2)
            if not status & 0x10:
                break
        else:
            raise OSError("poll limit reached, check RUN before issuing ABORT")
        cause = await self.read(3)
        result = await self.read(24)
        age = await self.read(25)
        age |= (await self.read(26)) << 8
        pins = await self.read(27)
        count = (await self.read(15)) & 15
        rx = bytearray()
        for _ in range(count):
            rx.append(await self.read(14))
        return {"cause": cause, "status": status, "result": result,
                "age": age, "pins": pins, "rx": bytes(rx)}
