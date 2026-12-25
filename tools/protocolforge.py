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

    def __init__(self, io, tick=_board_tick, *, clock_mhz=40):
        self.io = io
        self.tick = tick
        self.req = 0
        self.clock_mhz = clock_mhz
        self._profile = None
        self.last_report = None

    @property
    def selected(self):
        return self._profile["name"] if self._profile else None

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
        # Raw image or drive-mask edits invalidate high-level assumptions.
        if (address == 1 and value == 1) or address in (6, 7, 9, 10):
            self._profile = None
            self.last_report = None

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

    async def select(self, protocol, **options):
        """Replace a stopped image, verify it and return the effective settings."""
        # Binary-only users still need just protocolforge.py on the board.
        if "." in __name__:
            from .pf_profiles import profile
        else:
            from pf_profiles import profile
        if isinstance(protocol, str) and protocol.upper() == "I2C":
            options["register_io"] = True
        config = profile(protocol, clock_mhz=self.clock_mhz, **options)
        if await self.read(2) & 0x10:
            raise RuntimeError("finish or abort the current program before switching")
        await self.load(config["image"], config["allow"], config["od"])
        if config["window"] is not None:
            await self.window(*config["window"])
        self.last_report = None
        self._profile = config
        settings = dict(config["settings"])
        settings.update(name=config["name"], pins=config["pins"], words=len(config["image"])//2)
        return settings

    async def _start_profile(self, tx):
        if await self.read(2) & 0x10:
            raise RuntimeError("program is already running")
        # Each high-level exchange owns its queues. A NACK or timed-out
        # WAIT can leave unconsumed TX bytes. Preserve diagnostics until
        # the caller starts the next exchange, then flush before queuing.
        await self.write(1, 4)
        self.last_report = None
        for value in tx:
            await self.write(13, value)
        await self.start()

    async def _run_profile(self, tx, polls):
        if type(polls) is not int or polls < 1:
            raise ValueError("polls must be positive")
        await self._start_profile(tx)
        report = await self.wait(polls)
        if report["cause"] != 1 or report["status"] & 8:
            raise OSError("transaction failed, inspect last_report")
        return report["rx"]

    async def exchange(self, data=b"", *, polls=300000):
        """Run once. SPI and UART TX take 1..8 bytes. CAN replays the selected frame."""
        if not self.selected:
            raise RuntimeError("select a profile first")
        if self.selected == "I2C":
            raise ValueError("use i2c_read_register, i2c_read_registers or i2c_write_register")
        if self.selected == "I2C_TARGET":
            raise ValueError("use arm_i2c_target(value) followed by wait()")
        if not isinstance(data, (bytes, bytearray)):
            raise ValueError("expected bytes or bytearray")
        if self.selected == "CAN" and data:
            raise ValueError("set CAN identifier and data at select time")
        if self._profile["accepts_tx"]:
            if not 1 <= len(data) <= 8:
                raise ValueError("expected 1..8 bytes per exchange")
        elif data:
            raise ValueError("this profile takes no TX data")
        rx = await self._run_profile(data, polls)
        if self.selected == "SPI" and len(rx) != len(data):
            raise OSError("short SPI exchange")
        if self.selected == "UART" and not self._profile["accepts_tx"]:
            if len(rx) != self._profile["settings"]["rx_count"]:
                raise OSError("unexpected UART byte count, inspect last_report")
        return rx

    def _check_i2c(self, address, register):
        if self.selected != "I2C":
            raise RuntimeError("select I2C first")
        if (type(address) is not int or not 8 <= address <= 0x77 or
                type(register) is not int or not 0 <= register <= 255):
            raise ValueError("expected a non-reserved 7-bit address and an 8-bit register")

    async def i2c_read_register(self, address, register, *, polls=40000):
        """Read one register and return its integer value."""
        return (await self.i2c_read_registers(address, register, 1, polls=polls))[0]

    async def i2c_read_registers(self, address, register, count, *, polls=40000):
        """Return 1..8 bytes from one repeated-START transaction."""
        self._check_i2c(address, register)
        if type(count) is not int or not 1 <= count <= 8:
            raise ValueError("expected an I2C read count of 1..8")
        tx = (0, count, address << 1, register, (address << 1) | 1)
        rx = await self._run_profile(tx, polls)
        if len(rx) != count:
            raise OSError("unexpected I2C byte count, inspect last_report")
        return rx

    async def i2c_write_register(self, address, register, value, *, polls=40000):
        """Write an integer byte or 1..6 bytes after the register index."""
        self._check_i2c(address, register)
        if type(value) is int and 0 <= value <= 255:
            value = bytes((value,))
        if not isinstance(value, (bytes, bytearray)) or not 1 <= len(value) <= 6:
            raise ValueError("expected an I2C byte or 1..6 data bytes")
        await self._run_profile(bytes((address << 1, register)) + bytes(value), polls)

    async def arm_i2c_target(self, value, *, nack=None, stretch_us=0, xor_mask=0):
        """Arm one register read on an idle bus. Start the controller after this returns.

        nack selects the address, register or read_address byte. With "retry",
        NACK the first address and service one in-window retry after STOP.
        The target holds SCL low for stretch_us before the first data bit is
        sampled. The transmitted value is value XOR xor_mask. Use wait() for
        the received bytes, checker result and age, then read_trace() for tags.
        """
        if self.selected != "I2C_TARGET":
            raise RuntimeError("select I2C_TARGET first")
        policies = (None, "address", "register", "read_address", "retry")
        if nack not in policies:
            raise ValueError("invalid NACK policy")
        if any(type(n) is not int or not 0 <= n <= 255 for n in (value, stretch_us, xor_mask)):
            raise ValueError("value, stretch_us and xor_mask must be integers in 0..255")
        await self._start_profile((policies.index(nack), stretch_us, value ^ xor_mask))
        # Allow initialization to reach the START listener even on a fast host.
        await self.read(2)

    async def read_trace(self):
        """Drain complete trace records after a run. Status bit 7 reports overflow."""
        if await self.read(2) & 0x10:
            raise RuntimeError("wait for the program to stop before reading the trace")
        level = await self.read(16)
        if level >> 4:
            raise RuntimeError("partial trace record, finish reading it before draining")
        records = []
        for _ in range(level & 15):
            stamp = await self.read(17)
            stamp |= (await self.read(17)) << 8
            stamp |= (await self.read(17)) << 16
            pins = await self.read(17)
            tag = await self.read(17)
            records.append({"timestamp": stamp, "pins": pins, "tag": tag})
        return records

    async def tcan_read32(self, address):
        """Read one TCAN4550-Q1 SPI register. This does not start CAN traffic."""
        if (self.selected != "SPI" or self._profile["settings"]["mode"] != 0
                or self._profile["settings"]["lsb_first"]):
            raise RuntimeError("TCAN4550 requires SPI mode 0, MSB first")
        if type(address) is not int or not 0 <= address <= 0xfffc or address & 3:
            raise ValueError("expected a word-aligned 16-bit address")
        # TI TCAN4550-Q1 table 8-7. Keep chip select low for header and payload.
        request = bytes((0x41, address >> 8, address & 255, 1, 0, 0, 0, 0))
        reply = await self.exchange(request)
        return int.from_bytes(reply[4:], "big")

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
        self.last_report = {"cause": cause, "status": status, "result": result,
                            "age": age, "pins": pins, "rx": bytes(rx)}
        return self.last_report
