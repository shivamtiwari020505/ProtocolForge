"""Two independent 16-bit programs on ProtocolForge."""


class Pair:
    def __init__(self, link):
        self.link = link
        self.loaded = False

    async def bank(self, index):
        if index not in (0, 1):
            raise ValueError("bank must be 0 or 1")
        await self.link.write(1, 6 + index)

    async def load(self, a, b):
        """Use two profile() dictionaries, or equivalent raw image descriptors."""
        for config in (a, b):
            image = config["image"]
            if not isinstance(image, (bytes, bytearray)) or len(image) % 2 or not 2 <= len(image) <= 128:
                raise ValueError("each concurrent image must contain 1..64 words")
            for key in ("allow", "od"):
                if type(config[key]) is not int or not 0 <= config[key] <= 255:
                    raise ValueError("invalid pin mask")
            if config.get("window") is not None:
                lo, hi, end = config["window"]
                if not 1 <= lo <= hi <= end <= 65535:
                    raise ValueError("invalid observation window")
        if a["allow"] & b["allow"]:
            raise ValueError("both programs request drive permission on the same pin")
        h = self.link
        state = await h.read(1)
        if state >> 4 != 13 or state & 12:
            raise RuntimeError("requires stopped dual-engine hardware")
        self.loaded = False
        await h.load(a["image"], a["allow"], a["od"])
        if a.get("window") is not None:
            await h.window(*a["window"])
        await self.bank(1)
        image = b["image"]
        for pos in range(0, len(image), 2):
            await h.write(6, image[pos])
            await h.write(7, image[pos+1])
        if await h.read(5) != len(image)//2:
            raise OSError("B image length mismatch")
        for pos in range(0, len(image), 2):
            await h.write(8, pos//2)
            if await h.read(6) != image[pos] or await h.read(7) != image[pos+1]:
                raise OSError("B image readback failed")
        await h.write(10, b["od"])
        await h.write(9, b["allow"])
        if b.get("window") is not None:
            await h.window(*b["window"])
        await self.bank(0)
        self.loaded = True

    async def start(self, tx_a=b"", tx_b=b""):
        """Queue both payloads before issuing a single synchronous RUN."""
        for data in (tx_a, tx_b):
            if not isinstance(data, (bytes, bytearray)) or len(data) > 8:
                raise ValueError("expected at most eight TX bytes per bank")
        h = self.link
        if not self.loaded or (await h.read(1) & 0xfe) != 0xd2:
            raise RuntimeError("load a stopped program pair first")
        await h.write(1, 4)
        for index, data in ((1, tx_b), (0, tx_a)):
            await self.bank(index)
            for value in data:
                await h.write(13, value)
        await h.start()

    async def abort(self, index=None):
        if index is not None:
            await self.bank(index)
        await self.link.write(1, 3 if index is None else 8)

    async def wait(self, polls=40000):
        """Preserve both reports on faults. Timeout leaves live engines running."""
        h = self.link
        for _ in range(polls):
            if not (await h.read(1) & 12):
                break
        else:
            raise OSError("pair still running")
        reports = []
        for index in (0, 1):
            await self.bank(index)
            report = await h.wait()
            report["trace"] = await h.read_trace()
            report["pc"] = await h.read(4)
            report["clocks"] = await h.read(28) | ((await h.read(29)) << 8) | ((await h.read(30)) << 16)
            reports.append(report)
        await self.bank(0)
        return tuple(reports)
