"""Independent clock-by-clock receiver for the isolated CAN TXD/RXD test."""


class CanPeer:
    def __init__(self, period, *, ack=True, fault=None):
        self.period = period
        self.ack = ack
        self.fault = fault
        self.idle = self.clocks = 0
        self.wire = []
        self.raw = []
        self.length = self.frame = None
        self.stuff = False
        self.tail = None

    def _receive(self, tx):
        # Decode from TXD only. No identifier, DLC or frame length hints.
        self.wire.append(tx)
        if self.tail is not None:
            assert tx == 1 and self.tail < 13, "invalid delimiter, ACK drive or frame length"
            self.tail += 1
            return
        if self.stuff:
            assert tx != self.wire[-2], "missing stuff bit"
            self.stuff = False
        else:
            self.raw.append(str(tx))
            self.stuff = len(self.wire) >= 5 and len(set(self.wire[-5:])) == 1
            if len(self.raw) == 19:
                header = "".join(self.raw)
                assert header[0] == "0" and header[12:15] == "000"
                dlc = int(header[15:], 2)
                assert dlc <= 8
                self.length = 19 + 8*dlc + 15
        if len(self.raw) == self.length and not self.stuff:
            # Polynomial long division of the entire received codeword.
            bits = "".join(self.raw)
            dividend = int(bits, 2)
            while dividend.bit_length() >= 16:
                dividend ^= 0xc599 << (dividend.bit_length()-16)
            assert dividend == 0, "invalid CRC-15"
            data = bytes(int(bits[i:i+8], 2) for i in range(19, len(bits)-15, 8))
            self.frame = (int(bits[1:12], 2), data)
            self.tail = 0

    def step(self, tx):
        """Consume one enabled TXD clock and return the bus level on RXD."""
        if not self.clocks and tx:
            self.idle += 1
            return int(self.fault != "busy")
        assert self.idle >= 11*self.period and self.fault != "busy", "SOF on busy bus"
        if self.clocks % self.period == 0:
            self._receive(tx)
        assert tx == self.wire[-1], "TXD changed inside a bit"
        self.clocks += 1
        if self.fault == "echo" and len(self.wire) == 1:
            return 1
        if self.fault == "form" and self.tail == 3:
            return 0
        return 0 if self.ack and self.tail == 2 else tx

    def check(self, identifier, data):
        assert self.frame == (identifier, data), self.frame
        assert self.tail == 13 and self.clocks == len(self.wire)*self.period
