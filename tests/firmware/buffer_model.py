"""A model of the sector buffer: the filters, their connections, the partitions, the free pool and the
bytes of each slot, changed as the buffer's commands change them.

The buffer test makes each change on the model too and compares the firmware's memory with it.
"""
from collections import deque

from .bench import bcd, require, slot


def unbcd(value):
    return (value >> 4) * 10 + (value & 15)


class Model:
    """The filter records (0x0f000420 + 16f), the connection bytes (0x0f0005a0 + 4f: the filter's
    source, the partition's end, the filter's true and false outputs), the CD device's bytes
    (0x0f000690 + n), the partitions and the free pool as lists of slots, and every slot's bytes. A
    slot in unknown was put without its words: only the 24 bytes the put clears are modelled.

    An end is a byte: 0x00 + f filter f's source, 0x20 + p partition p's end, 0x40 + f and 0x60 + f
    filter f's true and false outputs, 0x80 + n device n, 0xa0 + p a delivery to partition p, and ff
    none."""

    def __init__(self):
        # As startup leaves it: filter i's true output to partition i, nothing else connected, and
        # slots 2 to 201 in the pool after task 5's two.
        self.filter = [[0] * 16 for _ in range(24)]
        self.end = [[0xFF, 0xFF, 0xA0 | i, 0xFF] for i in range(24)]
        self.device = [0xFF] * 16
        self.part = [[] for _ in range(24)]
        self.pool = deque(range(2, 202))
        self.bytes = {}
        self.unknown = set()
        # How often a delivery has filled the buffer since the test last took the count.
        self.full = 0

    def buffered(self):
        return sum(len(p) for p in self.part)

    # Connections.

    def at(self, e):
        """The list and index of a source end's byte: a device below 16, or a connection byte of a
        filter or partition below 24. Other ends have none."""
        if e == 0xFF:
            return None
        if e & 0xE0 == 0x80:
            return None if e & 0x10 else (self.device, e & 0x0F)
        if e & 0x80:
            return None
        return (self.end[e & 0x1F], e >> 5) if e & 0x1F < 24 else None

    @staticmethod
    def destination(d):
        """The end as a connection byte keeps it: a device below 16, a partition or a filter's end
        below 24, otherwise ff."""
        if d == 0xFF:
            return 0xFF
        if d & 0xE0 == 0x80:
            return 0xFF if d & 0x10 else d
        if d & 0xE0 == 0xA0 or not d & 0x80:
            return d if d & 0x1F < 24 else 0xFF
        return 0xFF

    def set(self, s, d):
        p = self.at(s)
        if p:
            p[0][p[1]] = self.destination(d)

    def get(self, s):
        p = self.at(s)
        return p[0][p[1]] if p else 0xFF

    def clear(self, e):
        """Disconnects an end and the one it is connected to."""
        if e == 0xFF:
            return
        self.set(self.get(e), 0xFF)
        self.set(e, 0xFF)

    def pair(self, a, b):
        """Connects two ends, each cut from the one it had."""
        self.clear(a)
        self.clear(b)
        self.set(b, a)
        self.set(a, b)

    # Delivery.

    @staticmethod
    def frame(s):
        """The frame in a sector's header."""
        return unbcd(s[12]) * 4500 + unbcd(s[13]) * 75 + unbcd(s[14])

    def passes(self, f, s):
        """Whether filter f passes a sector."""
        r, frame = self.filter[f], self.frame(s)
        mode, start, count = r[0], int.from_bytes(r[8:12], "big"), int.from_bytes(r[12:16], "big")
        if mode & 0x40 and not start <= frame < start + count:
            return False
        if not mode & 15:
            return True
        file, channel, submode, coding = s[16:20] if s[15] == 2 else bytes(4)
        match = ((not mode & 1 or r[2] == file) and (not mode & 2 or r[3] == channel)
                 and (not mode & 4 or r[4] & submode == r[6]) and (not mode & 8 or r[5] & coding == r[7]))
        return match != bool(mode & 0x10)

    def route(self, s, source):
        """The true output of the first filter that passes a sector, from the source device's filter
        along the false outputs, or ff."""
        e, tried = self.device[source & 0x0F], set()
        while e != 0xFF and e & 0x1F < 24:
            f = e & 0x1F
            require(f not in tried, "model: a loop of false outputs")
            tried.add(f)
            if self.passes(f, s):
                return self.end[f][2]
            e = self.end[f][3]
        return 0xFF

    def deliver(self, n, source):
        """Slot n from a device's end to the partition its sector is routed to, or to the pool's
        tail."""
        d = self.route(self.bytes[n], source)
        if d == 0xFF:
            self.pool.append(n)
            return
        self.part[d & 0x1F].append(n)
        if self.buffered() == 200:
            self.full += 1

    def take(self, sectors):
        """The next free slots, each with its sector, or None for one put without its words."""
        run = [self.pool.popleft() for _ in sectors]
        for n, s in zip(run, sectors):
            self.bytes[n] = bytes(0x930) if s is None else s
            self.unknown.discard(n)
            if s is None:
                self.unknown.add(n)
        return run

    def empty(self, p):
        """Partition p's slots to the pool's tail."""
        self.pool.extend(self.part[p])
        self.part[p] = []

    def unlink(self, p, position, count):
        run = self.part[p][position:position + count]
        del self.part[p][position:position + count]
        return run

    # Task 4's settings: 40, 42, 44, 46 and 48.

    def range(self, f, start, count):
        self.filter[f][8:16] = [*(start & 0xFFFFFF).to_bytes(4, "big"), *(count & 0xFFFFFF).to_bytes(4, "big")]

    def subheader(self, f, file, channel, masks, values):
        self.filter[f][2:8] = [file, channel, masks >> 8, masks & 0xFF, values >> 8, values & 0xFF]

    def mode(self, f, m):
        if m & 0x80:
            self.filter[f] = [0] * 16
        else:
            self.filter[f][0] = m

    def connect(self, f, flags, p, g):
        if flags & 1:
            self.clear(0x40 | f) if p == 0xFF else self.pair(0x40 | f, 0xA0 | p)
        if flags & 2:
            self.clear(0x60 | f) if g == 0xFF else self.pair(0x60 | f, g)

    def reset(self, flags, p):
        if not flags:
            self.empty(p)
            return
        for i in range(24):
            if flags & 4:
                self.empty(i)
            if flags & 8:
                self.clear(0x20 | i)
            if flags & 0x10:
                self.filter[i] = [0] * 16
            if flags & 0x20:
                self.clear(i)
            if flags & 0x40:
                self.end[i][2] = 0xA0 | i
            if flags & 0x80:
                self.clear(0x60 | i)

    # Task 4's searches: 52 and 55.

    def actual(self, p, position, count, length):
        """The words 52 counts with the get sector length."""
        if length:
            return count * (0x490, 0x492, 0x498)[length - 1]
        self.clear(0x20 | p)
        sectors = [self.bytes[n] for n in self.part[p][position:position + count]]
        return sum(0x48A if s[15] == 2 and s[18] & 0x20 else 0x400 for s in sectors)

    def search(self, p, position, target):
        """The frame 55 finds and its position: the target, or else the highest below it, from the
        position to the partition's end."""
        self.clear(0x20 | p)
        frames = [(self.frame(self.bytes[n]), i) for i, n in enumerate(self.part[p]) if i >= position]
        for frame, i in frames:
            if frame == target:
                return frame, i
        below = [f for f in frames if 0 < f[0] < target]
        return max(below, key=lambda f: f[0]) if below else (0, 0xFFFF)

    # Task 13's copy and move, and task 12's delete.

    def pairs(self, p, f):
        """The connections of a copy or a move from partition p into filter f."""
        self.pair(0x81, 0x20 | p)
        self.pair(0x89, f)

    def copy(self, p, position, count, f):
        """Copies the sectors that some partition takes. Returns the copies made."""
        self.pairs(p, f)
        made = 0
        for i in range(count):
            n = self.part[p][position + i]
            if self.route(self.bytes[n], 0x89) == 0xFF:
                continue
            c = self.pool.popleft()
            self.bytes[c] = self.bytes[n]
            self.unknown.discard(c)
            if n in self.unknown:
                self.unknown.add(c)
            self.deliver(c, 0x89)
            made += 1
        return made

    def move(self, p, position, count, f):
        self.pairs(p, f)
        for n in self.unlink(p, position, count):
            self.deliver(n, 0x89)

    def erase(self, p, position, count):
        self.pair(0x88, 0x20 | p)
        self.pool.extend(self.unlink(p, position, count))

    # The firmware's memory.

    def compare(self, bd, why):
        """The filters, connections, partitions, pool and slots in the board's memory equal the
        model's."""
        filters = bd.peek(0x0F000420, 16 * 24)
        ends = bd.peek(0x0F0005A0, 4 * 24)
        for f in range(24):
            require(list(filters[16 * f:16 * f + 16]) == self.filter[f], f"{why}: filter {f}")
            require(list(ends[4 * f:4 * f + 4]) == self.end[f],
                    f"{why}: connections {f} {ends[4 * f:4 * f + 4].hex()}, expected {bytes(self.end[f]).hex()}")
        require(list(bd.peek(0x0F000690, 16)) == self.device, f"{why}: the device's connections")
        links = bd.peek(0x0F000354, 256)

        def chain(head, count):
            slots = []
            for _ in range(count):
                slots.append(head)
                head = links[head]
            return slots
        parts = bd.peek(0x0F000600, 6 * 24)
        for p in range(24):
            head, tail, count = parts[6 * p:6 * p + 3]
            expected = self.part[p]
            require(chain(head, count) == expected, f"{why}: partition {p}")
            if expected:
                require(tail == expected[-1] and links[tail] == 0xFF, f"{why}: partition {p}'s tail")
            else:
                require(head == tail == 0xFF, f"{why}: partition {p} empty")
        head, tail, count = bd.peek(0x0F000348, 3)
        require(chain(head, count) == list(self.pool), f"{why}: the free pool")
        require(tail == self.pool[-1] if self.pool else head == tail == 0xFF, f"{why}: the pool's tail")
        require(bd.peek16(0x0F000350) == self.buffered(), f"{why}: the count of buffered sectors")
        for n in (n for p in self.part for n in p):
            size = 24 if n in self.unknown else 0x930
            require(bd.peek(slot(n), size) == bytes(self.bytes[n][:size]), f"{why}: slot {n}'s bytes")


def sector(f, mode, subheader=(0, 0, 0, 0)):
    """A whole sector as the host puts it with put length 3: sync, the header of frame f with the
    mode, for mode 2 the subheader twice, then bytes that depend on the frame."""
    s = bytearray(0x930)
    s[1:11] = b"\xff" * 10
    s[12:16] = bytes([bcd(f // 4500), bcd(f % 4500 // 75), bcd(f % 75), mode])
    for i in range(16, 0x930):
        s[i] = (i * 7 + f * 3) & 0xFF
    if mode == 2:
        s[16:20] = s[20:24] = bytes(subheader)
    return bytes(s)
