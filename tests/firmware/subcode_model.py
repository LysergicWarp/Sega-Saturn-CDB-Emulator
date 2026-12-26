"""The R-W subcode the subcode test sends, and a model of what the firmware makes of it.

rw.py has the packs' parity, swaps and interleave. A Source gives the stream frame by frame, with
errors in its packs, frames without an interrupt and block starts out of place. The model follows the
interrupt handler's count of the frames and task 2's decoding, with a decoder of its own: syndromes,
Newton's identities and a search for the two locators. It does not decode a pack with a symbol of more
than six bits, whose result the case gives.
"""
from collections import namedtuple
from dataclasses import dataclass

from .bench import require
from .rw import EXP, LOG, PACK, div, mul, p_parity, p_weight, q_parity, solve, swapped

# The ring's packs, the frames of a block and those of them with a symbol, and the timer's counts from
# a frame to the next.
PACKS, BLOCK, SYMBOLS, INTERVAL = 32, 98, 96, 340
# The decoder's flags: a subcode frame, and the first one of a block.
FRAME, START = 0x20, 0x40
# A pack that could not be corrected.
FAILED = 0x80


def power(k):
    return EXP[k % 63]


# The packs and their errors.

def pack(x):
    """Pack x: symbol 0 of mode 1, item 1, an instruction and 16 data symbols that all follow from x,
    and both parities."""
    u = x + 1000
    s = [0] * PACK
    s[0], s[1] = 0x09, (u * 11 + 6) & 63
    for i in range(4, 20):
        s[i] = (u * 7 + i * 13 + 1) & 63
    q_parity(s)
    p_parity(s)
    return s


def added(s, errors):
    return [a ^ e for a, e in zip(s, errors)]


def errors_at(*errors):
    """An error pattern, each error a symbol and what it is off by."""
    p = [0] * PACK
    for i, v in errors:
        p[i] ^= v
    return p


def looks_like(syndromes, symbols=(6, 9, 13, 17)):
    """Errors in four symbols that give the four P syndromes, those of any other pattern."""
    values = solve([[p_weight(k, i) for i in symbols] for k in range(4)], syndromes)
    require(all(values), "four errors")
    return errors_at(*zip(symbols, values))


def beyond(*errors):
    """The P syndromes of errors at locators alpha^l, those past 23 outside the pack."""
    return [xor(mul(v, power(k * l)) for l, v in errors) for k in range(4)]


def failing(x, *errors):
    """The errors with two more, at symbols 8 and 12, that make pack x's P parity fail."""
    for v in range(1, 64):
        p = errors_at(*errors, (8, 0x1B), (12, v))
        if decode_p(added(pack(x), p))[0] == FAILED:
            return p
    raise ValueError("no failing pattern")


class Source:
    """The stream: pack x with the errors set for it, or another pack in its place. Symbol n of stream
    pack y is symbol n of pack y - n mod 8 after the swaps, and block b holds stream packs 4b to
    4b + 3."""

    def __init__(self):
        self.errors, self.replaced, self.packs = {}, {}, {}

    def symbol(self, y, n):
        x = y - n % 8
        if x not in self.packs:
            p = self.replaced[x] if x in self.replaced else pack(x)
            self.packs[x] = swapped(added(p, self.errors.get(x, [0] * PACK)))
        return self.packs[x][n]

    def blocks(self, last):
        """The frames of a stream the firmware starts to follow at frame 60 of block -2, up to block
        last. The two frames that end a block raise the flag with its last symbol still there."""
        frames = []
        for block in range(-2, last + 1):
            for k in range(BLOCK):
                j = min(k, SYMBOLS - 1)
                frames.append(Frame(FRAME | START * (k == 0), self.symbol(4 * block + j // PACK, j % PACK), INTERVAL))
        return frames[60:]


@dataclass
class Frame:
    """The decoder's flags, the symbol and the timer's counts since the frame before."""
    flags: int
    symbol: int
    gap: int


def index(block, k):
    """Frame k of a block in Source.blocks."""
    return BLOCK * (block + 2) + k - 60


def lose(frames, i):
    """Frame i raises no interrupt: its time goes to the next one."""
    frames[i + 1].gap += frames[i].gap
    del frames[i]


# The decoder.

def xor(values):
    total = 0
    for v in values:
        total ^= v
    return total


def p_syndromes(s):
    return [xor(mul(v, p_weight(k, i)) for i, v in enumerate(s)) for k in range(4)]


def decode_p(s):
    """Corrects up to two symbols of a pack by its P parity: 0, 1 or 2 for the symbols, or FAILED. The
    second value is whether the pair is one the firmware places outside a search's result."""
    s0, s1, s2, s3 = p_syndromes(s)
    if not any((s0, s1, s2, s3)):
        return 0, False
    d = mul(s0, s2) ^ mul(s1, s1)
    if not d:
        if not s0 or not s1:
            return FAILED, False
        x = div(s1, s0)
        if mul(x, s1) != s2 or mul(x, s2) != s3 or LOG[x] >= PACK:
            return FAILED, False
        s[23 - LOG[x]] ^= s0
        return 1, False
    sum_, product = div(mul(s1, s2) ^ mul(s0, s3), d), div(mul(s1, s3) ^ mul(s2, s2), d)
    logs = [k for k in range(63) if not power(2 * k) ^ mul(sum_, power(k)) ^ product]
    if len(logs) != 2:
        return FAILED, False
    first, second = logs
    outside = second >= PACK
    if outside:
        # The firmware takes the locators' logs from their distance and from the product's log, half
        # their sum plus and minus half the distance. Logs that add up to 63 or more wrap in the
        # product's log, and the pair can come out inside the pack at symbols that hold no error.
        distance = min(second - first, 63 - (second - first))
        if distance >= PACK:
            return FAILED, False
        first = (distance + LOG[product]) >> 1
        second = LOG[product] - first
        if first >= PACK or not 0 <= second < PACK:
            return FAILED, False
    e = div(s1 ^ mul(s0, power(first)), sum_)
    s[23 - second] ^= e
    s[23 - first] ^= e ^ s0
    return 2, outside


def decode_q(s):
    """Corrects one of symbols 0 to 3 by the Q parity: 0, 1 or FAILED."""
    s0 = xor(s[:4])
    s1 = xor(mul(v, power(3 - i)) for i, v in enumerate(s[:4]))
    if not s0 and not s1:
        return 0
    if not s0 or not s1 or LOG[div(s1, s0)] > 3:
        return FAILED
    s[3 - LOG[div(s1, s0)]] ^= s0
    return 1


# A pack task 2 decoded: its place in the ring and the results of the two parities.
Decoded = namedtuple("Decoded", "slot p q")
# 20's answer: the flags, the pack's place in the ring and its symbols.
Answer = namedtuple("Answer", "flags slot pack")


def failures(decoded):
    return sum(1 for d in decoded if (d.p | d.q) & FAILED)


def slot_of(x):
    """Pack x's place in the ring, when the handler locked at block 0."""
    return (x + 7) % PACKS


class Model:
    """The handler's record, the ring and task 2's state. The handler hunts for a block's start, then
    counts frames by time and stores each symbol where the interleave puts it. Task 2 decodes from its
    next pack up to the handler's, at least one pack for each message."""

    HUNTING, LOCKED = 1, 2
    # Task 2 before its first message, waiting for pack 9, decoding, and past the host's pack.
    OFF, WAITING, DECODING, OVERRUN = range(4)

    def __init__(self):
        self.state = self.done = self.pack = self.symbol = self.frame = self.misses = self.last = 0
        self.next = self.host = 0
        self.task = self.OFF
        self.ring = bytearray(PACKS * PACK)
        self.decoded = []
        # Messages to task 2 it has not taken, and what the cases ask about the stream.
        self.messages = self.outside = self.hunts = self.restarts = self.missed = 0
        # What a pack with a symbol above six bits decodes to: (slot, symbols) to Decoded, the symbols
        # changed in place.
        self.unmodelled = None

    # The interrupt handler.

    def store(self, symbol):
        self.ring[((self.pack + 7 - self.symbol % 8) * PACK + self.symbol) % len(self.ring)] = symbol

    def hunt(self):
        self.pack, self.symbol, self.state, self.frame = (self.pack + 4) & 28, 0, self.HUNTING, 0xFF
        self.hunts += 1

    def next_pack(self):
        self.pack, self.done = (self.pack + 1) % PACKS, 1

    def takes(self, start, symbol, t):
        """A frame at timer count t. Returns whether it completed a pack and posted a message."""
        since, self.last = (t - self.last) & 0xFFFF, t
        if self.state == self.HUNTING:
            if not start:
                return False
            self.frame = (self.frame + 1) & 0xFF
            if self.frame:
                return False
            self.misses, self.state = 0, self.LOCKED
            self.store(symbol)
            return self.posts()
        # The done byte is cleared here alone, so a pack that completes on the frame that starts
        # another hunt is posted when the handler locks again.
        self.done = 0
        since -= 85
        require(since != 16 * INTERVAL, "a time the model covers")
        if not 0 <= since < 16 * INTERVAL:
            self.hunt()
            return False
        frames = 1 if since <= INTERVAL else since // INTERVAL + 1
        self.frame += frames
        if self.frame >= BLOCK:
            self.frame = self.symbol = self.frame - BLOCK
            self.next_pack()
        elif self.frame < SYMBOLS:
            self.symbol += frames
            if self.symbol >= PACK:
                self.symbol -= PACK
                self.next_pack()
        if start and not self.frame:
            self.misses = 0
        elif start and self.frame <= 4:
            self.frame = self.symbol = 0
            self.restarts += 1
        elif start:
            self.missed += 1
            self.misses += 1
            if self.misses == 3:
                self.hunt()
                return False
        self.store(symbol)
        return self.posts()

    def posts(self):
        if not self.done:
            return False
        if (self.pack + 8) % PACKS == self.host:
            self.task = self.OVERRUN
        self.messages += 1
        return True

    # Task 2.

    def decode(self, slot):
        at = PACK * slot
        s = swapped(self.ring[at:at + PACK])
        if max(s) > 63:
            require(self.unmodelled is not None, "symbols of six bits")
            result = self.unmodelled(slot, s)
        else:
            p, outside = decode_p(s)
            result = Decoded(slot, p, decode_q(s))
            self.outside += outside
            if (result.p | result.q) & FAILED:
                s[0] |= FAILED
        self.decoded.append(result)
        self.ring[at:at + PACK] = bytes(s)

    def run_task2(self):
        while self.messages:
            self.messages -= 1
            if self.task == self.OFF:
                self.task = self.WAITING
            if self.task == self.WAITING:
                if self.pack != 9:
                    continue
                self.next = self.host = 8
                self.task = self.DECODING
            while True:
                self.decode(self.next)
                self.next = (self.next + 1) % PACKS
                if self.next == self.pack:
                    break

    def command20(self):
        """20 type 1: None without a pack for the host. The flags are 2 after an overrun and 1 with a
        pack that failed, whose bit in symbol 0 goes."""
        if self.task < self.DECODING or self.host == self.next:
            return None
        slot, at, overrun = self.host, PACK * self.host, self.task == self.OVERRUN
        flags = 2 * overrun | self.ring[at] >> 7
        self.ring[at] &= 63
        self.host = (self.next + 9) % PACKS if overrun else (slot + 1) % PACKS
        self.task = self.DECODING
        return Answer(flags, slot, list(self.ring[at:at + PACK]))
