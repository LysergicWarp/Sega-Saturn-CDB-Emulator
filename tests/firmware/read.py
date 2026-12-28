"""Task 5's reads of a data track on CDB104 and CDB105, on a bench at the sector correction's layer,
with commands 30 to 32, which connect the CD device to a filter.

- The drive is started through the link on a disc with data track 1 and audio track 2, and 10 reads
  from it. Two sector pulses lock the decoder, each sector then comes on DMA channel 0 with the
  decoder's status, and compare match B posts it to task 5.
- The delivery gate: closed, the sectors go back to the pool. E0 on a disc without the Saturn
  identifier opens it, and they reach partition 0 through filter 0, for 61 and 62 to get and delete.
- The approach to the first frame, attempts from other frames, breaks in the sequence, the retries
  that 04 sets, the forms of mode 2 and the buffer full and free again.
- Task 1 corrects a sector while others arrive: the cases that need it still correcting stop it after
  its first P pass, and each later event returns to it there.
- Task 5 entered at its wake with a message: those it ignores, and the ends of a correction with the
  result set in memory.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses and the slots task 1 took, and the area's instructions the cases reach.
"""
from .bench import (CHCR0, CHCR0_ARMED, DECODER_ENABLES, HIRQ, IRQ7, Bench, drive_command, hex_words, msf, partition,
                    point, qpos, require, run_test, slot)
from .state import CURRENT, poke32
from .transfer import STOPS, end, erase, open_transfer

# Task 5's queue, with its state at +4 and its flags at +5, and the decoder's control word.
QUEUE = 0x0F000314
DECODER_CONTROL = 0x0A00001A
# Task 5's wait for a message and where it wakes with one, task 1's start on a slot and the end of its
# first P pass, and the subcode's interrupt.
TASK5_WAIT, TASK5_WAKE = 0x45E0, 0x45E2
CORRECTION, FIRST_PASS, SUBCODE = 0x63F2, 0x64A4, 0x5CB8
# What each sector of a stream posts: itself to task 5 and its position to task 6.
STREAM = (0x05840010, 0x06050003)


def data(status, fad):
    """A report from the disc's data track 1, which starts at frame 150."""
    return qpos(status, 0x41, 1, 1, fad, 150)


PAUSED = data(0x46, 150)
LEAD_IN = (point(0x41, 0x01, 150), point(0x01, 0x02, 20000), [0x04, 0x41, 0, 0xA0, 0, 0, 0, 0, 0x01, 0, 0],
           [0x04, 0x01, 0, 0xA1, 0, 0, 0, 0, 0x02, 0, 0], point(0x01, 0xA2, 60000))


class ReadBench(Bench):
    """A bench that keeps the message and the slot of each sector task 1 takes."""

    def __init__(self, board, name="correction"):
        super().__init__(board, name, STOPS)
        self.corrections = []

    def events(self):
        events = super().events()
        events[CORRECTION] = lambda b: self.corrections.append((b.cpu().r[11], b.peek8(0x0F00071B)))
        return events

    def state(self):
        return self.bd.peek8(QUEUE + 4)

    def flags(self):
        return self.bd.peek8(QUEUE + 5)

    def posted_beside(self, routine, messages, why):
        """The messages posted since the last look, the routine ones left out."""
        self.posts[:] = [p for p in self.posts if p[1] not in routine]
        self.posted(messages, why)


class RequestBench(ReadBench):
    """A bench for the requests task 7 serves with reads of its own."""

    def posted(self, messages, why):
        """The messages posted since the last look, without task 5's own and what a read's sectors and
        its stop post to task 6."""
        self.posts[:] = [p for p in self.posts if p[1] >> 24 != 5 and p[1] not in (0x06050003, 0x06050001)]
        super().posted(messages, why)

    def taken(self, *messages):
        """How many of the messages were posted since the last look, which leaves the others."""
        n = len(self.posts)
        self.posts[:] = [p for p in self.posts if p[1] not in messages]
        return n - len(self.posts)


# Sectors.

def raw(fad, mode):
    """A raw sector: sync, the header of frame fad with the mode, and bytes that depend on the frame."""
    s = bytearray(0x930)
    s[1:11] = b"\xff" * 10
    s[12:16] = bytes([*msf(fad), mode])
    for i in range(16, 0x930):
        s[i] = (i * 7 + fad) & 0xFF
    return s


def mode2(fad, submode, edc, equal=True):
    """A mode 2 sector of file 1, channel 0, with the submode in both copies of the subheader, or
    different copies. Bit 5 of the submode selects form 2. Form 2's EDC word is zero or not."""
    s = bytearray(0x930)
    s[1:11] = b"\xff" * 10
    s[12:16] = bytes([*msf(fad), 2])
    for i in range(24, 0x930):
        s[i] = (i * 5 + fad) & 0xFF
    s[16:24] = bytes([1, 0, submode, 0, 1, 0, submode ^ (0 if equal else 1), 0])
    s[0x92C:0x930] = bytes(i & 0xFF for i in range(0x92C, 0x930)) if edc else bytes(4)
    return s


def partition_is(b, sectors):
    """Partition 0 holds the sectors, from their headers on."""
    slots = partition(b, 0)
    require(len(slots) == len(sectors), f"partition 0: {len(slots)} sectors of {len(sectors)}")
    for n, s in zip(slots, sectors):
        require(b.bd.peek(slot(n) + 12, 0x930 - 12) == bytes(s[12:]), f"the sector in slot {n}")


def partition0(b, *frames):
    partition_is(b, [raw(f, 1) for f in frames])


# The parts of a read.

def startup(b):
    b.start_drive(PAUSED, LEAD_IN)
    require(b.bd.peek32(0x09000068) == 0x41000096 and b.bd.peek32(0x0900006C) == 0x01004E20, "both tracks in the TOC")


def read_start(b, target, mode, first=0, sent=-1, interval=0x411A, speed=2):
    """The staged read goes out from frame sent, the one before the target by default. The drive
    reports reading at frame first, task 6 starts delivery with the mode, two pulses the interval
    apart lock the decoder and the sector of frame first arrives. Without an interval it ends where
    task 5 waits for the pulses."""
    bd = b.bd
    if sent < 0:
        sent = target - 1
    first = first or sent
    require(bd.peek8(0x0F0002A5) == 4, "read staged")
    b.sends(drive_command(0x06, sent >> 16, sent >> 8 & 0xFF, sent & 0xFF, speed=speed), PAUSED, f"read from {sent}")
    b.frame(data(0x36, first))
    require(bd.peek8(0x0F0002A5) == 12 and bd.peek32(0x0F0002B8) == target and b.state() == 1,
            "drive state 12, task 5 waits for pulses")
    require(bd.peek16(DECODER_ENABLES) == 0x10 and bd.peek16(DECODER_CONTROL) & 7 == 2,
            "sector pulse enabled, decoder bits 2")
    b.posted([0x05060000 | mode], "delivery started")
    if not interval:
        return
    b.lock(interval)
    require(b.state() == 2 and bd.peek16(CHCR0) == CHCR0_ARMED and bd.peek16(DECODER_CONTROL) & 7 == 7
            and bd.peek16(DECODER_ENABLES) == 0, "locked, DMA armed")
    b.posted([0x05800012], "lock posted")
    b.sector(raw(first, 1))
    require(b.state() == 2 and bd.peek32(QUEUE + 32) == first, "first sector kept")
    b.posted([0x05840010], "sector posted")


def open_gate(b):
    """E0 subcode 0 on a disc without the Saturn identifier: 15 sectors from 150 end the header scan
    with result 2, which leaves the delivery gate open, then the seek back to 150."""
    bd = b.bd
    b.host(0xE000, 0, 0x0500, 0)
    require(bd.peek8(0x0907ADCB) == 3 and bd.peek32(0x0F0002BC) == 150, "header scan requested")
    b.posted([0x07810008, 0x06070002], "E0 request")
    read_start(b, 150, 1)
    for f in range(150, 165):
        at(b, f)
    b.host(0xE100)
    require(bd.peek16(0x0F000786) == 0x0002 and bd.peek8(0x0F000788) == 0xFF and bd.peek8(0x0F0007B0) == 0
            and bd.peek8(0x0F000690) == 0xFF and bd.peek8(0x0F000470) == 0, "result 2, gate open, device disconnected")
    require(bd.peek16(0x0F000350) == 0 and b.state() == 0, "sectors released, read stopped")
    b.sends(drive_command(0x09, 0, 0, 0x96, speed=2), PAUSED, "seek back to 150")
    b.frame(PAUSED)
    b.frame(PAUSED)
    require(bd.peek8(0x0F0002A5) == 5, "paused at 150")
    b.posts.clear()


def at(b, f, s=None, status=0):
    """The drive reports frame f, then a sector arrives with the decoder's status: frame f's in mode 1,
    or s."""
    b.frame(data(0x36, f))
    b.sector(raw(f, 1) if s is None else s, status)


def play(b, first, count):
    """30 connects device 0 to filter 0, 10 plays count frames from first."""
    b.host(0x3000)
    b.host(0x1080 | first >> 16, first & 0xFFFF, 0x0080, count)
    b.posted([0x05810030, 0x06810004], "connect and play")


def reading(b, count=5, first=0):
    """The drive started, the gate open, and count frames from 1000 read until the first sector, of
    frame first or the one before the target."""
    startup(b)
    open_gate(b)
    play(b, 1000, count)
    read_start(b, 1000, 0, first)


def settings(b, flags, cr4):
    """04 at idle, where task 6 drops the pause it posts: the low byte of CR1 to 0x0f00025c, CR4's
    bytes to 0x0f000262 (correction) and 0x0f000263 (retries)."""
    b.host(0x0400 | flags, 0xFFFF, 0, cr4)
    b.posted([0x06810008], "pause dropped in drive state 0")
    require(b.bd.peek8(0x0F00025C) == flags and (cr4 == 0xFFFF or b.bd.peek16(0x0F000262) == cr4), "settings stored")


def streaming(b, flags, cr4, count=5):
    settings(b, flags, cr4)
    reading(b, count)
    require(b.bd.peek8(0x0F00025C) == flags and b.bd.peek16(0x0F000262) == cr4, "settings kept through startup and E0")


# Task 1 held at the end of its first P pass, as when later sectors arrive while it corrects. A sector is
# frame f's in mode 1, or s.

def held(b):
    require(b.exit == FIRST_PASS and b.bd.peek32(CURRENT) == b.record(1), "task 1 at the end of its first P pass")


def first_pass(b, f, status, s=None):
    b.frame(data(0x36, f))
    b.dma0(raw(f, 1) if s is None else s, status)
    b.deferred(at=FIRST_PASS)
    held(b)


def held_sector(b, f, status, s=None):
    b.frame(data(0x36, f), FIRST_PASS)
    b.dma0(raw(f, 1) if s is None else s, status, FIRST_PASS)
    held(b)
    b.deferred(at=FIRST_PASS)
    held(b)


def correcting(b):
    """Task 1 on the sector of frame 1000, those of 1001 and 1002 with errors too, 1003's without."""
    streaming(b, 0, 0x0080)
    first_pass(b, 1000, 0x0001)
    held_sector(b, 1001, 0x0001)
    held_sector(b, 1002, 0x0001)
    held_sector(b, 1003, 0)
    b.posts.clear()


def task5(b, message):
    """Task 5 entered at its wake with a message, until it waits again."""
    b.wake(5, TASK5_WAKE, message, TASK5_WAIT, r7=QUEUE)


def corrected(b, result):
    """Task 1's message that it is done, with the result word at 0x0f000718."""
    b.bd.poke(0x0F000718, result)
    task5(b, 0x05010011)


def empty_pool(b):
    b.bd.poke(0x0F000348, b"\xff\xff\x00")


# Connections and delivery.

def connection_commands(b):
    bd = b.bd
    s = b.status_byte()
    require(b.host(0x3100) == [s << 8, 0, 0xFF00, 0], "31: no connection")
    require(b.host(0x3200) == [s << 8, 0, 0xFF00, 0], "32: no destination")
    b.host(0x3000, 0, 0x0000, 0)
    b.posted([0x05810030], "connect request")
    require(bd.peek8(0x0F000344) == 0 and bd.peek8(0x0F000690) == 0, "device 0 feeds filter 0")
    require(b.host(0x3100) == [s << 8, 0, 0x0000, 0], "31: filter 0")
    b.host(0x3000, 0, 0xFF00, 0)
    b.posted([0x05810030], "disconnect request")
    require(bd.peek8(0x0F000690) == 0xFF, "disconnected")
    require(b.host(0x3000, 0, 0x1800, 0)[0] >> 8 == 0xFF and b.host(0x3300)[0] >> 8 == 0xFF, "24 and 33 rejected")
    b.posted([], "nothing posted")


def gate_closed(b):
    bd = b.bd
    startup(b)
    play(b, 1000, 5)
    read_start(b, 1000, 0)
    b.sector(raw(1000, 1))
    b.posted([0x05840010, 0x06050003, 0x06050003], "synchronized at the target")
    require(b.state() == 4 and bd.peek32(0x0F0002B0) == 1000 and bd.peek8(0x0F000690) == 0xFF
            and bd.peek8(0x0F00034A) == 200 and bd.peek8(QUEUE + 15) == 0xFF, "streaming, sector returned to the pool")
    b.frame(data(0x36, 1001))
    require(bd.peek8(0x0F0002A5) == 6 and bd.peek8(0x0F00028A) == 3, "target reached: drive state 6, host status 3")
    for f in range(1001, 1004):
        b.sector(raw(f, 1))
        b.posted([0x05840010, 0x06050003], "streaming")
    b.sector(raw(1004, 1))
    b.posted([0x05840010, 0x06050003, 0x06050001], "end of the range")
    require(b.state() == 0 and bd.peek32(QUEUE + 44) == 1005 and bd.peek32(0x0F0002AC) == 0x80000000 | 1005
            and bd.peek8(0x0F00034A) == 200, "read ended")
    # The stop masks CHCR0 with an immediate that is zero-extended, so its upper byte clears with DE.
    require(bd.peek16(CHCR0) == 0x006C and bd.peek16(DECODER_ENABLES) == 0 and bd.peek16(DECODER_CONTROL) & 7 == 0,
            "DMA and decoder stopped")
    s = b.status_byte()
    require(b.host(0x3200) == [s << 8, 0, 0xFF00, 0], "32: no destination")


def into_partition(b):
    bd = b.bd
    reading(b)
    for f in range(1000, 1004):
        b.sector(raw(f, 1))
    require(bd.peek8(0x0F000690) == 0 and bd.peek8(QUEUE + 15) == 0 and bd.peek32(0x0F0002AC) == 0x80000000 | 1004,
            "delivered through filter 0")
    partition0(b, 1000, 1001, 1002, 1003)
    b.sector(raw(1004, 1))
    b.posted([0x05840010, 0x06050003, 0x06050003] + [0x05840010, 0x06050003] * 4 + [0x06050001],
             "five sectors, then the end")
    partition0(b, 1000, 1001, 1002, 1003, 1004)
    require(bd.peek16(0x0F000350) == 5 and bd.peek8(0x0F00034A) == 195, "five buffered, pool 195")
    s = b.status_byte()
    require(b.host(0x3200) == [s << 8, 0, 0x0000, 0], "32: partition 0")


def then_get(b):
    bd = b.bd
    reading(b)
    for f in range(1000, 1005):
        b.sector(raw(f, 1))
    b.posts.clear()
    partition0(b, 1000, 1001, 1002, 1003, 1004)
    open_transfer(b, 0x6100, 0, 0x0000, 0xFFFF)
    for _ in range(5):
        b.dma_end()
    sent = b"".join(raw(f, 1)[16:16 + 2048] for f in range(1000, 1005))
    require(hex_words(b.host_words) == sent.hex(), "the five sectors' data to the host")
    end(b, 0x1400)
    require(bd.peek8(0x0F000602) == 5, "sectors kept")
    erase(b, 0, 0, 0xFFFF)
    require(bd.peek8(0x0F000602) == 0 and bd.peek8(0x0F00034A) == 200 and bd.peek16(0x0F000350) == 0,
            "partition 0 empty, 200 free slots")


# The way to the target.

def approach(b):
    bd = b.bd
    reading(b, 3, 995)
    b.sector(raw(996, 1))
    require(b.state() == 3 and bd.peek32(QUEUE + 40) == 997 and bd.peek32(0x0F0002B0) == 996, "approaching, position 996")
    for f in (997, 998, 999):
        b.sector(raw(f, 1))
    require(b.state() == 3 and bd.peek32(QUEUE + 40) == 1000 and bd.peek8(0x0F000602) == 0,
            "nothing delivered before the target")
    b.sector(raw(1000, 1))
    require(b.state() == 4 and bd.peek32(0x0F0002B0) == 1000, "streaming from the target")
    partition0(b, 1000)
    b.posted([0x05840010, 0x06050003, 0x05840010, 0x05840010, 0x05840010, 0x05840010, 0x06050003],
             "positions at the pair and the target")


def approach_mismatch(b):
    bd = b.bd
    reading(b, 3, 996)
    for f in (997, 998, 999):
        at(b, f)
    at(b, 1000, raw(1001, 1))
    b.posted([0x05840010, 0x06050003, 0x05840010, 0x05840010, 0x05840010, 0x06050004], "attempt")
    require(b.state() == 0 and bd.peek8(QUEUE + 9) == 1 and bd.peek8(0x0F0002A4) == 0 and bd.peek32(0x0F0002B0) == 1000
            and bd.peek32(0x0F0002B4) == 1000 and bd.peek8(0x0F0002A7) & 0x14 == 0x14, "attempt 1, offset 0")
    read_start(b, 1000, 8)
    require(bd.peek8(QUEUE + 9) == 1, "attempt count kept")
    at(b, 1000)
    require(b.state() == 4 and bd.peek8(QUEUE + 9) == 0, "streaming, attempts cleared")
    partition0(b, 1000)


def away(first):
    """The drive lands past the target, or too far before it to wait."""
    def body(b):
        reading(b, 3, first)
        b.sector(raw(first + 1, 1))
        b.posted([0x05840010, 0x06050003, 0x06050004], "position, then an attempt")
        require(b.state() == 0 and b.bd.peek32(0x0F0002B0) == first + 1, f"attempt from {first + 1}")
        require(first < 1000 or b.bd.peek8(QUEUE + 9) == 1, "attempt 1")
    return body


def sequence_break(b):
    bd = b.bd
    reading(b)
    at(b, 1000)
    at(b, 1001)
    at(b, 1002, raw(1003, 1))
    b.posted([0x05840010, 0x06050003, 0x06050003, 0x05840010, 0x06050003, 0x05840010, 0x06050004],
             "stream, then an attempt")
    require(b.state() == 0 and bd.peek32(0x0F0002B0) == 1000 and bd.peek32(0x0F0002B4) == 1002
            and bd.peek8(0x0F0002A4) == 2, "attempt, offset +2, resume from 1002")
    partition0(b, 1000, 1001)
    read_start(b, 1002, 8, 0, 1003)
    at(b, 1004)
    b.posted([0x05840010, 0x06050003, 0x06050004], "position, then an attempt")
    require(b.state() == 0 and bd.peek32(0x0F0002B0) == 1005 and bd.peek8(0x0F0002A4) == 0xFF
            and bd.peek8(QUEUE + 9) == 2, "overshoot, offset -1")
    read_start(b, 1002, 8, 0, 1000)
    at(b, 1001)
    at(b, 1002)
    require(b.state() == 4, "streaming")
    partition0(b, 1000, 1001, 1002)


def attempts_exhausted(b):
    bd = b.bd
    startup(b)
    open_gate(b)
    play(b, 1000, 3)
    for attempt in range(1, 18):
        offset = bd.peek8(0x0F0002A4)
        read_start(b, 1000, 0 if attempt == 1 else 8, 1001, 999 + offset - (offset >> 7) * 256)
        at(b, 1002)
        if attempt <= 16:
            b.posted_beside(STREAM, [0x06050004], f"attempt {attempt}")
    b.posted_beside(STREAM, [0x06050002], "read error")
    require(b.state() == 0 and bd.peek8(0x0F0002A7) & 8 and bd.peek8(0x0F0002A5) == 10,
            "read error, pause in drive state 10")
    b.sends(drive_command(0x08, speed=2), PAUSED, "pause")
    b.frame(data(0x46, 1002))
    require(b.host(0x0000) == [0x09FF, 0xFFFF, 0xFFFF, 0xFFFF], "00 answers status 9")


# Errors the decoder reports, with 04's settings.

def no_retries(b):
    streaming(b, 0, 0x8000)
    at(b, 1000)
    b.posts.clear()
    b.sector(raw(1001, 1), 0x0001)
    b.posted([0x05840010, 0x06050003, 0x06050002], "read error")
    require(b.state() == 0 and b.flags() == 0 and b.bd.peek8(QUEUE + 11) == 1, "stopped, flags cleared, mode 1")
    partition0(b, 1000)


def retry_without_limit(b):
    bd = b.bd
    streaming(b, 0, 0x8080)
    at(b, 1000)
    b.sector(raw(1001, 1), 0x0001)
    b.posted_beside(STREAM, [0x06050000], "retry")
    require(b.state() == 0 and b.flags() & 0x10 and bd.peek32(0x0F0002B4) == 1001 and bd.peek8(QUEUE + 8) == 0,
            "retry from 1001")
    # Task 6's offset is its last report, 1000, less the last position, 1001: the read goes out from 999.
    read_start(b, 1001, 2, 0, 999)
    at(b, 1000)
    at(b, 1001)
    require(b.state() == 4 and not b.flags() & 0x10, "streaming, retry flag cleared")
    partition0(b, 1000, 1001)


def one_retry(retry):
    """One retry, after which the sector ends the read, or with bit 6 of the retry byte is delivered."""
    def body(b):
        streaming(b, 0, retry)
        at(b, 1000)
        b.sector(raw(1001, 1), 0x0001)
        b.posted_beside(STREAM, [0x06050000], "retry")
        require(b.bd.peek8(QUEUE + 8) == 1, "error count 1")
        read_start(b, 1001, 2, 0, 999)
        at(b, 1000)
        at(b, 1001, status=0x0001)
        if retry & 0x40:
            b.posted_beside(STREAM, [], "delivered")
            require(b.state() == 4, "streaming")
            partition0(b, 1000, 1001)
        else:
            b.posted_beside(STREAM, [0x06050002], "read error")
            partition0(b, 1000)
    return body


def mode2_forms(b):
    bd = b.bd
    streaming(b, 0, 0x8000, 6)
    sectors = [mode2(1000, 0x08, True), mode2(1001, 0x20, True), mode2(1002, 0x20, False), raw(1003, 0),
               mode2(1004, 0x20, True)]
    at(b, 1000, sectors[0])
    require(bd.peek8(QUEUE + 11) == 1, "form 1")
    at(b, 1001, sectors[1], 0x0002)
    require(bd.peek8(QUEUE + 11) == 2, "form 2, bit 1 not in its mask")
    at(b, 1002, sectors[2], 0x0004)
    at(b, 1003, sectors[3], 0x0001)
    require(bd.peek8(QUEUE + 11) == 0, "mode 0, mask 0x20")
    at(b, 1004, sectors[4], 0x0004)
    require(b.state() == 4, "form 2 error delivered")
    partition_is(b, sectors)


def form2_retried(b):
    streaming(b, 0x08, 0x8000)
    at(b, 1000, mode2(1000, 0x20, True), 0x0004)
    b.posted_beside(STREAM, [0x06050002], "read error")


def subheader_differs(b):
    streaming(b, 0, 0x8000)
    at(b, 1000, mode2(1000, 0x08, True, False))
    b.posted_beside(STREAM, [0x06050002], "read error")


def no_subheader_check(b):
    streaming(b, 0x04, 0x8000)
    s = mode2(1000, 0x08, True, False)
    at(b, 1000, s, 0x0002)
    require(b.state() == 4 and b.bd.peek8(QUEUE + 11) == 0, "delivered, form 0")
    partition_is(b, [s])
    at(b, 1001, mode2(1001, 0x08, True), 0x0020)
    b.posted_beside(STREAM, [0x06050002], "read error for mask 0x20")


def correction(b):
    """A pause while task 1 corrects: the read stops, the queue is flushed and task 1 starts again."""
    bd = b.bd
    streaming(b, 0, 0x0080)
    first = bd.peek8(QUEUE + 13)
    first_pass(b, 1000, 0x0001)
    require(b.corrections == [(0x01050010, first)], "slot of 1000 to task 1")
    require(b.flags() & 0x0C == 0x0C, "correction running")
    second = bd.peek8(QUEUE + 13)
    held_sector(b, 1001, 0x0001)
    require(bd.peek8(0x0F0006A0 + second // 8) & 1 << second % 8, "slot of 1001 marked")
    held_sector(b, 1002, 0)
    require(bd.peek8(0x0F000602) == 0 and bd.peek8(QUEUE + 2) == 5, "nothing completed, five slots queued")
    b.posts.clear()
    b.host(0x11FF, 0xFFFF, 0, 0)
    b.posted([0x06810008, 0x05060003, 0x06050001], "pause, then the read stops")
    require(b.state() == 0 and b.flags() & 0x0C == 0 and bd.peek8(QUEUE + 2) == 2
            and bd.peek8(0x0F0006A0 + second // 8) == 0, "stopped, queue and bitmap flushed")
    r = b.record(1)
    require(b.visited(0x0E5C) and bd.peek8(r + 1) == 1 and bd.peek32(bd.peek32(r + 8)) == 0x63E0,
            "task 1 started again, waiting")


# Subcode and the sector pulse.

def subcode_play(b, waiting=None):
    """04 turns the subcode on, 10 plays audio track 2 and the drive reports it. waiting(b) runs while
    the play waits for its drive command to go out."""
    settings(b, 0x02, 0xFFFF)
    startup(b)
    b.host(0x1080, 20000, 0x0080, 10)
    b.posted([0x06810004], "play")
    if waiting:
        waiting(b)
    b.sends(drive_command(0x06, 0, 0x4E, 0x20), PAUSED, "audio read from 20000")
    b.frame(qpos(0x34, 0x01, 2, 1, 20000, 20000))
    b.posted([0x05060005], "subcode on")


def subcode_on_off(b):
    bd = b.bd
    subcode_play(b)
    require(bd.peek16(DECODER_ENABLES) == 0x20 and bd.peek8(0x0F0006DD) == 1 and bd.peek8(0x0F0006E2) == 0xFE,
            "subcode interrupt enabled")
    b.host(0x11FF, 0xFFFF, 0, 0)
    b.posted([0x06810008, 0x05060007], "pause, subcode off")
    require(bd.peek16(DECODER_ENABLES) == 0 and bd.peek8(0x0F0006DD) == 0, "subcode interrupt disabled")


def subcode_interrupt(b):
    bd = b.bd
    subcode_play(b)
    require(bd.peek16(DECODER_ENABLES) & 0x20, "subcode interrupt enabled")
    bd.timer_counter(4, 0x1000)
    start = bd.log_count()
    bd.decoder_flags(0x20)
    b.run({SUBCODE})
    require(IRQ7 in b.interrupts(start) and b.exit == SUBCODE and bd.peek8(0x0F0006DE) == 0x20, "subcode flag taken")


def pulse_single_speed(b):
    bd = b.bd
    settings(b, 0x10, 0xFFFF)
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0, interval=0, speed=1)
    b.pulse(0x1000)
    require(bd.peek8(0x0F0006DC) == 1 and bd.peek32(0x0F0006E4) == 0x8235 and bd.peek8(0x0F0006DF) == 28,
            "interval and tolerance")
    b.pulse(0x1000 + 0x8235 + 29)
    require(bd.peek8(0x0F0006DC) == 1 and bd.peek8(0x0F0006E3) == 1, "miss")
    b.pulse((0x1000 + 0x8235 + 29 + 0x8235 - 28) & 0xFFFF, overflow=True)
    require(bd.peek8(0x0F0006DC) == 2 and bd.peek16(DECODER_ENABLES) == 0, "locked")
    b.deferred()
    b.posted([0x05800012], "locked")
    require(b.state() == 2, "task 5 locked")


def pulse_double_speed(b):
    bd = b.bd
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0, interval=0)
    b.pulse(0x1000)
    require(bd.peek32(0x0F0006E4) == 0x411A and bd.peek8(0x0F0006DF) == 14, "interval and tolerance")
    b.pulse(0x1000 + 0x411A + 15)
    require(bd.peek8(0x0F0006E3) == 1, "miss")
    b.pulse(0x1000 + 0x411A + 15 + 0x411A - 14)
    require(bd.peek8(0x0F0006DC) == 2, "locked")


def pulse_after_lock(b):
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0, interval=0)
    b.bd.poke(0x0F0006DC, b"\x02")
    b.pulse(0x1000)
    require(b.bd.peek8(0x0F0006DC) == 2 and b.bd.peek16(DECODER_ENABLES) == 0, "pulse disabled")
    b.posted([], "nothing posted")


def two_sectors(b):
    bd = b.bd
    reading(b, 3)
    b.dma0(raw(1000, 1))
    require(bd.peek32(0x0F000240) == 0x05840010 and bd.peek16(CHCR0) == CHCR0_ARMED,
            "first post pending, channel armed again")
    b.dma0(raw(1001, 1))
    require(bd.peek32(0x0F000244) == 0x05840010 and bd.peek16(CHCR0) == 0x4368, "second post pending, channel off")
    b.deferred()
    b.posted([0x05840010, 0x05840010], "both posted")
    require(bd.peek32(0x0F000240) == 0 and bd.peek32(0x0F000244) == 0 and b.state() == 2
            and bd.peek32(QUEUE + 32) == 1001, "1001 seen twice")


def mode_byte(b):
    bd = b.bd
    reading(b)
    at(b, 1000)
    at(b, 1001, raw(1001, 2), 0x0040)
    require(b.state() == 4 and bd.peek8(QUEUE + 10) == 1 and bd.peek8(QUEUE + 7) == 1, "mode 1 kept")
    # The two frames' sectors with mode 1 in both headers.
    partition0(b, 1000, 1001)


# The buffer full.

def full(b):
    """200 sectors fill the buffer: 8 to 0x0a00001e, the buffer-full byte and 06040001, on which task
    6 holds the read and task 5 stops."""
    reading(b, 400)
    for f in range(1000, 1200):
        at(b, f)
    require(b.bd.peek16(0x0F000350) == 200 and b.bd.peek8(0x0F00034B) == 0xFF, "200 buffered, buffer full")
    b.posted_beside(STREAM, [0x06040001, 0x05060009, 0x06050001], "buffer full, hold")


def buffer_full(b):
    bd = b.bd
    full(b)
    require(b.state() == 0 and b.flags() & 0x60 == 0x60 and bd.peek8(0x0F0002A5) == 10, "held")
    b.host(0x1080, 1300, 0x0080, 5)
    b.posted([0x06810004, 0x05060003, 0x06050001], "play, task 5 told to stop")
    require(bd.peek8(0x0F0002A5) == 4 and b.staged()[0] == 0x06, "read staged")
    b.sends(b.staged(), PAUSED, "read")
    b.frame(data(0x36, 1299))
    b.posted([0x05060000, 0x06040001, 0x05060009, 0x06050001], "read start finds the buffer full")
    require(b.state() == 0 and b.flags() & 0x20, "stopped with flag 5")


def buffer_released(b):
    bd = b.bd
    full(b)
    s = b.status_byte()
    require(b.host(0x6200, 0, 0x0000, 0xFFFF)[0] >> 8 == s, "62 answered")
    require(bd.peek8(0x0F00034B) == 0 and bd.peek16(0x0F000350) == 0 and bd.peek32(0x0F0002C0) == 1200
            and bd.peek8(0x0F00034A) == 200, "buffer free, continue from 1200")
    b.posted([0x0C810062, 0x06040000], "delete to task 12, buffer free, nothing to task 5")
    read_start(b, 1200, 6)
    at(b, 1200)
    require(b.state() == 4 and bd.peek8(0x0F000602) == 1, "streaming into the empty partition")


def no_slot_at_read_start(b):
    startup(b)
    play(b, 1000, 3)
    empty_pool(b)
    b.sends(b.staged(), PAUSED, "read")
    b.frame(data(0x36, 999))
    b.posted([0x05060000, 0x06040001, 0x05060009, 0x06050001], "buffer full at the read start, task 6 holds")
    require(b.bd.peek8(0x0F00034B) == 0xFF and b.state() == 0, "buffer-full byte")
    require(8 in b.written(HIRQ), "8 to 0x0a00001e")


def no_slot_at_synchronization(b):
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0, 996)
    empty_pool(b)
    b.sector(raw(997, 1))
    b.posted_beside(STREAM, [0x06040001, 0x05060009, 0x06050001], "buffer full, task 6 holds")
    require(b.bd.peek8(0x0F00034B) == 0xFF, "buffer-full byte")


def no_slot_while_streaming(b):
    startup(b)
    play(b, 1000, 5)
    read_start(b, 1000, 0)
    at(b, 1000)
    empty_pool(b)
    b.posts.clear()
    at(b, 1001)
    b.posted_beside(STREAM, [0x06040001, 0x05060009, 0x06050001], "buffer full, task 6 holds")


def no_slot_while_correcting(b):
    correcting(b)
    empty_pool(b)
    held_sector(b, 1004, 0)
    require(b.flags() & 2 and not b.bd.peek16(CHCR0) & 1 and b.bd.peek16(DECODER_ENABLES) == 0, "held for a slot")


# Task 5 entered at its wake.

def ignores(message):
    def body(b):
        before = b.bd.peek(0x0F000000, 0x1000)
        task5(b, message)
        require(b.bd.peek(0x0F000000, 0x1000) == before, "nothing changed")
        b.posted([], "nothing posted")
    return body


def sector_in_state_1(b):
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0, interval=0)
    poke32(b.bd, QUEUE + 24, slot(0))
    task5(b, 0x05840010)
    require(b.state() == 0 and b.bd.peek16(DECODER_ENABLES) == 0, "stopped")


def read_start_while_active(b):
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0)
    task5(b, 0x05060000)
    require(b.state() == 1 and b.flags() == 0x40 and b.bd.peek16(DECODER_ENABLES) == 0x10, "stopped, then started again")


def hold_buffer_not_full(b):
    startup(b)
    play(b, 1000, 3)
    read_start(b, 1000, 0)
    at(b, 1000)
    b.posts.clear()
    task5(b, 0x05060009)
    b.posted([0x06050001, 0x06040000], "hold, then continue")
    require(b.bd.peek32(0x0F0002B4) == 1001 and b.flags() & 0x20, "next frame 1001, flag 5")


def done_next_slot(b):
    correcting(b)
    corrected(b, b"\x00\x00")
    require(b.bd.peek8(0x0F000602) == 1 and len(b.corrections) == 1, "1000 completed")
    b.posted([0x01050010], "next slot to task 1")


def done_all(b):
    correcting(b)
    for _ in range(3):
        corrected(b, b"\x00\x00")
    require(b.bd.peek8(0x0F000602) == 4 and b.flags() & 0x0C == 0 and b.bd.peek8(QUEUE + 2) == 2,
            "all completed, correction over")


def done_uncorrectable(b):
    correcting(b)
    corrected(b, b"\x00\x80")
    b.posted([0x06050000], "retry")


def done_retries_used(b):
    correcting(b)
    b.bd.poke(0x0F000263, b"\x41")
    b.bd.poke(QUEUE + 8, b"\x01")
    corrected(b, b"\x80\x00")
    require(b.bd.peek8(0x0F000602) == 1, "completed")


def done_held(b):
    correcting(b)
    b.bd.poke(QUEUE + 5, bytes([b.flags() | 2]))
    for _ in range(3):
        corrected(b, b"\x00\x00")
    b.posted_beside((0x01050010, 0x07040000), [0x06050004], "read again")


def done_end(b):
    correcting(b)
    poke32(b.bd, 0x0F000284, 1001)
    corrected(b, b"\x00\x00")
    b.posted([0x06050001], "end")
    require(b.state() == 0, "stopped")


POOL = "reset, the free pool emptied on the way"
WAKE = f"reset, task 5 entered at 0x{TASK5_WAKE:04x} on the way"
CASES = [
    ("connection-commands", "reset", connection_commands),
    ("read-gate-closed", "reset", gate_closed),
    ("read-into-partition", "reset", into_partition),
    ("read-then-get", "reset", then_get),
    ("read-approach", "reset", approach),
    ("read-approach-mismatch-resumes", "reset", approach_mismatch),
    ("read-overshoot", "reset", away(1001)),
    ("read-far-before-target", "reset", away(900)),
    ("read-sequence-break", "reset", sequence_break),
    ("read-attempts-exhausted", "reset", attempts_exhausted),
    ("read-error-no-retries", "reset", no_retries),
    ("read-error-retry-without-limit", "reset", retry_without_limit),
    ("read-error-one-retry", "reset", one_retry(0x8001)),
    ("read-error-one-retry-then-deliver", "reset", one_retry(0x8041)),
    ("read-mode2-forms", "reset", mode2_forms),
    ("read-mode2-form2-errors-retried", "reset", form2_retried),
    ("read-mode2-subheader-differs", "reset", subheader_differs),
    ("read-mode2-no-subheader-check", "reset", no_subheader_check),
    ("read-correction", "reset", correction),
    ("subcode-on-off", "reset", subcode_on_off),
    ("pulse-single-speed", "reset", pulse_single_speed),
    ("pulse-double-speed", "reset", pulse_double_speed),
    ("two-sectors-one-deferred-post", "reset", two_sectors),
    ("read-buffer-full", "reset", buffer_full),
    ("read-buffer-released", "reset", buffer_released),
    ("read-mode-byte-rewritten", "reset", mode_byte),
    ("subcode-interrupt-stops", "reset", subcode_interrupt),
]
CASES += [(f"task5-ignores-{m:08x}", f"0x{TASK5_WAKE:04x}, from the idle state", ignores(m))
          for m in (0x05020000, 0x05840011, 0x05800013, 0x05010012, 0x05810031, 0x0506000A, 0x05060004)]
CASES += [
    ("task5-sector-in-state-1", WAKE, sector_in_state_1),
    ("task5-read-start-while-active", WAKE, read_start_while_active),
    ("task5-hold-buffer-not-full", WAKE, hold_buffer_not_full),
    ("pulse-after-lock", "reset, the pulse's state changed on the way", pulse_after_lock),
    ("no-slot-at-read-start", POOL, no_slot_at_read_start),
    ("no-slot-at-synchronization", POOL, no_slot_at_synchronization),
    ("no-slot-while-streaming", POOL, no_slot_while_streaming),
    ("no-slot-while-correcting", POOL, no_slot_while_correcting),
    ("correction-done-next-slot", WAKE, done_next_slot),
    ("correction-done-all", WAKE, done_all),
    ("correction-done-uncorrectable", WAKE, done_uncorrectable),
    ("correction-done-retries-used", WAKE, done_retries_used),
    ("correction-done-held", WAKE, done_held),
    ("correction-done-end", WAKE, done_end),
]


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses],
                corrections=[n for _, n in b.corrections])


def run(context):
    return run_test(context, "read", CASES, ReadBench, figures)
