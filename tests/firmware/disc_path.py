"""The disc check from E0 to its result on a bench, for the tests of the check and of the extension a
disc's header names.

The drive is started through the link. E0's header scan, the four seeks and the three passes of the
sector check then run with the drive's reports and one sector at a time. The sectors of a pass are
built to match a row of the logo in the columns a case gives, and ring.py, on the tables of the ROM
under test, gives what the firmware makes of them.
"""
from dataclasses import dataclass
from functools import lru_cache

from cdblock import _scripts, binding

from .bench import HIRQ, bcd, drive_command, point, require
from .read import RequestBench, data, raw

ring = _scripts.load("ring", "ring")

COLUMNS = ring.LOGO_COLUMNS
ALL = [True] * COLUMNS
# The frame buffer, and the part of it a pass compares with a row of the logo.
FRAMES = 0x09078530
COMPARED = FRAMES + ring.COMPARE_START
SCRAMBLED = 0x09077C00
# Task 5 past a sector's completion.
COMPLETED = 0x4896
# Task 7's end of a request, where it writes 0x200 to 0x0a00001e.
NOTIFY, EFLS = range(0x8C3E, 0x8C84), 0x200
# What a sector's delivery and a finished seek post to task 7.
NOTIFIED, SEEK_DONE = 0x07040000, 0x07060002
AT_150, PAUSED = data(0x46, 150), data(0x46, 160)
# The drive's answers to the four seeks: the report word and the report bytes a to d. The words of a
# pair are as far apart as passes, 18 and 20, and the bytes b and d half of a and c.
PASSING = [(0x1000, 0, 0), (0x1012, 0, 0), (0x2000, 0x6130, 0x8140), (0x1FEC, 0x6130, 0x8140)]


def first(n):
    """The first n columns good."""
    return [k < n for k in range(COLUMNS)]


@dataclass
class Disc:
    """A disc of data tracks 1000 frames apart, and the fields of its header. The product number starts
    like SEGASYSTEM and is another one. With mixed every other lead-in report has status bit 3 set."""
    maker: bytes = b"SEGA ENT"
    product: bytes = b"SEGASATURN"
    address: int = 0
    length: int = 0
    tracks: int = 10
    mixed: bool = False


class DiscBench(RequestBench):
    """A bench that marks where its last E0 was sent."""

    def __init__(self, board, name="buffer"):
        super().__init__(board, name)
        self.requested = 0


class Model:
    """The sector check on the tables of one ROM."""

    def __init__(self, rom):
        self.tables = ring.Tables(rom, 0)
        # Where each byte of the frame buffer comes from: the sector of the pass and the place in the
        # scramble buffer.
        self.source = {(ring.SECTOR_SMALL_FRAMES * s + f) * ring.SMALL_FRAME + offset: (s, ring.SMALL_FRAME * f + k)
                       for s in range(3) for f in range(ring.SECTOR_SMALL_FRAMES)
                       for k, offset in enumerate(self.tables.spread)}

    def expected(self, row, column):
        return ring.SET if self.tables.bit(row, column) else ring.CLEAR

    def sectors(self, position, row, good):
        """Three sectors from frame position. Their data gives the good columns the bytes the row
        expects and leaves every other byte of the frame buffer 0."""
        out = []
        for s in range(3):
            sector = raw(position + s, 1)
            sector[16:] = ring.SCRAMBLER[4:]
            out.append(sector)
        p = ring.COMPARE_START
        for column in range(COLUMNS):
            for _ in range(self.tables.sizes[column]):
                s, index = self.source[p]
                p += 1
                if index >= 16 and good[column]:
                    j = (index - 12) ^ 1
                    out[s][12 + j] = self.expected(row, column) ^ ring.SCRAMBLER[j]
        return out

    def interleaved(self, sectors, before):
        """The frame buffer after the three sectors, the bytes they do not reach as before."""
        buffers, out = [ring.rescramble(s) for s in sectors], bytearray(before)
        for p, (s, index) in self.source.items():
            out[p] = buffers[s][index]
        return bytes(out)

    def walk(self, stream, row):
        return ring.Walk(stream, row, self.tables)


@lru_cache(maxsize=None)
def _model(rom):
    return Model(rom)


def model(b):
    return _model(b.bd.peek(0, 0x10000))


# Sectors with a header, and those of a read.

def header(d, fad, identifier=b"SEGA SEGASATURN "):
    """The disc's header sector."""
    s = raw(fad, 1)
    for at, field in ((0, identifier), (0x10, d.maker), (0x20, d.product), (0xF8, d.address.to_bytes(4, "big")),
                      (0xFC, d.length.to_bytes(4, "big"))):
        s[16 + at:16 + at + len(field)] = field
    return s


def other(fad):
    """A sector whose identifier differs from the header's in its last byte."""
    return header(Disc(), fad, b"SEGA SEGASATURNX")


def frame_bytes(f):
    return f.to_bytes(3, "big")


def startup(b, d):
    lead_in = [point(0x41, bcd(n), 150 + 1000 * (n - 1)) for n in range(1, d.tracks + 1)]
    lead_in += [[0x04, 0x41, 0, 0xA0, 0, 0, 0, 0, 0x01, 0, 0], [0x04, 0x41, 0, 0xA1, 0, 0, 0, 0, bcd(d.tracks), 0, 0],
                point(0x41, 0xA2, 300000)]
    if d.mixed:
        for report in lead_in[1::2]:
            report[0] = 0x0C
    b.start_drive(AT_150, lead_in)
    require(b.bd.peek32(0x09000068) == 0x41000096 and b.bd.peek8(0x090001F9) == d.tracks
            and b.bd.peek32(0x090001FC) == 0x41000000 | 300000, "the disc's tracks and lead-out in the TOC")


def read(b, f):
    """The read task 6 staged for frame f: 06 goes out with the frame before it plus the offset task 6
    keeps, the drive reports reading at f and task 5 starts. Two pulses lock the decoder, then the
    sectors from the command's frame up to the one before f arrive."""
    bd = b.bd
    require(bd.peek8(0x0F0002A5) == 4, f"read staged for {f}")
    sent = f - 1 + int.from_bytes(bd.peek(0x0F0002A4, 1), "big", signed=True)
    require(sent < f, f"{sent}, before {f}")
    b.taken(0x05060001)
    b.sends(drive_command(0x06, *frame_bytes(sent), speed=2), PAUSED, f"read from {sent}")
    b.frame(data(0x36, f))
    require(bd.peek8(0x0F0002A5) == 12 and bd.peek32(0x0F000294) == f and bd.peek8(0x0F0002A7) & 0x40,
            "drive state 12, reading")
    require(b.taken(0x05060001) == 1, "delivery started")
    b.lock(0x411A)
    for n in range(sent, f):
        b.sector(raw(n, 1))
    require(b.state() == (2 if sent + 1 == f else 3), "locked, on the way to the frame")
    b.posted([], "nothing posted by the read's start")


def deliver(b, sector, tcnt4=None):
    """The next sector of a read, added to the partition. Task 7 has taken it when the run is back at
    idle, with TCNT4 at tcnt4 where a case gives it."""
    b.sector(sector, tcnt4=tcnt4)
    require(b.taken(NOTIFIED) == 1, "the sector to task 7")


def deliver_two(b, one, two):
    """Two sectors before task 7 runs: the second arrives with task 5 stopped past the first one's
    completion, and task 7 takes both in one run."""
    b.dma0(one)
    b.deferred(at=COMPLETED)
    b.dma0(two, at=COMPLETED)
    b.deferred()
    require(b.taken(NOTIFIED) == 2, "both sectors to task 7")


# The stages of a request.

def request(b, d):
    """E0 subcode 0 for partition 5, up to the header scan's read from frame 150. The drive is started
    first where it has not been."""
    bd = b.bd
    if bd.peek8(0x0F0002A5) == 0:
        startup(b, d)
    b.requested = bd.log_count()
    b.host(0xE000, 0, 0x0500, 0)
    scan_requested(b)
    read(b, 150)


def scan_requested(b):
    require(b.bd.peek8(0x0907ADCB) == 3 and b.bd.peek32(0x0F0002BC) == 150, "header scan requested")
    b.posted([0x07810008, 0x06070002], "E0 request")


def scan(b, d, tcnt4):
    """The header in the scan's third sector. The value of TCNT4 when task 7 takes it gives the zone and
    the column. Returns ring.py's check for that value."""
    bd = b.bd
    deliver(b, other(150))
    b.frame(data(0x36, 151))
    require(bd.peek8(0x0F0002A5) == 6 and bd.peek32(0x0F0002B0) == 150, "drive state 6, task 5 at 150")
    deliver(b, other(151))
    deliver(b, header(d, 152), tcnt4)
    b.host(0xE100)
    check = ring.Check(tcnt4)
    require(bd.peek8(0x0907ADCB) == 5 and bd.peek8(0x0907ADCE) == 13, "disc state 5 with 13 sectors of the scan left")
    require(bd.peek8(0x0907ADCD) == check.zone and positions(b) == check.positions, "zone and check positions")
    require(bd.peek(0x0F000774, 18) == d.maker + d.product, "header ID and product number kept")
    b.posted([0x06070001, 0x06070004], "header recognized, first seek")
    return check


def positions(b):
    return [b.bd.peek32(0x0907ADB8 + 4 * i) for i in range(3)]


def ring_report(status, word, frame, ab, cd):
    """A seek's report: the status, the report word, the frame and the report bytes a to d."""
    return [status, word >> 8, word & 0xFF, *frame_bytes(frame), ab >> 8, ab & 0xFF, cd >> 8, cd & 0xFF, 0]


def attempt(b, word, ab, cd):
    """One attempt at a seek: 02 goes out with its frame, and the drive reports there. Returns the
    frame."""
    target = b.bd.peek32(0x0F0002A0)
    require(b.bd.peek8(0x0F0002A5) == 0x21, "seek staged")
    b.sends(drive_command(0x02, *frame_bytes(target), speed=2), PAUSED, f"seek to {target}")
    b.frame(ring_report(0xB6, word, target, ab, cd))
    return target


def seeks(b, check, answers=PASSING, start=0):
    """The seeks from number start on, each with the drive's answer. Returns whether the request goes on
    to the sector check, or False from the seek that ends it."""
    bd = b.bd
    for i in range(start, 4):
        require(bd.peek8(0x0907ADCB) == 5 and bd.peek8(0x0907ADCF) == i and bd.peek32(0x0F0002BC) == check.targets[i],
                f"seek {i} wanted")
        attempt(b, *answers[i])
        require(b.taken(SEEK_DONE) == 1, f"seek {i} to task 7")
        b.host(0xE100)
        if not bd.peek8(0x0F0007B0):
            return False
        b.posted([0x06070004 if i < 3 else 0x06070002], f"the request after seek {i}")
    require(bd.peek16(0x0907ADC8) == answers[2][0], "word of seek 2 kept")
    return True


def sector_pass(b, check, i, good, columns, together=False):
    """Pass i: three sectors with the given columns good, of which the firmware counts columns. An E1
    follows each, or the first two reach task 7 together. The scramble buffer and the frame buffer hold
    what ring.py gives."""
    bd, m = b.bd, model(b)
    position, row = check.positions[i], check.zone + i
    require(bd.peek8(0x0907ADCB) == 6 and bd.peek32(0x0F0002BC) == position and bd.peek8(0x0907ADCD) == row,
            f"pass {i} wanted at {position} for row {row}")
    read(b, position)
    require(bd.peek(SCRAMBLED, 12) == ring.BUFFER_HEAD, "the scramble buffer's first 12 bytes 0")
    sectors = m.sectors(position, row, good)
    frames = m.interleaved(sectors, bd.peek(FRAMES, ring.STREAM))
    walked = m.walk(frames, row).good
    require(walked == columns, f"the sectors of pass {i} give {walked} good columns")
    score = bd.peek8(0x0F000789)
    if together:
        deliver_two(b, *sectors[:2])
        require(bd.peek8(0x0907ADCA) == 2, "both sectors checked")
    else:
        for n in range(2):
            deliver(b, sectors[n])
            b.host(0xE100)
            require(bd.peek8(0x0907ADCA) == n + 1, f"sector {n} checked")
            b.posted([], "task 7 waits for the next one")
    deliver(b, sectors[2])
    b.host(0xE100)
    if bd.peek8(0x0907ADCB) == 6:
        b.posted([0x06070002], "the next pass's read")
    require(bd.peek(FRAMES, ring.STREAM) == frames, f"pass {i}: the frame buffer")
    require(bd.peek(SCRAMBLED, ring.SECTOR) == ring.rescramble(sectors[2]), f"pass {i}: the scramble buffer")
    require(bd.peek8(0x0F000789) == score + (columns >= 85) and bd.peek8(0x0907ADCA) == 0, f"pass {i}: check score")


def passes(b, check, good=(ALL,) * 3, columns=(COLUMNS,) * 3, together=(False, True, True)):
    for i in range(3):
        sector_pass(b, check, i, good[i], columns[i], together[i])


def checked(b, d, tcnt4=0x0145, good=(ALL,) * 3, columns=(COLUMNS,) * 3):
    """A whole request up to the end of its last pass."""
    request(b, d)
    check = scan(b, d, tcnt4)
    require(seeks(b, check), "the seeks pass")
    passes(b, check, good, columns)
    return check


def completed(b, word, gate_open):
    """The request's end: the result word, the delivery gate, one write of 0x200 to 0x0a00001e, the CD
    device disconnected and the filter cleared. E1 reports the word."""
    bd = b.bd
    ends = [e.value for e in b.device(b.requested)
            if e.kind == binding.LOG_WRITE and e.address == HIRQ and e.pc in NOTIFY]
    require(ends == [EFLS], "0x200 to 0x0a00001e once")
    require(bd.peek16(0x0F000786) == word and bd.peek8(0x0907ADCB) == 0 and bd.peek8(0x0F0007B0) == 0
            and bd.peek8(0x0F000788) == (0xFF if gate_open else 0), "result, disc state 0, busy flag clear, gate")
    require(bd.peek8(0x0F000470) == 0 and bd.peek8(0x0F000690) == 0xFF and bd.peek8(0x0F000621) == 0,
            "filter cleared, device disconnected")
    b.posted([0x06070003], "end to task 6")
    require(b.host(0xE100) == [0, word, 0, 0], "E1 reports the result")
    b.posted([], "E1 posts nothing")
