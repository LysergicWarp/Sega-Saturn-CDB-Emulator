"""The disc check on CDB104 and CDB105, on a bench at the buffer's layer.

- Whole requests from E0 to the result E1 reports (disc_path.py): the drive is started through the
  link, the header scan finds the disc's header, the drive answers the four seeks and three passes of
  three sectors are compared with rows of the logo in the ROM. The sectors are built from the tables of
  the ROM under test, with the columns a case wants good.
- Discs that pass with three and with two good passes, one with the product number SEGASYSTEM, after
  which a disc of the same maker passes from its header alone, one with 30 tracks, after which any disc
  does, and one whose header names an extension that the loader rejects.
- Requests that end early: no header in 15 sectors, a seek whose word is too far from the one before,
  three seeks the drive does not measure, the disc gone during a seek, and one good pass of three.
- A sector that ends while task 7 checks the one before, and a copy between partitions that holds the
  sector lock when E0 arrives, or that is asked for during a request.
- Task 7's parts entered on their own, on its stack: the check positions from TCNT4, the seeks' answers
  at their limits, the comparison with a row of the logo and the result from the check score and the
  product number.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses, the messages posted, the result word and the check score, and the area's
  instructions the cases reach.
"""
from .bench import IDLE, drive_frame, hex_messages, hex_words, partition, require, run_test
from .disc_path import (ALL, COLUMNS, COMPARED, PASSING, PAUSED, Disc, DiscBench, attempt, checked, completed, deliver,
                        deliver_two, first, header, model, other, passes, positions, read, request, ring, ring_report,
                        scan, scan_requested, seeks, startup)
from .read import raw
from .state import CURRENT, set_registers
from .transfer import put, words

# Task 7's parts: the choice of the check positions, a finished seek, the comparison with a row of the
# logo and the result.
SEEKS, SEEK_FINISHED, COMPARE, CLASSIFY = 0x8874, 0x8952, 0x8E6E, 0x8B62
# Where they lead: task 7's wait, the first pass, a result and an accepted disc.
WAIT, PASS, RESULT, ACCEPTED = 0x77C0, 0x8A46, 0x8BD0, 0x8D00
# The check of a sector: the slot asked for, the slot there, and two addresses inside the check of the
# first one. An interrupt raised at the first of the two is accepted at the second.
CHECK_SECTOR, CHECK_SLOT, CHECKING, CHECKING_NEXT = 0x8A60, 0x8A7C, 0x8ABC, 0x8ABE
# Task 6 with the end of a request, in the drive state after the disc is gone.
TASK6_END = 0x2B1E
# Task 13 with the sector lock taken for a copy.
COPYING = 0x7250
# The diagnostic trap, and task 7's two releases of the sector lock at a request's start.
DIAGNOSTIC_TRAP, RELEASES = 0x1BF8, (0x864C, 0x8D96)
TCNT4 = 0x05FFFF36


class CheckBench(DiscBench):
    """A bench that keeps r0 and the task at each diagnostic trap, and r11 at the two releases."""

    def __init__(self, board):
        super().__init__(board)
        self.diagnostics, self.releases = [], []

    def events(self):
        events = super().events()
        events[DIAGNOSTIC_TRAP] = lambda b: self.diagnostics.append((b.cpu().r[0], b.peek8(b.peek32(CURRENT))))
        for pc in RELEASES:
            events[pc] = lambda b, pc=pc: self.releases.append((pc, b.cpu().r[11]))
        return events


# Whole requests.

def accepted(b):
    bd = b.bd
    checked(b, Disc())
    require(bd.peek8(0x0F000789) == 3 and bd.peek8(0x0907ADCC) == 2 and bd.peek8(0x0907ADCD) == 7, "three good passes")
    require(bd.peek8(0x0F0002F9) == 0 and not b.visited(0x8D14), "ID gate closed, no extension")
    completed(b, 0x0004, True)
    require([m for m in b.messages if m >> 24 == 5 and m >> 16 != 0x0584 and m >> 16 != 0x0580]
            == [0x05060001, 0x05060003] * 4, "four reads started and stopped")


def two_good_passes(b):
    """84 good columns of 106 are too few, 85 are enough."""
    checked(b, Disc(), 0x001A, (first(84), first(85), ALL), (84, 85, 106))
    require(b.bd.peek8(0x0F000789) == 2, "check score 2")
    completed(b, 0x0004, True)


def one_good_pass(b):
    checked(b, Disc(), 0x0279, (ALL, first(0), first(84)), (106, 0, 84))
    require(b.bd.peek8(0x0F000789) == 1, "check score 1")
    completed(b, 0x0003, False)


def bad_columns(b):
    """Ten bad columns in a row leave the comparison going, eleven stop it. 21 bad columns apart from
    each other leave 85."""
    def without(n):
        return [k >= n for k in range(COLUMNS)]
    apart = [k < 4 or (k - 4) % 5 != 0 for k in range(COLUMNS)]
    checked(b, Disc(), 0x044B, (without(10), without(11), apart), (96, 0, 85))
    require(b.bd.peek8(0x0F000789) == 2, "check score 2")
    completed(b, 0x0004, True)


def no_header(b):
    request(b, Disc())
    for f in range(150, 165):
        deliver(b, other(f))
    b.host(0xE100)
    require(b.bd.peek8(0x0907ADCE) == 1 and b.bd.peek16(0x0F000350) == 0, "15 sectors scanned and released")
    completed(b, 0x0002, True)


def seek_too_far(b):
    """The word of seek 1 is 19 from the one before, one more than passes."""
    request(b, Disc())
    check = scan(b, Disc(), 0x0145)
    answers = [PASSING[0], (0x1013, 0, 0), *PASSING[2:]]
    require(not seeks(b, check, answers) and b.bd.peek8(0x0907ADCF) == 1, "the request ends at seek 1")
    completed(b, 0x0003, False)


def seek_again(b):
    """The drive answers the first attempt with word 0: task 6 seeks again 206 frames further on, and
    the second answer counts."""
    bd = b.bd
    request(b, Disc())
    check = scan(b, Disc(), 0x0145)
    target = attempt(b, 0, 0, 0)
    b.posted([], "task 7 not told")
    require(bd.peek8(0x0F0002FA) == 1 and bd.peek32(0x0F0002A0) == target + 206 and bd.peek16(0x0F00027E) == 0,
            "206 frames further on")
    require(seeks(b, check), "the seeks pass")
    passes(b, check, together=(True, True, True))
    completed(b, 0x0004, True)


def seek_given_up(b):
    """Three attempts answered with 0 or ffff."""
    bd = b.bd
    request(b, Disc())
    target = scan(b, Disc(), 0x0145).targets[0]
    attempt(b, 0, 0, 0)
    attempt(b, 0xFFFF, 0, 0)
    b.posted([], "task 7 not told")
    require(bd.peek8(0x0F0002FA) == 2 and bd.peek32(0x0F0002A0) == target + 412, "third attempt")
    attempt(b, 0, 0, 0)
    require(b.taken(0x07060003) == 1, "task 6 gives up")
    require(bd.peek8(0x0F0002A5) == 4 and b.staged()[0] == 0x09, "seek back to the disc's start")
    completed(b, 0x0003, False)


def disc_gone(b):
    """The drive reports status 80 during a seek. Task 7 ends the request with result 11 and starts the
    disc's state again, which clears the result."""
    bd = b.bd
    request(b, Disc())
    scan(b, Disc(), 0x0145)
    b.frame(PAUSED)
    b.stops.add(TASK6_END)
    b.link(drive_frame(ring_report(0x80, 0, 0, 0, 0)))
    require(b.exit == TASK6_END and bd.cpu().r[12] == 0x06070003, "task 6 has the request's end")
    b.posted([0x07060003, 0x07060000, 0x06070003], "the seek's end and the disc gone to task 7, the request's to task 6")
    require(bd.peek8(0x0F0002A5) == 0x12 and bd.peek8(0x0F00028A) == 6 and bd.peek8(0x0F0002CF) == 0
            and bd.peek32(0x09000068) == 0xFFFFFFFF, "drive state 12, host status 6, TOC cleared")
    require(b.visited(0x849C) and b.visited(0x7838) and bd.peek8(0x0F0007B0) == 0 and bd.peek8(0x0F000787) == 0
            and bd.peek8(0x0F000788) == 0, "result 11, then the disc's state from the start")


def same_maker(b):
    """A disc with the product number SEGASYSTEM passes. One from another maker goes on to the seeks and
    fails there, and then one from the first maker is accepted at its header."""
    bd = b.bd
    system = Disc(maker=b"SEGA TP ", product=b"SEGASYSTEM")
    checked(b, system)
    require(bd.peek8(0x0F0002F9) == 1 and bd.peek8(0x0F0002F8) == 0 and bd.peek(0x0F0002F0, 8) == system.maker,
            "ID gate open, maker's ID kept")
    completed(b, 0x0104, True)
    another = Disc()
    request(b, another)
    check = scan(b, another, 0x0145)
    require(not seeks(b, check, [PASSING[0], (0x1013, 0, 0), *PASSING[2:]]), "the request ends at seek 1")
    completed(b, 0x0103, False)
    require(not b.visited(0x882E), "the maker's ID not matched")
    accepted_at_header(b, Disc(maker=b"SEGA TP "))
    require(b.visited(0x882E), "the maker's ID matched")
    require(b.host(0xE100) == [0, 0x0104, 0, 0], "E1 reports the result")


def any_maker(b):
    """The same with 30 tracks, whose lead-in reports have status bit 3 set and clear: the next disc is
    accepted at its header whatever its maker."""
    bd = b.bd
    checked(b, Disc(maker=b"SEGA TP ", product=b"SEGASYSTEM", tracks=30, mixed=True))
    require(bd.peek8(0x0F00078A) == 1 and bd.peek8(0x0F0002F9) == 1 and bd.peek8(0x0F0002F8) == 1, "both ID gates open")
    completed(b, 0x0104, True)
    accepted_at_header(b, Disc())
    require(b.visited(0x8814) and not b.visited(0x881A), "accepted without the comparison")


def accepted_at_header(b, d):
    bd = b.bd
    request(b, d)
    deliver(b, header(d, 150))
    b.host(0xE100)
    require(bd.peek(0x0F000774, 8) == d.maker and bd.peek8(0x0907ADCE) == 15, "header of the scan's first sector")
    b.posted([0x06070001, 0x06070003], "header recognized, end to task 6")
    require(bd.peek16(0x0F000786) == 0x0104 and bd.peek8(0x0F0007B0) == 0 and bd.peek8(0x0F000788) == 0xFF,
            "result 4 beside the byte the first disc left, gate open")


def extension_rejected(b):
    """The header names 5000 bytes from frame 0x1000: three sectors, the last two of which reach task 7
    together. The bytes are no payload, so the loader clears the extension's buffer, and the result
    stays 4."""
    bd = b.bd
    checked(b, Disc(address=0x1000, length=5000))
    require(bd.peek8(0x0907ADCB) == 7 and bd.peek32(0x0F0002BC) == 0x1000 and bd.peek8(0x0F000208) == 3,
            "three sectors wanted")
    require(bd.peek8(0x0F000470) == 0x40 and bd.peek32(0x0F000478) == 0x1000 and bd.peek32(0x0F00047C) == 3,
            "filter 5's frame range")
    b.posted([0x06070002], "the extension's read")
    read(b, 0x1000)
    deliver(b, raw(0x1000, 1))
    b.host(0xE100)
    require(bd.peek32(0x0907ADC4) == 5000 - 2048 and bd.peek8(0x0907ADCB) == 7, "first sector copied")
    b.posted([], "task 7 waits for the next one")
    deliver_two(b, raw(0x1001, 1), raw(0x1002, 1))
    b.host(0xE100)
    require(b.visited(0x8E12) and bd.peek32(0x0907ADC4) == 0, "both copied in one run")
    require(b.visited(0x9904) and b.visited(0x1AAA) and bd.cpu().vbr == 0 and bd.peek(0x09075800, 0x2400) == bytes(0x2400),
            "decoded and rejected, the buffer cleared")
    completed(b, 0x0004, True)


def sector_during_check(b):
    """The second sector of a pass ends while task 7 checks the first. Task 7 checks both in one run, and
    the second one's message still waits: task 7 wakes for it with the partition empty and gets slot
    ff."""
    bd = b.bd
    request(b, Disc())
    check = scan(b, Disc(), 0x0145)
    require(seeks(b, check), "the seeks pass")
    read(b, check.positions[0])
    sectors = model(b).sectors(check.positions[0], check.zone, ALL)
    b.dma0(sectors[0])
    b.deferred(at=CHECKING)
    bd.step()
    b.dma0(sectors[1], at=CHECKING_NEXT)
    b.deferred(at=CHECK_SLOT)
    require(bd.cpu().r[1] < 202 and bd.peek8(0x0907ADCA) == 1, "the second sector's slot in the same run")
    b.run({CHECK_SECTOR})
    require(b.exit == CHECK_SECTOR and not partition(b, 5) and bd.peek8(0x0907ADCA) == 2, "woken with the partition empty")
    b.run({CHECK_SLOT})
    require(b.exit == CHECK_SLOT and bd.cpu().r[1] == 0xFF, "slot ff")


# A copy between partitions beside a request.

def sector_lock(b):
    """The task that holds the sector lock and the record of the first one waiting, 0 for none."""
    return b.lock_owner(11), b.bd.peek32(b.record(11) + 12)


def lock_held_at_start(b):
    """65 copies a sector, and E0 arrives with task 13 holding the sector lock. Task 7 waits for it, and
    after that its first release names no lock: diagnostic 1, and task 7 keeps the lock. The next
    acquire is diagnostic 10, its release frees the lock and the request goes on to its end."""
    bd = b.bd
    put(b, 2, [words(0x5A00)])
    startup(b, Disc())
    b.host(0x6503, 0, 0x0200, 1, at=COPYING)
    b.posted([0x0D810065], "copy to task 13")
    require(sector_lock(b) == (13, 0) and bd.peek32(CURRENT) == b.record(13), "task 13 holds the sector lock")
    b.releases.clear()
    b.requested = bd.log_count()
    b.host(0xE000, 0, 0x0500, 0, at=COPYING)
    require(b.visited(0x8608) and sector_lock(b) == (13, b.record(7)), "task 7 waits for the lock")
    b.run()
    require(b.exit == IDLE and sector_lock(b) == (0, 0), "the lock free")
    require(b.releases == [(RELEASES[0], 0x11AA), (RELEASES[1], 0x0B070000)], "r11 at the two releases")
    require(b.diagnostics == [(1, 7), (10, 7)], "diagnostics 1 and 10 in task 7")
    scan_requested(b)
    require(len(partition(b, 3)) == 1 and bd.peek8(0x0F000730) == 0, "the copy done")
    read(b, 150)
    check = scan(b, Disc(), 0x0145)
    require(seeks(b, check), "the seeks pass")
    passes(b, check)
    completed(b, 0x0004, True)


def copy_during_request(b):
    """65 is rejected while the request runs and copies after its end."""
    bd = b.bd
    put(b, 2, [words(0x5A00)])
    request(b, Disc())
    check = scan(b, Disc(), 0x0145)
    require(b.host(0x6503, 0, 0x0200, 1) == [0xFFFF] * 4, "65 rejected")
    b.posted([], "nothing to task 13")
    require(seeks(b, check), "the seeks pass")
    passes(b, check)
    completed(b, 0x0004, True)
    b.host(0x6503, 0, 0x0200, 1)
    b.posted([0x0D810065], "copy to task 13")
    require(len(partition(b, 3)) == 1 and bd.peek8(0x0F000730) == 0, "the copy done")


CASES = [
    ("accepted", "reset", accepted),
    ("two-of-three-passes", "reset", two_good_passes),
    ("one-of-three-passes", "reset", one_good_pass),
    ("bad-column-runs", "reset", bad_columns),
    ("no-header-in-15-sectors", "reset", no_header),
    ("seek-difference-fails", "reset", seek_too_far),
    ("seek-retry", "reset", seek_again),
    ("seek-gives-up", "reset", seek_given_up),
    ("disc-gone-during-seek", "reset", disc_gone),
    ("segasystem-same-maker", "reset", same_maker),
    ("segasystem-thirty-tracks", "reset", any_maker),
    ("extension-rejected", "reset", extension_rejected),
    ("sector-during-check", "reset", sector_during_check),
    ("lock-held-at-request-start", "reset", lock_held_at_start),
    ("copy-rejected-during-request", "reset", copy_during_request),
]


# Task 7's parts on their own.

def add(name, entry, setup, check, exits=()):
    def body(b):
        setup(b)
        b.clear_device()
        b.call(entry, 7, exits)
        check(b)
    CASES.append((name, f"0x{entry:04x}, from the idle state", body))


def poke(b, address, value, size=1):
    b.bd.poke(address, value.to_bytes(size, "big"))


def check_positions(tcnt4):
    """The zone and the column from TCNT4, read once, and the first seek."""
    def setup(b):
        b.bd.timer_counter(4, tcnt4)

    def check(b):
        bd = b.bd
        expected = ring.Check(tcnt4)
        require(b.exit == WAIT and bd.peek8(0x0907ADCB) == 5 and bd.peek8(0x0907ADCD) == expected.zone, "disc state 5, zone")
        require(positions(b) == expected.positions, "check positions")
        require(bd.peek32(0x0F0002BC) == expected.targets[0], "first seek")
        b.posted([0x06070004], "first seek to task 6")
        require([(e.pc, e.address, e.size) for e in b.device()] == [(0x8880, TCNT4, 2)], "TCNT4 read once")
    return setup, check


for value in (0x0000, 0x001A, 0x0020, 0x045A, 0x026C, 0x0279, 0x0459, 0x07FF, 0x0467, 0xFC4B):
    add(f"check-positions-tcnt4-{value:04x}", SEEKS, *check_positions(value), {WAIT})


FIRST_POSITION = 50000


def seek_finished(phase, kept, word, ab, cd, passes_):
    """An answer to seek number phase, with the word kept from the seek before it."""
    def setup(b):
        poke(b, 0x0907ADCB, 5)
        poke(b, 0x0907ADCF, phase)
        poke(b, 0x0907ADC8, kept, 2)
        poke(b, 0x0F00027E, word, 2)
        poke(b, 0x0F0002EC, ab, 2)
        poke(b, 0x0F0002EE, cd, 2)
        poke(b, 0x0F000788, 0xFF)
        poke(b, 0x0907ADB8, FIRST_POSITION, 4)

    def check(b):
        bd = b.bd
        if not passes_:
            require(b.exit == RESULT and bd.cpu().r[0] == 3 and bd.peek8(0x0F000788) == 0, "result 3, gate closed")
            b.posted([], "no seek")
            return
        require(bd.peek8(0x0F000788) == 0xFF, "gate open")
        if phase == 3:
            require(b.exit == PASS and bd.cpu().r[1] == FIRST_POSITION, "first pass")
            return
        target = (*ring.SEEK_TARGETS, FIRST_POSITION + ring.SEEK_2_DISTANCE, FIRST_POSITION)[phase + 1]
        require(b.exit == WAIT and bd.peek8(0x0907ADCF) == phase + 1 and bd.peek32(0x0F0002BC) == target, "next seek")
        b.posted([0x06070004], "next seek to task 6")
        if phase % 2 == 0:
            require(bd.peek16(0x0907ADC8) == word, "word kept")
    return setup, check


for name, *fields in (
        ("seek-0-keeps-word", 0, 0, 0x1234, 0xFF00, 0xFF00, True),
        ("seek-1-difference-18", 1, 0x1000, 0x1012, 0, 0, True),
        ("seek-1-difference-19", 1, 0x1000, 0x1013, 0, 0, False),
        ("seek-1-difference-minus-18", 1, 0x1000, 0x0FEE, 0, 0, True),
        ("seek-1-difference-minus-19", 1, 0x1000, 0x0FED, 0, 0, False),
        # The kept word is sign-extended and the new one is not, so equal words are far apart.
        ("seek-1-kept-word-negative", 1, 0xFFF0, 0xFFF0, 0, 0, False),
        ("seek-2-bytes-at-half", 2, 0, 0x2000, 0x6130, 0x8140, True),
        ("seek-2-byte-b-below-half", 2, 0, 0x2000, 0x612F, 0x8140, False),
        ("seek-2-byte-d-below-half", 2, 0, 0x2000, 0x6130, 0x813F, False),
        ("seek-3-difference-20", 3, 0x2000, 0x2014, 0x6130, 0x8140, True),
        ("seek-3-difference-21", 3, 0x2000, 0x2015, 0x6130, 0x8140, False),
        ("seek-3-difference-minus-20", 3, 0x2000, 0x1FEC, 0x6130, 0x8140, True),
        ("seek-3-difference-minus-21", 3, 0x2000, 0x1FEB, 0x6130, 0x8140, False),
        ("seek-3-byte-d-below-half", 3, 0x2000, 0x2000, 0x6130, 0x8130, False)):
    add(name, SEEK_FINISHED, *seek_finished(*fields), {WAIT, RESULT, PASS})


def compared(row, more, good, inverted):
    """The columns of the frame buffer's compared part, a good one with as many bytes as the row expects
    as its threshold and more, or all of them with None, a bad one with one byte below the threshold.
    The rest of a column is 0. Inverted columns hold the row's other byte."""
    def setup(b):
        m, stream = model(b), bytearray()
        for column in range(COLUMNS):
            size = m.tables.sizes[column]
            n = size if more is None else m.tables.threshold(column) + (more if good[column] else -1)
            value = m.expected(row, column)
            if inverted:
                value ^= ring.SET ^ ring.CLEAR
            stream += (bytes([value]) * n).ljust(size, b"\0")
        b.walked = m.walk(bytes(ring.COMPARE_START) + stream, row)
        b.bd.poke(COMPARED, bytes(stream))
        poke(b, 0x0F000789, 0)
        set_registers(b.bd, r1=COMPARED, r2=ring.LOGO_BITMAP + 16 * row)

    def check(b):
        cpu, walked = b.bd.cpu(), b.walked
        require(cpu.r[11] == walked.good and b.bd.peek8(0x0F000789) == (walked.good >= 85), "good columns and check score")
        require(cpu.r[9] == (0 if walked.stopped is None else COLUMNS - walked.stopped), "columns left")
    return setup, check


def every(n):
    """Every nth column bad."""
    return [(k + 1) % n != 0 for k in range(COLUMNS)]


def after(bad):
    """The first columns bad, the others good."""
    return [k >= bad for k in range(COLUMNS)]


for name, *fields in (
        ("logo-row-0-all-match", 0, None, ALL, False),
        ("logo-row-7-at-threshold", 7, 0, ALL, False),
        ("logo-row-14-below-threshold", 14, -1, ALL, False),
        ("logo-row-3-inverted", 3, None, ALL, True),
        ("logo-85-good-then-stop", 2, 0, first(85), False),
        ("logo-84-good-then-stop", 2, 0, first(84), False),
        ("logo-10-bad-then-good", 9, 0, after(10), False),
        ("logo-11-bad-stop", 9, 0, after(11), False),
        ("logo-every-fifth-bad", 5, 0, every(5), False),
        ("logo-every-fourth-bad", 5, 0, every(4), False)):
    add(name, COMPARE, *compared(*fields))


def classified(score, product, thirty, word):
    maker = b"SEGA TP "

    def setup(b):
        poke(b, 0x0F000789, score)
        poke(b, 0x0F00078A, thirty)
        poke(b, 0x0F000788, 0xFF)
        b.bd.poke(0x0F000774, maker + product)

    def check(b):
        bd = b.bd
        if score < 2:
            require(b.exit == RESULT and bd.cpu().r[0] == 3 and bd.peek8(0x0F000788) == 0 and bd.peek8(0x0F0002F9) == 0,
                    "result 3, gate closed")
            return
        system = word == 0x0104
        require(b.exit == ACCEPTED and bd.peek16(0x0F000786) == word and bd.peek8(0x0F000788) == 0xFF, "result 4")
        require(bd.peek8(0x0F0002F9) == system and bd.peek8(0x0F0002F8) == (system and thirty == 1)
                and bd.peek(0x0F0002F0, 8) == (maker if system else bytes(8)), "the ID gates and the maker's ID")
    return setup, check


for name, *fields in (
        ("classify-score-1", 1, b"SEGASYSTEM", 1, 0x0003),
        ("classify-score-2", 2, b"SEGASATURN", 0, 0x0004),
        ("classify-segasystem", 3, b"SEGASYSTEM", 0, 0x0104),
        ("classify-segasystem-thirty-tracks", 2, b"SEGASYSTEM", 1, 0x0104),
        ("classify-segasystem-flag-2", 2, b"SEGASYSTEM", 2, 0x0104),
        ("classify-first-word-differs", 2, b"SEGBSYSTEM", 1, 0x0004),
        ("classify-second-word-differs", 2, b"SEGASYSUEM", 1, 0x0004),
        ("classify-last-bytes-differ", 2, b"SEGASYSTEN", 1, 0x0004)):
    add(name, CLASSIFY, *classified(*fields), {ACCEPTED, RESULT})


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses],
                messages=hex_messages(b), result=f"{b.bd.peek16(0x0F000786):04x}", checkScore=b.bd.peek8(0x0F000789))


def run(context):
    return run_test(context, "disc", CASES, CheckBench, figures)
