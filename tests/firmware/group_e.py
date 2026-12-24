"""Group E on CDB104 and CDB105: E0, which asks for the disc check or the card's check, E1, which reads
their results, and E2, on a bench at their layer, with task 7's part of the disc check up to its
sectors and the timers on ITU4 that end it.

- The commands from the idle state, and with the drive's status, the TOC, the card's flags and the
  busy flag set in memory. E0 for the disc ends at task 6's dispatch, before the timer of a data
  track or, with the timer started, at the idle loop with 15 sectors asked for. E0 and E2 for the
  card end at the first check that reaches it.
- A sector for the disc check, queued and completed by task 5's own routines, with a poll by E1 and
  the check's timeout after it. The timeout in each state of the check, and the whole wait for it,
  one overflow and one compare match A at a time.
- Tasks 7 and 9 entered at their dispatches with each class of message, and the ends of the check.
- The timer services TRAPA 0x24 and 0x25 on tables set in memory, and ITU4's two handlers.
- The handler of compare match A has its full frame checked, and a command its device accesses and
  what it may change in memory.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses and the messages posted, and the area's instructions the cases reach.
"""
from cdblock import binding

from .areas import inside
from .bench import (HIRQ, IDLE, IMIA4, OVI4, TIER4, TRANSACTIONS, Bench, check_frame, hex_messages, hex_words, partition,
                    require, run_test, slot)
from .state import CURRENT, HEADS, poke32, set_registers
from .transfer import STOPS

TSR4, TCNT4, GRA4 = 0x05FFFF35, 0x05FFFF36, 0x05FFFF38
# Where the handler of compare match A has saved the full frame, with SP kept in the current record.
TIMER_FRAME = 0x1CDE
# Task 6's dispatch, the card's first check with something to send, and the start of the disc check
# on a data track, before its timer. A command run on ends at the first it reaches.
TASK6_DISPATCH, CARD_CHECK, DATA_START = 0x2798, 0xBCC4, 0x85F0
ENDS = {TASK6_DISPATCH, CARD_CHECK, DATA_START}
# Task 7's dispatch, its wait, and the header scan, which a sector for the check goes to.
TASK7_DISPATCH, TASK7_WAIT, HEADER_SCAN = 0x77C2, 0x77C0, 0x86D2
# The count of ITU4's overflows, then the timer table: four entries of an ID and a deadline, which
# counts in 256ths of an overflow. Task 7's own ID.
OVERFLOWS, TIMERS, TASK7_TIMER = 0x0F00021C, 0x0F000220, 0x07070000
# The disc check's timeout in those counts.
TIMEOUT = 200000 - (6 * 200000 >> 8)
# The disc check: the result, the delivery gate, the busy flag, the check's state, and the settings
# of 04, which it saves.
RESULT, GATE, BUSY, DISC_STATE, SAVED_SETTINGS = 0x0F000787, 0x0F000788, 0x0F0007B0, 0x0907ADCB, 0x0907ADD0
SETTINGS = (0x0F00025C, 0x0F000262, 0x0F000263)
# The check's score, then its sector index, pass count and seek phase.
SCORE, COUNTS = 0x0F000789, (0x0907ADCA, 0x0907ADCC, 0x0907ADCF)
# The host status, the hardware flag, the card's flags, the version of a loaded card extension and the
# buffer-full byte.
HOST_STATUS, HARDWARE_FLAG, CARD_FLAGS, CARD_VERSION = 0x0F00028A, 0x0F00027D, 0x0F000892, 0x0F0002FD
BUFFER_FULL = 0x0F00034B
# E0's parameters, the message task 7 or 9 took, and the byte that tells task 9 what was asked for.
PARAMETERS, TAKEN, CARD_REQUEST = 0x0907ADB0, 0x09075384, 0x0907538A
BUFFER_RAM, BUFFER_RAM_SIZE = 0x09000000, 0x80000
# On-chip RAM a command of the group may change.
MUTABLE = [(0x0F0000B4, 0x0F000168), (0x0F0001BC, 0x0F000208), (0x0F00025C, 0x0F00025D), (0x0F000262, 0x0F000264),
           (0x0F000787, 0x0F00078B), (0x0F0007B0, 0x0F0007B2), (0x0F0008C0, 0x0F0008F8), (0x0F000A00, 0x0F000B18),
           (0x0F000DE0, 0x0F000E88), (0x0F000FA0, 0x0F001000)]


class GroupEBench(Bench):
    """A bench with ITU4's compare match A and overflow, and the timer table."""

    def __init__(self, board):
        super().__init__(board, "group_e", STOPS)
        self.at_idle = self.settings()
        self.timer_interrupted = None

    def events(self):
        events = super().events()
        if self.timer_interrupted:
            events[TIMER_FRAME] = lambda b: check_frame(b, self.timer_interrupted, "compare match A")
        return events

    def settings(self):
        return [self.bd.peek8(a) for a in SETTINGS]

    def compare_a(self, exits=()):
        """Compare match A of ITU4, run to a stop or to one of exits."""
        bd = self.bd
        self.timer_interrupted, start = bd.cpu(), bd.log_count()
        bd.timer_compare(4)
        self.run(exits)
        require(IMIA4 in self.interrupts(start), "compare match A accepted")

    def overflow(self, exits=()):
        bd = self.bd
        start = bd.log_count()
        bd.timer_overflow(4)
        self.run(exits)
        require(OVI4 in self.interrupts(start), "overflow accepted")

    def enter(self, entry, exits):
        """The firmware entered with the registers of the idle loop, run to one of exits."""
        self.clear_device()
        set_registers(self.bd, pc=entry)
        self.run(exits)
        require(self.exit in exits, f"0x{entry:04x} ends at 0x{self.exit:04x}")

    def timers(self):
        """The timer table's entries up to the first free one, which leaves the rest free too."""
        words = [self.bd.peek32(TIMERS + 4 * i) for i in range(8)]
        table = list(zip(words[::2], words[1::2]))
        used = [entry for entry in table if entry[0]]
        require(table == used + [(0, 0)] * (4 - len(used)), f"the timer table without gaps: {table}")
        return used

    def set_timers(self, entries):
        self.bd.poke(TIMERS, b"".join(v.to_bytes(4, "big") for e in entries for v in e).ljust(32, b"\0"))

    def after_answer(self):
        """The device accesses since mark past those of the command's handler."""
        return self.device()[len(TRANSACTIONS):]


def poke8(b, address, *values):
    b.bd.poke(address, bytes(values))


def changed(now, old, base):
    """The addresses whose bytes differ."""
    out = []
    for k in range(0, len(now), 4096):
        a, b = now[k:k + 4096], old[k:k + 4096]
        if a != b:
            out += [base + k + i for i in range(len(a)) if a[i] != b[i]]
    return out


def only(addresses, allowed, what):
    outside = [f"{a:08x}" for a in addresses if not inside(a, allowed)]
    require(not outside, f"{what} changed outside what the request writes: {outside[:8]}")


def ready_empty(b):
    return all(b.bd.peek32(HEADS + 4 * i) == 0 for i in range(12))


def idle_queued(b):
    bd, r = b.bd, b.record(14)
    require(bd.peek32(0x0F000204) == r and bd.peek8(r + 1) == 4 and bd.peek32(r + 8) == 0x0F000FB0,
            "the idle task queued with its full frame")


def tasks_waiting(b):
    bd = b.bd
    c = bd.cpu()
    require(bd.peek32(CURRENT) == b.record(14) and c.pc == IDLE and c.sr == 0x20 and ready_empty(b), "the idle task alone")
    for ident, wake in ((7, TASK7_DISPATCH), (6, TASK6_DISPATCH)):
        r = b.record(ident)
        require(bd.peek8(r + 1) == 1 and bd.peek32(bd.peek32(r + 8)) == wake, f"task {ident} waits")


def set_toc(b, first, last, control):
    """A TOC of the tracks first to last, the first with the control byte's upper bits."""
    poke32(b.bd, 0x090001F4, 0x01000000 | first << 16)
    poke32(b.bd, 0x090001F8, 0x01000000 | last << 16)
    poke32(b.bd, 0x09000068 + 4 * (first - 1), control << 24 | 150)


AUDIO, DATA = 0x01, 0x41
CASES = []


# Commands from the idle state.

def command(name, cr1, cr2, cr3, cr4, check, setup=None):
    """A case of one command, run to the idle loop or one of ENDS. The check gets the response and the
    addresses in the buffer RAM that changed."""
    def body(b):
        bd = b.bd
        if setup:
            setup(b)
        ram, buffer_ram = bd.peek(0x0F000000, 0x1000), bd.peek(BUFFER_RAM, BUFFER_RAM_SIZE)
        before = bd.cpu()
        response = b.command(cr1, cr2, cr3, cr4, ENDS)
        if b.exit == IDLE:
            b.returned(before, "a command that posts nothing")
            require(bd.peek32(CURRENT) == b.record(14) and bd.peek8(b.record(14) + 1) == 5 and ready_empty(b),
                    "the idle task runs again")
            require(not b.after_answer(), "no device access past the answer")
        only(changed(bd.peek(0x0F000000, 0x1000), ram, 0x0F000000), MUTABLE, "on-chip RAM")
        check(b, response, changed(bd.peek(BUFFER_RAM, BUFFER_RAM_SIZE), buffer_ram, BUFFER_RAM))
    CASES.append((name, "reset, the idle state changed" if setup else "reset", body))


CACHED = [0x00FF, 0xFFFF, 0xFFFF, 0xFFFF]


def rejected(b, response, buffer_ram):
    require(b.exit == IDLE and not b.posts and b.traps() == 0 and response == [0xFFFF] * 4, "rejected, nothing posted")
    require(not buffer_ram, "the buffer RAM unchanged")


def completed(b, response, buffer_ram, result, cleared):
    """E0 for the disc, ended by task 7 at once: the result, 0x200 to 0x0a00001e and task 6 told. In
    the buffer RAM the addresses in cleared may change too."""
    bd = b.bd
    require(b.exit == TASK6_DISPATCH and b.traps() == 4, "task 7's turn, then task 6's")
    require(b.posts == [(14, 0x07810008, 0x0F000110), (7, 0x06070003, 0x0F0000E0)], "the request, then the end")
    require(bd.peek8(RESULT) == result and bd.peek8(DISC_STATE) == 0 and bd.peek8(BUSY) == 0, "the result, not busy")
    require(list(bd.peek(SAVED_SETTINGS, 3)) == b.at_idle and b.settings() == b.at_idle, "04's settings saved and restored")
    r = b.record(7)
    require(bd.peek8(r + 1) == 1 and bd.peek8(r + 7) == 0 and bd.peek32(0x0F000110) == 0
            and bd.peek32(bd.peek32(r + 8)) == TASK7_DISPATCH, "task 7 waits again")
    c, r = bd.cpu(), b.record(6)
    require(bd.peek32(CURRENT) == r and c.r[11] == 0x06070003 and bd.peek8(r + 4) == 7 and bd.peek32(0x0F0000E0) == 0,
            "task 6 runs with the message")
    idle_queued(b)
    require(response == CACHED, "the kept response")
    require([(e.pc, e.address, e.value) for e in b.after_answer()] == [(0x8C7C, HIRQ, 0x200)], "0x200 to 0x0a00001e alone")
    require(bd.peek32(TAKEN) == 0x07810008, "the message kept")
    only(buffer_ram, [(PARAMETERS, PARAMETERS + 8), (SAVED_SETTINGS, SAVED_SETTINGS + 3), (TAKEN, TAKEN + 4)]
         + [(a, a + 1) for a in cleared], "buffer RAM")


def completes(result, *words, passed=(), not_passed=(), cleared=()):
    """The check of an E0 that completes: its CR1..CR4 kept where the case gives them, and the
    addresses its way passed or did not."""
    def check(b, response, buffer_ram):
        completed(b, response, buffer_ram, result, cleared)
        if words:
            require(b.words(PARAMETERS, 4) == list(words), "CR1..CR4 kept")
        require(all(map(b.visited, passed)) and not any(map(b.visited, not_passed)), "the way to the result")
    return check


def partition_24(b, response, buffer_ram):
    require(b.exit == IDLE and not b.posts and response == [0xFFFF] * 4, "rejected")
    require(b.words(PARAMETERS, 4) == [0xE000, 0, 0x1800, 0], "CR1..CR4 kept before the check")
    only(buffer_ram, [(PARAMETERS, PARAMETERS + 8)], "buffer RAM")


def card_check(b, response, message):
    """A request for the card, stopped at the check that first sends to it."""
    bd = b.bd
    c = bd.cpu()
    require(b.exit == CARD_CHECK and b.posts == [(14, message, 0x0F000160)] and b.traps() == 1, "the request to task 9")
    require(bd.peek32(CURRENT) == b.record(9) and c.r[11] == message and c.r[0] == 1 and c.pr == 0xBB08,
            "the second of the checks")
    require(bd.peek8(0x0F0007B1) == 0 and b.visited(0xBC7C), "the first passed")
    require(bd.peek32(TAKEN) == message and bd.peek8(BUSY) == 1 and bd.peek8(b.record(9) + 7) == 0, "busy, message taken")
    require(not b.after_answer(), "no device access before the check")
    idle_queued(b)
    require(response == CACHED, "the kept response")


def card(b, response, buffer_ram):
    card_check(b, response, 0x09810002)
    require(b.bd.peek8(CARD_REQUEST) == 1, "request 1")
    only(buffer_ram, [(TAKEN, TAKEN + 4), (CARD_REQUEST, CARD_REQUEST + 1)], "buffer RAM")


def answers(*words):
    def check(b, response, buffer_ram):
        require(b.exit == IDLE and not b.posts and not buffer_ram and response == list(words),
                f"answer {hex_words(response)}")
    return check


def not_reached(entry):
    def check(b, response, buffer_ram):
        rejected(b, response, buffer_ram)
        require(not b.visited(entry), f"rejected before 0x{entry:04x}")
    return check


def old_result(*settings):
    """The result of an earlier check in memory, then bytes at an address each."""
    def setup(b):
        poke8(b, RESULT, 0x5A)
        for address, value in settings:
            poke8(b, address, value)
    return setup


command("e0-disc-completes-without-disc", 0xE000, 0, 0, 0, completes(0, 0xE000, 0, 0, 0), old_result())
command("e0-disc-parameters-partition-23", 0xE012, 0x3400, 0x17FE, 0xDCBA, completes(0, 0xE012, 0x3400, 0x17FE, 0xDCBA),
        old_result())
command("e0-disc-partition-24-rejected", 0xE000, 0, 0x1800, 0, partition_24)
command("e0-subcode-2-rejected", 0xE000, 2, 0, 0, rejected)
command("e0-subcode-255-rejected", 0xE000, 0xFF, 0, 0, rejected)
command("e0-mpeg-reaches-card-check", 0xE000, 1, 0, 0, card)
command("e1-disc-status-at-reset", 0xE100, 0, 0x1234, 0x5678, answers(0, 0, 0, 0))
command("e1-mpeg-status-at-reset", 0xE100, 1, 0, 0, answers(0, 0, 0, 0))
command("e1-subcode-2-rejected", 0xE100, 2, 0, 0, rejected)
command("e2-rejected-without-expansion", 0xE200, 0, 0, 0, rejected)
# The bound of the group's table, and IRQ6's gate for a command while a request runs.
command("command-e3-rejected", 0xE300, 0, 0, 0, not_reached(0xC2B6))
command("command-ef-rejected", 0xEF00, 0, 0, 0, not_reached(0xC2B6))
command("e0-busy-rejected-at-entry", 0xE000, 0, 0, 0, not_reached(0x2270), lambda b: poke8(b, BUSY, 1))


def then_e1(b):
    """E1 while task 6 runs, once E0 has completed."""
    bd = b.bd
    old_result()(b)
    b.command(0xE000, extra=ENDS)
    require(b.exit == TASK6_DISPATCH and bd.peek8(BUSY) == 0, "E0 completed")
    b.posts.clear()
    before, traps = bd.cpu(), b.traps()
    require(before.sr == 0x21, "task 6 at mask 2")
    response = b.command(0xE100, extra=ENDS)
    require(b.exit == TASK6_DISPATCH and not b.posts and b.traps() == traps and not b.after_answer(), "answered on its own")
    b.returned(before, "E1")
    require(response == [0, 0, 0, 0], "status 0, result 0")
    r = b.record(6)
    require(bd.peek32(CURRENT) == r and bd.peek8(r + 1) == 5 and bd.peek32(0x0F0001E0) == 0, "task 6 runs on")


CASES.append(("e0-disc-then-e1", "reset, the idle state changed", then_e1))


# E0 for the disc by the host status and the TOC.

def with_toc(first, last, control):
    def setup(b):
        poke8(b, HOST_STATUS, 1)
        set_toc(b, first, last, control)
    return setup


def audio_disc(first, last):
    """A TOC of audio tracks, with the score and the counts of an earlier check in memory."""
    def setup(b):
        with_toc(first, last, AUDIO)(b)
        for address in (SCORE, *COUNTS):
            poke8(b, address, 0x77)
    return setup


def audio_result(thirty, not_passed=()):
    """Result 1, no data track, with the flag of a TOC of 30 tracks."""
    def check(b, response, buffer_ram):
        completes(1, not_passed=not_passed, cleared=COUNTS)(b, response, buffer_ram)
        bd = b.bd
        require(tuple(bd.peek(GATE, 3)) == (0xFF, 0, thirty), "gate open, the score cleared, the 30-track flag")
        require(all(bd.peek8(a) == 0 for a in COUNTS), "the check's counts cleared")
    return check


def report_counts(set_bit3, clear_bit3):
    """A TOC of 30 tracks from 256 lead-in reports, of which one kind is under a quarter."""
    def setup(b):
        audio_disc(1, 30)(b)
        for address, count in ((0x0F0002E0, 0x100), (0x0F0002E4, set_bit3), (0x0F0002E8, clear_bit3)):
            poke32(b.bd, address, count)
    return setup


def before_timer(b, response, buffer_ram):
    bd = b.bd
    require(b.exit == DATA_START and b.posts == [(14, 0x07810008, 0x0F000110)] and b.traps() == 1, "the request alone")
    require(bd.peek32(CURRENT) == b.record(7) and bd.peek8(BUSY) == 1 and bd.peek8(DISC_STATE) == 2
            and bd.peek8(RESULT) == 0 and bd.peek8(GATE) == 0xFF, "the check in progress")
    require(b.settings() == [0, 5, 15] and list(bd.peek(SAVED_SETTINGS, 3)) == b.at_idle, "its own settings, 04's saved")
    require(not b.after_answer(), "no device access before the timer")
    idle_queued(b)
    only(buffer_ram, [(PARAMETERS, PARAMETERS + 8), (SAVED_SETTINGS, SAVED_SETTINGS + 3), (DISC_STATE, DISC_STATE + 1),
                      (TAKEN, TAKEN + 4)], "buffer RAM")


command("e0-disc-host-status-6", 0xE000, 0, 0, 0, completes(0, passed=[0x8544]), old_result((HOST_STATUS, 6)))
command("e0-disc-host-status-7", 0xE000, 0, 0, 0, completes(0, passed=[0x854E]), old_result((HOST_STATUS, 7)))
command("e0-disc-buffer-full", 0xE000, 0, 0, 0, completes(0, passed=[0x855E], not_passed=[0x8564]),
        old_result((HOST_STATUS, 1), (BUFFER_FULL, 1)))
command("e0-disc-audio-toc", 0xE000, 0, 0, 0, audio_result(0), audio_disc(1, 10))
command("e0-disc-audio-toc-30-tracks", 0xE000, 0, 0, 0, audio_result(1), audio_disc(3, 32))
command("e0-disc-toc-count-gate-e4", 0xE000, 0, 0, 0, audio_result(0, [0x858E]), report_counts(0x3F, 0x40))
command("e0-disc-toc-count-gate-e8", 0xE000, 0, 0, 0, audio_result(0, [0x858E]), report_counts(0x40, 0x3F))
command("e0-disc-data-toc-reaches-timer", 0xE000, 0, 0, 0, before_timer, with_toc(1, 10, DATA))
command("e0-disc-without-summary-bit1", 0xE000, 0, 0, 0, completes(0), old_result((HARDWARE_FLAG, 0)))
command("e0-subcode-0-rejects-0892-bit7", 0xE000, 0, 0, 0, rejected, lambda b: poke8(b, CARD_FLAGS, 0x80))
command("e0-subcode-1-rejects-0892-bit7", 0xE000, 1, 0, 0, rejected, lambda b: poke8(b, CARD_FLAGS, 0x80))
command("e0-mpeg-requires-summary-bit1", 0xE000, 1, 0, 0, rejected, lambda b: poke8(b, HARDWARE_FLAG, 0))


# E2 with a card extension's version set. Each: the case's name, CR1..CR4 and whether it is accepted.
E2_REQUESTS = [
    ("e2-offset-123-count-10-filter-5", 0xE200, 0x0123, 0x0500, 0x0010, True),
    ("e2-end-0800-accepted", 0xE200, 0x07FF, 0x0000, 0x0001, True),
    ("e2-filter-23-accepted", 0xE200, 0, 0x1700, 0, True),
    ("e2-offset-0800-rejected", 0xE200, 0x0800, 0, 0, False),
    ("e2-offset-high-byte-rejected", 0xE201, 0, 0, 0, False),
    ("e2-end-0801-rejected", 0xE200, 0x07FF, 0x0000, 0x0002, False),
    ("e2-filter-24-rejected", 0xE200, 0, 0x1800, 0, False),
]


def e2_accepted(offset, f, count):
    def check(b, response, buffer_ram):
        bd = b.bd
        card_check(b, response, 0x09810004)
        require(bd.peek8(CARD_REQUEST) == 2 and bd.peek32(0x0907538C) == offset and bd.peek32(0x09075390) == offset + count
                and bd.peek8(0x09075398) == f, "request 2 with its offset, end and filter")
        only(buffer_ram, [(TAKEN, TAKEN + 4), (CARD_REQUEST, CARD_REQUEST + 1), (0x0907538C, 0x09075394),
                          (0x09075398, 0x09075399)], "buffer RAM")
    return check


def e2_setup(*values):
    """A card extension's version, then a byte at an address."""
    def setup(b):
        poke8(b, CARD_VERSION, 1)
        if values:
            poke8(b, *values)
    return setup


for name, cr1, cr2, cr3, cr4, accepted in E2_REQUESTS:
    command(name, cr1, cr2, cr3, cr4, e2_accepted(cr2, cr3 >> 8, cr4) if accepted else rejected, e2_setup())
command("e2-rejects-clear-summary-bit1", 0xE200, 0, 0, 0, rejected, e2_setup(HARDWARE_FLAG, 0))
command("e2-rejects-0892-bit7", 0xE200, 0, 0, 0, rejected, e2_setup(CARD_FLAGS, 0x80))


# E1 with results set in memory: the disc's word 0104, the card's words 0302 and 1234. Each: the case's
# name, the subcode, the bytes set beside them and the response.
E1_ANSWERS = [
    ("e1-disc-result-word", 0, [], (0x0000, 0x0104, 0, 0)),
    ("e1-mpeg-words", 1, [], (0x0000, 0x0302, 0, 0x1234)),
    ("e1-disc-ignores-0892-bit7", 0, [(CARD_FLAGS, 0x80)], (0x0000, 0x0104, 0, 0)),
    ("e1-mpeg-rejects-0892-bit7", 1, [(CARD_FLAGS, 0x80)], (0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF)),
    ("e1-status-selector-0", 0, [(0x0F00026C, 0x21), (0x0F000274, 0x33)], (0x2100, 0x0104, 0, 0)),
    ("e1-status-selector-1", 0, [(0x0F00026C, 0x21), (0x0F000274, 0x33), (0x0F00027C, 1)], (0x3300, 0x0104, 0, 0)),
    ("e1-status-forced-zero", 0, [(0x0F00026C, 0x21), (0x0F0002A6, 0x08)], (0x0000, 0x0104, 0, 0)),
    ("e1-status-forced-9", 0, [(0x0F00026C, 0x21), (0x0F0002A7, 0x08)], (0x0900, 0x0104, 0, 0)),
]


def results_setup(settings):
    def setup(b):
        poke8(b, 0x0F000786, 0x01, 0x04)
        poke8(b, 0x0F0007AC, 0x03, 0x02, 0x12, 0x34)
        for address, value in settings:
            poke8(b, address, value)
    return setup


for name, subcode, settings, response in E1_ANSWERS:
    command(name, 0xE100, subcode, 0, 0, answers(*response), results_setup(settings))


# Tasks 7 and 9 entered at their dispatches, and task 7 at the ends of the check.

def entered(name, entry, exits, setup, check):
    def body(b):
        setup(b)
        b.enter(entry, exits)
        check(b)
    CASES.append((name, f"0x{entry:04x}, from the idle state", body))


def goes_to(end):
    def check(b):
        require(b.exit == end and b.traps() == 0 and not b.device(), f"the message goes to 0x{b.exit:04x}")
    return check


# Each: the message, the root directory's frame, which payload 0 looks at, and where it goes.
TASK7_REQUESTS = [
    (0x07060000, 0, 0x7822), (0x07030000, 0, 0x77D4), (0x07810000, 0, 0x7B6C), (0x07810000, 1, 0x7C06),
    (0x07810001, 0, 0x7E88), (0x07810002, 0, 0x7F88), (0x07810004, 0, 0x7F10), (0x07810005, 0, 0x7F44),
    (0x07810006, 0, 0x8228), (0x07810007, 0, 0x78B2), (0x07810008, 0, 0x8510), (0x07810009, 0, TASK7_WAIT),
]


def message_setup(message, *settings):
    def setup(b):
        set_registers(b.bd, r11=message)
        for address, *values in settings:
            poke8(b, address, *values)
    return setup


for message, root, end in TASK7_REQUESTS:
    entered(f"task7-route-{message:08x}{'-0760-set' if root else ''}", TASK7_DISPATCH, {e for *_, e in TASK7_REQUESTS},
            message_setup(message, (0x0F000760, 0, 0, 0, root)), goes_to(end))
for message, flags, end in ((0x09810000, 0, 0xBBC6), (0x09810001, 0, 0xBA46), (0x09810002, 0x80, 0xBA5E)):
    entered(f"task9-route-{message:08x}{'-0892-bit7' if flags else ''}", 0xBA48, {0xBBC6, 0xBA46, 0xBA5E},
            message_setup(message, (CARD_FLAGS, flags)), goes_to(end))

# Task 7's other classes. Each: the message, the check's state, the busy flag and where it goes.
TASK7_CLASSES = [
    (0x07030000, 0, 0, 0x79E4), (0x07050000, 0, 0, TASK7_WAIT),
    (0x07060000, 0, 1, 0x8494), (0x07060000, 0, 0, TASK7_WAIT), (0x07060001, 0, 0, TASK7_WAIT),
    (0x07060002, 5, 1, 0x8952), (0x07060003, 0, 0, 0x8494), (0x07060004, 0, 0, TASK7_WAIT),
    (0x07070001, 3, 1, TASK7_WAIT),
    (0x07040000, 1, 1, 0x7954), (0x07040000, 3, 1, HEADER_SCAN), (0x07040000, 6, 1, 0x8A60), (0x07040000, 7, 1, 0x8DA8),
    (0x07040000, 0, 0, TASK7_WAIT), (0x07040000, 5, 1, TASK7_WAIT),
    (0x07040001, 3, 1, 0x82BE), (0x07040002, 3, 1, TASK7_WAIT), (0x07040003, 3, 1, TASK7_WAIT),
]


def class_goes_to(message, busy, end):
    def check(b):
        require(b.exit == end and not b.posts, f"the message goes to 0x{b.exit:04x}")
        if message == 0x07060000 and not busy:
            require(b.visited(0x7ABC) and b.last_written(HIRQ) == 0x200, "the disc gone: its state set up again")
    return check


for message, state, busy, end in TASK7_CLASSES:
    entered(f"task7-{message:08x}-state-{state}{'-busy' if busy else ''}", TASK7_DISPATCH, {e for *_, e in TASK7_CLASSES},
            message_setup(message, (DISC_STATE, state), (BUSY, busy)), class_goes_to(message, busy, end))


def timed_out(result, gate):
    def check(b):
        require(b.bd.peek8(RESULT) == result and b.bd.peek8(GATE) == gate, "the timeout's result and gate")
    return check


# State 7 keeps the result, so one no other state stores is there before.
for state, before, result in ((2, 4, 0), (3, 4, 0), (6, 4, 3), (7, 0x5A, 0x5A), (0, 4, 3)):
    entered(f"task7-07070000-state-{state}", TASK7_DISPATCH, {0x8BD4},
            message_setup(TASK7_TIMER, (DISC_STATE, state), (RESULT, before), (GATE, 0xFF)),
            timed_out(result, 0xFF if state == 7 else 0))


def result_setup(result, state, busy, *settings):
    def setup(b):
        set_registers(b.bd, r0=result)
        poke8(b, DISC_STATE, state)
        poke8(b, BUSY, busy)
        if settings:
            poke8(b, SAVED_SETTINGS, *settings)
    return setup


def result_other_state(b):
    r = b.bd.cpu().r
    require(b.bd.peek8(RESULT) == 3 and r[0] == 3 and r[11] == TASK7_TIMER and b.traps() == 1,
            "the result stored, the timer cancelled, on to the release")


def result_11(b):
    require(b.posts == [(14, 0x06070003, 0x0F0000E0)] and b.bd.peek8(RESULT) == 0x11 and b.bd.peek8(BUSY) == 1
            and b.bd.peek8(DISC_STATE) == 2 and b.settings() == [0x44, 0x55, 0x66] and not b.device(),
            "task 6 told and 04's settings restored, then on to the disc gone")


entered("disc-auth-result-other-state", 0x8BD0, {0x8BE6}, result_setup(3, 3, 0), result_other_state)
entered("disc-auth-result-11-reinitializes", 0x8BD0, {0x7838}, result_setup(0x11, 2, 1, 0x44, 0x55, 0x66), result_11)


# Partition 9 with three sectors in slots 2, 4 and 3, the check's cursor past the first.

def three_sectors(b):
    poke8(b, 0x0F000772, 9)
    poke8(b, 0x0F00078B, 1)
    poke8(b, 0x0F000600 + 6 * 9, 2, 4, 3)
    poke8(b, 0x0F000354 + 4, 0xFF)
    poke8(b, 0x0F000348, 5)
    poke8(b, 0x0F00034A, 197)
    poke8(b, 0x0F000350, 0, 3)


def sectors_released(b):
    require(partition(b, 9) == [2] and b.bd.peek8(0x0F00034A) == 199 and b.bd.peek16(0x0F000350) == 1,
            "the sectors past the cursor back in the pool")


def state_4_setup(b):
    message_setup(0x07040000, (DISC_STATE, 4))(b)
    three_sectors(b)


def state_4(b):
    sectors_released(b)
    bd = b.bd
    require(bd.peek8(0x0F000601 + 6 * 9) == 2 and bd.peek8(0x0F000354 + 2) == 0xFF, "slot 2 the partition's tail")
    require(bd.peek8(0x0F000349) == 4 and bd.peek8(0x0F000354 + 201) == 3, "the run at the pool's tail")


def buffered_timeout_setup(b):
    message_setup(TASK7_TIMER, (DISC_STATE, 3), (BUSY, 1))(b)
    three_sectors(b)
    poke8(b, 0x0F000600 + 6 * 9 + 3, 1)
    poke8(b, 0x0F000420 + 16 * 9, 0x40)
    poke32(b.bd, 0x0F000420 + 16 * 9 + 8, 150)
    poke32(b.bd, 0x0F000420 + 16 * 9 + 12, 15)
    poke8(b, 0x0F000690, 9)
    poke8(b, 0x0F0005A0 + 4 * 9, 0x80)


def filter_cleared(b, f):
    record = 0x0F000420 + 16 * f
    return (b.bd.peek8(record) == 0 and b.bd.peek32(record + 8) == 0 and b.bd.peek32(record + 12) == 0
            and b.bd.peek8(0x0F000690) == 0xFF and b.bd.peek8(0x0F0005A0 + 4 * f) == 0xFF)


def buffered_timeout(b):
    b.posted([0x06070003], "the check over")
    require(b.bd.peek8(RESULT) == 0 and b.bd.peek8(BUSY) == 0, "result 0")
    sectors_released(b)
    require(b.bd.peek8(0x0F000600 + 6 * 9 + 3) == 0 and filter_cleared(b, 9), "the filter cleared, the device disconnected")


entered("task7-sector-state-4-releases", TASK7_DISPATCH, {TASK7_WAIT}, state_4_setup, state_4)
entered("task7-timeout-releases-buffered-sectors", TASK7_DISPATCH, {TASK7_WAIT}, buffered_timeout_setup, buffered_timeout)


# The sectors asked for by the state of the check: three for its sector checks, the count at
# 0x0f000208 for the extension.

def sector_request_setup(state):
    def setup(b):
        poke8(b, DISC_STATE, state)
        poke8(b, 0x0F000772, 2)
        poke32(b.bd, 0x0F0002BC, 0x49124)
        poke8(b, 0x0F000208, 9)
    return setup


def sectors_requested(count):
    def check(b):
        bd = b.bd
        b.posted([0x06070002], "the request to task 6")
        require(bd.peek8(0x0F000440) == 0x40 and bd.peek32(0x0F000448) == 0x49124 and bd.peek32(0x0F00044C) == count
                and bd.peek8(0x0F00060F) == 1 and bd.peek8(0x0F000690) == 2 and bd.peek8(0x0F0005A8) == 0x80,
                f"{count} frames through filter 2 from the device")
    return check


for state, count in ((6, 3), (7, 9)):
    entered(f"sector-request-state-{state}", 0x8D24, {TASK7_WAIT}, sector_request_setup(state), sectors_requested(count))


# TRAPA 0x25, which cancels a timer, from its call in the result's path. Each: the case's name, the
# table before and after, r0 and what it does to ITU4: nothing, the next deadline set or its
# interrupt off.
OTHERS = [(1, 0x10), (2, 0x20), (3, 0x30), (4, 0x40)]
CANCELS = [
    ("timer-cancel-empty", [], [], 0xFFFFFFFF, None),
    ("timer-cancel-absent", [(0x05050000, 0x100), (0x06060000, 0x200)], [(0x05050000, 0x100), (0x06060000, 0x200)],
     0xFFFFFFFF, None),
    ("timer-cancel-first-reprograms", [(TASK7_TIMER, 0x1234), (0x06060000, 0x5678), (0x05050000, 0x9ABC)],
     [(0x06060000, 0x5678), (0x05050000, 0x9ABC)], 0, "next"),
    ("timer-cancel-last-disables", [(TASK7_TIMER, 0x1234)], [], 0, "off"),
]
for n, place in ((1, "second"), (2, "third"), (3, "fourth")):
    CANCELS.append((f"timer-cancel-{place}", OTHERS[:n] + [(TASK7_TIMER, OTHERS[n][1])] + OTHERS[n + 1:],
                    OTHERS[:n] + OTHERS[n + 1:], 0, None))


def cancel_setup(before):
    def setup(b):
        b.set_timers(before)
        b.bd.write(TIER4, 1, 0x03)
        b.bd.write(GRA4, 2, 0xAABB)
    return setup


def cancelled(after, r0, itu4):
    def check(b):
        bd = b.bd
        c = bd.cpu()
        require(b.timers() == after, "the timer table")
        require(c.r[0] == r0 and b.traps() == 1 and c.gbr == 0x05FFFF00 and c.sr == 0x20, "the trap's return")
        accesses = [(e.address, e.kind == binding.LOG_WRITE) for e in b.device()]
        expected = {None: [], "next": [(GRA4, True)], "off": [(TIER4, False), (TIER4, True)]}
        require(accesses == expected[itu4], f"ITU4's accesses: {[(hex(a), w) for a, w in accesses]}")
        require(bd.peek16(GRA4) == (0x787F if itu4 == "next" else 0xAABB), "the next deadline in GRA4")
        require(bd.peek8(TIER4) & 7 == (2 if itu4 == "off" else 3), "compare match A's enable")
    return check


for name, before, *rest in CANCELS:
    entered(name, 0x8BD4, {0x8BDC}, cancel_setup(before), cancelled(*rest))


# TRAPA 0x24, which starts a timer, from its call at the start of the check, with 5 overflows counted
# and TCNT4 at 0x1234. Each: the case's name, the table before and the place of the new entry, none for
# a full table.
START_DONE = 0x85FA
DEADLINE = (5 << 8) + 0x12 + TIMEOUT
STARTS = [
    ("timer-start-empty-table", [], 0),
    ("timer-start-after-earlier-entry", [(0x06060000, DEADLINE - 1)], 1),
    ("timer-start-before-later-entry", [(0x06060000, DEADLINE + 1)], 0),
    ("timer-start-equal-deadline-after", [(0x06060000, DEADLINE)], 1),
    ("timer-start-third-of-four", [(1, DEADLINE - 2), (2, DEADLINE - 1), (3, DEADLINE + 1)], 2),
    ("timer-start-second-of-three", [(1, DEADLINE - 1), (2, DEADLINE + 1)], 1),
    ("timer-start-full-table", [(1, 1), (2, 2), (3, 3), (4, 4)], None),
]


def start_setup(before):
    def setup(b):
        b.set_timers(before)
        poke32(b.bd, OVERFLOWS, 5)
        b.bd.write(TIER4, 1, 4)
        b.bd.write(GRA4, 2, 0xAABB)
        b.bd.timer_compare(4)
        b.bd.timer_counter(4, 0x1234)
    return setup


def started(before, place):
    def check(b):
        bd = b.bd
        r0 = bd.cpu().r[0]
        accesses = [(e.pc, e.address) for e in b.device()]
        require(accesses[0] == (0x1D9C, TCNT4), "TCNT4 read")
        if place is None:
            require(b.visited(0x1BF8) and b.traps() == 2 and r0 == 0xFFFFFFFF, "a full table: the diagnostic trap, then -1")
            require(b.timers() == before and len(accesses) == 1, "the table and ITU4 kept")
            return
        require(b.timers() == before[:place] + [(TASK7_TIMER, DEADLINE)] + before[place:], "the table by deadline")
        require(r0 == 0 and bd.cpu().sr == 0x20 and b.traps() == 1, "the trap's return")
        if place == 0:
            require([a for _, a in accesses[1:]] == [GRA4, TSR4, TSR4, TIER4, TIER4], "GRA4, then TSR4 and TIER4")
            require(bd.peek16(GRA4) == (DEADLINE & 0xFF) << 8 | 0x7F and bd.peek8(TIER4) & 7 == 5 and bd.peek8(TSR4) == 0xF8,
                    "the first deadline in GRA4, its flag cleared, its interrupt on")
        else:
            require(len(accesses) == 1 and bd.peek16(GRA4) == 0xAABB and bd.peek8(TIER4) & 7 == 4, "ITU4 kept")
    return check


for name, before, place in STARTS:
    entered(name, DATA_START, {START_DONE}, start_setup(before), started(before, place))


def overflow_between_reads(b):
    """An overflow between the trap's reads of the count and of TCNT4: it reads both again."""
    bd = b.bd
    b.set_timers([])
    poke32(bd, OVERFLOWS, 5)
    bd.timer_counter(4, 0xFFF0)
    b.enter(DATA_START, {0x1D9E})
    b.overflow({START_DONE})
    require(b.exit == START_DONE and bd.peek32(OVERFLOWS) == 6 and b.timers() == [(TASK7_TIMER, (6 << 8) + TIMEOUT)],
            "a deadline from the new count")


CASES.append(("timer-start-overflow-between-reads", f"0x{DATA_START:04x}, from the idle state", overflow_between_reads))


# ITU4's handlers from the idle loop. A compare match A that posts ends at the scheduler. Each: the
# case's name, the table, the overflows counted and how many of its entries are due.
SCHEDULER = 0x102E
EXPIRIES = [
    ("timer-expiry-not-due", [(0x07070000, 0x2FB03)], 0x2FA, 0),
    ("timer-expiry-single", [(0x07070000, 0x2FB03)], 0x2FB, 1),
    ("timer-expiry-reprograms-next", [(0x07070000, 0x2FB03), (0x07040000, 0x2FE44)], 0x2FB, 1),
    ("timer-expiry-two-due", [(0x07070000, 0x2FB03), (0x07040000, 0x2FB03), (0x06070000, 0x30010)], 0x2FB, 2),
    ("timer-expiry-all-due", [(0x07070000, 0x2FA00), (0x07040000, 0x2FA10), (0x06070000, 0x2FB00), (0x07060000, 0x2FB03)],
     0x2FB, 4),
]


def expiry(table, overflows, due):
    def body(b):
        bd = b.bd
        b.set_timers(table)
        poke32(bd, OVERFLOWS, overflows)
        bd.write(TIER4, 1, 5)
        bd.write(GRA4, 2, 0x037F)
        b.clear_device()
        b.compare_a({SCHEDULER})
        require([(task, m) for task, m, _ in b.posts] == [(14, ident) for ident, _ in table[:due]],
                "the entries due posted in order")
        left = table[due:]
        require(b.timers() == left and not bd.peek8(TSR4) & 1, "the rest kept, the flag cleared")
        if not due:
            require(b.exit == IDLE and [e.address for e in b.device()] == [TSR4, TSR4, GRA4],
                    "the flag cleared, the time read from GRA4, back to the idle loop")
            return
        require(b.exit == SCHEDULER and bd.cpu().r[15] == 0x0F0008F8, "the scheduler, on the interrupt's stack")
        require(bd.peek8(TIER4) & 7 == (5 if left else 4), "the interrupt on while an entry is left")
        require(not left or bd.peek16(GRA4) == (left[0][1] & 0xFF) << 8 | 0x7F, "the next deadline in GRA4")
    return body


def overflow_counted(b):
    bd = b.bd
    poke32(bd, OVERFLOWS, 0x1234)
    b.clear_device()
    b.overflow()
    require(b.exit == IDLE and bd.peek32(OVERFLOWS) == 0x1235 and not bd.peek8(TSR4) & 4, "counted, the flag cleared")
    require([(e.pc, e.address) for e in b.device()] == [(0x1C7A, TSR4)] * 2, "TSR4 alone")


for name, *rest in EXPIRIES:
    CASES.append((name, "reset, the idle state changed", expiry(*rest)))
CASES.append(("timer-overflow-increments-counter", "reset, the idle state changed", overflow_counted))


# E0 for a data track, run past the timer to the idle loop, where the check waits for its sectors.

def request_sectors(b, p, tcnt=0x1234, frame=150, setup=None):
    """The request for partition p with TCNT4 at tcnt, which asks for 15 sectors from the frame."""
    bd = b.bd
    with_toc(1, 10, DATA)(b)
    if setup:
        setup(b)
    bd.timer_counter(4, tcnt)
    b.host(0xE000, 0, p << 8, 0)
    require(b.traps() == 9 and b.posts == [(14, 0x07810008, 0x0F000110), (7, 0x06070002, 0x0F0000E0)],
            "the request, then the sectors asked of task 6")
    deadline = (tcnt >> 8) + TIMEOUT
    require(b.timers() == [(TASK7_TIMER, deadline)], "the timeout")
    require(bd.peek16(GRA4) == (deadline & 0xFF) << 8 | 0x7F and bd.peek8(TIER4) & 5 == 5 and not bd.peek8(TSR4) & 1,
            "the deadline in GRA4, its interrupt on")
    require([(e.pc, e.address) for e in b.after_answer()] ==
            [(0x1D9C, TCNT4), (0x1E26, GRA4), (0x1E2A, TSR4), (0x1E2A, TSR4), (0x1E2E, TIER4), (0x1E2E, TIER4)],
            "ITU4's registers alone past the answer")
    f, connections, record = 0x0F000420 + 16 * p, 0x0F0005A0 + 4 * p, 0x0F000600 + 6 * p
    require(bd.peek8(f) == 0x40 and bd.peek32(f + 8) == frame and bd.peek32(f + 12) == 15, "the filter's 15 frames")
    require(bd.peek8(connections) == 0x80 and bd.peek16(connections + 2) == 0xA0FF | p << 8 and bd.peek8(0x0F000690) == p,
            "the device to filter p, filter p to partition p")
    require(bd.peek8(record + 2) == 0 and bd.peek8(record + 3) == 1 and bd.peek8(0x0F00078B) == 0
            and bd.peek8(0x0F000772) == p, "an empty partition that notifies, the cursor at 0")
    require(bd.peek8(0x0907ADCE) == 15 and bd.peek8(DISC_STATE) == 3 and bd.peek8(GATE) == 0xFF and bd.peek8(BUSY) == 1
            and bd.peek32(0x0F0002BC) == frame and bd.peek8(RESULT) == 0, "the header scan's state")
    tasks_waiting(b)
    b.posts.clear()
    b.clear_device()


def second_session(b):
    """Bit 7 of the disc flags with a TOC entry of track 3, where the sectors then start."""
    poke8(b, 0x0F00025F, 0x80)
    poke8(b, 0x09000000, 0x10)
    poke8(b, 0x09000010, 3)
    poke32(b.bd, 0x09000070, 0x41012345)


def sector_arrives(b, header):
    """A sector in the oldest queued slot, one more slot queued behind it, and task 5's completion of
    it on its own stack. The interrupted context is put back. Returns the slot."""
    bd = b.bd
    interrupted = bd.cpu()
    b.call(0x4E98, 5)
    b.call(0x4BAE, 5)
    n = bd.peek8(0x0F000314)
    bd.poke(slot(n), b"\x00" + b"\xff" * 10 + b"\x00" + header.to_bytes(4, "big")
            + bytes(i * 7 & 0xFF for i in range(16, 0x930)))
    b.call(0x4C52, 5)
    bd.set_cpu(interrupted)
    return n


def sector_then_poll(b):
    bd = b.bd
    request_sectors(b, 5)
    n = sector_arrives(b, 0x00020001)
    require(b.posts == [(14, 0x07040000, 0x0F000104)], "the sector's message to task 7")
    require(partition(b, 5) == [n] and bd.peek16(0x0F000350) == 1 and bd.peek8(0x0F000323) == 5
            and bd.peek8(0x0F000317) == n, "in partition 5")
    require(bd.peek32(0x0F000340) == 151 and bd.peek32(0x0F0002AC) == 0x80000000 | 151
            and bd.peek32(HEADS + 20) == b.record(7), "the next frame, task 7 ready")
    require([(e.pc, e.address, e.value) for e in b.device()] == [(0x4CB2, HIRQ, 4)], "4 to 0x0a00001e alone")
    b.posts.clear()
    response = b.host(0xE100, at=HEADER_SCAN)
    require(response[:2] == [0xFFFF, 0xFFFF] and not b.posts, "E1 rejected while busy")
    require(bd.peek32(CURRENT) == b.record(7) and bd.cpu().r[11] == 0x07040000 and bd.peek32(0x0F000104) == 0,
            "task 7 takes the sector to the header scan")


def times_out(b):
    """No sector: an overflow and a compare match A each period until the deadline."""
    bd = b.bd
    request_sectors(b, 5)
    (_, deadline), = b.timers()
    periods = 0
    while not b.posts:
        count = bd.peek32(OVERFLOWS)
        b.overflow()
        require(b.exit == IDLE and not b.posts and bd.peek32(OVERFLOWS) == count + 1 and not bd.peek8(TSR4) & 4, "counted")
        b.compare_a()
        require(b.exit == IDLE and (b.posts or b.timers() == [(TASK7_TIMER, deadline)]) and not bd.peek8(TSR4) & 1,
                "not due before the deadline")
        periods += 1
    require(periods == deadline >> 8, f"due after {periods} periods")
    require([(task, m) for task, m, _ in b.posts] == [(14, TASK7_TIMER), (7, 0x06070003)], "the timer, then the end")
    require(bd.peek8(RESULT) == 0 and bd.peek8(GATE) == 0 and bd.peek8(DISC_STATE) == 0 and bd.peek8(BUSY) == 0
            and b.last_written(HIRQ) == 0x200, "result 0, the gate shut, not busy")
    require(not b.timers() and not bd.peek8(TIER4) & 1, "no timer, its interrupt off")
    require(filter_cleared(b, 5) and bd.peek8(0x0F0005B6) == 0xA5 and bd.peek8(0x0F000621) == 0,
            "the filter cleared, the device disconnected")
    require(b.settings() == b.at_idle, "04's settings restored")
    tasks_waiting(b)
    # A sector that completes after the end goes back to the pool.
    b.posts.clear()
    free = bd.peek8(0x0F00034A)
    n = sector_arrives(b, 0x00020101)
    require(not b.posts and bd.peek8(0x0F00034A) == free and bd.peek8(0x0F000349) == n and bd.peek8(0x0F000323) == 0xFF
            and bd.peek16(0x0F000350) == 0, "a later sector dropped at the gate")


def due(b):
    """The overflow count set to the deadline's, so the next compare match A finds the timer due."""
    (_, deadline), = b.timers()
    poke32(b.bd, OVERFLOWS, deadline >> 8)


def sector_then_timeout(b):
    bd = b.bd
    request_sectors(b, 5)
    sector_arrives(b, 0x00020001)
    b.posts.clear()
    due(b)
    b.compare_a({HEADER_SCAN})
    require(b.exit == HEADER_SCAN and [m for _, m, _ in b.posts] == [TASK7_TIMER], "the timer posted")
    require(bd.peek32(CURRENT) == b.record(7) and bd.cpu().r[11] == 0x07040000 and bd.peek32(0x0F00010C) == TASK7_TIMER
            and bd.peek32(0x0F000104) == 0, "task 7 takes the sector first, the timer's message waits")


def timeout_in_state(state, result, before, released):
    """The timeout with the check in a state, where only state 2 leaves the filter connected."""
    def body(b):
        bd = b.bd
        request_sectors(b, 5)
        poke8(b, DISC_STATE, state)
        poke8(b, RESULT, before)
        due(b)
        b.compare_a()
        require(b.exit == IDLE, "idle")
        b.posted([TASK7_TIMER, 0x06070003], "the timer, then the end")
        require(bd.peek8(RESULT) == result and bd.peek8(GATE) == (0xFF if state == 7 else 0) and bd.peek8(DISC_STATE) == 0
                and bd.peek8(BUSY) == 0, "the result by the state")
        require((bd.peek8(0x0F000470) == 0) == released and (bd.peek8(0x0F000690) == 0xFF) == released, "the filter")
        tasks_waiting(b)
    return body


ON_DATA = "reset, a TOC and the host status set at idle"
CASES += [
    ("e0-data-disc-requests-header-sectors", ON_DATA, lambda b: request_sectors(b, 5)),
    ("e0-data-disc-partition-0", ON_DATA, lambda b: request_sectors(b, 0, 0xFF00)),
    ("e0-data-disc-partition-23", ON_DATA, lambda b: request_sectors(b, 23, 0x0001)),
    ("e0-data-disc-start-from-toc", ON_DATA, lambda b: request_sectors(b, 5, frame=0x012345, setup=second_session)),
    ("e0-data-disc-sector-then-e1-poll", ON_DATA, sector_then_poll),
    ("e0-data-disc-times-out", ON_DATA, times_out),
    ("e0-data-disc-sector-then-timeout", ON_DATA, sector_then_timeout),
]
CASES += [(f"timeout-in-disc-state-{state}", ON_DATA, timeout_in_state(state, *rest))
          for state, *rest in ((2, 0, 0, False), (3, 0, 0, True), (4, 3, 0, True), (5, 3, 0, True), (6, 3, 0, True),
                               (7, 0x5A, 0x5A, True))]


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses],
                messages=hex_messages(b))


def run(context):
    return run_test(context, "group_e", CASES, GroupEBench, figures)
