"""A board at the idle loop that a test gives events one at a time, for the tests of the firmware's
commands, drive link, sector reads and transfers.

A bench is a board at idle with one layer's allowances. The test raises each event on the board and
the CPU accepts it: a command is CR1..CR4 from the host, a link frame comes from the fed drive, a
sector pulse is the decoder's flag with TCNT4 set, a sector is the decoder input moved by DMA channel
0, a deferred post is ITU4's compare match B, channel 1 moves words from or to the host's side and
the data port reads the words the host put in the FIFO. Each run goes on to one of the bench's stops,
and the messages posted on the way are kept. A test can also enter a routine on a task's stack, or
wake a task with a message at the address its wait returns to.

The handlers' frames are checked on every event against the CPU as it was when the board raised
it: IRQ6's full frame and its workspace, and the full frames of the strobe, the receive and compare
match B. IRQ7, DEI0 and DEI1 return to the interrupted registers.
"""
from collections import Counter

from cdblock import binding, cdb105, host
from cdblock.host import RunError

from . import areas
from .areas import inside
from .checks import IO, allow, layer, stray_writes, watch
from .common import EmulatorError, Suite
from .pins import Pins
from .state import CURRENT, RETURN, idle_board, record, set_registers

IDLE = cdb105.IDLE
# Interrupt vectors: IRQ6, IRQ7, DEI0, DEI1, IMIB3 (the link's strobe), ITU4's compare matches A and
# B and its overflow, and RXI0.
IRQ6, IRQ7, DEI0, DEI1, STROBE, IMIA4, IMIB4, OVI4, RECEIVE = 70, 71, 72, 74, 93, 96, 97, 98, 101
NAMES = {IRQ6: "IRQ6", IRQ7: "IRQ7", DEI0: "DEI0", DEI1: "DEI1", STROBE: "IMIB3", IMIA4: "IMIA4", IMIB4: "IMIB4",
         OVI4: "OVI4", RECEIVE: "RXI0"}
# The IRQ6 handler's device accesses for an answered command, in order: PC, address, write. The
# command's own accesses may come between the reads and the writes.
TRANSACTIONS = [(0x1F70, 0x0A000004, True), (0x1F74, 0x0A000016, False), (0x1F78, 0x0A000014, False),
                (0x1F7C, 0x0A000012, False), (0x1F80, 0x0A000010, False), (0x1FB6, 0x0A000010, True),
                (0x1FBA, 0x0A000012, True), (0x1FBE, 0x0A000014, True), (0x1FC2, 0x0A000016, True),
                (0x1FC8, 0x0A00001E, True)]
POST = 0x1208
# Where the handlers have saved the full frame and kept SP in the current record: IRQ6, the link's
# strobe, its receive and compare match B. IRQ6 posts with its workspace restored.
IRQ6_FRAME, IRQ6_POSTING, STROBE_FRAME, RECEIVE_FRAME, COMPARE_B_FRAME = 0x1F6A, 0x1FCE, 0x97F2, 0x98A6, 0x1D62
DMAOR, SAR1, DAR1, TCR1, CHCR1 = 0x05FFFF48, 0x05FFFF50, 0x05FFFF54, 0x05FFFF5A, 0x05FFFF5E
TCR0, CHCR0, TIER4 = 0x05FFFF4A, 0x05FFFF4E, 0x05FFFF34
# CHCR0 as the firmware arms channel 0 for a sector.
CHCR0_ARMED = 0x436D
HIRQ, DECODER_ENABLES = 0x0A00001E, 0x0A00000A
# A drive report's message to task 6.
REPORT = 0x06830000


class Failure(Exception):
    """A requirement that did not hold, which ends the case."""


def require(condition, what):
    if not condition:
        raise Failure(what)


def bcd(value):
    return (value // 10) << 4 | value % 10


def msf(frame):
    return bcd(frame // 4500), bcd(frame % 4500 // 75), bcd(frame % 75)


# The drive's reports and commands, 11 bytes each, and the link frame that carries one.

def qpos(status, control, track, index, fad, start):
    """A report of the position fad in a track that starts at frame start."""
    return [status, control, bcd(track), bcd(index), *msf(abs(fad - start)), 0, *msf(fad)]


def point(control, p, frame):
    """A lead-in report of the TOC entry p, a track or the lead-out."""
    return [0x04, control, 0, p, 0, 0, 0, 0, *msf(frame)]


def drive_frame(report):
    """The 13 bytes of an 11-byte report or command on the link: its bytes, their check byte and the
    last byte."""
    return bytes(report) + bytes([~sum(report) & 0xFF, 0])


def drive_command(*head, speed=1):
    """The 12 bytes task 6 stages for a drive command: its first bytes, byte 10, which behaves as the
    drive's speed, 1 single and 2 double, and byte 11."""
    return bytes(head).ljust(10, b"\0") + bytes([speed, 1])


# The sector buffer.

def slot(n):
    return 0x09000230 + 0x930 * n


def pool(b, n):
    """The next n slots of the free pool."""
    slots, p = [], b.bd.peek8(0x0F000348)
    for _ in range(n):
        slots.append(p)
        p = b.bd.peek8(0x0F000354 + p)
    return slots


def partition(b, p):
    """Partition p's slots in link order."""
    bd = b.bd
    slots, n = [], bd.peek8(0x0F000600 + 6 * p)
    for _ in range(bd.peek8(0x0F000602 + 6 * p)):
        slots.append(n)
        n = bd.peek8(0x0F000354 + n)
    return slots


def check_frame(bd, interrupted, what):
    """The full frame a handler saved below the interrupted SP: PC and SR, r0..r13, PR, GBR, MACH and
    MACL, with SP kept in the current record."""
    top = interrupted.r[15]
    require(bd.cpu().r[15] == top - 80 and bd.peek32(bd.peek32(CURRENT) + 8) == top - 80, f"saved full {what} frame")
    require(bd.peek32(top - 8) == interrupted.pc and bd.peek32(top - 4) == interrupted.sr, f"{what} architectural PC/SR")
    require(all(bd.peek32(top - 12 - 4 * r) == interrupted.r[r] for r in range(14)), f"{what} general-register frame")
    require(bd.peek32(top - 68) == interrupted.pr and bd.peek32(top - 72) == interrupted.gbr
            and bd.peek32(top - 76) == interrupted.mach and bd.peek32(top - 80) == interrupted.macl,
            f"{what} special-register frame")


class Bench:
    def __init__(self, board, name, stops):
        """A bench on a board at the idle loop, which it takes over: the layer name's allowances from
        there on, and the stops its runs go on to."""
        self.bd = bd = board
        code, self.writes = layer(name)
        allow(bd, code, self.writes)
        watch(bd, IO)
        bd.drive_select(binding.DRIVE_FED)
        bd.clear_log()
        bd.clear_coverage()
        self.start = bd.instructions
        self.stops = set(stops)
        self.exit = IDLE
        # The messages posted since the test last looked, each as the task that posted it, the message
        # and the mailbox slot, and every message since the bench's start.
        self.posts = []
        self.messages = []
        self.responses = []
        self.host_words = []
        self.mark = self.port_mark = 0
        # The CPU when the board last raised IRQ6, a link event and compare match B, for the
        # handlers' frame checks.
        self.command_interrupted = self.link_interrupted = self.compare_interrupted = None

    def close(self):
        self.bd.close()

    # Running.

    def events(self):
        """What runs at stops on the way: the posts recorded and the handlers' frame checks."""
        def post(b):
            c = b.cpu()
            self.posts.append((b.peek8(b.peek32(CURRENT)), c.r[11], c.r[13]))
            self.messages.append(c.r[11])
        events = {POST: post}
        if self.command_interrupted:
            events[IRQ6_FRAME] = lambda b: check_frame(b, self.command_interrupted, "IRQ")
            events[IRQ6_POSTING] = lambda b: require(b.cpu().r[15] == 0x0F0008F8, "IRQ workspace restored before posting")
        if self.link_interrupted:
            events[STROBE_FRAME] = lambda b: check_frame(b, self.link_interrupted, "strobe")
            events[RECEIVE_FRAME] = lambda b: check_frame(b, self.link_interrupted, "receive")
        if self.compare_interrupted:
            events[COMPARE_B_FRAME] = lambda b: check_frame(b, self.compare_interrupted, "compare match B")
        return events

    def run(self, extra=(), from_stop=False):
        """Runs to one of the stops. A pending interrupt is accepted before the first stop check, so
        a run from idle after an event enters its handler."""
        self.exit = host.run_to(self.bd, self.stops | set(extra), self.events(), from_stop=from_stop)
        return self.exit

    def interrupts(self, start=0):
        return [e.value for e in self.bd.log(binding.LOG_INTERRUPT, start)]

    def accepted(self):
        """How often the CPU accepted each interrupt since the bench's start, by its name."""
        counts = Counter(self.interrupts())
        return {NAMES.get(vector, str(vector)): counts[vector] for vector in sorted(counts)}

    def traps(self):
        """The exceptions entered since the bench's start."""
        return len(self.bd.log(binding.LOG_EXCEPTION))

    def visited(self, pc):
        return bool(self.bd.coverage(pc, pc + 2))

    def returned(self, interrupted, what):
        """The handler returned to the interrupted PC, SR and registers."""
        now = self.bd.cpu()
        require(list(now.r) == list(interrupted.r) and all(getattr(now, n) == getattr(interrupted, n)
                for n in ("pc", "sr", "pr", "gbr", "mach", "macl")), f"{what} returned to the interrupted context")

    # The firmware entered on its own.

    def call(self, entry, task, exits=()):
        """A routine entered on a task's stack, with PR the return address, run until it returns or to
        one of exits."""
        sp = self.bd.peek32(self.record(task) + 8)
        set_registers(self.bd, pc=entry, pr=RETURN, r15=sp, delay=0)
        self.run(exits)
        require(self.exit in exits or self.exit == RETURN and self.bd.cpu().r[15] == sp,
                f"0x{entry:04x} returns, at 0x{self.exit:04x}")

    def wake(self, task, entry, message, stop, **registers):
        """A task entered where it wakes with a message, on its stack, run to the address stop. The
        interrupted context is put back. Returns the CPU as it was at the stop."""
        bd = self.bd
        interrupted = bd.cpu()
        set_registers(bd, pc=entry, pr=RETURN, r11=message, r15=bd.peek32(self.record(task) + 8), delay=0, **registers)
        self.run({stop})
        require(self.exit == stop, f"0x{stop:04x} after {message:08x}, at 0x{self.exit:04x}")
        cpu = bd.cpu()
        bd.set_cpu(interrupted)
        return cpu

    # The device registers' accesses logged since mark.

    def device(self, start=None):
        start = self.mark if start is None else start
        return [e for e in self.bd.log(None, start)
                if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.address, IO)]

    def clear_device(self):
        self.mark = self.bd.log_count()

    def written(self, address):
        """The word writes to address since mark, in order."""
        return [e.value for e in self.device() if e.kind == binding.LOG_WRITE and e.address == address]

    def last_written(self, address):
        writes = [e.value for e in self.device(0) if e.kind == binding.LOG_WRITE and e.address == address]
        require(writes, f"a write to {address:#010x}")
        return writes[-1]

    def stray_writes(self):
        """The writes to the device registers outside the layer's, since the bench's start."""
        return stray_writes(self.bd, self.writes)

    def require_transfers(self, mark):
        """No strobe since log index mark that the SH-1 answered with no transfer."""
        missed = [e.value for e in self.bd.log(binding.LOG_LINK_MISSED, mark)]
        require(not missed, f"no missed transfer, strobes {missed} missed")

    # Host commands.

    def send(self, cr1, cr2, cr3, cr4, extra=()):
        """CR1..CR4 from the host, then IRQ6 and the tasks it wakes run to a stop, or to one of extra.
        The command may not be answered there."""
        bd = self.bd
        self.clear_device()
        start = bd.log_count()
        self.command_interrupted = bd.cpu()
        bd.host_command([cr1, cr2, cr3, cr4])
        self.run(extra)
        require(self.interrupts(start)[:1] == [IRQ6], "IRQ6 accepted")
        device = [(e.pc, e.address, e.kind == binding.LOG_WRITE, e.size) for e in self.device()]
        expected = [(*t, 2) for t in TRANSACTIONS]
        require(device[:5] == expected[:5], "ordered IRQ word transactions")
        return device

    def command(self, cr1, cr2=0, cr3=0, cr4=0, extra=()):
        """CR1..CR4 from the host, then IRQ6 and the tasks it wakes run to a stop, or to one of extra.
        Returns the response words."""
        device = self.send(cr1, cr2, cr3, cr4, extra)
        expected = [(*t, 2) for t in TRANSACTIONS]
        k = next((i for i in range(5, len(device)) if device[i][0] == TRANSACTIONS[5][0]), len(device))
        require(device[k:k + 5] == expected[5:], "ordered IRQ word transactions")
        response = self.bd.host_response()
        self.responses.append(response)
        return response

    def host(self, cr1, cr2=0, cr3=0, cr4=0, at=IDLE):
        """A command whose run ends at the idle loop, or at the stop at."""
        response = self.command(cr1, cr2, cr3, cr4, {at})
        require(self.exit == at, f"0x{at:04x} after {cr1:04x}, at 0x{self.exit:04x}")
        return response

    def posted(self, messages, why):
        """The messages posted since the last call, other than drive reports."""
        posts = [m for _, m, _ in self.posts if m != REPORT]
        require(posts == list(messages), f"{why}: messages {' '.join(f'{m:08x}' for m in posts)}")
        self.posts.clear()

    def status_byte(self):
        """The status byte as 0x91a8 builds it: 0 while a command waits for its reply, 9 after a read
        error, otherwise byte 0 of the last status buffer."""
        bd = self.bd
        if bd.peek8(0x0F0002A6) & 0x28:
            return 0
        if bd.peek8(0x0F0002A7) & 8:
            return 9
        return bd.peek8(0x0F000274 if bd.peek8(0x0F00027C) else 0x0F00026C)

    # The drive link.

    def link(self, frame, at=IDLE):
        """One link frame from the fed drive: 13 strobes, each run back to the idle loop or the stop
        at, then the end of the last transfer. Returns the bytes the SH-1 sent."""
        self.bd.drive_feed_link_frame(frame)
        return self.transfers(13, at)

    def transfers(self, n, at=IDLE, receive=True):
        """The n transfers of the frame the drive was given, each run back to idle or the stop at,
        then the end of the last one, with the receive interrupt unless receive is False. Returns the
        bytes the SH-1 sent."""
        bd = self.bd
        mark = bd.log_count()
        require(bd.drive_turn() & 1, "frame started")
        for k in range(1, n + 2):
            start = bd.log_count()
            self.link_interrupted = bd.cpu()
            require(bd.link_step() == k, f"link step {k}")
            self.run({at})
            if k <= n:
                require(STROBE in self.interrupts(start), "strobe accepted")
                require(self.exit == at, f"0x{at:04x} after strobe {k}")
            else:
                require((RECEIVE in self.interrupts(start)) == receive, f"receive {'' if receive else 'not '}accepted")
        self.require_transfers(mark)
        return bd.link_sent()

    def frame(self, report, at=IDLE):
        """A link frame with the drive's report. Returns the bytes the SH-1 sent."""
        sent = self.link(drive_frame(report), at)
        require(self.exit == at, f"0x{at:04x} after the frame")
        return sent

    def staged(self):
        """The drive command task 6 last staged."""
        return self.bd.peek(0x0F0002C4, 12)

    def sends(self, command, report, why):
        """The command task 6 staged goes out in the next frame, which brings report."""
        require(self.staged() == command, f"{why}: staged {self.staged().hex()}")
        require(self.frame(report) == drive_frame(command[:11]), f"{why}: command sent")

    def start_drive(self, paused, lead_in):
        """The drive started through the link from idle: the first report stages command 03 (read
        TOC), the lead-in reports fill the TOC, the seek to frame 150 settles and the drive pauses
        there, reporting paused."""
        bd = self.bd
        self.frame(paused)
        require(bd.peek8(0x0F0002A5) == 21 and self.staged()[0] == 0x03, "command 03 staged")
        self.frame(paused)
        for report in lead_in:
            self.frame(report)
        require(bd.peek8(0x0F0002A5) == 22, "TOC collected")
        for _ in range(3):
            self.frame(paused)
        require(bd.peek8(0x0F0002A5) == 5 and bd.peek8(0x0F00028A) == 1, "paused after startup")
        self.posted([0x07060001], "task 7 told the seek settled")
        self.clear_device()

    # The decoder, DMA channel 0 and ITU4's compare match B.

    def pulse(self, tcnt, overflow=False):
        """One sector pulse at TCNT4 tcnt: IRQ7, which the decoder's enables must allow, runs to idle.
        With overflow TCNT4 has wrapped to tcnt with its OVF flag set, so the overflow's interrupt
        follows where it is enabled."""
        bd = self.bd
        require(bd.peek16(DECODER_ENABLES) & 0x10, "sector pulse enabled")
        if overflow:
            bd.timer_overflow(4)
        bd.timer_counter(4, tcnt)
        before, start = bd.cpu(), bd.log_count()
        bd.decoder_flags(0x10)
        self.run()
        require(IRQ7 in self.interrupts(start) and self.exit == IDLE, "idle after IRQ7")
        self.returned(before, "IRQ7")

    def deferred(self, at=IDLE, tcnt4=None):
        """A deferred post: compare match B, then the tasks it wakes run to idle or the stop at. They
        read TCNT4 as the match leaves it, or as tcnt4."""
        bd = self.bd
        require(bd.peek8(TIER4) & 2, "compare match B enabled")
        self.compare_interrupted, start = bd.cpu(), bd.log_count()
        bd.timer_compare(4, True)
        if tcnt4 is not None:
            bd.timer_counter(4, tcnt4)
        self.run({at})
        require(IMIB4 in self.interrupts(start) and self.exit == at, f"0x{at:04x} after the deferred post")

    def lock(self, interval, first=0x1000):
        """Two pulses interval counts apart lock the decoder, then the deferred 05800012 reaches task
        5."""
        self.pulse(first)
        self.pulse((first + interval) & 0xFFFF)
        self.deferred()

    def dma0(self, raw, status=0, at=IDLE):
        """Sector bytes 12 to 2351 through the decoder input on DMA channel 0, armed as the firmware
        leaves it, with the decoder's status word. DEI0 then returns to the interrupted context, which
        runs to idle or the stop at."""
        bd = self.bd
        data = bytes(raw[12:])
        require(bd.peek16(CHCR0) == CHCR0_ARMED and bd.peek16(DMAOR) & 1, "DMA channel 0 armed")
        require(len(data) == 2 * bd.peek16(TCR0), "a sector's words in TCR0")
        before, start = bd.cpu(), bd.log_count()
        bd.decoder_load(data, status)
        require(bd.decoder_transfer() == len(data) // 2, "the sector moved")
        self.run({at})
        require(DEI0 in self.interrupts(start) and self.exit == at, f"0x{at:04x} after DEI0")
        self.returned(before, "DEI0")

    def sector(self, raw, status=0, tcnt4=None):
        """One raw sector: DEI0 returns to idle, then the deferred 05840010 reaches task 5."""
        self.dma0(raw, status)
        self.deferred(tcnt4=tcnt4)

    # DMA channel 1 and the data port.

    def channel(self, sar, dar, tcr, chcr):
        bd = self.bd
        return (bd.peek32(SAR1) == sar and bd.peek32(DAR1) == dar and bd.peek16(TCR1) == tcr
                and bd.peek16(CHCR1) == chcr)

    def dma_words(self, n, words=None):
        """n words on channel 1, armed as the firmware leaves it: to the host, or the given words
        from it."""
        bd = self.bd
        chcr = bd.peek16(CHCR1)
        require(chcr in (0x125D, 0x435D) and bd.peek16(DMAOR) & 1, "DMA channel 1 armed")
        require(n <= bd.peek16(TCR1) and (chcr == 0x125D or len(words) == n), "words within TCR1")
        if chcr == 0x125D:
            moved = bd.host_transfer(n)
            require(len(moved) == n, "words to the host")
            self.host_words += moved
        else:
            require(bd.host_transfer(n, words) == n, "words from the host")

    def dma_end(self, words=None):
        """The rest of the armed transfer, then DEI1 runs to idle and returns to it."""
        bd = self.bd
        before = bd.cpu()
        start = bd.log_count()
        self.dma_words(bd.peek16(TCR1), words)
        self.run()
        require(DEI1 in self.interrupts(start), "DEI1 accepted")
        require(self.exit == IDLE, "idle after DEI1")
        self.returned(before, "DEI1")

    def port(self, words):
        """Words the host put in the FIFO, which the SH-1 reads at the data port."""
        self.port_mark = self.bd.log_count()
        self.bd.host_port_push(words)

    def port_taken(self):
        """The SH-1's reads of the data port since the host last put words in the FIFO, or since the
        bench's start."""
        return sum(1 for e in self.device(self.port_mark) if e.kind == binding.LOG_READ and e.address == 0x0A000000)

    # Memory.

    def words(self, address, n):
        data = self.bd.peek(address, 2 * n)
        return [data[i] << 8 | data[i + 1] for i in range(0, 2 * n, 2)]

    def record(self, ident):
        return record(self.bd, ident)

    def lock_owner(self, ident):
        """The task that holds the lock of record ident, 0 with the lock free."""
        r = self.record(ident)
        return self.bd.peek8(r + 3) if self.bd.peek8(r + 2) else 0


def hex_words(words):
    return "".join(f"{w:04x}" for w in words)


def hex_messages(b):
    """Every message a bench's runs posted, other than drive reports."""
    return [f"{m:08x}" for m in b.messages if m != REPORT]


def run_test(context, test, cases, new, figures, area=None):
    """A test's results on each revision it runs on. A case is its name, what its record says of its
    start, and a body, which gets the bench new(board) makes of a board at idle. figures(bench) gives
    what the test pins of a case beside its end and its instructions from idle. The totals are of the
    area named, or of the one with the test's name."""
    return [run_revision(context, test, revision, cases, new, figures, area or test) for revision in areas.REVISIONS]


def run_revision(context, test, revision, cases, new, figures, area):
    suite = Suite(f"{test}-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    try:
        idle = idle_board(context.dumps.rom(revision))
    except (RunError, EmulatorError) as error:
        suite.case("reset to the idle loop").check(False, f"failed: {error}")
        return suite
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, start, body in cases:
        case = suite.case(name)
        case.info["start"] = start
        b = new(idle.clone())
        try:
            body(b)
        except (Failure, RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        stray = b.stray_writes()
        case.check(not stray, f"a device register written outside the layer's: {stray[:4]}")
        covered.update(b.bd.coverage(0, 0x10000))
        pins.case(case, exitPc=f"{b.exit:08x}", instructions=b.bd.instructions - b.start, **figures(b))
        b.close()
    idle.close()
    pcs = areas.pcs(areas.ranges(area))
    pins.total("distinctPcs", len(covered & pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(pcs - covered)])
    pins.close()
    return suite
