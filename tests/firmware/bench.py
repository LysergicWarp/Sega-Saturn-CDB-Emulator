"""A board at the idle loop that a test gives events one at a time, for the tests of the firmware's
commands, drive link, transfers and reads on CDB105.

A bench is a board at idle with one layer's allowances. The test raises each event on the board and
the CPU accepts it: a command is CR1..CR4 from the host, a link frame comes from the fed drive,
channel 1 moves words from or to the host's side and the data port reads the words the host put in
the FIFO. A sector pulse is the decoder's flag with TCNT4 at a value the test gives, a sector is
the decoder's input moved by DMA channel 0, and a deferred post is ITU4's compare match B. Each run
goes on to one of the bench's stops, and the messages posted on the way are kept.

The handlers' frames are checked on every event against the CPU as it was when the board raised
it: IRQ6's full frame and its workspace, the strobe's and the receive's full frames, and compare
match B's. IRQ7 and DEI0 return to the interrupted context.
"""
from collections import namedtuple

from cdblock import binding, cdb105, host

from .areas import inside
from .checks import IO, STOPS, allow, layer, watch
from .state import CURRENT, idle_board, record

Access = namedtuple("Access", "pc address value write")

IDLE = cdb105.IDLE
# Interrupt vectors: IRQ6, IRQ7, DEI0, DEI1, IMIB3 (the link's strobe), IMIA4, IMIB4, OVI4, RXI0.
IRQ6, IRQ7, DEI0, DEI1, STROBE, IMIA4, IMIB4, OVI4, RECEIVE = 70, 71, 72, 74, 93, 96, 97, 98, 101
# The IRQ6 handler's device accesses for an answered command, in order: PC, address, write. The
# command's own accesses may come between the reads and the writes.
TRANSACTIONS = [(0x1F70, 0x0A000004, True), (0x1F74, 0x0A000016, False), (0x1F78, 0x0A000014, False),
                (0x1F7C, 0x0A000012, False), (0x1F80, 0x0A000010, False), (0x1FB6, 0x0A000010, True),
                (0x1FBA, 0x0A000012, True), (0x1FBE, 0x0A000014, True), (0x1FC2, 0x0A000016, True),
                (0x1FC8, 0x0A00001E, True)]
POST = 0x1208
# Where the handlers have saved the full frame and kept SP in the current record: IRQ6, the link's
# strobe and its receive. IRQ6 posts with its workspace restored.
IRQ6_FRAME, IRQ6_POSTING, STROBE_FRAME, RECEIVE_FRAME = 0x1F6A, 0x1FCE, 0x97F2, 0x98A6
DMAOR, SAR1, DAR1, TCR1, CHCR1 = 0x05FFFF48, 0x05FFFF50, 0x05FFFF54, 0x05FFFF5A, 0x05FFFF5E
HIRQ = 0x0A00001E
# For reads: where compare match B's handler has saved the full frame, DMA channel 0 as 0x5b84 arms
# it, ITU4's TIER and the decoder's enables.
COMPARE_B_FRAME = 0x1D62
TCR0, CHCR0, CHCR0_ARMED = 0x05FFFF4A, 0x05FFFF4E, 0x436D
TIER4, DECODER_ENABLES = 0x05FFFF34, 0x0A00000A
# The periodic status's store of CR1, the first of the four (0x2982..0x2988) it makes after a report
# while bit 1 of 0x0a000004 shows the host has read the last response. The bench reads each response,
# so the four run, and a test counts them here.
PERIODIC_CR1 = 0x2982


class Failure(Exception):
    """A requirement that did not hold, which ends the case."""


def require(condition, what):
    if not condition:
        raise Failure(what)


def bcd(value):
    return (value // 10) << 4 | value % 10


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


def drive_frame(report, corrupt=False, last=0):
    """The drive's 13 bytes for an 11-byte report: the report, its check byte and the last byte."""
    check = ~sum(report) & 0xFF
    return bytes(report) + bytes([check ^ (1 if corrupt else 0), last])


class Bench:
    def __init__(self, image, name, stops=None, board=None):
        """A bench on a new board run to idle with the layer name's allowances, or on board, set up
        already."""
        if board is None:
            board = idle_board(image)
            code, writes = layer(name)
            allow(board, code, writes)
            watch(board, IO)
            board.drive_select(binding.DRIVE_FED)
            board.clear_log()
            board.clear_coverage()
        self.bd = bd = board
        self.start = bd.instructions
        self.diagnostics = bd.peek32(0x0F000000), bd.peek32(0x0F000004)
        default = (set(STOPS) - {0xA010}) | {IDLE, 0x2798, 0x1210, 0x1218}
        self.stops = set(default if stops is None else stops)
        self.exit = IDLE
        self.posts = []
        self.responses = []
        self.host_words = []
        self.mark = 0
        self.port_mark = None
        # The CPU when the board last raised IRQ6, a link event and compare match B, for the
        # handlers' frame checks.
        self.command_interrupted = self.link_interrupted = self.compare_interrupted = None
        # Messages posted to task 5 with class 6, link frames received, sectors moved and the periodic
        # status's stores of CR1.
        self.task5 = []
        self.frames = self.sectors = self.periodic = 0

    def close(self):
        self.bd.close()

    # Running.

    def events(self):
        """What runs at stops on the way: the posts recorded and the handlers' frame checks."""
        def post(b):
            c = b.cpu()
            self.posts.append((b.peek8(b.peek32(CURRENT)), c.r[11], c.r[13]))
            if c.r[11] >> 16 == 0x0506:
                self.task5.append(c.r[11])

        def periodic(b):
            self.periodic += 1
        events = {POST: post, PERIODIC_CR1: periodic}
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

    # The device registers' accesses logged since mark.

    def device(self, start=None):
        start = self.mark if start is None else start
        return [e for e in self.bd.log(None, start)
                if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.address, IO)]

    def clear_device(self):
        self.mark = self.bd.log_count()

    def byte_accesses(self, start, ranges=IO):
        """The logged accesses in ranges from log index start, a byte each."""
        out = []
        for e in self.bd.log(None, start):
            if e.kind not in (binding.LOG_READ, binding.LOG_WRITE) or not inside(e.address, ranges):
                continue
            for i in range(e.size):
                out.append(Access(e.pc, e.address + i, e.value >> 8 * (e.size - 1 - i) & 0xFF,
                                  e.kind == binding.LOG_WRITE))
        return out

    def written(self, address):
        """The word writes to address since mark, in order."""
        return [e.value for e in self.device() if e.kind == binding.LOG_WRITE and e.address == address]

    def last_written(self, address):
        writes = [e.value for e in self.device(0) if e.kind == binding.LOG_WRITE and e.address == address]
        require(writes, f"a write to {address:#010x}")
        return writes[-1]

    def hirq_word(self):
        """HIRQ as the SH-1 last wrote it, byte by byte, whatever the host has cleared since."""
        word = 0
        for a in self.byte_accesses(0):
            if a.write and a.address in (HIRQ, HIRQ + 1):
                shift = 8 if a.address == HIRQ else 0
                word = word & ~(0xFF << shift) | a.value << shift
        return word

    def require_transfers(self, mark):
        """No strobe since log index mark that the SH-1 answered with no transfer."""
        missed = [e.value for e in self.bd.log(binding.LOG_LINK_MISSED, mark)]
        require(not missed, f"no missed transfer, strobes {missed} missed")

    # Host commands.

    def command(self, cr1, cr2=0, cr3=0, cr4=0):
        """CR1..CR4 from the host, then IRQ6 and the tasks it wakes run to a stop. Returns the
        response words."""
        bd = self.bd
        self.clear_device()
        start = bd.log_count()
        self.command_interrupted = bd.cpu()
        bd.host_command([cr1, cr2, cr3, cr4])
        self.run()
        require(self.interrupts(start)[:1] == [IRQ6], "IRQ6 accepted")
        device = [(e.pc, e.address, e.kind == binding.LOG_WRITE, e.size) for e in self.device()]
        expected = [(*t, 2) for t in TRANSACTIONS]
        require(device[:5] == expected[:5], "ordered IRQ word transactions")
        k = next((i for i in range(5, len(device)) if device[i][0] == TRANSACTIONS[5][0]), len(device))
        require(device[k:k + 5] == expected[5:], "ordered IRQ word transactions")
        response = bd.host_response()
        self.responses.append(response)
        return response

    def posted(self, messages, why):
        """The messages posted since the last call, other than drive reports (06830000) and those to
        task 5."""
        posts = [m for _, m, _ in self.posts if m != 0x06830000 and m >> 24 != 5]
        require(len(posts) == len(messages), f"{why}: message count {len(posts)}")
        for actual, expected in zip(posts, messages):
            require(actual == expected, f"{why}: message {expected:08x}")
        self.posts.clear()

    # The drive link.

    def link(self, frame):
        """One link frame from the fed drive: 13 strobes, each run to idle, then the end of the last
        transfer. Returns the bytes the SH-1 sent."""
        bd = self.bd
        mark = bd.log_count()
        bd.drive_feed_link_frame(frame)
        require(bd.drive_turn() & 1, "frame started")
        for k in range(1, 15):
            start = bd.log_count()
            self.link_interrupted = bd.cpu()
            require(bd.link_step() == k, f"link step {k}")
            self.run()
            require((STROBE if k <= 13 else RECEIVE) in self.interrupts(start),
                    "strobe accepted" if k <= 13 else "receive accepted")
            if k <= 13:
                require(self.exit == IDLE, f"idle after strobe {k}")
        self.require_transfers(mark)
        self.frames += 1
        return bd.link_sent()

    def frame(self, report, **options):
        self.link(drive_frame(report, **options))
        require(self.exit == IDLE, "idle after the frame")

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
        after = bd.cpu()
        require(list(after.r) == list(before.r) and all(getattr(after, n) == getattr(before, n)
                for n in ("pc", "sr", "pr", "gbr", "mach", "macl")), "DEI1 returned to the interrupted context")

    # The events of a read: the decoder, DMA channel 0 and ITU4's compare match B.

    def returned(self, interrupted, what):
        """The handler returned with RTE to the interrupted PC, SR and registers."""
        now = self.bd.cpu()
        require(all(getattr(now, n) == getattr(interrupted, n) for n in ("pc", "sr", "pr", "gbr", "mach", "macl")),
                f"{what} returned to the interrupted context")
        for r in range(16):
            require(now.r[r] == interrupted.r[r], f"{what} preserved r{r}")

    def pulse(self, tcnt, overflow=False):
        """One sector pulse at TCNT4 tcnt: IRQ7, which the decoder's enables must allow, runs to idle.
        With overflow TCNT4 has wrapped to tcnt, its OVF flag set, so the overflow interrupt follows
        where it is enabled."""
        bd = self.bd
        require(bd.peek16(DECODER_ENABLES) & 0x10, "IRQ7 accepted")
        if overflow:
            bd.timer_overflow(4)
        bd.timer_counter(4, tcnt)
        before, start = bd.cpu(), bd.log_count()
        bd.decoder_flags(0x10)
        self.run()
        require(IRQ7 in self.interrupts(start) and self.exit == IDLE, "idle after IRQ7")
        self.returned(before, "IRQ7")

    def deferred(self, tcnt=None, stop=IDLE):
        """A deferred post: compare match B, then the woken tasks run to idle or stop. tcnt sets the
        counter value that later reads see."""
        bd = self.bd
        require(bd.peek8(TIER4) & 2, "compare match B accepted")
        self.compare_interrupted, start = bd.cpu(), bd.log_count()
        bd.timer_compare(4, True)
        if tcnt is not None:
            bd.timer_counter(4, tcnt)
        self.run(extra={stop})
        require(IMIB4 in self.interrupts(start) and self.exit == stop, f"0x{stop:08x} after the deferred post")

    def lock(self, interval, first=0x1000):
        """Two pulses interval counts apart lock the decoder, then the deferred 05800012 reaches task 5."""
        self.pulse(first)
        self.pulse((first + interval) & 0xFFFF)
        self.deferred()

    def dma0(self, raw, status=0, stop=IDLE):
        """Sector bytes 12..2351 through the decoder input on DMA channel 0, armed as 0x5b84 leaves it,
        with the decoder status word. DEI0 then returns to the interrupted context, which runs to idle
        or stop."""
        bd = self.bd
        data = bytes(raw[12:])
        require(bd.peek16(CHCR0) == CHCR0_ARMED and bd.peek16(DMAOR) & 1, "DMA channel 0 armed")
        require(len(data) == 2 * bd.peek16(TCR0), "transfer size from TCR0")
        before, start = bd.cpu(), bd.log_count()
        bd.decoder_load(data, status)
        require(bd.decoder_transfer() == len(data) // 2, "the sector moved")
        self.sectors += 1
        self.run(extra={stop})
        require(DEI0 in self.interrupts(start) and self.exit == stop, f"0x{stop:08x} after DEI0")
        if stop == IDLE or before.pc == stop:
            self.returned(before, "DEI0")

    def sector(self, raw, status=0, tcnt=None):
        """One raw sector: DEI0 runs to idle, then the deferred 05840010 reaches task 5."""
        self.dma0(raw, status)
        self.deferred(tcnt)

    def port(self, words):
        """Words the host put in the FIFO, which the SH-1 reads at the data port."""
        self.port_mark = self.bd.log_count()
        self.bd.host_port_push(words)

    def port_taken(self):
        if self.port_mark is None:
            return 0
        return sum(1 for e in self.device(self.port_mark) if e.kind == binding.LOG_READ and e.address == 0x0A000000)

    # Memory.

    def words(self, address, n):
        data = self.bd.peek(address, 2 * n)
        return [data[i] << 8 | data[i + 1] for i in range(0, 2 * n, 2)]

    def record(self, ident):
        return record(self.bd, ident)
