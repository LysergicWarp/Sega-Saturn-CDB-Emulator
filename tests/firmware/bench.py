"""A board at the idle loop that a test gives events one at a time, for the tests of the firmware's
commands, drive link and transfers.

A bench is a board at idle with one layer's allowances. The test raises each event on the board and
the CPU accepts it: a command is CR1..CR4 from the host, a link frame comes from the fed drive,
channel 1 moves words from or to the host's side and the data port reads the words the host put in
the FIFO. Each run goes on to one of the bench's stops, and the messages posted on the way are kept.

The handlers' frames are checked on every event against the CPU as it was when the board raised
it: IRQ6's full frame and its workspace, and the strobe's and the receive's full frames.
"""
from cdblock import binding, cdb105, host

from .areas import inside
from .checks import IO, allow, layer, stray_writes, watch
from .state import CURRENT, idle_board, record

IDLE = cdb105.IDLE
# Interrupt vectors: IRQ6, DEI1, IMIB3 (the link's strobe) and RXI0.
IRQ6, DEI1, STROBE, RECEIVE = 70, 74, 93, 101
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


def drive_frame(report):
    """The drive's 13 bytes for an 11-byte report: the report, its check byte and the last byte."""
    return bytes(report) + bytes([~sum(report) & 0xFF, 0])


class Bench:
    def __init__(self, image, name, stops):
        """A bench on a new board run to idle, with the layer name's allowances from there on and
        the stops its runs go on to."""
        self.bd = bd = idle_board(image)
        code, self.writes = layer(name)
        allow(bd, code, self.writes)
        watch(bd, IO)
        bd.drive_select(binding.DRIVE_FED)
        bd.clear_log()
        bd.clear_coverage()
        self.start = bd.instructions
        self.stops = set(stops)
        self.exit = IDLE
        self.posts = []
        self.responses = []
        self.host_words = []
        self.mark = self.port_mark = 0
        # The CPU when the board last raised IRQ6 and a link event, for the handlers' frame checks.
        self.command_interrupted = self.link_interrupted = None

    def close(self):
        self.bd.close()

    # Running.

    def events(self):
        """What runs at stops on the way: the posts recorded and the handlers' frame checks."""
        def post(b):
            c = b.cpu()
            self.posts.append((b.peek8(b.peek32(CURRENT)), c.r[11], c.r[13]))
        events = {POST: post}
        if self.command_interrupted:
            events[IRQ6_FRAME] = lambda b: check_frame(b, self.command_interrupted, "IRQ")
            events[IRQ6_POSTING] = lambda b: require(b.cpu().r[15] == 0x0F0008F8, "IRQ workspace restored before posting")
        if self.link_interrupted:
            events[STROBE_FRAME] = lambda b: check_frame(b, self.link_interrupted, "strobe")
            events[RECEIVE_FRAME] = lambda b: check_frame(b, self.link_interrupted, "receive")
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
        return bd.link_sent()

    def frame(self, report):
        self.link(drive_frame(report))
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
