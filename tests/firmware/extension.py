"""A disc extension loaded and run on CDB104 and CDB105, on a bench at the sector data layer.

- The disc check accepts a disc whose header names an extension (disc_path.py). Task 7 reads its
  sectors, and the loader decodes them into the disc extension area, checks them, keeps the revision
  byte, sets VBR and calls the entry.
- The extension is probe.s, assembled with the reader's binutils and encoded by payload.py. A case
  gives its header an entry, a vector table that counts each IRQ6 before the ROM's handler runs, and a
  hook where task 6 wakes with a message, which counts and keeps the messages.
- The cases: the entry's registers, sectors in mode 1 and in mode 2, no entry, and the two ways the
  loader rejects an extension, a revision byte of 0 and a check value that does not match.
- The vector table and the hook at work, through the reset of command 04, through a request that
  fails, and up to another accepted disc, which clears them. Each of these cases runs again on a second
  board whose extension has neither, and both boards end the same outside the extension.
- Pinned: where each case ends, its instructions from idle and the second board's, the interrupts
  accepted, the exceptions entered, the responses, VBR, the revision byte, the entries, how often task
  6 woke with a message, how many messages the hook saw and IRQ6 the table counted, and the loaders'
  instructions the cases reach.
"""
import pathlib

from cdblock.extension import DISC_END, DISC_LOAD, assemble, elf_image, payload

from . import areas
from .bench import IRQ6, REPORT, hex_words, msf, require, run_test, slot
from .checks import IO
from .common import EmulatorError, Suite
from .disc_path import PASSING, PAUSED, Disc, DiscBench, checked, completed, deliver, read, request, scan, seeks
from .read import mode2, raw

PROBE = pathlib.Path(__file__).with_name("probe.s")
# What the probe is padded to, which makes its payload three sectors, and the frame of the first one.
SIZE, FRAME, SECTORS = 0x1300, 0x1000, 3
REVISION = 0x5A
# Where the scheduler resumes a task from its wait, with the task's record in r13.
RESUME = 0x1130
# The payload decoder's workspace, which holds words of the payload.
WORKSPACE = range(0x0F00078C, 0x0F0007AC)
# The loader's return address for the entry, and task 7's stack.
CALLED_FROM, TASK7_STACK = 0x1ACA, range(0x0F000A94, 0x0F000B1C)


class Probe:
    """The probe's code and the addresses it lists after the loader's header."""

    def __init__(self, prefix):
        _, self.code, _ = elf_image(assemble(PROBE, prefix))
        self.entry, self.hook, self.irq6, self.table, self.context, self.log, self.end = (
            int.from_bytes(self.code[0x48 + 4 * i:0x4C + 4 * i], "big") for i in range(7))

    def image(self, table=False, hook=False, entry=True, revision=REVISION):
        """The code with the header a case gives it, padded to SIZE."""
        code = bytearray(self.code.ljust(SIZE, b"\0"))
        code[0x00:0x04] = (self.table if table else 0).to_bytes(4, "big")
        code[0x18:0x1C] = (self.hook if hook else 0).to_bytes(4, "big")
        code[0x3C:0x40] = (self.entry if entry else 0).to_bytes(4, "big")
        code[0x44] = revision
        return bytes(code)


class ExtensionBench(DiscBench):
    """A bench that lets the probe run and counts its entry, the messages its hook gets, the IRQ6 its
    table takes and how often task 6 wakes with a message."""

    def __init__(self, board, probe):
        self.idle = board.clone()
        super().__init__(board, "sectordata")
        self.probe = probe
        self.bd.add_code_range(probe.entry, probe.end)
        self.entries = self.counted = self.wakes = 0
        self.hooked = []
        # The IRQ6 accepted and task 6's wakes when the entry was called.
        self.irq6_before = self.wakes_before = 0
        self.second_board = None

    def close(self):
        super().close()
        self.idle.close()

    def events(self):
        events, probe = super().events(), self.probe

        def resumed(b):
            self.wakes += b.peek8(b.cpu().r[13]) == 6

        def entered(b):
            self.entries += 1
            self.irq6_before, self.wakes_before = self.irq6(), self.wakes

        def counted(b):
            self.counted += 1
        events[RESUME], events[probe.entry], events[probe.irq6] = resumed, entered, counted
        events[probe.hook] = lambda b: self.hooked.append(b.cpu().r[11])
        return events

    def irq6(self):
        return self.interrupts().count(IRQ6)


# An extension's way onto the board.

def install(b, image, check_value=True, mode=1):
    """An accepted disc whose header names the image's payload, and the read of its sectors, with an E1
    after each. Without check_value the payload's last byte is wrong."""
    bd = b.bd
    encoded = bytearray(payload.encode(image))
    if not check_value:
        encoded[-1] ^= 1
    checked(b, Disc(address=FRAME, length=len(encoded)))
    require(bd.peek8(0x0907ADCB) == 7 and bd.peek32(0x0F0002BC) == FRAME and bd.peek8(0x0F000208) == SECTORS,
            "the extension's sectors wanted")
    b.posted([0x06070002], "the extension's read")
    read(b, FRAME)
    for i in range(SECTORS):
        sector, start = (raw(FRAME + i, 1), 16) if mode == 1 else (mode2(FRAME + i, 0x08, False), 24)
        part = encoded[2048 * i:2048 * (i + 1)]
        sector[start:start + len(part)] = part
        deliver(b, sector)
        b.host(0xE100)
        require(bd.peek32(0x0907ADC4) == max(0, len(encoded) - 2048 * (i + 1)), f"sector {i} copied")
    require(b.visited(0x9904), "decoded")
    completed(b, 0x0004, True)


def revision(b):
    """The revision byte as 01 reports it, in the low byte of CR4."""
    info = b.host(0x0100)
    require(info[2] << 16 | info[3] == b.bd.peek32(0x0F0002FC), "01 answers the hardware information")
    return info[3] & 0xFF


def installed(b, image, table=False):
    bd = b.bd
    require(bd.peek(DISC_LOAD, len(image)) == image, "the image decoded")
    require(bd.peek8(0x0F0002FF) == REVISION and bd.cpu().vbr == (b.probe.table if table else 0), "revision kept, VBR set")


def entered(b, table=False):
    """The entry ran once, called by the loader in task 7 with interrupts masked and VBR set. The probe
    kept SR, SP, PR, VBR, the current task's record, r0 and r1."""
    c = b.probe.context
    sr, sp, pr, vbr, task, r0, r1, count = (b.bd.peek32(c + 4 * i) for i in range(8))
    require(b.entries == 1 and count == 1, "entered once")
    require(sr == 0xF0 and sp in TASK7_STACK and pr == CALLED_FROM, "SR f0, task 7's stack, PR in the loader")
    require(vbr == (b.probe.table if table else 0) and task == b.record(7), "VBR set before, task 7 current")
    require(r0 == b.probe.entry and r1 == DISC_LOAD + 0x3C, "r0 the entry, r1 where the header names it")


def rejected(b):
    bd = b.bd
    require(b.entries == 0 and bd.cpu().vbr == 0 and bd.peek8(0x0F0002FF) == 0 and b.visited(0x1AAA), "not installed")
    require(bd.peek(DISC_LOAD, DISC_END - DISC_LOAD) == bytes(DISC_END - DISC_LOAD), "the extension's area cleared")


def hook_used(b):
    """Task 6 woke through the hook every time since the entry, and the probe kept the messages."""
    bd, n = b.bd, len(b.hooked)
    require(n > 0 and n == b.wakes - b.wakes_before and bd.peek32(b.probe.log) == n, f"{n} messages through the hook")
    require([bd.peek32(b.probe.log + 4 + 4 * i) for i in range(min(n, 64))] == b.hooked[:64], "the messages kept")


def table_used(b):
    n = b.irq6() - b.irq6_before
    require(n > 0 and b.counted == n and b.bd.peek32(b.probe.context + 32) == n, f"{n} IRQ6 through the table")


# Two boards, one of them with an extension that has no table and no hook.

def registers(bd):
    """The device registers that can be read without a read's effects."""
    values = {}
    for start, end in IO:
        for address in range(start, end):
            try:
                values[address] = bd.peek8(address)
            except EmulatorError:
                pass
    return values


def same(b, other, area_too):
    """Both boards ended with the same registers and events, and with the same memory but for what the
    two headers' words reach: the decoder's workspace, the sectors of the extension and, without
    area_too, its area."""
    x, y = b.bd, other.bd
    require(registers(x) == registers(y), "the device registers")
    p, q = x.cpu(), y.cpu()
    require(list(p.r) == list(q.r) and all(getattr(p, n) == getattr(q, n) for n in ("pc", "sr", "pr", "gbr", "mach", "macl")),
            "the CPU's registers")
    require(b.accepted() == other.accepted() and b.traps() == other.traps() and b.messages == other.messages
            and b.responses == other.responses, "the interrupts, the exceptions, the messages and the responses")
    apart = [address for start, size in ((0x0F000000, 0x1000), (0x09000000, 0x80000))
             for address, (m, n) in enumerate(zip(x.peek(start, size), y.peek(start, size)), start) if m != n]
    apart = [a for a in apart if a not in WORKSPACE and (area_too or not DISC_LOAD <= a < DISC_END)]
    frames = {bytes(msf(FRAME + i)) for i in range(SECTORS)}
    for n in {(a - slot(0)) // 0x930 for a in apart}:
        require(0 <= n < 202 and x.peek(slot(n) + 12, 3) == y.peek(slot(n) + 12, 3) and x.peek(slot(n) + 12, 3) in frames,
                f"memory but for the extension's sectors, at 0x{next(a for a in apart if (a - slot(0)) // 0x930 == n):08x}")


def beside(steps, check, area_too=False):
    """A case on two boards: the steps with the table and the hook at work and the check, then the steps
    without them."""
    def body(b):
        steps(b, True)
        check(b)
        other = ExtensionBench(b.idle.clone(), b.probe)
        try:
            steps(other, False)
            same(b, other, area_too)
            b.second_board = other.bd.instructions - other.start
        finally:
            other.close()
    return body


# The cases.

def entry_called(b):
    image = b.probe.image()
    install(b, image)
    installed(b, image)
    entered(b)
    require(b.visited(0x1AC6) and not b.hooked and not b.counted, "nothing hooked")
    require(revision(b) == REVISION, "01 reports the revision")


def from_mode_2(b):
    """The payload in mode 2 form 1 sectors, from byte 24."""
    image = b.probe.image()
    install(b, image, mode=2)
    installed(b, image)
    entered(b)


def no_entry(b):
    image = b.probe.image(entry=False)
    install(b, image)
    installed(b, image)
    require(b.entries == 0 and not b.visited(0x1AC6), "nothing called")
    require(revision(b) == REVISION, "01 reports the revision")


def revision_0(b):
    install(b, b.probe.image(revision=0))
    rejected(b)
    require(b.visited(0x1AA0), "decoded, then rejected for its revision byte")


def wrong_check_value(b):
    install(b, b.probe.image(), check_value=False)
    rejected(b)
    require(not b.visited(0x1AA0), "rejected for the decoder's result")


def with_table(b, on):
    install(b, b.probe.image(table=on))
    require(revision(b) == REVISION, "01 reports the revision")


def table_checked(b):
    bd, table = b.bd, b.probe.table
    installed(b, b.probe.image(table=True), True)
    entered(b, True)
    table_used(b)
    vectors = [bd.peek32(4 * i) for i in range(256)]
    vectors[IRQ6] = b.probe.irq6
    require([bd.peek32(table + 4 * i) for i in range(256)] == vectors, "the ROM's vectors but for IRQ6")


def with_hook(b, on):
    install(b, b.probe.image(hook=on))


def hook_checked(b):
    hook_used(b)
    require(b.hooked[0] == 0x06070003, "the request's end the first message through the hook")


def with_both(b, on):
    install(b, b.probe.image(table=on, hook=on))


def both_kept(b):
    installed(b, b.probe.image(table=True, hook=True), True)
    hook_used(b)
    table_used(b)


def through_restart(b, on):
    with_both(b, on)
    b.host(0x0401)
    require(b.visited(0x0D94), "the tasks restarted")
    b.frame(PAUSED)
    b.host(0xE100)
    require(revision(b) == REVISION, "01 reports the revision")


def restart_checked(b):
    both_kept(b)
    require(b.hooked.count(0x06810000) == 1 and b.hooked[-2:] == [0x06810000, REPORT],
            "04's message through the hook, and a drive report after the restart")


def through_failed_request(b, on):
    with_both(b, on)
    request(b, Disc())
    check = scan(b, Disc(), 0x0145)
    require(not seeks(b, check, [PASSING[0], (0x1013, 0, 0), *PASSING[2:]]), "the request ends at seek 1")
    completed(b, 0x0003, False)


def until_accepted_disc(b, on):
    with_both(b, on)
    checked(b, Disc())
    completed(b, 0x0004, True)
    require(revision(b) == 0, "01 reports revision 0")


def cleared(b):
    bd = b.bd
    require(bd.cpu().vbr == 0 and bd.peek8(0x0F0002FF) == 0, "VBR and the revision byte cleared")
    require(bd.peek(DISC_LOAD, DISC_END - DISC_LOAD) == bytes(DISC_END - DISC_LOAD), "the extension's area cleared")
    require(0 < len(b.hooked) < b.wakes - b.wakes_before and 0 < b.counted < b.irq6() - b.irq6_before,
            "the hook and the table used up to there")


CASES = [
    ("entered", "reset", entry_called),
    ("mode-2-sectors", "reset", from_mode_2),
    ("without-entry", "reset", no_entry),
    ("revision-zero", "reset", revision_0),
    ("check-value-mismatch", "reset", wrong_check_value),
    ("vector-table", "reset", beside(with_table, table_checked)),
    ("task-hook", "reset", beside(with_hook, hook_checked)),
    ("kept-by-restart", "reset", beside(through_restart, restart_checked)),
    ("kept-by-failed-request", "reset", beside(through_failed_request, both_kept)),
    ("cleared-by-accepted-disc", "reset", beside(until_accepted_disc, cleared, area_too=True)),
]


def figures(b):
    return dict(secondBoard=b.second_board, interrupts=b.accepted(), traps=b.traps(),
                responses=[hex_words(r) for r in b.responses], vbr=f"{b.bd.cpu().vbr:08x}", revision=b.bd.peek8(0x0F0002FF),
                entries=b.entries, task6Wakes=b.wakes, hookMessages=len(b.hooked), irq6Counted=b.counted)


def run(context):
    if not context.binutils:
        suites = [Suite(f"extension-{revision}") for revision in areas.REVISIONS]
        for suite in suites:
            suite.skip("every case: no sh-elf- or sh2eb-elf- binutils")
        return suites
    probe = Probe(context.binutils)
    return run_test(context, "extension", CASES, lambda board: ExtensionBench(board, probe), figures, "loaders")
