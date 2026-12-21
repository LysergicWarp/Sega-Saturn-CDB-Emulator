"""The tasks' setup and their wait for a message on CDB104 and CDB105: the first seven tasks' setups
after reset, the resume of a task with a message, the wait itself, and the initializers the setups
call.

- Reset runs on through the first seven tasks' setups and waits to task 8's entry, the devices
  answered as in the startup test.
- The other cases enter a routine on a new board from a declared state: the scheduler's dispatch
  with a message waiting for a task, task 1's wait and its message filter, and the initializers of
  the sector buffer, of three tasks' own state and of the disc state.
- From the first task on a run is allowed the code of the tasks' setup and the scheduler's
  selection and dispatch, and the memory they write. Its accesses to the device registers are
  logged.
- A resume takes its message from the task's mailbox, and jumps through the disc extension's word
  for the task where that is set.
- Pinned: where each case ends, its instructions and the exceptions it enters, the ends reached and
  the area's instructions the cases reach.

Run is the runner of this test and of the tests of task 5 and task 6.
"""
from cdblock import binding, host
from cdblock.host import RunError

from . import areas
from .checks import IO, SETUP_BESIDE, SETUP_WRITES, STOPS, TASK_ENTRIES, accesses, allow, stray_writes, tally, watch
from .common import EmulatorError, Suite, board
from .pins import Pins
from .startup import BESIDE, FIRST_TASK
from .state import (CARD_ROM, CURRENT, HEADS, RETURN, STARTUP_CARD_TEST, STARTUP_PORT_WORDS, TARGET,
                    answer_startup_card_test, entered, fill, frame, mailbox, poke32, record, set_registers, start_cpu)
from .trace import traced

TASKS = areas.ranges("tasks")
CODE = TASKS + SETUP_BESIDE
# The resume's scan of the mailbox for a message.
SCAN = 0x1142


class Run:
    """A case's board entered at a routine on its own, with the code and the writes a run is
    allowed. events maps PCs to functions called with the run and the CPU at each visit, before the
    task entries are noted and the ends looked at. With trace set, steps holds the run's
    instructions."""

    def __init__(self, image, entry, code=CODE, writes=SETUP_WRITES):
        self.bd = board(image, card_rom=CARD_ROM)
        entered(self.bd, entry)
        self.code, self.writes = code, writes
        self.stops = set(STOPS)
        self.events, self.trace, self.steps = {}, False, []
        # Whether the case runs from reset, and where a case has the mailbox's scan end.
        self.from_reset, self.mailbox_end = False, 0
        self.exit, self.entries, self.traps, self.mark = 0, [], 0, 0

    def reset(self, events=None):
        """Reset to the first task in place of the routine's entry: the on-chip RAM filled with
        0xa5, the buffer RAM clear, the devices answered as in the startup test. events maps PCs
        to functions called with the board on the way."""
        bd = self.bd
        bd.poke(0x0F000000, b"\xa5" * 0x1000)
        start_cpu(bd)
        for start, end in areas.ranges("startup") + BESIDE:
            bd.add_code_range(start, end)
        bd.host_port_push(STARTUP_PORT_WORDS)
        host.run_to(bd, [FIRST_TASK], {STARTUP_CARD_TEST: answer_startup_card_test, **(events or {})})
        self.from_reset = True

    def execute(self):
        bd = self.bd
        allow(bd, self.code, self.writes)
        watch(bd, self.watches())
        self.mark = mark = bd.log_count()
        bd.add_stop(*self.stops, *TASK_ENTRIES, *self.events, *([SCAN] if self.mailbox_end else []))
        if self.trace:
            _, self.steps = traced(bd, self._run)
        else:
            self._run()
        self.cpu = bd.cpu()
        self.traps = len(bd.log(binding.LOG_EXCEPTION))
        self.io_reads = tally(accesses(bd, binding.LOG_READ, start=mark))
        self.io_writes = tally(accesses(bd, binding.LOG_WRITE, start=mark))
        self.io_last = {e.address: e.value for e in accesses(bd, binding.LOG_WRITE, start=mark)}

    def watches(self):
        return IO

    def _run(self):
        bd = self.bd
        from_stop, start = False, bd.instructions
        while True:
            left = 100_000_000 - (bd.instructions - start)
            if left <= 0:
                raise RunError("budget of 100000000 instructions spent")
            reason, pc = bd.run(left, from_stop)
            if reason != binding.EXIT_STOP:
                raise RunError(f"exit {reason} at 0x{pc:08x}: {bd.error()}")
            from_stop = True
            cpu = bd.cpu()
            if pc in self.events:
                self.events[pc](self, cpu)
            if pc in TASK_ENTRIES:
                self.entries.append({"id": bd.peek8(bd.peek32(CURRENT)), "pc": pc, "sp": cpu.r[15], "sr": cpu.sr,
                                     "pr": cpu.pr, "r14": cpu.r[14], "vbr": cpu.vbr,
                                     "traps": len(bd.log(binding.LOG_EXCEPTION))})
            if pc in self.stops or (pc == SCAN and self.mailbox_end and cpu.r[12] >= self.mailbox_end):
                self.exit = pc
                return


def initialized(case, bd):
    """The sector buffer's state as its initializer leaves it."""
    case.check(bd.peek(0x0F000354, 201) == bytes(range(1, 202)), "the free chain's links")
    case.check(bd.peek8(0x0F00041D) == 255 and bd.peek32(0x0F000348) == 0x00C9CA00, "the free chain's end, head and count")
    for i in range(24):
        case.check(not any(bd.peek(0x0F000420 + 16 * i, 16)), f"slot {i}'s record clear")
        case.check(bd.peek16(0x0F000600 + 6 * i) == 0xFFFF and bd.peek16(0x0F000602 + 6 * i) == 0
                   and bd.peek16(0x0F000604 + 6 * i) == 0xFFFF, f"slot {i}'s three words at their start values")
        case.check(bd.peek32(0x0F0005A0 + 4 * i) == 0xFFFF00FF | (0xA0 + i) << 8, f"slot {i}'s longword with its number")


def cases():
    """Each case: its name, where it enters, its setup and its checks, which take the case, the run
    and the CPU as the setup left it."""
    out = []

    def reset_check(case, r, initial):
        bd = r.bd
        case.check(r.exit == 0xA010 and r.traps == 7 and len(r.entries) == 8, "seven waits, then task 8's entry")
        ids = (1, 2, 4, 12, 13, 7, 9, 8)
        tops = (0x0F000CB0, 0x0F000D38, 0x0F000C28, 0x0F000F10, 0x0F000F98, 0x0F000B18, 0x0F000E88, 0x0F000DE0)
        resumes = (0x63E0, 0x5E74, 0x5704, 0x699A, 0x6FD2, 0x77C2, 0xBA48)
        for i, e in enumerate(r.entries[:8]):
            case.check(e["id"] == ids[i] and e["sp"] == tops[i] and e["sr"] == 0x20 and e["r14"] == 0 and e["vbr"] == 0
                       and e["traps"] == i and e["pr"] == (0xD90 if i == 0 else 0xED2),
                       f"task {ids[i]} entered on its stack, with SR 0x20 and a wait behind each task before it")
            if i < 7:
                p = record(bd, ids[i])
                case.check(bd.peek8(p + 1) == 1 and bd.peek8(p + 7) == 0 and bd.peek32(p + 8) == tops[i] - 8
                           and bd.peek32(tops[i] - 8) == resumes[i]
                           and bd.peek32(tops[i] - 4) == (0x21 if ids[i] == 7 else 0x20),
                           f"task {ids[i]} waiting for a message, its resume and SR in its frame")
        case.check(r.io_reads == 0 and r.io_writes == 0, "no device register accessed")
        case.check(bd.peek32(CURRENT) == record(bd, 8) and bd.peek32(HEADS) == record(bd, 5),
                   "task 8 current, task 5 at the ready chain's head")
        initialized(case, bd)
        case.check(bd.peek8(0x0F000725) == 255 and bd.peek8(0x0F000727) == 255 and bd.peek8(0x0F000731) == 255,
                   "the three bytes tasks 12 and 13 set to 0xff")
        case.check(not {0x1130, 0x1B06, 0x9904} & set(bd.coverage(0, 0x10000)),
                   "no message taken, no extension loaded")
    out.append(("reset-through-seven-waits", None, lambda r: r.reset(), reset_check))

    # The dispatch of a task that waits for a message, with one in its mailbox: taken in the ROM, or
    # through the disc extension's word for the task.
    for ident in (1, 2, 4, 12, 13, 7, 9):
        for hook in (False, True):
            def setup(r, ident=ident, hook=hook):
                bd = r.bd
                p = record(bd, ident)
                frame(bd, ident, 0x0F000E00, RETURN, 1)
                set_registers(bd, r13=p)
                bd.poke(p + 6, b"\x7c\x02")
                poke32(bd, mailbox(bd, ident), ident << 24 | 0x0050A510)
                poke32(bd, 0x09075800 + 4 * ident, TARGET if hook else 0)

            def check(case, r, before, ident=ident, hook=hook):
                bd, c = r.bd, r.cpu
                p = record(bd, ident)
                case.check(r.exit == (TARGET if hook else RETURN) and c.r[11] == ident << 24 | 0x0050A510
                           and c.r[15] == 0x0F000E00 and c.sr == 0x20, "the message in r11, SR and SP from the frame")
                case.check(bd.peek32(CURRENT) == p and bd.peek8(p + 1) == 5 and bd.peek8(p + 4) == 0x50
                           and bd.peek8(p + 6) == 0 and bd.peek8(p + 7) == 1 and bd.peek32(p + 8) == 0x0F000DF8
                           and bd.peek32(mailbox(bd, ident)) == 0 and c.r[13] == 0,
                           "the task current and running, the message taken and one less counted")
                case.check(bd.peek32(0x0F000DF8) == (TARGET if hook else RETURN) and bd.peek8(0x0F0002FF) == 0,
                           "the extension's word in the frame's PC where set, whatever the extension's flag")
                for n in range(1, 10):
                    case.check(c.r[n] == before.r[n], f"r{n} kept")
                case.check(c.r[14] == before.r[14] and c.vbr == before.vbr and c.pr == before.pr and c.gbr == before.gbr
                           and c.mach == before.mach and c.macl == before.macl, "r14, VBR, PR, GBR, MACH and MACL kept")
            out.append((f"resume-id-{ident}-{'hook' if hook else 'rom'}", 0x1118, setup, check))

    def waiting(r, ident=1):
        frame(r.bd, ident, 0x0F000E00, RETURN, 1)
        set_registers(r.bd, r13=record(r.bd, ident))

    def hole(r):
        waiting(r, 2)
        poke32(r.bd, mailbox(r.bd, 2) + 8, 0x0207ABCD)

    def hole_check(case, r, before):
        bd = r.bd
        case.check(r.exit == RETURN and r.cpu.r[11] == 0x0207ABCD and bd.peek8(record(bd, 2) + 7) == 255
                   and bd.peek32(mailbox(bd, 2) + 8) == 0,
                   "the message found past two empty slots, the count taken from 0 to 255")
    out.append(("mailbox-hole-and-count-wrap", 0x1118, hole, hole_check))

    def wrong_destination(r):
        waiting(r)
        r.bd.poke(record(r.bd, 1) + 7, b"\x01")
        poke32(r.bd, mailbox(r.bd, 1), 0x02050010)

    def wrong_destination_check(case, r, before):
        case.check(r.exit == 0x1164 and r.cpu.r[0] == 7 and r.traps == 0
                   and r.bd.peek32(mailbox(r.bd, 1)) == 0x02050010, "the diagnostic with 7 in r0, the message left")
    out.append(("mailbox-wrong-destination", 0x1118, wrong_destination, wrong_destination_check))

    def empty_scan(r):
        waiting(r)
        r.bd.poke(record(r.bd, 1) + 7, b"\x01")
        r.mailbox_end = mailbox(r.bd, 1) + 4

    def empty_scan_check(case, r, before):
        case.check(r.exit == SCAN and r.cpu.r[12] == r.mailbox_end and r.bd.peek8(record(r.bd, 1) + 7) == 1,
                   "the scan goes past the mailbox's one slot with a message counted and none there")
    out.append(("empty-mailbox-scan-leaves-mailbox", 0x1118, empty_scan, empty_scan_check))

    def unvalidated(r):
        waiting(r)
        poke32(r.bd, mailbox(r.bd, 1), 0x01050010)
        r.bd.poke(record(r.bd, 1) + 7, b"\x01")
        poke32(r.bd, 0x09075804, 0x12345678)
        r.stops.add(0x12345678)

    def unvalidated_check(case, r, before):
        case.check(r.exit == 0x12345678 and r.cpu.r[11] == 0x01050010, "the extension's word taken as it is")
    out.append(("unvalidated-hook-target", 0x1118, unvalidated, unvalidated_check))

    # Task 1's wait, with task 2 ready. A partner linked to the task is dispatched in place of the
    # ready task where one of the task's two partner bytes holds its ID. A message pending puts the
    # task in its ready chain first.
    partners = ("no-partner", "partner-in-first-byte", "partner-in-second-byte", "partner-in-neither-byte")
    for partner, word in enumerate(partners):
        for pending in (False, True):
            def setup(r, partner=partner, pending=pending):
                bd = r.bd
                p = record(bd, 1)
                frame(bd, 2, 0x0F000D38, RETURN)
                poke32(bd, HEADS, record(bd, 2))
                bd.poke(p + 4, bytes([7 if partner == 1 else 9, 7 if partner == 2 else 8]))
                bd.poke(p + 7, bytes([1 if pending else 0]))
                if pending:
                    poke32(bd, 0x0F0001F8, record(bd, 4))
                    poke32(bd, mailbox(bd, 1), 0x01050010)
                if partner:
                    frame(bd, 7, 0x0F000B18, TARGET)
                    poke32(bd, p + 20, record(bd, 7))

            def check(case, r, before, partner=partner, pending=pending):
                bd, c = r.bd, r.cpu
                direct = partner in (1, 2)
                p = record(bd, 1)
                case.check(r.exit == (TARGET if direct else RETURN) and r.traps == 1 and bd.peek8(p + 1) == 1
                           and bd.peek32(p + 8) == 0x0F000CA8 and bd.peek32(0x0F000CA8) == 0x63E0
                           and bd.peek32(0x0F000CAC) == before.sr, "task 1 waiting, its resume and SR in its frame")
                case.check(bd.peek32(CURRENT) == record(bd, 7 if direct else 2)
                           and c.pr == (before.pr if direct else 0xED2) and c.r[14] == before.r[14] and c.vbr == 0,
                           "the partner dispatched where a byte holds its ID, the ready task otherwise")
                case.check(bd.peek32(p + 20) == (record(bd, 7) if partner and not direct else 0)
                           and bd.peek8(p + 4) == (9 if partner == 2 else 0)
                           and bd.peek8(p + 5) == (0 if partner == 2 else 8),
                           "the matching byte and the link cleared, the first byte cleared with no match")
                case.check(bd.peek8(p + 6) == (4 if pending else 0)
                           and (not pending or bd.peek32(record(bd, 4) + 16) == p),
                           "task 1 behind the task in its ready chain where a message is pending")
            out.append((f"wait-{word}-{'message-pending' if pending else 'mailbox-empty'}", 0x63DE, setup, check))

    def self_resumption(r):
        r.bd.poke(record(r.bd, 1) + 7, b"\x01")
        poke32(r.bd, mailbox(r.bd, 1), 0x01050010)
        r.stops.add(0x63E0)

    def self_resumption_check(case, r, before):
        c = r.cpu
        case.check(r.exit == 0x63E0 and c.sr == before.sr and c.r[15] == before.r[15] and c.pr == 0xED2
                   and r.bd.peek8(record(r.bd, 1) + 7) == 0 and r.bd.peek32(0x0F0001F8) == 0
                   and c.r[11] == 0x01050010, "task 1 made ready, selected and resumed with its message")
    out.append(("pending-self-resumption", 0x63DE, self_resumption, self_resumption_check))

    def nothing_ready_check(case, r, before):
        case.check(r.exit == 0x10F4 and r.cpu.r[0] == 6 and r.traps == 1, "the scheduler's diagnostic with 6 in r0")
    out.append(("wait-no-task-ready", 0x63DE, lambda r: None, nothing_ready_check))

    for message in (0x01040010, 0x01050011, 0x0105FF10):
        def setup(r, message=message):
            set_registers(r.bd, r11=message)
            r.stops |= {0x63DE, 0x63F2}

        def check(case, r, before, message=message):
            case.check(r.exit == (0x63F2 if message == 0x0105FF10 else 0x63DE),
                       "back to the wait, but for the one message task 1 acts on")
        out.append((f"task1-filter-{message:08x}", 0x63E0, setup, check))

    def dirty(r):
        r.bd.poke(0x0F000000, b"\xa5" * 0x1000)

    def buffer_init_check(case, r, before):
        bd, c = r.bd, r.cpu
        initialized(case, bd)
        case.check(c.pr == before.pr and c.r[15] == before.r[15] and bd.peek8(0x0F00041E) == 0xA5
                   and bd.peek8(0x0F000353) == 0xA5 and bd.peek8(0x0F0006A0) == 0xA5,
                   "returned, with nothing written around the state")
    out.append(("buffer-init-dirty-memory", 0x5370, dirty, buffer_init_check))

    for entry, begin, end in ((0x5790, 0x0F0006BC, 0x0F0006DA), (0x6B34, 0x0F00071C, 0x0F000728),
                              (0x7026, 0x0F000728, 0x0F000736)):
        def check(case, r, before, begin=begin, end=end):
            bd, c = r.bd, r.cpu
            expected = bytes(255 if p in (0x0F000725, 0x0F000727, 0x0F000731) else 0 for p in range(begin, end))
            case.check(bd.peek(begin, end - begin) == expected, "the task's state cleared, its 0xff bytes set")
            case.check(bd.peek8(begin - 1) == 0xA5 and bd.peek8(end) == 0xA5 and c.pr == before.pr
                       and c.r[15] == before.r[15], "returned, with nothing written around the state")
        out.append((f"local-init-{entry:08x}", entry, dirty, check))

    # The disc state's initializer by its two entries, the second of which writes HIRQ.
    for entry in (0x7A60, 0x7ABC):
        for prior in (False, True):
            def setup(r, prior=prior):
                fill(r.bd)
                r.bd.poke(0x0907ADCB, bytes([1 if prior else 0]))

            def check(case, r, before, entry=entry, prior=prior):
                bd, c = r.bd, r.cpu
                case.check(not any(bd.peek(0x09074210, 0x09074E10 - 0x09074210)), "the workspace in the buffer RAM cleared")
                case.check(bd.peek8(0x0F0007B0) == (0 if prior else 0xA5) and bd.peek8(0x0907ADCB) == 0
                           and bd.peek32(0x0F000760) == 0 and bd.peek8(0x0F000773) == 0xA5,
                           "the busy flag cleared where the header's flag was set, the byte after the state kept")
                case.check(c.r[15] == before.r[15] and c.pr == before.pr
                           and r.io_writes == (2 if entry == 0x7ABC else 0),
                           "returned, one word written by the second entry")
                if entry == 0x7ABC:
                    case.check(r.io_last.get(0x0A00001E) == 0x200 and bd.peek8(0x0F000787) == 0
                               and bd.peek8(0x0F000788) == 0, "0x200 written to HIRQ, the two state bytes cleared")
            out.append((f"disc-init-{entry:08x}-{'prior' if prior else 'clear'}", entry, setup, check))
    return out


def run_rom(revision, context):
    suite = Suite(f"tasks-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered, ends = set(), set()
    for name, entry, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = "reset" if entry is None else f"0x{entry:04x}"
        r = Run(image, entry or 0)
        try:
            setup(r)
            before = r.bd.cpu()
            r.execute()
            check(case, r, before)
            stray = stray_writes(r.bd, r.writes)
            case.check(not stray, f"a device register written outside the allowed ones: {stray[:4]}")
            covered.update(r.bd.coverage(0, 0x10000))
            ends.add(r.exit)
            pins.case(case, exitPc=f"{r.exit:08x}", instructions=r.bd.instructions, traps=r.traps)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        r.bd.close()
    tasks_pcs = areas.pcs(TASKS)
    pins.total("distinctPcs", len(covered & tasks_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(tasks_pcs - covered)])
    pins.total("exitPcs", [f"{p:08x}" for p in sorted(ends)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
