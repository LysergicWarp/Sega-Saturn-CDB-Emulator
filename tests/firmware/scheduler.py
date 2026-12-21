"""The scheduler on CDB104 and CDB105: the selection of a ready task, the requeue of the running one
and the dispatch of the selected one, with two tasks passing a lock between them.

- Every case enters the scheduler from a declared state: the on-chip RAM clear, three task records
  with their IDs, one of them current, and the ready chains and saved frames the case names.
- A run is allowed the scheduler's code, and writes of the records, the chains' heads and the two
  stacks. Its accesses to memory are logged, and a read outside what the case declares fails it.
- A run ends where the scheduler leaves its own code: the return to the caller, the diagnostic of no
  task ready, the resumes of a task that waits for a message or for a reply, or a lock service's
  diagnostic. On the way the test notes the records and the registers at five places: the suspend
  after selection, the dispatch, its two restores and the second task's entry.
- The cases: the selection from each of the twelve chains, with and without a task behind the head.
  No task ready. The requeue against what else is ready. The dispatch of a task in each state, with
  an exception frame or the full frame, for two values of SR.
- Two cases run two tasks from TRAPAs in the buffer RAM, with the lock services allowed: one asks
  for a lock the other holds, the holder releases it, and the selection that follows resumes the
  waiter or the holder by the order of the ready chains.
- Pinned: where each case ends, its instructions, the exceptions it enters and the places noted on
  the way, the ends reached and the scheduler's instructions the cases reach.
"""
from cdblock import binding, host
from cdblock.host import RunError

from . import areas
from .checks import IO, allow, stray_reads, stray_writes, watch
from .common import EmulatorError, Suite, board
from .pins import Pins
from .state import CURRENT, HEADS, fill, poke32, set_registers

SCHEDULER = areas.ranges("scheduler")
LOCKS = areas.ranges("locks")
# Two tasks' records, a third behind one of them in a chain, the lock's record and the record of a
# task of lower priority.
A, B, TAIL, LOCK, LOW = 0x0F000060, 0x0F0000E8, 0x0F000084, 0x0F000168, 0x0F000114
SP_A, SP_B = 0x0F001000, 0x0F000F00
# The two tasks' TRAPAs, and where a dispatched frame or the caller's PR leads.
INVOKE_A, INVOKE_B, DONE = 0x09070200, 0x09070300, 0x09070400
# The diagnostic of no task ready, the resumes of a task that waits for a message and of one that
# waits for a reply, and the lock services' two diagnostics.
NOTHING_READY, MESSAGE_RESUME, REPLY_RESUME = 0x10F4, 0x1130, 0x116C
ENDS = (DONE, NOTHING_READY, MESSAGE_RESUME, REPLY_RESUME, 0x12CC, 0x12FE)
# The suspend after selection, the dispatch, its two restores and task B's entry.
SUSPEND, DISPATCH = 0x1316, 0x1118
NOTED = (SUSPEND, DISPATCH, 0x117C, 0x11AA, INVOKE_B)
MEMORY = [(0x00000000, 0x00010000), (0x0F000000, 0x0F001000), (0x09000000, 0x09080000)]
# The saved frame's MACH, 0xfedcba98, as the SH-1 holds it once restored: 10 bits, sign-extended
# when read.
MACH = 0xFFFFFE98


def saved(r):
    return 0xB2000000 + r


class Run:
    """A case's board at the scheduler, from the declared state: the on-chip RAM clear and the buffer
    RAM filled with 0xa5, r0..r14 0xa1000000 + n, SP at the top of the on-chip RAM, PR the return to
    the caller, and records A, B and the third with their IDs, A current."""

    def __init__(self, image, entry):
        self.bd = bd = board(image)
        fill(bd, ram=0)
        cpu = bd.cpu()
        for n in range(15):
            cpu.r[n] = 0xA1000000 + n
        cpu.r[15], cpu.pc, cpu.pr, cpu.sr, cpu.delay = SP_A, entry, DONE, 0x3F3, 0
        cpu.gbr, cpu.mach, cpu.macl, cpu.vbr = 0x0F000300, 0x10203040, 0x50607080, 0
        bd.set_cpu(cpu)
        # The scheduler's code and literals, the tables of the chains' heads, of the records and of
        # the stacks, the records, the current pointer with the chains' heads, and the two stacks.
        self.readable = SCHEDULER + [(0x1108, 0x110C), (0x1114, 0x1118), (0x1320, 0x1324), (0x1328, 0x1330),
                                     (0x133C, 0x1340), (0x1358, 0x1374), (0x13EC, 0x1428), (0x1464, 0x14A0),
                                     (A, A + 24), (LOW, LOW + 24), (B, B + 24), (TAIL, TAIL + 24), (LOCK, LOCK + 24),
                                     (CURRENT, HEADS + 48), (SP_A - 80, SP_A), (SP_B - 80, SP_B)]
        self.writable = [(A + 1, A + 2), (A + 6, A + 7), (A + 8, A + 20), (B + 1, B + 2), (B + 6, B + 7), (B + 8, B + 20),
                         (LOW + 1, LOW + 2), (LOW + 6, LOW + 7), (LOW + 8, LOW + 20), (TAIL + 16, TAIL + 20),
                         (LOCK + 2, LOCK + 4), (LOCK + 12, LOCK + 16), (CURRENT, HEADS + 48), (SP_A - 80, SP_A),
                         (SP_B - 80, SP_B)]
        bd.poke(A, b"\x04")
        bd.poke(B, b"\x07")
        bd.poke(TAIL, b"\x05")
        poke32(bd, CURRENT, A)
        self.ends = set(ENDS)
        # The record noted as the first task's, and whether the two tasks' TRAPAs run.
        self.first, self.tasks = A, False
        self.exit, self.notes = 0, []

    def full_frame(self, record, top, pc, sr):
        """A frame the requeue saved: MACL, MACH, GBR and PR, r13 down to r0, then the PC and SR."""
        bd = self.bd
        bd.poke(record + 1, b"\x04")
        bd.poke(record + 6, b"\x7c")
        poke32(bd, record + 8, top - 80)
        for n, value in enumerate((0x76543210, 0xFEDCBA98, 0x0F000400, 0x09070500)):
            poke32(bd, top - 80 + 4 * n, value)
        for r in range(14):
            poke32(bd, top - 12 - 4 * r, saved(r))
        poke32(bd, top - 8, pc)
        poke32(bd, top - 4, sr)

    def exception_frame(self, record, top, pc, sr, state):
        """The frame an exception leaves, the PC and SR alone, with the task's state byte."""
        bd = self.bd
        bd.poke(record + 1, bytes([state]))
        bd.poke(record + 6, b"\x7c")
        poke32(bd, record + 8, top - 8)
        poke32(bd, top - 8, pc)
        poke32(bd, top - 4, sr)

    def note(self, bd):
        first, cpu = self.first, bd.cpu()
        self.notes.append({"pc": cpu.pc, "current": bd.peek32(CURRENT), "firstState": bd.peek8(first + 1),
                           "firstSavedSp": bd.peek32(first + 8), "waiter": bd.peek32(LOCK + 12), "cpu": cpu})

    def execute(self):
        bd = self.bd
        code = SCHEDULER + (LOCKS + [(INVOKE_A, INVOKE_A + 2), (INVOKE_B, INVOKE_B + 2)] if self.tasks else [])
        allow(bd, code, self.writable)
        watch(bd, MEMORY + IO)
        self.exit = host.run_to(bd, self.ends, {pc: self.note for pc in self.ends | set(NOTED)}, budget=10_000)
        self.cpu = bd.cpu()
        self.traps = len(bd.log(binding.LOG_EXCEPTION))


def cases():
    """Each case: its name, where it enters, its setup and its checks, which take the case, the run
    and the CPU as the setup left it."""
    out = []
    for slot in range(12):
        for chain in (False, True):
            def setup(s, slot=slot, chain=chain):
                poke32(s.bd, HEADS + 4 * slot, A)
                poke32(s.bd, A + 16, TAIL if chain else 0)
                if slot < 11:
                    poke32(s.bd, HEADS + 4 * (slot + 1), B)

            def check(case, s, initial, slot=slot, chain=chain):
                bd, c = s.bd, s.cpu
                case.check(c.r[0] == 0 and c.r[12] == A and c.r[13] == A, "the head's record selected, 0 in r0")
                case.check(bd.peek32(HEADS + 4 * slot) == (TAIL if chain else 0) and bd.peek32(A + 16) == 0,
                           "the head taken off its chain, its link cleared")
                if slot < 11:
                    case.check(bd.peek32(HEADS + 4 * (slot + 1)) == B, "the next chain's head as it was")
                for r in range(1, 16):
                    if r not in (12, 13):
                        case.check(c.r[r] == initial.r[r], f"r{r} kept")
                case.check(c.pr == initial.pr and c.sr == initial.sr & ~1 and c.gbr == initial.gbr
                           and c.mach == initial.mach and c.macl == initial.macl and bd.peek32(CURRENT) == A,
                           "PR, GBR, MACH, MACL and the current record kept, T clear")
            out.append((f"select-slot-{slot}-{'chain' if chain else 'single'}", 0x10A8, setup, check))

    def nothing_ready(case, s, initial):
        c = s.cpu
        case.check(s.exit == NOTHING_READY and c.r[0] == 6 and c.r[13] == HEADS + 48 and c.r[12] == 0
                   and c.r[15] == initial.r[15] and s.traps == 0, "the diagnostic with 6 in r0, past the last chain")
    out.append(("select-no-task-ready", 0x10A8, lambda s: None, nothing_ready))

    # The running task B goes back into its chain, then the selection: a task ready in a chain above
    # B's, the same with a task in B's chain already, or nothing else ready.
    for name, above, behind in (("requeue-below-ready-task", True, False), ("requeue-behind-task-in-its-chain", True, True),
                                ("requeue-nothing-else-ready", False, False)):
        def setup(s, above=above, behind=behind):
            s.ends.add(DISPATCH)
            poke32(s.bd, CURRENT, B)
            if above:
                poke32(s.bd, HEADS + 4, A)
            if behind:
                poke32(s.bd, 0x0F0001EC, TAIL)

        def check(case, s, initial, above=above, behind=behind):
            bd, c = s.bd, s.cpu
            case.check(bd.peek8(B + 1) == 4 and bd.peek8(B + 6) == 28 and bd.peek32(CURRENT) == B and c.pr == 0x1054
                       and c.r[15] == initial.r[15], "B in state 4 with its chain's offset, still current at the dispatch")
            case.check(c.r[13] == (A if above else B), "the task selected")
            case.check(bd.peek32(0x0F0001EC) == (TAIL if behind else B if above else 0), "the head of B's chain")
            if behind:
                case.check(bd.peek32(TAIL + 16) == B, "B behind the task in its chain")
            case.check(bd.peek32(B + 16) == 0 and c.r[14] == initial.r[14], "B's link not written, r14 kept")
        out.append((name, 0x102E, setup, check))

    for state in (0, 3, 5, 6):
        for sr in (0, 0x3F3):
            def setup(s, state=state, sr=sr):
                set_registers(s.bd, r13=A)
                s.exception_frame(A, SP_A, DONE, sr, state)

            def check(case, s, initial, sr=sr):
                bd, c = s.bd, s.cpu
                case.check(s.exit == DONE and c.r[15] == SP_A and c.sr == sr and bd.peek32(A + 8) == SP_A - 8,
                           "the PC and SR from the frame, the saved SP as it was")
                case.check(bd.peek8(A + 1) == 5 and bd.peek8(A + 6) == 0 and bd.peek32(CURRENT) == A,
                           "the task current, in state 5 and off its chain")
                case.check(c.r[0] == 0 and c.r[10] == CURRENT and c.r[11] == 0x11AA and c.r[12] == 0x1358
                           and c.r[13] == A, "r0 and r10 to r13 as the dispatch leaves them")
                for r in (1, 2, 3, 4, 5, 6, 7, 8, 9, 14):
                    case.check(c.r[r] == initial.r[r], f"r{r} kept")
                case.check(c.pr == initial.pr and c.gbr == initial.gbr and c.mach == initial.mach
                           and c.macl == initial.macl and c.vbr == initial.vbr, "PR, GBR, MACH, MACL and VBR kept")
            out.append((f"dispatch-state-{state}-sr-{sr:03x}", DISPATCH, setup, check))

    for sr in (0, 0x3F3):
        def setup(s, sr=sr):
            set_registers(s.bd, r13=B, vbr=0x09070600)
            s.full_frame(B, SP_B, DONE, sr)

        def check(case, s, initial, sr=sr):
            bd, c = s.bd, s.cpu
            for r in range(14):
                case.check(c.r[r] == saved(r), f"r{r} from the frame")
            case.check(c.r[14] == initial.r[14] and c.vbr == initial.vbr and c.r[15] == SP_B and c.sr == sr
                       and c.pr == 0x09070500 and c.gbr == 0x0F000400 and c.mach == MACH
                       and c.macl == 0x76543210, "PR, GBR, MACH, MACL and SR from the frame, r14 and VBR kept")
            case.check(bd.peek32(B + 8) == SP_B and bd.peek8(B + 1) == 5 and bd.peek8(B + 6) == 0
                       and bd.peek32(CURRENT) == B, "the task current, in state 5, its saved SP the frame's top")
        out.append((f"dispatch-state-4-full-frame-sr-{sr:03x}", DISPATCH, setup, check))

    for state, name in ((1, "message"), (2, "reply")):
        def setup(s, state=state):
            set_registers(s.bd, r13=B)
            s.exception_frame(B, SP_B, DONE, 0, state)

        def check(case, s, initial, state=state):
            bd, c = s.bd, s.cpu
            case.check(s.exit == (MESSAGE_RESUME if state == 1 else REPLY_RESUME) and c.r[15] == SP_B - 8
                       and c.sr == initial.sr and bd.peek32(CURRENT) == B and bd.peek8(B + 1) == 5
                       and bd.peek8(B + 6) == 0, "the task current and in state 5 at its resume, the frame not taken yet")
        out.append((f"dispatch-state-{state}-waits-for-{name}", DISPATCH, setup, check))

    # The first task asks for the lock B holds and waits. B's frame leads to a TRAPA that releases
    # it. The selection that follows resumes the first task where it is A, whose chain comes before
    # B's, and B where it is the task of lower priority.
    for name, a_first in (("two-tasks-lock-released-to-waiter-ahead", True),
                          ("two-tasks-lock-released-to-waiter-below", False)):
        def setup(s, a_first=a_first):
            bd = s.bd
            s.tasks = True
            set_registers(bd, r11=0x0B040000, sr=0x3F3)
            bd.poke(A, b"\x04\x05")
            s.full_frame(B, SP_B, INVOKE_B, 0x21)
            poke32(bd, SP_B - 12 - 4 * 11, 0x0B070000)
            bd.poke(LOCK + 2, b"\x80\x07")
            poke32(bd, 0x0F0001EC, B)
            if not a_first:
                s.first = LOW
                bd.poke(LOW, b"\x08\x05")
                poke32(bd, CURRENT, LOW)
                set_registers(bd, r11=0x0B080000)
            bd.poke(INVOKE_A, b"\xc3\x2a")
            bd.poke(INVOKE_B, b"\xc3\x27")
            s.readable += [(0x9C, 0xA0), (0xA8, 0xAC), *LOCKS, (INVOKE_A, INVOKE_A + 2), (INVOKE_B, INVOKE_B + 2)]
            s.ends |= {INVOKE_A + 2, INVOKE_B + 2}

        def check(case, s, initial, a_first=a_first):
            bd, c = s.bd, s.cpu
            waiting = A if a_first else LOW
            case.check(s.traps == 2 and bd.peek8(LOCK + 2) == 0x80 and bd.peek8(LOCK + 3) == (4 if a_first else 8)
                       and bd.peek32(LOCK + 12) == 0 and bd.peek32(waiting + 12) == 0,
                       "two exceptions entered, the lock the waiter's and no task waiting")
            case.check(bd.peek32(SP_A - 8) == INVOKE_A + 2 and bd.peek32(SP_A - 4) == 0x3F3
                       and bd.peek32(waiting + 8) == SP_A - 8, "the waiter's frame from its TRAPA")
            if not case.equal(len(s.notes), 7, "places noted"):
                return
            suspend, dispatch_b, b_entry = s.notes[0], s.notes[1], s.notes[3]
            case.check(suspend["pc"] == SUSPEND and suspend["cpu"].r[10] == waiting and suspend["cpu"].r[13] == B
                       and suspend["waiter"] == waiting and suspend["cpu"].pr == SUSPEND,
                       "B selected with the first task waiting for the lock")
            case.check(dispatch_b["pc"] == DISPATCH and dispatch_b["firstState"] == 6
                       and dispatch_b["firstSavedSp"] == SP_A - 8 and b_entry["pc"] == INVOKE_B
                       and b_entry["current"] == B and b_entry["cpu"].r[15] == SP_B
                       and b_entry["cpu"].pr == 0x09070500 and b_entry["cpu"].sr == 0x21,
                       "the first task in state 6, B dispatched from its full frame")
            case.check(c.r[14] == initial.r[14], "r14 kept across the switches")
            case.check(bd.peek32(SP_B - 8) == INVOKE_B + 2 and bd.peek32(SP_B - 4) == 0x21
                       and bd.peek32(SP_B - 68) == 0x09070500, "B's frame from its TRAPA, with its PR")
            if a_first:
                case.check(s.exit == INVOKE_A + 2 and c.r[15] == SP_A and c.sr == 0x3F3 and bd.peek32(CURRENT) == A
                           and bd.peek8(A + 1) == 5 and bd.peek8(A + 6) == 0 and bd.peek8(B + 1) == 4
                           and bd.peek32(B + 8) == SP_B - 80 and bd.peek32(0x0F0001EC) == B,
                           "A resumed after its TRAPA, B in its chain with a full frame")
                case.check(c.pr == 0x1054 and c.r[0] == 0 and c.r[1] == B and c.r[2] == 0x13EC and c.r[4] == 0x0F0001EC
                           and c.r[6] == CURRENT and c.r[10] == CURRENT and c.r[11] == 0x11AA and c.r[12] == 0x1358
                           and c.r[13] == A, "A resumes with the registers the requeue and the dispatch leave, not its own")
                for r in (3, 7, 8, 9):
                    case.check(c.r[r] == saved(r), f"r{r} as B had it")
                case.check(c.gbr == 0x0F000400 and c.mach == MACH and c.macl == 0x76543210,
                           "GBR, MACH and MACL as B had them")
            else:
                case.check(s.exit == INVOKE_B + 2 and c.r[15] == SP_B and c.sr == 0x21 and c.pr == 0x09070500
                           and bd.peek32(CURRENT) == B and bd.peek8(B + 1) == 5 and bd.peek32(B + 8) == SP_B
                           and bd.peek8(waiting + 1) == 6 and bd.peek8(waiting + 6) == 32
                           and bd.peek32(0x0F0001F0) == waiting,
                           "B resumed after its TRAPA, the waiter ready in its chain and holding the lock")
                for r in range(1, 10):
                    case.check(c.r[r] == saved(r), f"r{r} from B's frame")
        out.append((name, INVOKE_A, setup, check))
    return out


def run_rom(revision, context):
    suite = Suite(f"scheduler-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered, ends = set(), set()
    for name, entry, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = f"0x{entry:08x}, a TRAPA in the buffer RAM" if entry == INVOKE_A else f"0x{entry:04x}"
        s = Run(image, entry)
        try:
            setup(s)
            initial = s.bd.cpu()
            s.execute()
            check(case, s, initial)
            stray = stray_reads(s.bd, s.readable)
            case.check(not stray, f"a read outside the memory the case declares: {stray[:4]}")
            stray = stray_writes(s.bd, s.writable)
            case.check(not stray, f"a device register written: {stray[:4]}")
            covered.update(s.bd.coverage(0, 0x10000))
            ends.add(s.exit)
            pins.case(case, exitPc=f"{s.exit:08x}", instructions=s.bd.instructions, traps=s.traps,
                      noted=[f"{n['pc']:08x}" for n in s.notes])
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        s.bd.close()
    scheduler_pcs = areas.pcs(SCHEDULER)
    pins.total("distinctPcs", len(covered & scheduler_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(scheduler_pcs - covered)])
    pins.total("exitPcs", [f"{p:08x}" for p in sorted(ends)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
