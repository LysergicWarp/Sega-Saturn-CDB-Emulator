"""The lock services on CDB104 and CDB105: TRAPA 0x2a takes a lock and TRAPA 0x27 releases it.

- Every case starts at a TRAPA the test puts in the buffer RAM, from a declared state: the lock's
  record free with the caller's byte as its owner, no task waiting and a running task's record
  current. A case changes the lock's bytes and links other records to it.
- A run is allowed the TRAPA and the lock services' code, and writes of the stack and of the record
  fields its case names. Its accesses to memory are logged, and a read outside what the case
  declares fails it.
- A run ends where the service returns to the caller, or where it leaves its own code: the
  scheduler's selection, requeue or dispatch, or one of the services' two diagnostic TRAPAs.
- The cases: a free lock taken and a held one released, for five owner bytes. A lock taken by
  another record's index. The lock taken again by its holder and released by another task, which
  end at the diagnostics. A held lock asked for, with and without a task waiting already. A lock
  released to a waiting task, which is made ready.
- Four cases take the TRAPA through a vector table in the buffer RAM, VBR pointing at it, for four
  values of SR: the CPU's lookup, frame and return, with none of the firmware's code run.
- Pinned: where each case ends, its instructions and the exceptions it enters, the ends reached and
  the lock services' instructions the cases reach.
"""
from collections import namedtuple

from cdblock import binding, host
from cdblock.host import RunError

from . import areas
from .checks import IO, allow, stray_reads, stray_writes, watch
from .common import EmulatorError, Suite, board
from .pins import Pins
from .state import CURRENT, fill, poke32, set_registers
from .trace import sr_loads, traced

# The TRAPA, where its routine returns to, the stack's top and the caller's return address.
INVOKE, STACK, CALLER = 0x09070200, 0x0F001000, 0x09070100
RESUME = INVOKE + 2
# The lock, which is record 11, and the records the cases link to it: the running task's, a waiting
# task's and the one behind it.
LOCK, RUNNING, WAITER, TAIL = 0x0F000168, 0x0F0000E8, 0x0F000060, 0x0F000084
# The declared MACH, 0x12345678, as the SH-1 holds it: 10 bits, sign-extended when read.
MACH = 0xFFFFFE78
# The scheduler's selection, its requeue and its dispatch, and the diagnostic TRAPA 0x2b of a
# release by another task and of a lock taken again by its holder.
WRONG_OWNER, TAKEN_AGAIN = 0x12CC, 0x12FE
ENDS = (RESUME, 0x10A8, 0x102E, 0x1118, WRONG_OWNER, TAKEN_AGAIN)
LOCKS = areas.ranges("locks")
MEMORY = [(0x00000000, 0x00010000), (0x0F000000, 0x0F001000), (0x09000000, 0x09080000)]
# The vector table, and the routine its TRAPA 0x2a vector leads to, for the cases that set VBR.
VECTORS, VECTORED = 0x09070400, 0x09070300

Write = namedtuple("Write", "address size sp sr")


class Run:
    """A case's board at the TRAPA, from the declared state: the on-chip RAM and the buffer RAM filled
    with 0xa5, r0..r14 0x11110000 + n with the lock's index and the owner byte in r11, the lock free
    with that byte as its owner and no task waiting, and the running task's record current."""

    def __init__(self, image, number, token):
        self.bd = bd = board(image)
        fill(bd)
        cpu = bd.cpu()
        for n in range(15):
            cpu.r[n] = 0x11110000 + n
        cpu.r[11] = 11 << 24 | token << 16 | 0x1234
        cpu.r[15], cpu.pc, cpu.sr, cpu.pr, cpu.delay = STACK, INVOKE, 0x3F3, CALLER, 0
        cpu.mach, cpu.macl, cpu.gbr, cpu.vbr = 0x12345678, 0xABCDEF01, 0x0F000300, 0
        bd.set_cpu(cpu)
        bd.poke(INVOKE, (0xC300 | number).to_bytes(2, "big"))
        bd.poke(LOCK + 2, bytes([0, token]))
        poke32(bd, LOCK + 12, 0)
        poke32(bd, CURRENT, RUNNING)
        self.vectored, self.exit = False, 0
        # The two TRAPA vectors, the services' code and literals, the ready chains' table and the
        # record table, the TRAPA, the stack, the records, and the current pointer with the chains'
        # heads.
        self.readable = [(0x9C, 0xA0), (0xA8, 0xAC), *LOCKS, (0x1320, 0x1324), (0x1328, 0x1330), (0x13EC, 0x1428),
                         (0x1464, 0x14A0), (INVOKE, INVOKE + 2), (STACK - 80, STACK), (LOCK, LOCK + 24),
                         (RUNNING, RUNNING + 24), (WAITER, WAITER + 24), (TAIL, TAIL + 24), (CURRENT, 0x0F000208)]
        self.writable = [(STACK - 80, STACK), (LOCK + 2, LOCK + 4), (LOCK + 12, LOCK + 16)]

    def execute(self):
        bd = self.bd
        code = [(INVOKE, INVOKE + 2), *LOCKS] + ([(VECTORED, VECTORED + 0x10)] if self.vectored else [])
        allow(bd, code, self.writable)
        watch(bd, MEMORY + IO)
        self.exit, steps = traced(bd, lambda: host.run_to(bd, ENDS, budget=10_000))
        self.cpu = bd.cpu()
        self.traps = len(bd.log(binding.LOG_EXCEPTION))
        self.sr_loads = sr_loads(steps)
        # Each write with the SP and SR its instruction started with.
        by_number = {s.number: s for s in steps}
        self.writes = [Write(e.address, e.size, by_number[e.instruction].sp, by_number[e.instruction].sr)
                       for e in bd.log(binding.LOG_WRITE)]


def frame(case, t, sp=STACK):
    case.check(t.bd.peek32(sp - 8) == RESUME and t.bd.peek32(sp - 4) == 0x3F3, "the TRAPA's frame: the return PC and SR")
    case.check(len(t.writes) >= 2 and t.writes[0][:2] == (sp - 4, 4) and t.writes[1][:2] == (sp - 8, 4),
               "SR pushed first, then the PC")


def preserved(case, t):
    c = t.cpu
    for n in (1, 2, 3, 4, 5, 6, 7, 8, 9, 14):
        case.check(c.r[n] == 0x11110000 + n, f"r{n} kept")
    case.check(c.pr == CALLER and c.gbr == 0x0F000300 and c.mach == MACH and c.macl == 0xABCDEF01,
               "PR, GBR, MACH and MACL kept")


def cases():
    """Each case: its name, the TRAPA's number, the owner byte, its setup and its checks."""
    out = []

    def add(name, number, setup, check, token=7):
        out.append((name, number, token, setup, check))

    for token in (0, 7, 0x7F, 0x80, 0xFF):
        for acquire in (True, False):
            def setup(t, acquire=acquire):
                if not acquire:
                    t.bd.poke(LOCK + 2, b"\x80")

            def check(case, t, acquire=acquire, token=token):
                bd, c = t.bd, t.cpu
                frame(case, t)
                preserved(case, t)
                case.check(t.exit == RESUME and c.r[15] == STACK and c.sr == 0x3F3 and c.vbr == 0 and c.r[0] == 0
                           and t.traps == 1 and t.sr_loads == 2,
                           "back at the caller with 0 in r0, one exception entered and SR loaded twice")
                case.check(c.r[11] == 0x0B001234 | token << 16 and c.r[12] == LOCK, "r11 kept, the lock's record in r12")
                case.check(bd.peek8(LOCK + 2) == (0x80 if acquire else 0)
                           and bd.peek8(LOCK + 3) == (token if acquire else 0), "the lock's byte and its owner")
                case.check(c.r[10] == (LOCK + 2 if acquire else 0x12340B00 | token)
                           and c.r[13] == (0x1464 if acquire else 0), "r10 and r13 as the service leaves them")
                if not acquire:
                    last = t.writes[-1]
                    case.check(last == (LOCK + 2, 1, STACK, 0x3F3),
                               "the lock's byte cleared in RTE's delay slot, SP and SR restored already")
            add(f"{'take-free' if acquire else 'release-held'}-owner-{token:02x}", 0x2A if acquire else 0x27, setup, check,
                token)

    # The index in r11 selects the record, whatever the owner byte.
    for index in (1, 7, 14):
        def setup(t, index=index):
            record = t.bd.peek32(0x1464 + 4 * index)
            set_registers(t.bd, r11=index << 24 | 7 << 16)
            t.readable.append((record, record + 24))
            t.writable.append((record + 2, record + 4))
            t.bd.poke(record + 2, b"\x00")

        def check(case, t, index=index):
            case.check(t.cpu.r[12] == t.bd.peek32(0x1464 + 4 * index) and t.cpu.r[0] == 0, "the record of the index taken")
        add(f"take-record-{index}", 0x2A, setup, check)

    for value in (1, 0x7F, 0x80, 0xFF):
        def setup(t, value=value):
            t.bd.poke(LOCK + 2, bytes([value]))

        def check(case, t, value=value):
            frame(case, t)
            case.check(t.exit == TAKEN_AGAIN and t.cpu.r[0] == 10 and t.bd.peek8(LOCK + 2) == value | 0x80
                       and t.cpu.r[15] == STACK - 8, "the diagnostic with 10 in r0, the lock's byte with bit 7 set")
        add(f"take-again-lock-byte-{value:02x}", 0x2A, setup, check)

    def wrong_owner(t):
        t.bd.poke(LOCK + 2, b"\x80\x08")

    def wrong_owner_check(case, t):
        frame(case, t)
        case.check(t.exit == WRONG_OWNER and t.cpu.r[0] == 1 and t.bd.peek8(LOCK + 3) == 8
                   and t.bd.peek8(LOCK + 2) == 0x80 and len(t.writes) == 2,
                   "the diagnostic with 1 in r0, the lock as it was and nothing written but the frame")
    add("release-wrong-owner", 0x27, wrong_owner, wrong_owner_check)

    # The owner is compared sign-extended with the byte in r11 as it stands, so a lock whose owner
    # byte is 0x80 or 0xff is another task's to the caller that gives the same byte.
    for token in (7, 0x80, 0xFF):
        for waiting in (False, True):
            def setup(t, token=token, waiting=waiting):
                t.bd.poke(LOCK + 2, bytes([0x80, 8 if token == 7 else token]))
                poke32(t.bd, LOCK + 12, WAITER if waiting else 0)
                poke32(t.bd, WAITER + 12, 0)
                t.writable.append((WAITER + 12, WAITER + 16))

            def check(case, t, waiting=waiting):
                frame(case, t)
                case.check(t.exit == 0x10A8 and t.cpu.pr == 0x1316 and t.cpu.r[10] == RUNNING
                           and t.bd.peek32((WAITER if waiting else LOCK) + 12) == RUNNING
                           and t.cpu.r[15] == STACK - 8,
                           "the running task at the end of the lock's waiters, then the scheduler's selection")
            add(f"take-held-owner-{token:02x}-{'behind-waiter' if waiting else 'first-waiter'}", 0x2A, setup, check, token)

    for queued in (False, True):
        def setup(t, queued=queued):
            bd = t.bd
            bd.poke(LOCK + 2, b"\x80")
            poke32(bd, LOCK + 12, WAITER)
            bd.poke(WAITER, b"\x04")
            poke32(bd, WAITER + 12, TAIL)
            poke32(bd, WAITER + 16, 0)
            poke32(bd, 0x0F0001DC, TAIL if queued else 0)
            poke32(bd, TAIL + 16, 0)
            t.writable += [(WAITER + 6, WAITER + 7), (WAITER + 12, WAITER + 16), (TAIL + 16, TAIL + 20),
                           (0x0F0001DC, 0x0F0001E0), (RUNNING + 8, RUNNING + 12)]

        def check(case, t, queued=queued):
            bd, c, sp = t.bd, t.cpu, STACK - 80
            frame(case, t)
            case.check(t.exit == 0x102E and c.r[15] == sp and bd.peek32(RUNNING + 8) == sp,
                       "the requeue, with the full frame's SP in the running record")
            case.check(bd.peek8(LOCK + 3) == 4 and bd.peek8(LOCK + 2) == 0x80 and bd.peek32(LOCK + 12) == TAIL
                       and bd.peek32(WAITER + 12) == 0 and bd.peek8(WAITER + 6) == 16
                       and bd.peek32(TAIL + 16 if queued else 0x0F0001DC) == WAITER,
                       "the lock the waiter's, the next waiter first, the waiter in its ready chain")
            saved = [bd.peek32(sp + 4 * n) for n in range(18)]
            case.check(saved[:8] == [0xABCDEF01, MACH, 0x0F000300, CALLER, WAITER,
                                     TAIL + 16 if queued else 0x0F0001DC, 0x0B071234, 0]
                       and saved[17] == 0, "MACL, MACH, GBR, PR and r13 to r10 in the frame, and r0")
            for r in range(1, 10):
                case.check(bd.peek32(sp + 68 - r * 4) == 0x11110000 + r, f"r{r} in the frame")
            case.check(c.r[14] == 0x1111000E and c.pr == CALLER, "r14 and PR as they were")
        add(f"release-to-waiter-{'behind-ready-task' if queued else 'ready-chain-empty'}", 0x27, setup, check)

    # The CPU's side alone: the vector read through VBR, the frame and the return. The routine sets
    # SR and returns, with an instruction in RTE's delay slot.
    for sr in (0, 1, 0x3F2, 0x3F3):
        def setup(t, sr=sr):
            t.vectored = True
            set_registers(t.bd, sr=sr, vbr=VECTORS)
            poke32(t.bd, VECTORS + 0xA8, VECTORED)
            # MOV #0x60,R0, LDC R0,SR, RTE and ADD #1,R2.
            t.bd.poke(VECTORED, bytes.fromhex("e060400e002b7201"))
            t.readable += [(VECTORED, VECTORED + 8), (VECTORS + 0xA8, VECTORS + 0xAC)]

        def check(case, t, sr=sr):
            c = t.cpu
            case.check(c.sr == sr and c.r[15] == STACK and c.r[2] == 0x11110003 and t.bd.peek32(STACK - 8) == RESUME
                       and t.bd.peek32(STACK - 4) == sr
                       and set(t.bd.coverage(0, 0x10000000)) == {INVOKE, VECTORED, VECTORED + 2, VECTORED + 4,
                                                                 VECTORED + 6},
                       "the vector taken from VBR's table, SR and the PC back from the frame, the delay slot run")
        add(f"trapa-through-vbr-sr-{sr:03x}", 0x2A, setup, check)
    return out


def run_rom(revision, context):
    suite = Suite(f"locks-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered, ends = set(), set()
    for name, number, token, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = f"0x{INVOKE:08x}, a TRAPA in the buffer RAM"
        t = Run(image, number, token)
        try:
            setup(t)
            t.execute()
            check(case, t)
            stray = stray_reads(t.bd, t.readable)
            case.check(not stray, f"a read outside the memory the case declares: {stray[:4]}")
            stray = stray_writes(t.bd, t.writable)
            case.check(not stray, f"a device register written: {stray[:4]}")
            covered.update(t.bd.coverage(0, 0x10000))
            ends.add(t.exit)
            pins.case(case, exitPc=f"{t.exit:08x}", instructions=t.bd.instructions, traps=t.traps)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        t.bd.close()
    locks_pcs = areas.pcs(LOCKS)
    pins.total("distinctPcs", len(covered & locks_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(locks_pcs - covered)])
    pins.total("exitPcs", [f"{p:08x}" for p in sorted(ends)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
