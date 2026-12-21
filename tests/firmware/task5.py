"""Task 5's setup on CDB104 and CDB105: its state cleared, two entries taken from the sector
buffer's free chain for its own queue, and six accesses to the device registers.

- Reset runs on through nine tasks' setups and waits to task 6's entry, the devices answered as in
  the startup test.
- The other cases enter a routine on a new board from a declared state: task 5's entry with the
  free chain holding 0, 1, 2 or 202 entries and marker values in the two registers it reads, the
  routine that takes an entry off the free chain, and the one that appends an entry to the task's
  queue.
- From the first task on a run is allowed the code of the tasks' setup, of task 8 and of this area,
  and the memory they write. Its accesses to the device registers are logged.
- Pinned: where each case ends, its instructions and the exceptions it enters, and the area's
  instructions the cases reach.
"""
from cdblock import binding
from cdblock.host import RunError

from . import areas
from .areas import inside
from .checks import IO, SETUP_BESIDE, SETUP_WRITES, stray_writes
from .common import EmulatorError, Suite
from .pins import Pins
from .state import CURRENT, RETURN, record
from .tasks import Run

TASK5 = areas.ranges("task5")
CODE = areas.ranges("tasks", "task8", "task5") + SETUP_BESIDE
# Beside the setup's: the MPEG state and the card register task 8 writes, the interface chip's
# words at 0x0a000006, 0x0a00000a and 0x0a00001a, and IPRB.
WRITES = SETUP_WRITES + [(0x090752A0, 0x090753EC), (0x0A10001A, 0x0A10001C), (0x0A000006, 0x0A000008),
                         (0x0A00000A, 0x0A00000C), (0x0A00001A, 0x0A00001C), (0x05FFFF86, 0x05FFFF88)]
SETUP, WAIT = 0x4594, 0x45E0
# Task 5's state with its queue at its start, the free chain's head, tail and count, and the links.
LOCAL, POOL, LINKS = 0x0F000314, 0x0F000348, 0x0F000354


class Task5(Run):
    def __init__(self, image, entry):
        super().__init__(image, entry, CODE, WRITES)
        self.stops.discard(0xA010)
        self.stops.add(0x2718)
        self.setup_visits, self.wait = 0, None
        self.events = {SETUP: Task5.at_setup, WAIT: Task5.at_wait}

    def at_setup(self, cpu):
        self.setup_visits += 1
        if self.from_reset:
            bd = self.bd
            if not (bd.peek32(CURRENT) == record(bd, 5) and cpu.r[15] == 0x0F000BA0 and cpu.sr == 0x20
                    and cpu.pr == 0xED2 and cpu.gbr == 0x05FFFF00 and cpu.r[14] == 0 and cpu.vbr == 0):
                raise RunError("task 5 not entered on its stack with the registers the tasks before it leave")

    def at_wait(self, cpu):
        self.wait = (cpu.pr, cpu.r[15], cpu.sr)

    def seed_pool(self, count):
        """A free chain of count entries, entry 0 first."""
        self.bd.poke(POOL, bytes([0 if count else 255, count - 1 if count else 255, count & 0xFF]))
        if count:
            self.bd.poke(LINKS, bytes(255 if i + 1 == count else i + 1 for i in range(count)))

    def device(self):
        """Task 5's accesses to the device registers: PC, address, size, value and whether a write."""
        return [(e.pc, e.address, e.size, e.value, e.kind == binding.LOG_WRITE) for e in self.bd.log(start=self.mark)
                if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.address, IO) and inside(e.pc, TASK5)]


def device(case, t, first, second):
    """The setup's six word accesses: two words cleared, then 0x0a00001a and IPRB read and written
    back, the first with its low three bits clear and the second with its low four bits 8."""
    expected = [(0x459A, 0x0A00000A, 2, 0, True), (0x459C, 0x0A000006, 2, 0, True),
                (0x459E, 0x0A00001A, 2, first, False), (0x45A4, 0x0A00001A, 2, first & 0xFFF8, True),
                (0x45AA, 0x05FFFF86, 2, second, False), (0x45B0, 0x05FFFF86, 2, (second & 0xFFF0) | 8, True)]
    case.check(t.device() == expected, "the six word accesses in order, with their values, and no other")


def setup_state(case, t, count):
    bd = t.bd
    taken = min(count, 2)
    remaining = count - taken
    case.check(bd.peek(LOCAL, 4) == bytes([0 if taken else 255, taken - 1 if taken else 255, taken, 255]),
               "the queue's head, tail and count, and 0xff after them")
    case.check(bd.peek(LOCAL + 4, 44) == bytes(255 if 12 <= p < 16 else 0 for p in range(4, 48)),
               "the rest of the task's state cleared, four bytes of it 0xff")
    case.check(bd.peek(POOL, 3) == bytes([taken if remaining else 255, count - 1 if remaining else 255, remaining]),
               "the free chain less the two entries taken, or less what it held")
    case.check(not count or bd.peek(LINKS, count) == bytes(255 if i + 1 in (taken, count) else i + 1
                                                           for i in range(count)), "the links of the two chains")
    case.check(not {0xF72, 0x9904, 0x1B06} & set(bd.coverage(0, 0x10000)), "no message posted, no extension loaded")
    case.check(t.wait is not None and t.wait[0] == 0x45E0,
               "PR at the wait still the return address of the setup's last call")


def preserved(case, t, before, scratch):
    c = t.cpu
    case.check(t.exit == RETURN and t.traps == 0 and t.io_reads == 0 and t.io_writes == 0,
               "returned, with no exception and no device register accessed")
    for n in range(16):
        if n not in scratch:
            case.check(c.r[n] == before.r[n], f"r{n} kept")
    case.check(c.pr == before.pr and c.gbr == before.gbr and c.vbr == before.vbr and c.mach == before.mach
               and c.macl == before.macl and c.sr & ~1 == before.sr & ~1, "PR, GBR, VBR, MACH and MACL kept, SR but for T")


def cases():
    """Each case: its name, where it enters, its setup and its checks, which take the case, the run,
    and the CPU and the on-chip RAM as the setup left them."""
    out = []

    def reset_check(case, t, before, ram):
        bd, c = t.bd, t.cpu
        setup_state(case, t, 202)
        case.check(t.setup_visits == 1 and t.traps == 9 and len(t.entries) == 8, "nine waits, task 5's setup entered once")
        case.check(t.exit == 0x2718 and bd.peek32(CURRENT) == record(bd, 6) and bd.peek8(record(bd, 6) + 1) == 5,
                   "task 6 current and running at its entry")
        case.check(c.r[15] == bd.peek32(0x1374 + 6 * 4) and c.sr == 0x20 and c.pr == 0xED2 and c.gbr == 0x05FFFF00
                   and c.r[14] == 0 and c.vbr == 0, "task 6 on its stack, with SR 0x20")
        p = record(bd, 5)
        case.check(bd.peek8(p + 1) == 1 and bd.peek8(p + 7) == 0 and bd.peek8(p + 6) == 0
                   and bd.peek32(p + 8) == 0x0F000B98 and bd.peek32(0x0F000B98) == 0x45E2
                   and t.wait is not None and bd.peek32(0x0F000B9C) == t.wait[2] and t.wait[1] == 0x0F000BA0,
                   "task 5 waiting for a message, its resume and SR in its frame")
        case.check(t.io_reads == 4 and t.io_writes == 10, "two words read, five written: task 8's one and task 5's")
        # Both registers the setup reads hold 0 as startup leaves them.
        device(case, t, 0, 0)
    out.append(("reset-through-nine-waits", None, lambda t: t.reset(), reset_check))

    for count in (0, 1, 2, 202):
        def setup(t, count=count):
            t.bd.poke(0x0F000000, b"\xa5" * 0x1000)
            t.seed_pool(count)
            t.stops.add(WAIT)
            t.bd.write(0x0A00001A, 2, 0xA5FF)
            t.bd.write(0x05FFFF86, 2, 0x5A57)

        def check(case, t, before, ram, count=count):
            c = t.cpu
            setup_state(case, t, count)
            device(case, t, 0xA5FF, 0x5A57)
            case.check(t.exit == WAIT and t.traps == 0 and t.wait is not None and t.wait[1] == before.r[15]
                       and c.r[14] == before.r[14] and c.gbr == before.gbr and c.vbr == before.vbr
                       and c.mach == before.mach and c.macl == before.macl,
                       "at the wait with SP, r14, GBR, VBR, MACH and MACL as they were")
            after = t.bd.peek(0x0F000000, 0x1000)
            changed = [i for i in range(0x1000) if after[i] != ram[i]
                       and not (0x314 <= i < 0x344 or 0x348 <= i < 0x34B or 0x354 <= i < 0x354 + min(count, 2))]
            case.check(not changed, f"on-chip RAM changed outside the task's state, the free chain and the links taken: "
                                    f"{[hex(i) for i in changed[:4]]}")
            case.check(t.io_reads == 4 and t.io_writes == 8, "two words read, four written")
        out.append((f"setup-pool-count-{count}", SETUP, setup, check))

    # An entry taken off the free chain, whose head is entry 0x80 where the chain is not empty.
    for count in (0, 1, 2, 202):
        def setup(t, count=count):
            t.bd.poke(0x0F000000, b"\xa5" * 0x1000)
            t.seed_pool(count)
            if count:
                t.bd.poke(POOL, b"\x80")
                t.bd.poke(LINKS + 0x80, b"\x81")

        def check(case, t, before, ram, count=count):
            c = t.cpu
            preserved(case, t, before, {0, 1, 2, 3, 7, 9})
            expected = bytearray(ram)
            if count:
                expected[0x34A] = count - 1
                expected[0x348] = 255 if count == 1 else 0x81
                if count == 1:
                    expected[0x349] = 255
                expected[0x354 + 0x80] = 255
            case.check(t.bd.peek(0x0F000000, 0x1000) == bytes(expected) and c.r[1] == (0x80 if count else 255)
                       and c.r[2] == (count - 1 if count else 0),
                       "the head in r1, or 0xff, the count left in r2, and the chain's bytes alone changed")
            case.check(c.sr & 1 == (1 if count < 2 else 0), "T set where the chain is left empty")
        out.append((f"take-pool-count-{count}", 0x4E98, setup, check))

    # An entry appended to the task's queue: the index 0xffffffff and one whose low byte is 0xff are
    # not appended. Index 0x80 is, to an empty queue, behind the tail of a queue of two, and with
    # the count at 255, which goes to 0.
    appends = (("index-ffffffff", 0xFFFFFFFF, 2), ("index-low-byte-ff", 0x123400FF, 2), ("to-empty-queue", 0x12340080, 0),
               ("behind-tail", 0x12340080, 2), ("count-wraps", 0x12340080, 255))
    for word, index, count in appends:
        def setup(t, index=index, count=count):
            t.bd.poke(0x0F000000, b"\xa5" * 0x1000)
            t.bd.poke(LOCAL, bytes([0x81, 0x82, count]))
            cpu = t.bd.cpu()
            cpu.r[1] = index
            t.bd.set_cpu(cpu)

        def check(case, t, before, ram, index=index, count=count):
            preserved(case, t, before, {0, 7, 8})
            expected = bytearray(ram)
            appended = index & 0xFF != 0xFF
            if appended:
                if count == 0:
                    expected[0x314] = 0x80
                else:
                    expected[0x354 + 0x82] = 0x80
                expected[0x315] = 0x80
                expected[0x316] = (ram[0x316] + 1) & 0xFF
            case.check(t.bd.peek(0x0F000000, 0x1000) == bytes(expected),
                       "the head or the old tail's link, the tail and the count changed, and nothing else")
            case.check(t.bd.peek8(LINKS + 0x80) == 0xA5, "the appended entry's own link not written")
            case.check(t.cpu.sr & 1 == (0 if appended and count else 1), "T clear where the queue held entries before")
        out.append((f"append-{word}", 0x4BAE, setup, check))
    return out


def run_rom(revision, context):
    suite = Suite(f"task5-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, entry, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = "reset" if entry is None else f"0x{entry:04x}"
        t = Task5(image, entry or 0)
        try:
            setup(t)
            before, ram = t.bd.cpu(), t.bd.peek(0x0F000000, 0x1000)
            t.execute()
            check(case, t, before, ram)
            stray = stray_writes(t.bd, t.writes)
            case.check(not stray, f"a device register written outside the allowed ones: {stray[:4]}")
            covered.update(t.bd.coverage(0, 0x10000))
            pins.case(case, exitPc=f"{t.exit:08x}", instructions=t.bd.instructions, traps=t.traps)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        t.bd.close()
    task5_pcs = areas.pcs(TASK5)
    pins.total("distinctPcs", len(covered & task5_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(task5_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
