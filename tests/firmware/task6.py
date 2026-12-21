"""Task 6's setup and the idle task's on CDB104 and CDB105: task 6's state and the first buffers
of the buffer RAM set, the drive link's registers prepared, then task 14's registers and the idle
loop.

- Reset runs on through ten tasks' setups and waits and task 14's setup into the idle loop, for
  four passes of it, the devices answered as in the startup test.
- The other cases enter a routine on a new board from a declared state: task 6's entry with marker
  values in the registers it reads, the routine that sets the first buffers, and task 14's register
  setup.
- From the first task on a run is allowed the code of the tasks' setup, of tasks 8 and 5 and of
  this area, and the memory they write. Its accesses to the device registers and to the first
  buffers are logged, each with the SR its instruction started with.
- TIOR3's bit 3 and TIER3's bits 6 to 3 always read as 1 (Hardware Manual, sections 10.2.10 and
  10.2.12, printed 248 and 251). Bit 7 of each is undefined in the manual and reads 1 in the
  library, unconfirmed. So the setup reads these bits set and writes them back set.
- Pinned: where each case ends, its instructions and the exceptions it enters, and the area's
  instructions the cases reach.
"""
from cdblock import binding, cdb105
from cdblock.host import SIGNATURE, RunError

from . import areas
from .areas import inside
from .checks import IO, SETUP_BESIDE, SETUP_WRITES, stray_writes
from .common import EmulatorError, Suite
from .pins import Pins
from .state import CURRENT, HEADS, RETURN, record
from .tasks import Run

TASK6 = areas.ranges("task6")
CODE = areas.ranges("tasks", "task8", "task5", "task6") + SETUP_BESIDE
# Beside the setup's and task 5's: the first buffers, SCR0, TIOR3 and TIER3, and the interface
# chip's words from 0x0a000004 to 0x0a00000a and its response registers.
WRITES = SETUP_WRITES + [(0x090752A0, 0x090753EC), (0x0A10001A, 0x0A10001C), (0x0A000006, 0x0A00000C),
                         (0x0A00001A, 0x0A00001C), (0x05FFFF86, 0x05FFFF88), (0x09000000, 0x09000204),
                         (0x09000210, 0x09000230), (0x05FFFEC2, 0x05FFFEC3), (0x05FFFF23, 0x05FFFF25),
                         (0x0A000004, 0x0A000006), (0x0A000010, 0x0A000018)]
BUFFERS = (0x09000000, 0x09000230)
# Task 6's state, whose byte 33 holds what startup found of the hardware.
LOCAL = 0x0F00025C
TIOR3, TIER3 = 0x05FFFF23, 0x05FFFF24
ENTRY, WAIT, TASK14, IDLE, DISPATCH = 0x2718, 0x2796, 0x1BE0, cdb105.IDLE, 0x1118


class Task6(Run):
    def __init__(self, image, entry):
        super().__init__(image, entry, CODE, WRITES)
        self.stops.discard(0xA010)
        self.trace = True
        self.idle_visits, self.selected = 0, []
        self.task6_entry = self.entry_ram = self.wait = self.task14_entry = self.idle = None
        self.idle_failures = []
        self.events = {DISPATCH: Task6.at_dispatch, ENTRY: Task6.at_entry, WAIT: Task6.at_wait,
                       TASK14: Task6.at_task14, IDLE: Task6.at_idle}

    def watches(self):
        return IO + [BUFFERS]

    def reset(self, events=None):
        # The tasks selected are noted from reset on, startup's dispatch of task 1 the first.
        super().reset({DISPATCH: lambda bd: self.selected.append(bd.peek8(bd.cpu().r[13]))})

    def at_dispatch(self, cpu):
        if self.from_reset:
            self.selected.append(self.bd.peek8(cpu.r[13]))

    def at_entry(self, cpu):
        self.task6_entry, self.entry_ram = cpu, self.bd.peek(0x0F000000, 0x1000)

    def at_wait(self, cpu):
        self.wait = cpu

    def at_task14(self, cpu):
        self.task14_entry = cpu

    def at_idle(self, cpu):
        bd = self.bd
        if not self.idle_visits:
            self.idle, self.idle_mark = cpu, bd.log_count()
        else:
            if list(cpu.r) != list(self.idle.r):
                self.idle_failures.append("the idle loop keeps the general registers")
            fields = ("sr", "pr", "gbr", "vbr", "mach", "macl")
            if any(getattr(cpu, f) != getattr(self.idle, f) for f in fields) or \
                    [e for e in bd.log(binding.LOG_WRITE, self.idle_mark) if inside(e.address, IO)]:
                self.idle_failures.append("the idle loop keeps the other registers and writes no device register")
        self.idle_visits += 1
        if self.idle_visits == 4:
            self.stops.add(IDLE)

    def accesses(self, devices_only=True):
        """The area's accesses: PC, address, size, value, whether a write, and the SR its instruction
        started with. To the device registers alone, or to the first buffers too."""
        sr = {s.number: s.sr for s in self.steps}
        return [(e.pc, e.address, e.size, e.value, e.kind == binding.LOG_WRITE, sr[e.instruction])
                for e in self.bd.log(start=self.mark)
                if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.pc, TASK6)
                and (inside(e.address, IO) or not devices_only)]


def task6_registers(case, t, word, tior3, tier3, sr):
    """Task 6's accesses to the device registers. word, tior3 and tier3 are the registers' values
    as last written: the two timer registers read with their reserved bits set. 0x0a00001a is read
    and written with interrupts masked."""
    tior3, tier3 = tior3 | 0x88, (tier3 & 7) | 0xF8
    expected = [(0x2778, 0x0A00001A, 2, word, False, sr | 0xF0),
                (0x277E, 0x0A00001A, 2, (word & 0xFFEF) | 0x40, True, sr | 0xF0),
                (0x2788, 0x05FFFEC2, 1, 0x30, True, sr),
                (0x2790, TIOR3, 1, tior3, False, sr), (0x2790, TIOR3, 1, tior3 | 0x50, True, sr),
                (0x2794, TIER3, 1, tier3, False, sr), (0x2794, TIER3, 1, tier3 | 2, True, sr)]
    actual = [x for x in t.accesses() if x[0] >= 0x2000]
    case.check(actual == expected, "task 6's seven register accesses in order, with their values and SR, and no other")


def task14_registers(case, t, iprb, sr):
    """Task 14's accesses: 0x0a000004 cleared, IPRB with 6 set in IRQ6's priority, 1 to 0x0a000008,
    HIRQ, and the response registers set to the signature."""
    expected = [(0x1F00, 0x0A000004, 2, 0, True, sr), (0x1F04, 0x05FFFF86, 2, iprb, False, sr),
                (0x1F0A, 0x05FFFF86, 2, iprb | 0x60, True, sr), (0x1F0E, 0x0A000008, 2, 1, True, sr),
                (0x1F12, 0x0A00001E, 2, 0x0BE1, True, sr)]
    expected += [(0x1F1A + 4 * n, 0x0A000010 + 2 * n, 2, value, True, sr) for n, value in enumerate(SIGNATURE)]
    actual = [x for x in t.accesses() if x[0] < 0x2000]
    case.check(actual == expected, "task 14's nine register accesses in order, with their values and SR, and no other")


def buffers(case, t, before):
    after = t.bd.peek(0x09000000, 0x80000)
    expected = bytearray(before)
    expected[:0x204] = b"\xff" * 0x204
    expected[0x210:0x218] = bytes(8)
    expected[0x218:0x230] = b"\xff" * 0x18
    case.check(after == bytes(expected), "the first buffers set, the bytes between and after them kept")


def local(case, t, status):
    expected = bytes(status if off == 33 else
                     255 if (16 <= off < 32 and off not in (16, 24)) or off in (162, 0xB3) else 0
                     for off in range(0xB8))
    case.check(t.bd.peek(LOCAL, 0xB8) == expected, "task 6's state cleared, its 0xff bytes set, the hardware byte kept")


def cases():
    """Each case: its name, where it enters, its setup and its checks, which take the case, the run,
    and the CPU, the on-chip RAM and the buffer RAM as the setup left them."""
    out = []

    def reset_check(case, t, before, ram, dram):
        bd, c = t.bd, t.cpu
        case.check(t.traps == 10 and t.idle_visits == 4 and t.exit == IDLE, "ten waits, then four passes of the idle loop")
        for failure in t.idle_failures:
            case.check(False, failure)
        case.check(t.selected == [1, 2, 4, 12, 13, 7, 9, 8, 5, 6, 14], f"the tasks in the order selected: {t.selected}")
        e = t.task6_entry
        case.check(e is not None and e.r[15] == 0x0F000A90 and e.pr == 0xED2 and e.sr == 0x20 and e.gbr == 0x05FFFF00
                   and e.r[14] == 0 and e.vbr == 0, "task 6 entered on its stack, with SR 0x20")
        if t.entry_ram is not None:
            local(case, t, t.entry_ram[0x27D])
        w = t.wait
        case.check(w is not None and w.r[15] == 0x0F000A90 and w.pr == 0xED2 and w.sr == 0x21 and w.gbr == 0x05FFFF00,
                   "task 6 at its wait with SR 0x21")
        p = record(bd, 6)
        case.check(bd.peek8(p + 1) == 1 and bd.peek8(p + 7) == 0 and bd.peek32(p + 8) == 0x0F000A88
                   and bd.peek32(0x0F000A88) == 0x2798 and bd.peek32(0x0F000A8C) == 0x21,
                   "task 6 waiting for a message, its resume and SR in its frame")
        case.check(bd.peek32(CURRENT) == record(bd, 14) and bd.peek8(record(bd, 14) + 1) == 5 and c.r[15] == 0x0F001000
                   and c.pr == IDLE and c.sr == 0x20 and c.gbr == 0x05FFFF00 and c.r[14] == 0 and c.vbr == 0,
                   "task 14 current and running in the idle loop")
        case.check(not any(bd.peek(HEADS, 48)), "the ready chains empty")
        case.check(t.entry_ram is not None and bd.peek(0x0F000314, 0x41E - 0x314) == t.entry_ram[0x314:0x41E],
                   "task 5's queue and the free chain as they were at task 6's entry")
        case.check(bd.peek(0x09000000, 0x230) == b"\xff" * 0x204 + bytes(0x14) + b"\xff" * 0x18, "the first buffers set")
        case.check(not {0xF72, 0x1F40, 0x2798} & set(bd.coverage(0, 0x10000)),
                   "no message posted, no command taken, task 6 not resumed")
        # Startup leaves 0x08 in TIOR3 and TIER3's interrupts off, and task 5's setup 8 in IPRB.
        task6_registers(case, t, 0, 0x08, 0, 0x21)
        task14_registers(case, t, 8, 0x20)
    out.append(("reset-through-ten-waits-and-idle", None, lambda t: t.reset(), reset_check))

    # Task 6's setup with the registers it reads holding marker values or all ones, and the hardware
    # byte with bit 7 alone or all ones.
    for ones in (False, True):
        for status in (0x80, 0xFF):
            def setup(t, ones=ones, status=status):
                bd = t.bd
                bd.poke(0x0F000000, b"\xa5" * 0x1000)
                bd.poke(0x09000000, b"\x5a" * 0x80000)
                t.stops.add(WAIT)
                cpu = bd.cpu()
                cpu.sr = 0x302 if ones else 0x20
                bd.set_cpu(cpu)
                bd.poke(LOCAL + 33, bytes([status]))
                bd.write(0x0A00001A, 2, 0xFFFF if ones else 0x8010)
                bd.write(TIOR3, 1, 0xFF if ones else 0xA5)
                bd.write(TIER3, 1, 0xFF if ones else 0x80)

            def check(case, t, before, ram, dram, ones=ones, status=status):
                bd, c = t.bd, t.cpu
                local(case, t, status)
                buffers(case, t, dram)
                after = bd.peek(0x0F000000, 0x1000)
                expected = bytearray(ram)
                expected[0x25C:0x314] = after[0x25C:0x314]
                stack = before.r[15] - 4 - 0x0F000000
                expected[stack:stack + 4] = before.pr.to_bytes(4, "big")
                case.check(after == bytes(expected), "on-chip RAM changed in the task's state and one saved PR alone")
                for n in range(6, 16):
                    case.check(c.r[n] == before.r[n], f"r{n} kept")
                case.check(c.pr == before.pr and c.sr == before.sr | 1 and c.gbr == 0x05FFFF00 and c.vbr == before.vbr
                           and c.mach == before.mach and c.macl == before.macl and t.traps == 0,
                           "PR, VBR, MACH and MACL kept, GBR set, T set and no exception")
                task6_registers(case, t, 0xFFFF if ones else 0x8010, 0xFF if ones else 0xA5,
                                0xFF if ones else 0x80, before.sr | 1)
            out.append((f"setup-registers-{'ones' if ones else 'marked'}-hardware-byte-{status:02x}", ENTRY, setup, check))

    for flags in (0x35, 0xFF):
        def setup(t, flags=flags):
            t.bd.poke(0x0F000000, b"\xa5" * 0x1000)
            cpu = t.bd.cpu()
            cpu.gbr = LOCAL
            t.bd.set_cpu(cpu)
            t.bd.poke(LOCAL + 3, bytes([flags]))

        def check(case, t, before, ram, dram):
            bd, c = t.bd, t.cpu
            expected = bytearray(ram)
            expected[0x25F] &= 0x7F
            expected[0x2E0:0x2EC] = bytes(12)
            case.check(bd.peek(0x0F000000, 0x1000) == bytes(expected),
                       "bit 7 of the state's byte 3 and twelve bytes of the state cleared, nothing else on chip")
            ext = bytearray(dram)
            ext[:0x204] = b"\xff" * 0x204
            ext[0x210:0x218] = bytes(8)
            case.check(bd.peek(0x09000000, 0x80000) == bytes(ext), "the first two buffers set, 0x204 to 0x20f kept")
            first_word = [x for x in t.accesses(False) if x[4] and x[1] == 0x09000210]
            case.check(len(first_word) == 2, "the word at 0x09000210 cleared twice")
            for n in range(3, 16):
                case.check(c.r[n] == before.r[n], f"r{n} kept")
            case.check(c.pr == before.pr and c.gbr == before.gbr and c.vbr == before.vbr and c.mach == before.mach
                       and c.macl == before.macl and c.sr == before.sr | 1 and not t.accesses() and t.traps == 0
                       and t.exit == RETURN, "returned with T set, no device register accessed and no exception")
        out.append((f"buffer-reset-flags-{flags:02x}", 0x2A38, setup, check))

    for iprb in (0x8008, 0xFFFF):
        def setup(t, iprb=iprb):
            t.bd.write(0x05FFFF86, 2, iprb)

        def check(case, t, before, ram, dram, iprb=iprb):
            bd, c = t.bd, t.cpu
            task14_registers(case, t, iprb, before.sr)
            case.check(bd.peek(0x0F000000, 0x1000) == ram and bd.peek(0x09000000, 0x80000) == dram,
                       "the on-chip RAM and the buffer RAM not written")
            for n in range(6, 16):
                case.check(c.r[n] == before.r[n], f"r{n} kept")
            case.check(c.pr == before.pr and c.sr == before.sr and c.gbr == before.gbr and c.vbr == before.vbr
                       and c.mach == before.mach and c.macl == before.macl and t.traps == 0 and t.exit == RETURN,
                       "returned with the other registers kept and no exception")
        out.append((f"task14-registers-iprb-{iprb:04x}", 0x1EFC, setup, check))
    return out


def run_rom(revision, context):
    suite = Suite(f"task6-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, entry, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = "reset" if entry is None else f"0x{entry:04x}"
        t = Task6(image, entry or 0)
        try:
            setup(t)
            before, ram, dram = t.bd.cpu(), t.bd.peek(0x0F000000, 0x1000), t.bd.peek(0x09000000, 0x80000)
            t.execute()
            check(case, t, before, ram, dram)
            stray = stray_writes(t.bd, t.writes)
            case.check(not stray, f"a device register written outside the allowed ones: {stray[:4]}")
            covered.update(t.bd.coverage(0, 0x10000))
            pins.case(case, exitPc=f"{t.exit:08x}", instructions=t.bd.instructions, traps=t.traps)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        t.bd.close()
    task6_pcs = areas.pcs(TASK6)
    pins.total("distinctPcs", len(covered & task6_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(task6_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
