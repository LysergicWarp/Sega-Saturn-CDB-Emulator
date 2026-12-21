"""The disc header's parser on CDB104 and CDB105: the system ID checked, the maker ID's start, the
product number and the disc extension's fields kept, task 6 told, and the ID compared with the one
saved before.

- Every case enters the parser at 0x86ee from a declared state: a sector slot holding a header
  that starts with SEGA SEGASATURN, the parser's state in the on-chip RAM, the lock free and task
  6's record taking messages of any class.
- A run is allowed the parser's code, the lock services' paths for a free lock and the message
  post, and writes of the fields the parser keeps, the lock's bytes and task 6's message slot. The
  post stores the message and returns, since task 6 does not wait for one.
- Two routines the parser calls outside its code are declared: at their entries the test notes the
  arguments and returns to the caller.
- A run ends where the parser leaves its code. Its delay loop is counted from the instructions it
  takes, three a pass.
- The cases: a header recognized, with the saved ID matching, differing or passed over. The gate
  and bypass bytes. A sector mode, a system ID or a retry count that ends the parse another way.
  The record count the parser passes on. Ten cases go on from the parse into the disc extension's
  preparation, entered at 0x19ec with the fields the parse kept.
- Pinned: where each case ends, its instructions, the exceptions it enters and the delay loop's
  passes, the ends reached and the parser's instructions the cases reach.
"""
from cdblock import binding
from cdblock.host import RunError

from . import areas
from .checks import IO, allow, stray_writes, watch
from .common import EmulatorError, Suite, board
from .pins import Pins
from .state import RETURN, fill, poke32, record, set_registers

HEADER = areas.ranges("header")
# The disc extension's preparation and the cleanup it calls.
PREPARATION = [(0x19EC, 0x1A36), (0x1AD6, 0x1B06)]
# The lock services' paths for a free lock taken and for a lock released with no task waiting, and
# the message post with its store.
LOCK_PATHS = [(0x1250, 0x1270), (0x12C2, 0x12CA), (0x12D2, 0x12F2)]
POST = [(0x0F72, 0x0FB8), (0x11BE, 0x121E)]
# The sector slot the parser is given, slot 2, and the sector's data in it.
SLOT = 0x09000230 + 2 * 0x930
DATA = SLOT + 16
ENDS = (0x86D2, 0x77C0, 0x8874, 0x8BD0, 0x8D00)
# The two routines declared, each with the return addresses of its calls.
ROUTINES = {0x51BE: (0x8746, 0x87FA), 0x54F0: (0x87D2,)}
# The parser's TRAPAs: the lock taken and released, twice, and the message to task 6.
TRAPS = {0x8732: 0x2A, 0x87C4: 0x2A, 0x875E: 0x27, 0x87FC: 0x27, 0x87BE: 0x21}
DELAY, DELAY_END = 0x8836, 0x883C
LOCK = 0x0F000168
# Task 6's slot for messages of class 7.
MESSAGE_SLOT = 0x0F0000E0
# The stack, the disc extension's fields, the saved ID and the product's copies, the parser's state
# byte, its flag and its retry count in the buffer RAM, the lock's bytes and the message slot.
WRITES = [(0x0F000FF4, 0x0F001000), (0x0F00020C, 0x0F000214), (0x0F000774, 0x0F000786), (0x0F000787, 0x0F000788),
          (0x0907ADCB, 0x0907ADCC), (0x0907ADCE, 0x0907ADCF), (LOCK + 2, LOCK + 4), (MESSAGE_SLOT, MESSAGE_SLOT + 4)]
# The disc extension's buffer, the loaders' state and the extension's flag.
PREPARATION_WRITES = [(0x09075800, 0x09077C00), (0x0F000208, 0x0F00021C), (0x0F0002FF, 0x0F000300)]


class Run:
    """A case's board at the parser, from the declared state: the on-chip RAM and the buffer RAM
    filled with 0xa5, r0..r14 0x11110000 + n with the slot's index in r1, PR the return address, SP
    at the top of the on-chip RAM, SR 0x3f1, the header in the slot and the parser's state."""

    def __init__(self, image):
        self.bd = bd = board(image)
        fill(bd)
        cpu = bd.cpu()
        for n in range(15):
            cpu.r[n] = 0x11110000 + n
        cpu.r[1], cpu.r[15], cpu.pr, cpu.pc, cpu.sr, cpu.vbr, cpu.delay = 2, 0x0F001000, RETURN, 0x86EE, 0x3F1, 0, 0
        cpu.gbr = cpu.mach = cpu.macl = 0
        bd.set_cpu(cpu)
        bd.poke(SLOT + 15, b"\x01")
        bd.poke(DATA, b"SEGA SEGASATURN " + bytes((0x40 + i) & 0xFF for i in range(16, 256)))
        poke32(bd, DATA + 0xF8, 0x1234)
        poke32(bd, DATA + 0xFC, 80)
        for address, value in ((0x0F000772, 1), (0x0F00078B, 3), (0x0F000608, 3), (0x0907ADCE, 3), (0x0F0002F9, 0),
                               (0x0F0002F8, 0)):
            bd.poke(address, bytes([value]))
        poke32(bd, 0x0F0002F0, bd.peek32(DATA + 0x10))
        poke32(bd, 0x0F0002F4, bd.peek32(DATA + 0x14))
        bd.poke(LOCK + 2, b"\x00\x00")
        poke32(bd, LOCK + 12, 0)
        bd.poke(record(bd, 6) + 3, b"\x00")
        # What a declared routine does beside returning, where a case gives it something.
        self.routine = None
        self.exit, self.delay_passes, self.told_after_fields = 0, 0, False
        self.calls, self.order = [], []

    def parse(self, case):
        bd = self.bd
        allow(bd, HEADER + LOCK_PATHS + POST, WRITES)
        watch(bd, IO)
        bd.add_stop(*ENDS, *ROUTINES, *TRAPS, DELAY)
        from_stop, delay_start = False, None
        while True:
            left = 100_000_000 - bd.instructions
            if left <= 0:
                raise RunError("budget of 100000000 instructions spent")
            reason, pc = bd.run(left, from_stop)
            if reason != binding.EXIT_STOP:
                raise RunError(f"exit {reason} at 0x{pc:08x}: {bd.error()}")
            from_stop = True
            cpu = bd.cpu()
            if pc in ENDS:
                self.exit = pc
                break
            if pc in ROUTINES:
                if cpu.pr not in ROUTINES[pc]:
                    raise RunError(f"0x{pc:04x} called from 0x{cpu.pr:08x}")
                self.calls.append((pc, cpu.r[1], cpu.r[2], cpu.r[3]))
                self.order.append(pc)
                if self.routine:
                    self.routine(self, pc)
                # The return to the caller: the routine's instructions do not run.
                cpu.pc = cpu.pr
                bd.set_cpu(cpu)
                from_stop = False
            elif pc in TRAPS:
                number = TRAPS[pc]
                if cpu.r[11] != (0x06070001 if number == 0x21 else 0x0B070000):
                    raise RunError(f"the TRAPA at 0x{pc:04x} with r11 {cpu.r[11]:08x}")
                if number == 0x21:
                    self.told_after_fields = (bd.peek32(0x0F00020C) == bd.peek32(DATA + 0xF8)
                                              and bd.peek32(0x0F000210) == bd.peek32(DATA + 0xFC))
                self.order.append(number)
            elif pc == DELAY:
                bd.remove_stop(DELAY)
                bd.add_stop(DELAY_END)
                delay_start = bd.instructions
            elif pc == DELAY_END:
                spent = bd.instructions - delay_start
                if spent % 3:
                    raise RunError(f"the delay loop took {spent} instructions, not three a pass")
                self.delay_passes += spent // 3
                bd.remove_stop(DELAY_END)
                bd.add_stop(DELAY)
        self.exceptions = [(e.pc, e.value) for e in bd.log(binding.LOG_EXCEPTION)]
        case.check(all(TRAPS.get(pc) == vector for pc, vector in self.exceptions), "no exception but the parser's TRAPAs")
        self.cpu = bd.cpu()

    def prepare(self):
        """The disc extension's preparation, entered with the fields the parse kept. What the
        firmware runs between the two is left out."""
        bd = self.bd
        allow(bd, PREPARATION, WRITES + PREPARATION_WRITES)
        bd.clear_stops()
        set_registers(bd, pc=0x19EC, pr=RETURN)
        bd.add_stop(RETURN)
        reason, pc = bd.run(100_000_000)
        if reason != binding.EXIT_STOP:
            raise RunError(f"exit {reason} at 0x{pc:08x}: {bd.error()}")
        self.cpu = bd.cpu()


def kept_fields(case, h):
    bd = h.bd
    case.check(bd.peek(0x0F000774, 8) == bd.peek(DATA + 0x10, 8), "the maker ID's first 8 bytes kept")
    case.check(bd.peek(0x0F00077C, 10) == bd.peek(DATA + 0x20, 10), "the product number kept")
    case.check(bd.peek32(0x0F00020C) == bd.peek32(DATA + 0xF8) and bd.peek32(0x0F000210) == bd.peek32(DATA + 0xFC),
               "the disc extension's address and length kept")
    case.check(bd.peek8(0x0907ADCB) == 4 and h.told_after_fields, "the flag set, task 6 told after the fields are kept")


def untouched_fields(case, h):
    bd = h.bd
    case.check(bd.peek(0x0F000774, 18) == b"\xa5" * 18, "the maker ID's bytes and the product number not written")
    case.check(bd.peek32(0x0F00020C) == 0xA5A5A5A5 and bd.peek32(0x0F000210) == 0xA5A5A5A5,
               "the disc extension's fields not written")
    case.check(bd.peek8(0x0907ADCB) == 0xA5 and not h.told_after_fields, "the flag not set, task 6 not told")


def rejected_calls(case, h):
    case.check(h.order == [0x2A, 0x51BE, 0x27], f"0x51be called between the lock's TRAPAs: {h.order}")
    case.check(len(h.calls) == 1 and h.calls[0][1:] == (1, 3, 1), "0x51be's arguments")


def goes_on(case, h):
    kept_fields(case, h)
    case.check(h.exit == 0x8874 and h.bd.peek8(0x0F000787) == 0xA5,
               "the parse goes on at 0x8874, the state byte not written")


def cases():
    """Each case: its name, its setup and its checks."""
    out = []

    def recognized(case, h):
        goes_on(case, h)
        case.check(h.order == [0x21, 0x2A, 0x54F0, 0x27], f"task 6 told, then 0x54f0 between the lock's TRAPAs: {h.order}")
        case.check(len(h.calls) == 1 and h.calls[0][1] == 0x80, "0x54f0's argument")
    out.append(("recognized-header-gate-zero", lambda h: None, recognized))

    for bypass in (False, True):
        def setup(h, bypass=bypass):
            h.bd.poke(0x0F0002F8, bytes([1 if bypass else 0, 1]))
            if bypass:
                poke32(h.bd, 0x0F0002F0, 0)

        def check(case, h):
            kept_fields(case, h)
            case.check(h.exit == 0x8D00 and h.bd.peek8(0x0F000787) == 4, "the parse ends at 0x8d00 with state 4")
            case.check(h.delay_passes == 14_000_000 and h.cpu.r[0] == 0, "the delay loop run to its end")
        out.append(("state-bypasses-id" if bypass else "matching-saved-id", setup, check))

    for word in (0, 4):
        def setup(h, word=word):
            h.bd.poke(0x0F0002F9, b"\x01")
            poke32(h.bd, 0x0F0002F0 + word, 0)
        out.append((f"saved-id-mismatch-{word}", setup, goes_on))

    for gate in (2, 0x80, 0xFF):
        out.append((f"gate-byte-{gate}", lambda h, gate=gate: h.bd.poke(0x0F0002F9, bytes([gate])), goes_on))

    for bypass in (0, 2, 0x80, 0xFF):
        def setup(h, bypass=bypass):
            h.bd.poke(0x0F0002F8, bytes([bypass, 1]))
            poke32(h.bd, 0x0F0002F0, 0)
        out.append((f"bypass-byte-{bypass}", setup, goes_on))

    for mode in (0, 2, 0xFF):
        def check(case, h):
            untouched_fields(case, h)
            rejected_calls(case, h)
            case.check(h.exit == 0x8BD0 and h.cpu.r[0] == 2 and h.bd.peek8(0x0907ADCE) == 1,
                       "the parse ends at 0x8bd0 with 2 in r0, the retry count at 1")
        out.append((f"mode-rejection-{mode}", lambda h, mode=mode: h.bd.poke(SLOT + 15, bytes([mode])), check))

    for word in (0, 4, 8, 12):
        def setup(h, word=word):
            poke32(h.bd, DATA + word, 0)
            h.bd.poke(0x0907ADCE, b"\x01")

        def check(case, h):
            untouched_fields(case, h)
            rejected_calls(case, h)
            case.check(h.exit == 0x8BD0 and h.bd.peek8(0x0907ADCE) == 1, "the parse ends at 0x8bd0, the retry count kept")
        out.append((f"identifier-mismatch-{word}", setup, check))

    for retry in (2, 0, 0x80, 0xFF):
        for same in (False, True):
            def setup(h, retry=retry, same=same):
                poke32(h.bd, DATA, 0)
                h.bd.poke(0x0907ADCE, bytes([retry]))
                h.bd.poke(0x0F000608, bytes([3 if same else 4]))

            def check(case, h, retry=retry, same=same):
                untouched_fields(case, h)
                rejected_calls(case, h)
                case.check(h.exit == (0x77C0 if same else 0x86D2) and h.bd.peek8(0x0907ADCE) == (retry - 1) & 0xFF,
                           "the retry count one less, as a byte, and the end by the record counts")
            out.append((f"retry-{retry}-{'same' if same else 'different'}", setup, check))

    for cursor, end in ((3, 5), (5, 3)):
        def setup(h, cursor=cursor, end=end):
            h.bd.poke(0x0F00078B, bytes([cursor]))
            h.bd.poke(0x0F000608, bytes([end]))

        def check(case, h, cursor=cursor, end=end):
            goes_on(case, h)
            case.check(h.order == [0x21, 0x2A, 0x54F0, 0x51BE, 0x27], f"0x54f0, then 0x51be: {h.order}")
            case.check(len(h.calls) > 1 and h.calls[1][1:] == (1, cursor, (end - cursor) & 0xFFFFFFFF),
                       "0x51be given the cursor and the count of records from it")
        out.append((f"record-count-{cursor}-{end}", setup, check))

    def cursor_changed(h):
        def routine(d, pc):
            if pc == 0x54F0:
                d.bd.poke(0x0F00078B, b"\x01")
        h.routine = routine

    def cursor_changed_check(case, h):
        goes_on(case, h)
        case.check(len(h.calls) == 2 and h.calls[1][2:] == (1, 2), "the cursor read again after 0x54f0")
    out.append(("cursor-changed-by-routine", cursor_changed, cursor_changed_check))

    out.append(("slot-index-low16", lambda h: set_registers(h.bd, r1=0xFFFF0002), goes_on))

    for address, length, limit, count in ((1, 0, 2, 0), (0, 16, 2, 0), (3, 16, 2, 0), (2, 16, 2, 1), (1, 1, 2, 1),
                                          (1, 15, 2, 1), (1, 17, 2, 1), (1, 2048, 2, 1), (1, 2049, 2, 2),
                                          (1, 0x80000, 2, 256)):
        def setup(h, address=address, length=length, limit=limit):
            poke32(h.bd, DATA + 0xF8, address)
            poke32(h.bd, DATA + 0xFC, length)
            poke32(h.bd, 0x090001FC, limit)

        def check(case, h, address=address, length=length, count=count):
            goes_on(case, h)
            h.prepare()
            bd, cpu = h.bd, h.cpu
            case.check(cpu.r[0] == count and cpu.vbr == 0 and bd.peek8(0x0F0002FF) == 0,
                       "the sectors to collect in r0, VBR and the extension's flag clear")
            case.check(bd.peek32(0x0F00020C) == address and bd.peek32(0x0F000210) == length,
                       "the address and the length as the parse kept them")
            if count:
                case.check(bd.peek8(0x0F000208) == count & 0xFF and bd.peek32(0x0F000214) == 0x09075848
                           and bd.peek32(0x0F000218) == length, "the collection's count, pointer and bytes left")
            end = 0x09075848 if count else 0x09077C00
            case.check(not any(bd.peek(0x09075800, end - 0x09075800)), "the disc extension's buffer cleared")
            case.check(bd.peek8(end) == 0xA5, "nothing cleared past it")
        out.append((f"parse-then-preparation-{address}-{length}", setup, check))
    return out


def run_rom(revision, context):
    suite = Suite(f"header-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered, ends = set(), set()
    for name, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = "0x86ee, then 0x19ec" if name.startswith("parse-then-preparation") else "0x86ee"
        h = Run(image)
        try:
            setup(h)
            h.parse(case)
            c = h.cpu
            case.check(c.r[15] == 0x0F001000 and c.pr == RETURN, "SP and PR as they were")
            case.check(c.vbr == 0 and c.sr & ~1 == 0x3F0, "VBR and SR as they were, but for T")
            for n in (7, 8, 9, 14):
                case.check(c.r[n] == 0x11110000 + n, f"r{n} kept")
            told = 0x21 in h.order
            case.check(len(h.exceptions) == 2 + told and c.r[10] == 0xB07 and c.r[12] == LOCK and c.r[13] == 0
                       and h.bd.peek8(LOCK + 2) == 0 and h.bd.peek8(LOCK + 3) == 0,
                       "the lock taken and released once, free at the end")
            if told:
                case.check(h.bd.peek32(MESSAGE_SLOT) == 0x06070001, "the message in task 6's slot")
            check(case, h)
            case.check(h.cpu.r[15] == 0x0F001000 and h.cpu.pr == RETURN, "SP and PR as they were at the end")
            stray = stray_writes(h.bd, WRITES + PREPARATION_WRITES)
            case.check(not stray, f"a device register written: {stray[:4]}")
            covered.update(h.bd.coverage(0, 0x10000))
            ends.add(h.exit)
            pins.case(case, exitPc=f"{h.exit:08x}", instructions=h.bd.instructions, traps=len(h.exceptions),
                      delayPasses=h.delay_passes)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        h.bd.close()
    header_pcs = areas.pcs(HEADER)
    pins.total("distinctPcs", len(covered & header_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(header_pcs - covered)])
    pins.total("exitPcs", [f"{p:08x}" for p in sorted(ends)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
