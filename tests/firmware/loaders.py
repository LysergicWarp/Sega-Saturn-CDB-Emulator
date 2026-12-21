"""The extension loaders on CDB104 and CDB105: the disc extension's preparation, collection and
installation, and the expansion extension's load from the card's ROM.

- Every case enters a loader routine from a declared state: the on-chip RAM and the buffer RAM
  filled, the registers clear, and the loader's fields as the case names them. The card's ROM
  holds the expansion extension's length.
- A run is allowed the loaders' code and the payload decoder's, and writes of the loaders' state,
  the disc extension's buffer and the expansion area. The collection takes and releases a lock, so
  its cases are allowed those two paths of the lock services and the lock's bytes.
- Where a case declares the decoder's outcome, the decoder's code does not run: at its entry the
  test writes what the decoder would leave and returns to the caller. An extension's entry and the
  disc extension's callback are addresses in the buffer RAM where the test returns to the caller
  too, so no extension code runs.
- The cases: the preparation over lengths, start addresses and the limit, and the reset. The
  collection of a sector in both sector modes, with more to come and as the last. The installation
  for each decoder result and flag byte, and with the decoder run on a payload it rejects. The
  expansion extension's length gate, where the decoder runs on the card ROM's zero bytes for each
  length the gate lets through, and the callback's decision from the two extensions' bytes.
- Pinned: where each case ends, its instructions and the exceptions it enters, and the loaders'
  instructions the cases reach.
"""
from cdblock import binding
from cdblock.host import RunError

from . import areas
from .checks import IO, allow, stray_writes, watch
from .common import EmulatorError, Suite, board
from .pins import Pins
from .state import RETURN, fill, poke32, set_registers
from .trace import sr_loads, traced

# The payload decoder's entry, and the two addresses in the buffer RAM a case gives as the disc
# extension's callback and as an extension's entry.
DECODER, CALLBACK, ENTRY = 0x9904, 0x09070100, 0x09070200
LOADERS = areas.ranges("loaders")
DECODE = areas.ranges("decoder")
# The lock services' paths for a free lock taken and for a lock released with no task waiting.
LOCK_PATHS = [(0x1250, 0x1270), (0x12C2, 0x12CA), (0x12D2, 0x12F2)]
# The collection's two TRAPAs and their vectors.
TRAPS = {0x1A3C: 0x2A, 0x1A7E: 0x27}
LOCK = 0x0F000168
# The card ROM's size: the length and the longest payload the loader takes.
EXPANSION = 0x5004
# The stack, the decoder's workspace, the disc extension's buffer, the expansion area, the
# loaders' state and their flags.
WRITES = [(0x0F000FE0, 0x0F001000), (0x0F00078C, 0x0F0007AC), (0x09075800, 0x09077C00), (0x0907B000, 0x09080000),
          (0x0F000208, 0x0F00021C), (0x0F0002FD, 0x0F000300), (0x0F0007AC, 0x0F0007AE)]


class Run:
    """A case's board at a loader routine, from the declared state: the on-chip RAM and the buffer
    RAM filled with 0xa5, the registers clear but for the PC, PR the return address, SP at the top
    of the on-chip RAM, SR 0x3f1, a VBR the firmware does not use, and the card's ROM starting with
    the expansion extension's length where the case gives one."""

    def __init__(self, image, entry, expansion=None):
        card = bytearray(EXPANSION)
        if expansion is not None:
            card[:4] = expansion.to_bytes(4, "big")
        self.bd = bd = board(image, card_rom=bytes(card))
        fill(bd)
        cpu = bd.cpu()
        for n in range(16):
            cpu.r[n] = 0
        cpu.pc, cpu.pr, cpu.r[15], cpu.sr, cpu.vbr, cpu.delay = entry, RETURN, 0x0F001000, 0x3F1, 0x09070400, 0
        cpu.gbr = cpu.mach = cpu.macl = 0
        bd.set_cpu(cpu)
        # What a case declares: the decoder's outcome, whether the run ends at the decoder's entry,
        # whether the callback changes r1, and whether the lock services run.
        self.decoder = None
        self.ends_at_decoder = self.callback_changes_r1 = self.locks = self.trace = False
        self.exit = 0
        self.calls, self.trapas, self.exceptions, self.decoder_calls, self.decoded = [], [], [], 0, None
        self.sr_loads = None

    def with_locks(self):
        """The ROM's vector table and the lock free, for the collection's TRAPAs."""
        set_registers(self.bd, vbr=0)
        self.bd.poke(LOCK + 2, b"\x00\x00")
        poke32(self.bd, LOCK + 12, 0)
        self.locks = True

    def execute(self, case):
        bd = self.bd
        self.writes = WRITES + ([(LOCK + 2, LOCK + 4)] if self.locks else [])
        allow(bd, LOADERS + DECODE + (LOCK_PATHS if self.locks else []), self.writes)
        watch(bd, IO)
        bd.add_stop(RETURN, DECODER, CALLBACK, ENTRY, *TRAPS)
        if self.trace:
            _, steps = traced(bd, self._run)
            self.sr_loads = sr_loads(steps)
        else:
            self._run()
        case.check((self.exit == DECODER) == self.ends_at_decoder, "the run ends where the case declares")
        self.cpu = bd.cpu()
        if self.exit == RETURN:
            case.check(self.cpu.r[15] == 0x0F001000 and self.cpu.pr == RETURN, "SP and PR back as they were")
        self.exceptions = [(e.pc, e.value) for e in bd.log(binding.LOG_EXCEPTION)]
        case.check(all(TRAPS.get(pc) == vector for pc, vector in self.exceptions),
                   "no exception but the collection's two TRAPAs")

    def _run(self):
        bd, from_stop = self.bd, False
        while True:
            left = 20_000_000 - bd.instructions
            if left <= 0:
                raise RunError("budget of 20000000 instructions spent")
            reason, pc = bd.run(left, from_stop)
            if reason != binding.EXIT_STOP:
                raise RunError(f"exit {reason} at 0x{pc:08x}: {bd.error()}")
            from_stop = True
            cpu = bd.cpu()
            if pc == RETURN:
                self.exit = pc
                return
            if pc in TRAPS:
                if cpu.r[11] != 0x0B070000 or cpu.vbr != 0:
                    raise RunError(f"the TRAPA at 0x{pc:04x} with r11 {cpu.r[11]:08x} and VBR {cpu.vbr:08x}")
                self.trapas.append(TRAPS[pc])
            elif pc == DECODER:
                self.decoder_calls += 1
                self.decoded = (cpu.r[1], cpu.r[2], cpu.r[3])
                if self.ends_at_decoder:
                    self.exit = pc
                    return
                if self.decoder:
                    # The declared outcome, then the return to the caller.
                    self.decoder(self, cpu)
                    cpu.pc = cpu.pr
                    bd.set_cpu(cpu)
                    from_stop = False
            elif pc in (CALLBACK, ENTRY):
                # The return to the caller, with a value in r0 the loader does not use.
                self.calls.append(pc)
                if pc == CALLBACK and self.callback_changes_r1:
                    cpu.r[1] = 0x09070300
                cpu.r[0], cpu.pc = 0x12345678, cpu.pr
                bd.set_cpu(cpu)
                from_stop = False


def zeroed(case, bd, first, end):
    case.check(not any(bd.peek(first, end - first)), f"0x{first:08x} to 0x{end:08x} cleared")


def cases():
    """Each case: its name, where it enters, the expansion extension's length, its setup and its
    checks."""
    out = []
    for length, address, limit, expected in ((0, 1, 2, 0), (16, 0, 2, 0), (16, 3, 2, 0), (16, 2, 2, 1), (2048, 1, 2, 1),
                                             (2049, 1, 2, 2), (0x80000, 1, 2, 256), (16, 2, 0xFF000002, 1)):
        def setup(c, length=length, address=address, limit=limit):
            poke32(c.bd, 0x0F00020C, address)
            poke32(c.bd, 0x0F000210, length)
            poke32(c.bd, 0x090001FC, limit)

        def check(case, c, length=length, expected=expected):
            bd = c.bd
            case.equal(c.cpu.r[0], expected, "the sectors to collect, in r0")
            case.check(c.cpu.vbr == 0 and bd.peek8(0x0F0002FF) == 0, "VBR and the disc extension's flag cleared")
            zeroed(case, bd, 0x09075800, 0x09075848 if expected else 0x09077C00)
            if expected:
                case.check(bd.peek8(0x0F000208) == expected & 0xFF, "the sector count's low byte stored")
                case.check(bd.peek32(0x0F000214) == 0x09075848 and bd.peek32(0x0F000218) == length,
                           "the collection's pointer and its bytes left")
        out.append((f"disc-prepare-{length}-{address:08x}-{limit:08x}", 0x19EC, None, setup, check))

    def reset_check(case, c):
        zeroed(case, c.bd, 0x0F000208, 0x0F00021C)
        zeroed(case, c.bd, 0x09075800, 0x09077C00)
    out.append(("disc-reset", 0x19D4, None, lambda c: None, reset_check))

    # The collection of one sector, between the lock's TRAPAs. A last sector's run ends at the
    # decoder's entry.
    for remaining, mode in ((4096, 1), (4096, 2), (17, 1), (0, 1)):
        count = min(remaining, 2048)
        copied = max(4, (count + 3) & ~3)

        def setup(c, remaining=remaining, mode=mode, copied=copied):
            bd = c.bd
            set_registers(bd, r0=2)
            c.ends_at_decoder = remaining <= 2048
            c.with_locks()
            poke32(bd, 0x09000230 + 2 * 0x930 + 12, mode)
            source = 0x09000230 + 2 * 0x930 + (16 if mode == 1 else 24)
            bd.poke(source, bytes(i & 0xFF for i in range(copied)))
            poke32(bd, 0x0F000214, 0x09075848)
            poke32(bd, 0x0F000218, remaining)
            poke32(bd, 0x0F000210, remaining)

        def check(case, c, remaining=remaining, count=count, copied=copied):
            bd = c.bd
            case.check(c.trapas == [0x2A, 0x27], f"the lock taken, then released: {c.trapas}")
            case.check(bd.peek32(0x0F000214) == 0x09075848 + count and bd.peek32(0x0F000218) == remaining - count,
                       "the pointer and the bytes left moved on by the sector's share")
            case.check(bd.peek(0x09075848, copied) == bytes(i & 0xFF for i in range(copied)),
                       "the sector's data copied, whole longwords")
            case.check(bd.peek8(0x09075848 + copied) == 0xA5, "nothing copied past them")
            case.check(len(c.exceptions) == 2 and bd.peek8(LOCK + 2) == 0 and bd.peek8(LOCK + 3) == 0
                       and c.cpu.r[10] == 0xB07 and c.cpu.r[12] == LOCK and c.cpu.r[13] == 0,
                       "the lock free again, r10, r12 and r13 as its release leaves them")
        out.append((f"disc-copy-{remaining}-mode-{mode}", 0x1A38, None, setup, check))

    # The installation against the decoder's result and what it leaves: the vector table's address,
    # the extension's entry and its flag byte.
    for result, flag, entry in ((0xFFFFFFFF, 1, 0), (0, 0, 0), (0, 1, 0), (0, 0x80, ENTRY), (0, 0xFF, ENTRY)):
        def setup(c, result=result, flag=flag, entry=entry):
            set_registers(c.bd, r4=0x0F000208)
            poke32(c.bd, 0x0F000210, 80)
            c.trace = True

            def decoder(d, cpu):
                if cpu.sr != 0xF0:
                    raise RunError(f"the decoder entered with SR {cpu.sr:08x}, not with interrupts masked")
                poke32(d.bd, 0x09075800, 0x09070500)
                poke32(d.bd, 0x0907583C, entry)
                d.bd.poke(0x09075844, bytes([flag]))
                cpu.r[0] = result
            c.decoder = decoder

        def check(case, c, result=result, flag=flag, entry=entry):
            bd, cpu = c.bd, c.cpu
            case.check(c.decoded == (0x09075848, 0x09075800, 80), "the decoder's source, destination and length")
            case.check(cpu.r[0] == 0 and cpu.sr == 0x3F1 and c.sr_loads == 2, "0 in r0, SR back after two loads of it")
            if result or not flag:
                zeroed(case, bd, 0x09075800, 0x09077C00)
                case.check(cpu.vbr == 0 and not c.calls, "nothing installed and no entry called")
            else:
                case.check(cpu.vbr == 0x09070500 and bd.peek8(0x0F0002FF) == flag
                           and len(c.calls) == (1 if entry else 0), "VBR and the flag set, the entry called where given")
        out.append((f"disc-result-{result:08x}-flag-{flag:02x}", 0x1A88, None, setup, check))

    def zero_payload(c):
        set_registers(c.bd, r4=0x0F000208)
        poke32(c.bd, 0x0F000210, 16)
        c.bd.poke(0x09075848, bytes(16))

    def zero_payload_check(case, c):
        case.check(c.decoder_calls == 1 and 0x9B80 in c.bd.coverage(0x9B80, 0x9B82), "the decoder run")
        case.check(c.cpu.r[0] == 0 and c.cpu.sr == 0x3F1 and c.cpu.vbr == 0 and not c.calls,
                   "nothing installed and no entry called")
        zeroed(case, c.bd, 0x09075800, 0x09077C00)
    out.append(("disc-decoder-rejects-zero-payload", 0x1A88, None, zero_payload, zero_payload_check))

    for length in (0, 1, 15, 16, 0x5000, 0x5001):
        def check(case, c, length=length):
            bd = c.bd
            case.check(c.cpu.r[0] == 0xFFFFFFFF and not c.calls, "-1 in r0 and no entry called")
            case.check(c.decoder_calls == (1 if 0 < length <= 0x5000 else 0), "the decoder run for 1 to 0x5000 bytes alone")
            if c.decoder_calls:
                case.check(c.decoded == (0x0E000004, 0x0907B000, length), "the decoder's source, destination and length")
            zeroed(case, bd, 0x0907B000, 0x09080000)
            case.check(bd.peek8(0x0F0002FD) == 0 and bd.peek16(0x0F0007AC) == 0, "the expansion extension's flags clear")
        out.append((f"expansion-length-{length}", 0x1B06, length, lambda c: None, check))

    def extended(x):
        return x if x < 128 else x | 0xFFFFFF00

    # The disc extension's callback is called before the expansion extension's entry where the disc
    # extension's byte is the greater of the two, compared signed.
    for disc_byte, expansion_byte, callback in ((0, 0, 0), (2, 1, 0), (2, 1, CALLBACK), (1, 2, CALLBACK),
                                                (0x80, 0x7F, CALLBACK), (0x7F, 0x80, CALLBACK)):
        def setup(c, disc_byte=disc_byte, expansion_byte=expansion_byte, callback=callback):
            c.bd.poke(0x09075845, bytes([disc_byte]))
            poke32(c.bd, 0x09075840, callback)
            c.trace = True

            def decoder(d, cpu):
                cpu.r[0] = 0
                d.bd.poke(0x0907B000, bytes([0x81, expansion_byte]))
                poke32(d.bd, 0x0907B004, ENTRY)
            c.decoder = decoder

        def check(case, c, disc_byte=disc_byte, expansion_byte=expansion_byte, callback=callback):
            called = callback and extended(disc_byte) > extended(expansion_byte)
            case.check(c.calls == ([callback, ENTRY] if called else [ENTRY]),
                       f"the callback first where it is called, then the entry: {[hex(p) for p in c.calls]}")
            case.check(c.cpu.r[0] == 0 and c.bd.peek8(0x0F0002FD) == 0x81 and c.cpu.vbr == 0x09070400
                       and c.sr_loads == 0, "0 in r0, the expansion extension's flag stored, VBR and SR not touched")
        out.append((f"expansion-callback-disc-{disc_byte:02x}-expansion-{expansion_byte:02x}-"
                    f"{'set' if callback else 'none'}", 0x1B06, 16, setup, check))

    # The entry is read through r1 after the callback returns: a callback that changes r1 moves the
    # read.
    def r1_changed(c):
        c.bd.poke(0x09075845, b"\x02")
        poke32(c.bd, 0x09075840, CALLBACK)
        c.callback_changes_r1 = True
        poke32(c.bd, 0x09070304, ENTRY)

        def decoder(d, cpu):
            cpu.r[0] = 0
            d.bd.poke(0x0907B001, b"\x01")
            poke32(d.bd, 0x0907B004, 0)
        c.decoder = decoder

    def r1_check(case, c):
        case.check(c.calls == [CALLBACK, ENTRY], f"the entry taken from where r1 points: {[hex(p) for p in c.calls]}")
    out.append(("expansion-callback-changes-r1", 0x1B06, 16, r1_changed, r1_check))
    return out


def run_rom(revision, context):
    suite = Suite(f"loaders-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, entry, expansion, setup, check in cases():
        case = suite.case(name)
        case.info["start"] = f"0x{entry:04x}"
        c = Run(image, entry, expansion)
        try:
            setup(c)
            c.execute(case)
            check(case, c)
            stray = stray_writes(c.bd, c.writes)
            case.check(not stray, f"a device register written: {stray[:4]}")
            covered.update(c.bd.coverage(0, 0x10000))
            pins.case(case, exitPc=f"{c.exit:08x}", instructions=c.bd.instructions, traps=len(c.exceptions))
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        c.bd.close()
    loader_pcs = areas.pcs(LOADERS)
    pins.total("distinctPcs", len(covered & loader_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(loader_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
