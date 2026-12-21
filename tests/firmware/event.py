"""A host command's way through the firmware on CDB105: IRQ6's handler, its response and the message
it posts.

- Every case starts from reset run to the idle loop. The host clears HIRQ and writes CR1..CR4, which
  raises IRQ6, and the CPU accepts it. From idle on a run is allowed the event layer's code and
  writes, and its accesses to the device registers are logged.
- The commands: ff with its subcodes, command bytes the handler answers from the kept response, 05,
  which wakes task 6, and 00 with each form of the status. Some cases change the idle state first:
  the status fields, the busy flag, the interrupted registers.
- IRQ6 against the mask: accepted with the mask below its priority, and not with the mask at or
  above it, at priority 0, in a delay slot or with no request.
- The handler's message post entered on its own with a message for task 6, in each state of the
  task's mailbox and of the ready chain, and with the two classes the post gives up on.
- Pinned: where each case ends, its instructions from idle, the exceptions it enters and the
  interrupts accepted, and the area's instructions the cases reach.
"""
from cdblock import binding, cdb105, host

from . import areas
from .areas import inside
from .checks import IO, allow, layer, watch
from .checks import STOPS as SETUP_STOPS
from .common import Suite
from .pins import Pins
from .state import CURRENT, HEADS, idle_board, poke32, record

IDLE = cdb105.IDLE
HANDLER = 0x1F40
# Task 6's message dispatch and the message post's two diagnostic ends, beside the setup's stops.
STOPS = (set(SETUP_STOPS) - {0xA010}) | {IDLE, 0x2798, 0x1210, 0x1218}
EVENT = areas.ranges("event")
CODE, WRITES = layer("event")
# The handler's device accesses, in order: PC, address, write.
TRANSACTIONS = [(0x1F70, 0x0A000004, True), (0x1F74, 0x0A000016, False), (0x1F78, 0x0A000014, False),
                (0x1F7C, 0x0A000012, False), (0x1F80, 0x0A000010, False), (0x1FB6, 0x0A000010, True),
                (0x1FBA, 0x0A000012, True), (0x1FBE, 0x0A000014, True), (0x1FC2, 0x0A000016, True),
                (0x1FC8, 0x0A00001E, True)]
# On-chip RAM the event paths may change: the stack, task records and mailboxes, one pending flag.
MUTABLE = [(0xFB0, 0x1000), (0x8EC, 0x8F8), (0x1BC, 0x208), (0xB4, 0xC8), (0xE4, 0xE8), (0x2A6, 0x2A7)]
REGISTERS = [(0x05FFFEC0, 0x140), (0x0A000000, 0x20), (0x0A100000, 0x22), (0x0A180000, 2)]


def idle(image):
    """A board at idle with the layer's allowances from here on, and the diagnostic words startup
    left, which ff subcode 1 answers."""
    bd = idle_board(image)
    c = bd.cpu()
    # IPRB gives IRQ6 priority 6, and ICR has it sensed by level.
    if not (c.pc == IDLE and len(bd.log(binding.LOG_EXCEPTION)) == 10 and bd.peek16(0x05FFFF86) == 0x68
            and not bd.peek16(0x05FFFF8E) & 2 and c.sr == 0x20):
        raise RuntimeError("not at idle with IRQ6 set up as startup leaves it")
    diagnostics = bd.peek32(0x0F000000), bd.peek32(0x0F000004)
    bd.clear_log()
    bd.clear_coverage()
    allow(bd, CODE, WRITES)
    watch(bd, IO)
    return bd, diagnostics


def same_state(a, b):
    names = ("pc", "pr", "sr", "gbr", "vbr", "mach", "macl", "delay")
    return list(a.r) == list(b.r) and all(getattr(a, n) == getattr(b, n) for n in names)


def registers(bd):
    return [bd.peek(start, size) for start, size in REGISTERS]


class Result:
    def __init__(self, bd):
        self.bd = bd
        self.start = bd.instructions
        self.exit = None
        self.dispatch = self.post = None
        self.message = (0, 0, 0, 0)
        self.response1 = self.response2 = None

    def finish(self):
        bd = self.bd
        self.cpu = bd.cpu()
        self.traps = len(bd.log(binding.LOG_EXCEPTION))
        self.interrupts = len(bd.log(binding.LOG_INTERRUPT))
        self.visited = set(bd.coverage(0, 0x10000))


def command(case, image, first, second, setup=None):
    """A host command at idle, run from IRQ6's entry to one of the stops."""
    bd, diagnostics = idle(image)
    result = Result(bd)
    result.diagnostics = diagnostics
    case.info["start"] = "reset, the idle state changed" if setup else "reset"
    if setup:
        setup(bd)
    bd.host_clear_flags(0)
    bd.host_command([first >> 16, first & 0xFFFF, second >> 16, second & 0xFFFF])
    before = bd.cpu()
    ram, dram = bd.peek(0x0F000000, 0x1000), bd.peek(0x09000000, 0x80000)
    entry = host.run_to(bd, [HANDLER, IDLE])
    case.check(entry == HANDLER, "IRQ6 accepted at idle")
    c = bd.cpu()
    case.check(c.sr == (before.sr & ~0xF0) | 0x60 and c.r[15] == before.r[15] - 8, "vector and architectural entry")

    def saved_frame(b):
        top = before.r[15]
        c = b.cpu()
        case.check(c.r[15] == top - 80 and b.peek32(b.peek32(CURRENT) + 8) == top - 80, "saved full IRQ frame")
        case.check(b.peek32(top - 8) == before.pc and b.peek32(top - 4) == before.sr, "architectural PC/SR")
        case.check(all(b.peek32(top - 12 - 4 * r) == before.r[r] for r in range(14)), "IRQ general-register frame")
        case.check(b.peek32(top - 68) == before.pr and b.peek32(top - 72) == before.gbr
                   and b.peek32(top - 76) == before.mach and b.peek32(top - 80) == before.macl,
                   "IRQ special-register frame")

    def dispatched(b):
        result.dispatch = b.cpu()

    def posting(b):
        result.post = b.cpu()
        case.check(result.post.r[15] == 0x0F0008F8, "IRQ workspace restored before posting")

    def posted(b):
        if b.coverage(0x0F72, 0x0F74):
            slot = b.peek32(0x16E4)
            result.message = (slot, b.peek32(slot), b.peek8(record(b, 6) + 7), b.peek32(0x0F0001E0))

    if entry == HANDLER:
        result.exit = host.run_to(bd, STOPS, {0x1F6A: saved_frame, 0x1FAE: dispatched, 0x1FCE: posting,
                                              0x1FD0: posted}, from_stop=True)
    result.finish()
    case.check(bd.peek(0x09000000, 0x80000) == dram and result.interrupts == 1, "one external event, no DRAM change")
    device = [(e.pc, e.address, e.kind == binding.LOG_WRITE, e.size) for e in bd.log()
              if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.address, IO)]
    case.check(device == [(pc, address, write, 2) for pc, address, write in TRANSACTIONS],
               f"ten word transactions, no polling: {[(hex(p), hex(a), w) for p, a, w, _ in device]}")
    case.check(bd.peek16(0x0A000004) == 0 and bd.peek16(0x0A00001E) == 1, "interface entry/completion writes")
    if result.dispatch:
        d = result.dispatch
        byte = first >> 24
        case.check(d.r[1] == first and d.r[2] == second and d.r[3] == (byte - 0x100 if byte & 0x80 else byte) & 0xFFFFFFFF,
                   "command packing and signed dispatch byte")
    if result.exit == IDLE:
        case.check(same_state(result.cpu, before), "restored registers and PC")
        case.check(bd.peek32(CURRENT) == record(bd, 14) and bd.peek8(record(bd, 14) + 1) == 5,
                   "idle resumed through scheduler")
        case.check(all(bd.peek32(HEADS + 4 * i) == 0 for i in range(12)), "ready queues empty after non-posting command")
    after = bd.peek(0x0F000000, 0x1000)
    changed = [i for i in range(0x1000) if after[i] != ram[i] and not inside(i, MUTABLE)]
    case.check(not changed, f"bounded event RAM mutation: {[hex(i) for i in changed[:8]]}")
    response = bd.host_response()
    result.response1, result.response2 = response[0] << 16 | response[1], response[2] << 16 | response[3]
    return result


def mask_boundary(case, image, kind):
    """IRQ6 at idle with the mask below its priority, at it and above it, at priority 0, in a delay
    slot and with no request. One instruction runs."""
    bd, _ = idle(image)
    result = Result(bd)
    case.info["start"] = "reset" if kind == 5 else "reset, the idle state changed"
    cpu = bd.cpu()
    cpu.sr = {0: 0x50, 1: 0x60, 2: 0xF0}.get(kind, cpu.sr)
    if kind == 4:
        cpu.delay = IDLE
    bd.set_cpu(cpu)
    if kind == 3:
        bd.write(0x05FFFF86, 2, 8)
    if kind != 5:
        bd.host_command([0, 0, 0, 0])
    before, ram, regs = bd.cpu(), bd.peek(0x0F000000, 0x1000), registers(bd)
    bd.add_stop(HANDLER)
    bd.add_stop(IDLE)
    exit_reason, pc = bd.run(1)
    result.exit = pc
    result.finish()
    accepted = exit_reason == binding.EXIT_STOP and pc == HANDLER and result.interrupts == 1
    case.check(accepted == (kind == 0), "IRQ mask strict greater, priority zero, delay and inactive level")
    if not accepted:
        case.check(same_state(result.cpu, before) and bd.peek(0x0F000000, 0x1000) == ram and registers(bd) == regs,
                   "rejected IRQ has no effects")
    return result


def message_post(case, image, kind):
    """The handler's message post entered on its own with a class 81 message for task 6."""
    bd, _ = idle(image)
    result = Result(bd)
    case.info["start"] = "0x1fce, from the idle state"
    cpu = bd.cpu()
    cpu.pc, cpu.r[15], cpu.sr, cpu.r[11] = 0x1FCE, 0x0F0008F8, 0x60, 0x06810002
    if kind == 4:
        cpu.r[11] = 0x06030002
    if kind == 5:
        cpu.r[11] = 0x06000002
    bd.set_cpu(cpu)
    task = record(bd, 6)
    if kind == 1:
        poke32(bd, 0x0F0000E4, 0x06810008)
        bd.poke(task + 7, b"\x01")
    if kind == 2:
        bd.poke(task + 6, bytes([24]))
        poke32(bd, 0x0F0001E0, task)
    if kind == 3:
        bd.poke(task + 1, b"\x05")
    if kind == 4:
        bd.poke(task + 3, b"\x04")
    if kind == 6:
        poke32(bd, 0x0F0001E0, record(bd, 2))
        poke32(bd, record(bd, 2) + 16, 0)

    def posting(b):
        case.check(b.cpu().r[15] == 0x0F0008F8, "IRQ workspace restored before posting")
    result.exit = host.run_to(bd, STOPS | {0x1FD0}, {0x1FCE: posting})
    result.finish()
    if kind in (4, 5):
        case.check(result.exit == (0x1210 if kind == 4 else 0x1218) and result.cpu.r[0] == (2 if kind == 4 else 3),
                   "the post's diagnostic end, with its code in r0")
    else:
        case.check(result.exit == 0x1FD0 and bd.peek32(0x0F0000E4) == 0x06810002 and bd.peek8(task + 7) == 1,
                   "coalescing occupied slot count")
        expected = 0 if kind == 3 else record(bd, 2) if kind == 6 else task
        case.equal(bd.peek32(0x0F0001E0), expected, "state/ready-membership gating")
        if kind == 6:
            case.equal(bd.peek32(record(bd, 2) + 16), task, "append behind existing ready tail")
    return result


def ff_subcode(sub):
    def body(case, image):
        r = command(case, image, 0xFF000000 | sub << 16 | 0x9876, 0x89ABCDEF)
        value = 0x89ABCDEF if sub == 0 else r.diagnostics[0] if sub == 1 else 0
        case.check(r.response1 == value and r.response2 == (r.diagnostics[1] if sub == 1 else value) and r.traps == 0,
                   "ff response and no posting")
        return r
    return body


def plain_command(cmd):
    def body(case, image):
        r = command(case, image, cmd << 24, 0xFEDCBA98)
        case.check(r.response1 == (0xFFFFFFFF if cmd else 0x00FFFFFF) and r.response2 == 0xFFFFFFFF and r.traps == 0,
                   "cached/invalid response")
        return r
    return body


def command05(case, image):
    r = command(case, image, 0x05000000, 0x80018002)
    bd, c = r.bd, r.cpu
    slot, message, count, head = r.message
    case.check(r.exit == 0x2798 and r.traps == 1 and r.post is not None and r.post.r[11] == 0x06810002
               and slot == 0x0F0000E4 and message == 0x06810002 and count == 1 and head == record(bd, 6),
               "ROM posting and ready queue")
    case.check(bd.peek32(CURRENT) == record(bd, 6) and c.r[11] == 0x06810002 and c.r[15] == 0x0F000A90
               and c.sr == 0x21 and bd.peek8(record(bd, 6) + 4) == 0x81 and bd.peek8(record(bd, 6) + 7) == 0
               and bd.peek32(slot) == 0, "task6 consumes message and resumes its retained wait frame")
    case.check(bd.peek32(0x0F000204) == record(bd, 14) and bd.peek8(record(bd, 14) + 1) == 4
               and bd.peek32(record(bd, 14) + 8) == 0x0F000FB0 and bd.peek8(0x0F0002A6) == 8,
               "idle remains queued with full frame, pending flag set")
    case.check(r.response1 == 0x00FFFFFF and r.response2 == 0xFFFFFFFF, "command05 cached response")
    return r


def status_fields(kind):
    def setup(bd):
        for address, value in ((0x0F00026C, 0x11223344), (0x0F000270, 0x55667788), (0x0F000274, 0x99AABBCC),
                               (0x0F000278, 0xDDEEFF00)):
            poke32(bd, address, value)
        if kind == 1:
            bd.poke(0x0F00027C, b"\x01")
        if kind == 2:
            bd.poke(0x0F0002A7, b"\x40")
            poke32(bd, 0x0F0002AC, 0xDEADBEEF)
        if kind == 3:
            bd.poke(0x0F0002A5, bytes([10]))
            poke32(bd, 0x0F0002AC, 0x12345678)
        if kind == 4:
            bd.poke(0x0F0002A6, b"\x20")
        if kind == 5:
            bd.poke(0x0F0002A7, b"\x08")

    def body(case, image):
        r = command(case, image, 0, 0, setup)
        a = (0x11223344, 0x99AABBCC, 0x11223344, 0x11223344, 0x00223344, 0x19FFFFFF)
        b = (0x55667788, 0xDDEEFF00, 0x55ADBEEF, 0x55345678, 0x55667788, 0xFFFFFFFF)
        case.check(r.response1 == a[kind] and r.response2 == b[kind], "status selection/flags/low24 mask")
        return r
    return body


def invalid_status(kind):
    def setup(bd):
        bd.poke(0x0F0002A6, bytes([0x28 if kind == 0 else 0]))
        bd.poke(0x0F0002A7, bytes([8 if kind == 1 else 0]))
        bd.poke(0x0F00027C, bytes([1 if kind == 2 else 0]))

    def body(case, image):
        r = command(case, image, 0x07000000, 0, setup)
        case.equal(r.response1, 0xFFFFFFFF, "invalid response retains ff status across flags")
        return r
    return body


def busy_flag(cmd):
    def body(case, image):
        r = command(case, image, cmd << 24, 0, lambda bd: bd.poke(0x0F0007B0, b"\x01"))
        case.check(r.response1 == (0x00FFFFFF if cmd == 5 else 0xFFFFFFFF) and r.response2 == 0xFFFFFFFF
                   and r.traps == (1 if cmd == 5 else 0), "busy gate exception for command05")
        return r
    return body


def dirty_registers(case, image):
    def setup(bd):
        cpu = bd.cpu()
        for n in range(14):
            cpu.r[n] = 0x81230000 + n
        cpu.pr, cpu.gbr, cpu.mach, cpu.macl, cpu.sr = 0x12345678, 0x0F000314, 0x76543210, 0xFEDCBA98, 0x323
        bd.set_cpu(cpu)
    return command(case, image, 0xFF000000, 0xABCD1234, setup)


def run(context):
    suite = Suite("event")
    if "cdb105" not in context.dumps.roms:
        suite.skip("every case: needs cdb105.bin")
        return [suite]
    image = context.dumps.rom("cdb105")
    pins = Pins(suite, context.write_pins)
    covered = set()
    cases = [(f"ff-subcode-{sub}", ff_subcode(sub)) for sub in (0, 1, 2, 255)]
    cases += [(f"command-{cmd}", plain_command(cmd)) for cmd in (0, 7, 15, 128, 240, 254)]
    cases.append(("command-05-wakes-task6", command05))
    cases += [(f"status-fields-{kind}", status_fields(kind)) for kind in range(6)]
    cases += [(f"invalid-status-{kind}", invalid_status(kind)) for kind in range(3)]
    cases += [(f"busy-flag-command-{cmd}", busy_flag(cmd)) for cmd in (0, 5, 255)]
    cases.append(("dirty-interrupted-registers", dirty_registers))
    cases += [(f"irq6-mask-boundary-{kind}", lambda case, image, kind=kind: mask_boundary(case, image, kind))
              for kind in range(6)]
    cases += [(f"isolated-message-post-{kind}", lambda case, image, kind=kind: message_post(case, image, kind))
              for kind in range(7)]
    for name, body in cases:
        case = suite.case(name)
        try:
            result = body(case, image)
            covered.update(result.visited)
            pins.case(case, exitPc=f"{result.exit or 0:08x}", instructions=result.bd.instructions - result.start,
                      traps=result.traps, interrupts=result.interrupts)
            if result.response1 is not None:
                case.info.update(response1=f"{result.response1:08x}", response2=f"{result.response2:08x}")
            result.bd.close()
        except Exception as error:  # a run that ends on an error fails its case
            case.failures.append(str(error))
    event_pcs = areas.pcs(EVENT)
    pins.total("distinctPcs", len(covered & event_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(event_pcs - covered)])
    pins.close()
    return [suite]
