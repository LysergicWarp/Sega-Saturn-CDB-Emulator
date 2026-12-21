"""A host command's way through the firmware on CDB104 and CDB105: IRQ6's handler, its response and
the message it posts.

- Every case starts from reset run to the idle loop. The host clears HIRQ and writes CR1..CR4, which
  raises IRQ6, and the CPU accepts it. From idle on a run is allowed the commands layer's code and
  writes, and its accesses to the device registers are logged.
- The commands: ff with its subcodes, command bytes the handler answers from the kept response, 05,
  which wakes task 6, and 00 with each form of the status. Some cases change the idle state first:
  the diagnostic words, the status fields, the busy flag, the interrupted registers.
- IRQ6 against the mask: accepted with the mask below its priority, and not with the mask at or
  above it, at priority 0, in a delay slot or with no request.
- The handler's message post entered on its own with a message for task 6, in each state of the
  task's mailbox and of the ready chain, and with the two classes the post gives up on.
- Pinned: where each case ends, its instructions from idle, the exceptions it enters, the
  interrupts accepted and a command's response, and the area's instructions the cases reach.
"""
from cdblock import binding, cdb105, host
from cdblock.host import RunError

from . import areas
from .areas import inside
from .bench import TRANSACTIONS
from .checks import IO, allow, layer, stray_writes, watch
from .checks import STOPS as SETUP_STOPS
from .common import EmulatorError, Suite
from .pins import Pins
from .state import CURRENT, HEADS, idle_board, poke32, record

IDLE = cdb105.IDLE
HANDLER = 0x1F40
# Task 6's message dispatch and the message post's two diagnostic ends, beside the setup's stops.
STOPS = (set(SETUP_STOPS) - {0xA010}) | {IDLE, 0x2798, 0x1210, 0x1218}
COMMANDS = areas.ranges("commands")
CODE, WRITES = layer("commands")
# On-chip RAM a command's path may change: the stack, task records and mailboxes, one pending flag.
MUTABLE = [(0xFB0, 0x1000), (0x8EC, 0x8F8), (0x1BC, 0x208), (0xB4, 0xC8), (0xE4, 0xE8), (0x2A6, 0x2A7)]
REGISTERS = [(0x05FFFEC0, 0x140), (0x0A000000, 0x20), (0x0A100000, 0x22), (0x0A180000, 2)]
# The two diagnostic words, which ff subcode 1 answers, and the values the ff cases give them:
# startup leaves both 0.
DIAGNOSTIC_WORDS, DIAGNOSTICS = (0x0F000000, 0x0F000004), (0x13572468, 0x2468ACE1)


def idle(image):
    """A board at idle with the layer's allowances from here on."""
    bd = idle_board(image)
    c = bd.cpu()
    # IPRB gives IRQ6 priority 6, and ICR has it sensed by level.
    if not (c.pc == IDLE and len(bd.log(binding.LOG_EXCEPTION)) == 10 and bd.peek16(0x05FFFF86) == 0x68
            and not bd.peek16(0x05FFFF8E) & 2 and c.sr == 0x20):
        raise RunError("not at idle with IRQ6 set up as startup leaves it")
    bd.clear_log()
    bd.clear_coverage()
    allow(bd, CODE, WRITES)
    watch(bd, IO)
    return bd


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
    bd = idle(image)
    result = Result(bd)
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
    case.check(c.sr == (before.sr & ~0xF0) | 0x60 and c.r[15] == before.r[15] - 8,
               "SR's mask at 6 and two longwords pushed at the handler's entry")

    def saved_frame(b):
        top = before.r[15]
        c = b.cpu()
        case.check(c.r[15] == top - 80 and b.peek32(b.peek32(CURRENT) + 8) == top - 80,
                   "the full frame saved, with SP kept in the current record")
        case.check(b.peek32(top - 8) == before.pc and b.peek32(top - 4) == before.sr,
                   "the interrupted PC and SR in the frame")
        case.check(all(b.peek32(top - 12 - 4 * r) == before.r[r] for r in range(14)), "r0 to r13 in the frame")
        case.check(b.peek32(top - 68) == before.pr and b.peek32(top - 72) == before.gbr
                   and b.peek32(top - 76) == before.mach and b.peek32(top - 80) == before.macl,
                   "PR, GBR, MACH and MACL in the frame")

    def dispatched(b):
        result.dispatch = b.cpu()

    def posting(b):
        result.post = b.cpu()
        case.check(result.post.r[15] == 0x0F0008F8, "the handler's workspace restored before posting")

    def posted(b):
        if b.coverage(0x0F72, 0x0F74):
            slot = b.peek32(0x16E4)
            result.message = (slot, b.peek32(slot), b.peek8(record(b, 6) + 7), b.peek32(0x0F0001E0))

    if entry == HANDLER:
        result.exit = host.run_to(bd, STOPS, {0x1F6A: saved_frame, 0x1FAE: dispatched, 0x1FCE: posting,
                                              0x1FD0: posted}, from_stop=True)
    result.finish()
    case.check(bd.peek(0x09000000, 0x80000) == dram and result.interrupts == 1,
               "one interrupt accepted and the buffer RAM unchanged")
    device = [(e.pc, e.address, e.kind == binding.LOG_WRITE, e.size) for e in bd.log()
              if e.kind in (binding.LOG_READ, binding.LOG_WRITE) and inside(e.address, IO)]
    case.check(device == [(pc, address, write, 2) for pc, address, write in TRANSACTIONS],
               f"the handler's ten word accesses and no other: {[(hex(p), hex(a), w) for p, a, w, _ in device]}")
    case.check(bd.peek16(0x0A000004) == 0 and bd.peek16(0x0A00001E) == 1, "0 at 0x0a000004 and 1 in HIRQ")
    if result.dispatch:
        d = result.dispatch
        byte = first >> 24
        case.check(d.r[1] == first and d.r[2] == second and d.r[3] == (byte - 0x100 if byte & 0x80 else byte) & 0xFFFFFFFF,
                   "the command in r1 and r2, its byte sign-extended in r3")
    if result.exit == IDLE:
        case.check(same_state(result.cpu, before), "the interrupted registers and PC restored")
        case.check(bd.peek32(CURRENT) == record(bd, 14) and bd.peek8(record(bd, 14) + 1) == 5,
                   "the idle task current and running again")
        case.check(all(bd.peek32(HEADS + 4 * i) == 0 for i in range(12)),
                   "the ready chains empty after a command that posts nothing")
    after = bd.peek(0x0F000000, 0x1000)
    changed = [i for i in range(0x1000) if after[i] != ram[i] and not inside(i, MUTABLE)]
    case.check(not changed, f"on-chip RAM changed outside the stack, the records and the mailboxes: "
                            f"{[hex(i) for i in changed[:8]]}")
    response = bd.host_response()
    result.response1, result.response2 = response[0] << 16 | response[1], response[2] << 16 | response[3]
    return result


# IRQ6 against what keeps the CPU from accepting it. Each: the case's name and what it changes.
MASK_CASES = [("irq6-mask-below-priority", "mask 5"), ("irq6-mask-at-priority", "mask 6"),
              ("irq6-mask-above-priority", "mask 15"), ("irq6-priority-zero", "priority 0"),
              ("irq6-in-delay-slot", "delay slot"), ("irq6-no-request", "no request")]


def mask_boundary(change):
    """IRQ6 at idle with the mask below its priority, at it and above it, at priority 0, in a delay
    slot and with no request. The run ends before an instruction: at the handler's entry where the
    CPU accepts the interrupt, at the idle loop where it does not."""
    def body(case, image):
        bd = idle(image)
        result = Result(bd)
        case.info["start"] = "reset" if change == "no request" else "reset, the idle state changed"
        cpu = bd.cpu()
        cpu.sr = {"mask 5": 0x50, "mask 6": 0x60, "mask 15": 0xF0}.get(change, cpu.sr)
        if change == "delay slot":
            cpu.delay = IDLE
        bd.set_cpu(cpu)
        if change == "priority 0":
            bd.write(0x05FFFF86, 2, 8)
        if change != "no request":
            bd.host_command([0, 0, 0, 0])
        before, ram, regs = bd.cpu(), bd.peek(0x0F000000, 0x1000), registers(bd)
        bd.add_stop(HANDLER)
        bd.add_stop(IDLE)
        exit_reason, pc = bd.run(1)
        result.exit = pc
        result.finish()
        accepted = exit_reason == binding.EXIT_STOP and pc == HANDLER and result.interrupts == 1
        case.check(accepted == (change == "mask 5"),
                   "accepted only with the mask below the priority, a priority above 0, no delay slot and a request")
        if not accepted:
            case.check(same_state(result.cpu, before) and bd.peek(0x0F000000, 0x1000) == ram and registers(bd) == regs,
                       "a request the CPU does not accept changes nothing")
        return result
    return body


# The handler's message post entered on its own. Each: the case's name and the state it meets.
POST_CASES = [("message-post-empty-slot", "empty"), ("message-post-occupied-slot", "occupied"),
              ("message-post-task-queued", "queued"), ("message-post-task-running", "running"),
              ("message-post-class-03", "class 03"), ("message-post-class-00", "class 00"),
              ("message-post-behind-ready-task", "behind")]


def message_post(state):
    """The handler's message post entered on its own with a class 81 message for task 6: its slot
    empty or holding a message, the task queued already, running, or behind task 2 in the ready
    chain. Classes 03 and 00 are the two the post gives up on."""
    def body(case, image):
        bd = idle(image)
        result = Result(bd)
        case.info["start"] = "0x1fce, from the idle state"
        cpu = bd.cpu()
        cpu.pc, cpu.r[15], cpu.sr, cpu.r[11] = 0x1FCE, 0x0F0008F8, 0x60, 0x06810002
        if state == "class 03":
            cpu.r[11] = 0x06030002
        if state == "class 00":
            cpu.r[11] = 0x06000002
        bd.set_cpu(cpu)
        task = record(bd, 6)
        if state == "occupied":
            poke32(bd, 0x0F0000E4, 0x06810008)
            bd.poke(task + 7, b"\x01")
        if state == "queued":
            bd.poke(task + 6, bytes([24]))
            poke32(bd, 0x0F0001E0, task)
        if state == "running":
            bd.poke(task + 1, b"\x05")
        if state == "class 03":
            bd.poke(task + 3, b"\x04")
        if state == "behind":
            poke32(bd, 0x0F0001E0, record(bd, 2))
            poke32(bd, record(bd, 2) + 16, 0)
        result.exit = host.run_to(bd, STOPS | {0x1FD0})
        result.finish()
        if state in ("class 03", "class 00"):
            end, code = (0x1210, 2) if state == "class 03" else (0x1218, 3)
            case.check(result.exit == end and result.cpu.r[0] == code, "the post's diagnostic end, with its code in r0")
        else:
            case.check(result.exit == 0x1FD0 and bd.peek32(0x0F0000E4) == 0x06810002 and bd.peek8(task + 7) == 1,
                       "the message in the slot, and one message counted")
            expected = 0 if state == "running" else record(bd, 2) if state == "behind" else task
            case.equal(bd.peek32(0x0F0001E0), expected, "the ready chain's head")
            if state == "behind":
                case.equal(bd.peek32(record(bd, 2) + 16), task, "task 6 behind the task ready before it")
        return result
    return body


def ff_subcode(sub):
    def setup(bd):
        for address, value in zip(DIAGNOSTIC_WORDS, DIAGNOSTICS):
            poke32(bd, address, value)

    def body(case, image):
        r = command(case, image, 0xFF000000 | sub << 16 | 0x9876, 0x89ABCDEF, setup)
        expected = (0x89ABCDEF, 0x89ABCDEF) if sub == 0 else DIAGNOSTICS if sub == 1 else (0, 0)
        case.check((r.response1, r.response2) == expected and r.traps == 0, "ff's response, and no exception")
        return r
    return body


def plain_command(cmd):
    def body(case, image):
        r = command(case, image, cmd << 24, 0xFEDCBA98)
        case.check(r.response1 == (0xFFFFFFFF if cmd else 0x00FFFFFF) and r.response2 == 0xFFFFFFFF and r.traps == 0,
                   "the response of 00 at reset, or of a rejected command, and no exception")
        return r
    return body


def command05(case, image):
    r = command(case, image, 0x05000000, 0x80018002)
    bd, c = r.bd, r.cpu
    slot, message, count, head = r.message
    case.check(r.exit == 0x2798 and r.traps == 1 and r.post is not None and r.post.r[11] == 0x06810002
               and slot == 0x0F0000E4 and message == 0x06810002 and count == 1 and head == record(bd, 6),
               "06810002 posted to task 6, which heads the ready chain")
    case.check(bd.peek32(CURRENT) == record(bd, 6) and c.r[11] == 0x06810002 and c.r[15] == 0x0F000A90
               and c.sr == 0x21 and bd.peek8(record(bd, 6) + 4) == 0x81 and bd.peek8(record(bd, 6) + 7) == 0
               and bd.peek32(slot) == 0, "task 6 takes the message and resumes from its wait")
    case.check(bd.peek32(0x0F000204) == record(bd, 14) and bd.peek8(record(bd, 14) + 1) == 4
               and bd.peek32(record(bd, 14) + 8) == 0x0F000FB0 and bd.peek8(0x0F0002A6) == 8,
               "the idle task queued with its full frame, the pending flag set")
    case.check(r.response1 == 0x00FFFFFF and r.response2 == 0xFFFFFFFF, "05's response")
    return r


# 00's status response. Each: the case's name, what it changes of the status state, and the response.
STATUS_CASES = [("status-first-buffer", "first", (0x11223344, 0x55667788)),
                ("status-second-buffer", "second", (0x99AABBCC, 0xDDEEFF00)),
                ("status-frame-while-reading", "reading", (0x11223344, 0x55ADBEEF)),
                ("status-frame-in-drive-state-10", "state 10", (0x11223344, 0x55345678)),
                ("status-command-waiting", "waiting", (0x00223344, 0x55667788)),
                ("status-read-error", "read error", (0x19FFFFFF, 0xFFFFFFFF))]


def status_fields(change, expected):
    """00 with the two status buffers holding marker values: the buffer written last answers, the
    last delivered frame takes the frame's place while a read is marked or in drive state 10, the
    status byte is 0 while a drive command waits for its reply, and a read error has its own."""
    def setup(bd):
        for address, value in ((0x0F00026C, 0x11223344), (0x0F000270, 0x55667788), (0x0F000274, 0x99AABBCC),
                               (0x0F000278, 0xDDEEFF00)):
            poke32(bd, address, value)
        if change == "second":
            bd.poke(0x0F00027C, b"\x01")
        if change == "reading":
            bd.poke(0x0F0002A7, b"\x40")
            poke32(bd, 0x0F0002AC, 0xDEADBEEF)
        if change == "state 10":
            bd.poke(0x0F0002A5, bytes([10]))
            poke32(bd, 0x0F0002AC, 0x12345678)
        if change == "waiting":
            bd.poke(0x0F0002A6, b"\x20")
        if change == "read error":
            bd.poke(0x0F0002A7, b"\x08")

    def body(case, image):
        r = command(case, image, 0, 0, setup)
        case.check((r.response1, r.response2) == expected, "the status response")
        return r
    return body


# A rejected command, 07, with the flags that change 00's status. Each: the case's name and the flag.
REJECTED_CASES = [("rejected-command-waiting", "waiting"), ("rejected-command-read-error", "read error"),
                  ("rejected-command-second-buffer", "second")]


def rejected_status(change):
    def setup(bd):
        bd.poke(0x0F0002A6, bytes([0x28 if change == "waiting" else 0]))
        bd.poke(0x0F0002A7, bytes([8 if change == "read error" else 0]))
        bd.poke(0x0F00027C, bytes([1 if change == "second" else 0]))

    def body(case, image):
        r = command(case, image, 0x07000000, 0, setup)
        case.equal(r.response1, 0xFFFFFFFF, "a rejected command's status, ff whatever the flags")
        return r
    return body


def busy_flag(cmd):
    def body(case, image):
        r = command(case, image, cmd << 24, 0, lambda bd: bd.poke(0x0F0007B0, b"\x01"))
        case.check(r.response1 == (0x00FFFFFF if cmd == 5 else 0xFFFFFFFF) and r.response2 == 0xFFFFFFFF
                   and r.traps == (1 if cmd == 5 else 0), "the response with the busy flag set, and 05 alone posting")
        return r
    return body


def dirty_registers(case, image):
    def setup(bd):
        cpu = bd.cpu()
        for n in range(14):
            cpu.r[n] = 0x81230000 + n
        cpu.pr, cpu.gbr, cpu.mach, cpu.macl, cpu.sr = 0x12345678, 0x0F000314, 0x76543210, 0xFEDCBA98, 0x323
        bd.set_cpu(cpu)
    r = command(case, image, 0xFF000000, 0xABCD1234, setup)
    case.check(r.response1 == 0xABCD1234 and r.response2 == 0xABCD1234, "ff subcode 0's response")
    return r


def run_rom(revision, context):
    suite = Suite(f"commands-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    cases = [(f"ff-subcode-{sub:02x}", ff_subcode(sub)) for sub in (0, 1, 2, 255)]
    cases += [(f"command-{cmd:02x}", plain_command(cmd)) for cmd in (0x00, 0x07, 0x0F, 0x80, 0xF0, 0xFE)]
    cases.append(("command-05-wakes-task6", command05))
    cases += [(name, status_fields(change, expected)) for name, change, expected in STATUS_CASES]
    cases += [(name, rejected_status(change)) for name, change in REJECTED_CASES]
    cases += [(f"busy-flag-command-{cmd:02x}", busy_flag(cmd)) for cmd in (0x00, 0x05, 0xFF)]
    cases.append(("dirty-interrupted-registers", dirty_registers))
    cases += [(name, mask_boundary(change)) for name, change in MASK_CASES]
    cases += [(name, message_post(state)) for name, state in POST_CASES]
    for name, body in cases:
        case = suite.case(name)
        try:
            result = body(case, image)
            covered.update(result.visited)
            stray = stray_writes(result.bd, WRITES)
            case.check(not stray, f"a device register written outside the layer's: {stray[:4]}")
            figures = dict(exitPc=f"{result.exit or 0:08x}", instructions=result.bd.instructions - result.start,
                           traps=result.traps, interrupts=result.interrupts)
            if result.response1 is not None:
                figures.update(response1=f"{result.response1:08x}", response2=f"{result.response2:08x}")
            pins.case(case, **figures)
            result.bd.close()
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
    commands_pcs = areas.pcs(COMMANDS)
    pins.total("distinctPcs", len(covered & commands_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(commands_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
