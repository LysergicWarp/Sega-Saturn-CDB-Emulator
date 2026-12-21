"""Reset and startup on CDB104 and CDB105, from the reset vectors to where startup hands over: the
first task, the serial monitor's entry with TEST grounded, or the choice between the two.

- A run is allowed the startup area's code and what startup calls of the loaders and the scheduler.
  Anything else it reaches ends the case.
- The devices answer when execution reaches them: the data port with the four words startup's
  interface data test sent, the card at the startup card test with its data requests and its video
  interrupt. A case leaves card answers out, and the test's mask comes out as the answers missing.
- A read fault is one load that reads other bytes than are stored: they are changed around that
  instruction and put back after it. A fault that stays at any of the self-tests' loads uses up the
  three attempts, and startup still reaches the first task with the hardware error bit set. A fault
  on the first attempt alone leaves no trace.
- Two routines are entered on their own from a declared state: the ROM sum, on a dump with one bit
  changed, and the task record setup, for IDs 3 and 14.
- Pinned: where each case ends and the instructions it takes, the diagnostic word a fault that
  stays leaves, the startup area's instructions the cases reach and the four none reaches. A case's
  record says where it starts: reset, or the routine's address.
"""
from cdblock import binding
from cdblock.host import RunError

from . import areas
from .checks import SETUP_BESIDE
from .common import EmulatorError, Suite, board
from .pins import Pins
from .state import CARD_ROM, RETURN, STARTUP_CARD_TEST, answer_startup_card_test, fill, start_cpu

# Task 1's entry, the serial monitor's entry, the runtime initialization that follows the choice of
# mode, and the start of a pass of the self-tests.
FIRST_TASK, MONITOR, CHOICE, ATTEMPT = 0x63DC, 0x09D8, 0x08F8, 0x0472
# The interface data test's reads of the data port, and the word each takes.
PORT_READS = {0x087A: 0xAA55, 0x087E: 0x55AA, 0x088A: 0xAA55, 0x088E: 0x55AA}
# The self-tests' loads a fault is put on: the buffer RAM's, the interface registers' and the data
# port's.
FAULTS = (0x746, 0x748, 0x768, 0x76E, 0x774, 0x77A, 0x794, 0x7A6, 0x7B8, 0x812, 0x81E, 0x82C, 0x838, 0x87A, 0x88A)
# The interface register checks, whose fault changes bit 4 of each byte. The others change bit 0.
REGISTER_CHECKS = (0x082C, 0x0838)
# What startup calls outside its area: the disc extension's reset, the loaders' cleanup, and the
# scheduler's selection and dispatch.
BESIDE = [(0x19D4, 0x19EC), (0x1AD6, 0x1B06)] + SETUP_BESIDE
STARTUP = areas.ranges("startup")


def new_board(image, flags=0):
    bd = board(image, card_rom=CARD_ROM, flags=flags)
    fill(bd)
    start_cpu(bd)
    for start, end in STARTUP + BESIDE:
        bd.add_code_range(start, end)
    return bd


def load_target(bd, pc):
    """The address and size the load at pc reads, with the registers as they stand."""
    op = bd.peek16(pc)
    cpu = bd.cpu()
    r = cpu.r
    n4, m = op >> 12, (op >> 4) & 15
    sizes = (1, 2, 4)
    if n4 == 6 and (op & 15) in (0, 1, 2, 4, 5, 6):  # MOV.x @Rm,Rn and @Rm+,Rn
        return r[m], sizes[op & 3]
    if n4 == 0 and (op & 15) in (0xC, 0xD, 0xE):  # MOV.x @(R0,Rm),Rn
        return (r[0] + r[m]) & 0xFFFFFFFF, sizes[(op & 15) - 0xC]
    if n4 == 5:  # MOV.L @(disp,Rm),Rn
        return (r[m] + (op & 15) * 4) & 0xFFFFFFFF, 4
    if op >> 8 in (0x84, 0x85):  # MOV.B and MOV.W @(disp,Rm),R0
        size = 1 if op >> 8 == 0x84 else 2
        return (r[m] + (op & 15) * size) & 0xFFFFFFFF, size
    if op >> 8 in (0xC4, 0xC5, 0xC6):  # MOV.x @(disp,GBR),R0
        size = sizes[(op >> 8) - 0xC4]
        return (cpu.gbr + (op & 0xFF) * size) & 0xFFFFFFFF, size
    raise ValueError(f"no load at 0x{pc:08x}: {op:04x}")


def faulty_read(bd, pc, flip):
    """Executes the load at pc with each byte it reads XORed with flip, what is stored left as it
    was: memory is changed around the load, a register is written around it."""
    address, size = load_target(bd, pc)
    original = bd.peek(address, size)
    flipped = bytes(byte ^ flip for byte in original)
    if address & 0x08000000 and (address >> 24) & 7 in (1, 7):  # the buffer RAM and the on-chip RAM
        bd.poke(address, flipped)
        bd.step()
        bd.poke(address, original)
    else:
        bd.write(address, size, int.from_bytes(flipped, "big"))
        bd.step()
        bd.write(address, size, int.from_bytes(original, "big"))


def run_startup(bd, fault_pc=None, transient=False, missing=0, stop_at_choice=False):
    """Runs from the declared start to an end, answering the devices on the way. A fault at
    fault_pc stays, or with transient comes on the first attempt alone. Returns where the run ended
    and the attempts started."""
    ends = {FIRST_TASK, MONITOR, RETURN} | ({CHOICE} if stop_at_choice else set())
    bd.add_stop(*ends, ATTEMPT, STARTUP_CARD_TEST, *PORT_READS)
    if fault_pc is not None:
        bd.add_stop(fault_pc)
    attempts, from_stop = 0, False
    while True:
        exit_reason, pc = bd.run(100_000_000, from_stop)
        if exit_reason != binding.EXIT_STOP:
            raise RunError(f"exit {exit_reason} at 0x{pc:08x}: {bd.error()}")
        from_stop = True
        faulted = pc == fault_pc and (not transient or attempts == 1)
        if pc == ATTEMPT:
            attempts += 1
        if pc in PORT_READS:
            # A fault on a read of the data port changes the word the port gives.
            bd.host_port_push([PORT_READS[pc] ^ (0x0101 if faulted else 0)])
        elif faulted:
            faulty_read(bd, pc, 0x10 if pc in REGISTER_CHECKS else 0x01)
            from_stop = False
        if pc == STARTUP_CARD_TEST:
            answer_startup_card_test(bd, missing)
        if pc in ends:
            return pc, attempts


def handoff(case, bd):
    """The first task's start: its registers, its record and frame, the ready chain in the order
    startup builds it and what startup leaves in the shared state."""
    c = bd.cpu()
    case.check(c.pc == FIRST_TASK and c.r[15] == 0x0F000CB0 and c.sr == 0x20 and c.r[14] == 0 and c.vbr == 0
               and c.gbr == 0x05FFFF00 and c.pr == 0x0D90, "the first task's registers")
    case.check(bd.peek32(0x0F0001D4) == 0x0F000008 and bd.peek8(0x0F000009) == 5
               and bd.peek32(0x0F000010) == 0x0F000CA8 and bd.peek32(0x0F000018) == 0, "the current record and its frame")
    case.check(bd.peek32(0x0F000CA8) == 0x63DC and bd.peek32(0x0F000CAC) == 0x20, "the first frame's PC and SR")
    p = bd.peek32(0x0F0001D8)
    for ident in (2, 4, 12, 13, 7, 9, 8, 5, 6, 14):
        ok = p == bd.peek32(0x1464 + 4 * ident) and bd.peek8(p) == ident and bd.peek8(p + 1) == 0
        if not case.check(ok, f"the ready chain at task {ident}"):
            return
        p = bd.peek32(p + 16)
    case.check(p == 0, "the ready chain's end")
    case.check(all(bd.peek32(0x0F0001D8 + 4 * slot) == 0 for slot in range(1, 12)), "the other chains empty")
    case.check(bd.peek32(0x0F000004) == 0 and bd.peek8(0x0F000258) == 0xFF
               and all(bd.peek32(a) == 0 for a in (0x0F000208, 0x0F00020C, 0x0F000210, 0x0F000214, 0x0F000218))
               and bd.peek16(0x0F000786) == 0, "the shared state startup leaves")
    case.check(not bd.log(binding.LOG_EXCEPTION), "the first task entered by RTE with no exception taken")


def run_rom(revision, context):
    suite = Suite(f"startup-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered, ends = set(), set()

    def finish(case, bd, end, start="reset", **figures):
        case.info["start"] = start
        pins.case(case, exitPc=f"{end:08x}", instructions=bd.instructions, **figures)
        covered.update(bd.coverage(0, 0x10000))
        ends.add(end)
        bd.close()

    def attempt(case, body):
        try:
            body()
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")

    # Reset to the first task, the card in and passing its test.
    case = suite.case("reset-to-first-task")

    def first_task():
        bd = new_board(image)
        # The buffer RAM probe's last word, past the buffer's end.
        bd.add_watch(0x09080000, 0x09080002)
        end, attempts = run_startup(bd)
        handoff(case, bd)
        probe = [e for e in bd.log() if e.kind in (binding.LOG_READ, binding.LOG_WRITE)]
        reads = sum(e.size for e in probe if e.kind == binding.LOG_READ)
        writes = sum(e.size for e in probe if e.kind == binding.LOG_WRITE)
        case.check(attempts == 1 and bd.peek32(0x0F000000) == 0 and bd.peek8(0x0F00027D) == 2
                   and reads == 2 and writes == 2,
                   "one attempt, no diagnostic bit, the card present, one word read and written past the buffer")
        finish(case, bd, end)
    attempt(case, first_task)

    case = suite.case("reset-to-monitor-boundary")

    def monitor():
        bd = new_board(image, flags=binding.TEST_LOW)
        end, _ = run_startup(bd)
        c = bd.cpu()
        case.check(end == MONITOR and c.r[15] == 0x0F001000 and c.r[14] == 0 and c.vbr == 0
                   and c.gbr == 0x05FFFF80 and bd.peek32(0x0F0001D4) == 0 and bd.peek32(0x0F000004) == 0,
                   "the monitor's entry with no task set up")
        finish(case, bd, end)
    attempt(case, monitor)

    for fault in FAULTS:
        case = suite.case(f"persistent-read-fault-{fault:08x}")

        def persistent(case=case, fault=fault):
            bd = new_board(image)
            end, attempts = run_startup(bd, fault_pc=fault)
            handoff(case, bd)
            case.check(attempts == 3 and (bd.peek8(0x0F00027D) & 0x80) != 0 and bd.peek32(0x0F000000) != 0,
                       "three attempts, the hardware error bit and a diagnostic bit set")
            # Which bit is the fault's own: pinned.
            finish(case, bd, end, diagnostics=f"{bd.peek32(0x0F000000):08x}")
        attempt(case, persistent)

    case = suite.case("transient-read-fault-0000087a")

    def transient():
        bd = new_board(image)
        end, attempts = run_startup(bd, fault_pc=0x87A, transient=True)
        handoff(case, bd)
        case.check(attempts == 2 and bd.peek32(0x0F000000) == 0 and bd.peek8(0x0F00027D) == 2,
                   "the second attempt's results in place of the first's")
        finish(case, bd, end)
    attempt(case, transient)

    for mask in range(1, 16):
        case = suite.case(f"external-mask-{mask}")

        def external(case=case, mask=mask):
            bd = new_board(image)
            end, attempts = run_startup(bd, missing=mask, stop_at_choice=True)
            c = bd.cpu()
            case.check(end == CHOICE and attempts == 1 and bd.peek32(0x0F000000) == mask * 16
                       and bd.peek8(0x0F00027D) == 0 and c.r[14] == 0 and c.vbr == 0,
                       "the card mask in the diagnostic word and no card present")
            finish(case, bd, end)
        attempt(case, external)

    case = suite.case("sum-includes-compensation-word")

    def checksum():
        changed = bytearray(image)
        changed[0x427] ^= 1
        bd = new_board(bytes(changed))
        start_cpu(bd, pc=0x06F0)
        end, _ = run_startup(bd)
        expected = sum(int.from_bytes(changed[p:p + 4], "big") for p in range(0, 0x10000, 4)) & 0xFFFFFFFF
        case.check(end == RETURN and expected != 0 and bd.peek32(0x0F000004) == expected,
                   "the sum of the whole ROM, its compensation longword included")
        finish(case, bd, end, "0x06f0")
    attempt(case, checksum)

    for ident in (3, 14):
        case = suite.case(f"task-init-id-{ident}")

        def task_init(case=case, ident=ident):
            bd = new_board(image)
            start_cpu(bd, pc=0x1058)
            c = bd.cpu()
            c.r[1] = ident
            bd.set_cpu(c)
            end, _ = run_startup(bd)
            record = bd.peek32(0x1464 + 4 * ident)
            c = bd.cpu()
            case.check(end == RETURN and bd.peek32(record) == ident * 0x1000000 and bd.peek32(record + 4) == 0
                       and bd.peek32(record + 12) == 0 and bd.peek32(record + 16) == 0
                       and bd.peek32(record + 20) == 0, "the record set up")
            case.check(c.r[14] == 0xB100000E, "r14 left as it was")
            if ident == 3:
                case.check(bd.peek32(record + 8) == 0xA5A5A5A5, "no stack, so the saved SP is left as it was")
            else:
                case.check(bd.peek32(record + 8) == 0x0F000FF8 and bd.peek32(0x0F000FF8) == 0x1BE0
                           and bd.peek32(0x0F000FFC) == 0x20 and c.r[12] == 0x9D2 and c.r[13] == 0x9D2,
                           "task 14's frame, and an empty range to clear")
            finish(case, bd, end, "0x1058")
        attempt(case, task_init)

    startup_pcs = areas.pcs(STARTUP)
    pins.total("distinctPcs", len(covered & startup_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(startup_pcs - covered)])
    pins.total("exitPcs", [f"{p:08x}" for p in sorted(ends)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
