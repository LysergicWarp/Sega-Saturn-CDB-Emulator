"""Task 8's setup and message dispatch on CDB104 and CDB105: the MPEG state cleared, the card
register set, the wait for a message, and the dispatch of one through the task's table.

- Reset runs on through the first eight tasks' setups and waits to task 5's entry, the devices
  answered as in the startup test.
- The other cases enter the firmware on a new board from a declared state: the helper that clears
  the MPEG state, task 8's entry with task 5 ready, and the scheduler with one message waiting for
  task 8, once for each entry of the dispatch table, for the longword after it and with the disc
  extension's task 8 word set.
- From the first task on a run is allowed the code of the tasks' setup, this area and the
  scheduler, and the memory they write. Its stores and its accesses to the device registers are
  logged.
- Pinned: where each case ends, its instructions and the exceptions it enters, and the area's
  instructions the cases reach, which is all of them.
"""
from cdblock import binding, host
from cdblock.host import RunError

from . import areas
from .checks import (IO, SETUP_BESIDE, SETUP_WRITES, STOPS, TASK_ENTRIES, accesses, allow, stray_writes, tally,
                     watch)
from .common import EmulatorError, Suite, board
from .pins import Pins
from .startup import BESIDE, FIRST_TASK
from .state import (CARD_ROM, CURRENT, HEADS, RETURN, STARTUP_CARD_TEST, STARTUP_PORT_WORDS, TARGET,
                    answer_startup_card_test, entered, fill, frame, mailbox, poke32, record, start_cpu)

TASK5 = 0x4594
ENDS = (set(STOPS) - {0xA010}) | {TASK5}
INTERFACE = areas.ranges("interface")
CODE = areas.ranges("runtime") + INTERFACE + SETUP_BESIDE
# The MPEG state the helper clears, in the on-chip RAM and in the buffer RAM.
INTERNAL, BUFFER = (0x0F000840, 0x0F0008A0), (0x090752A0, 0x090753EC)
# The card register task 8 sets.
CARD_REGISTER = 0x0A10001A
WRITES = SETUP_WRITES + [BUFFER, (CARD_REGISTER, CARD_REGISTER + 2)]
MEMORY = [(0x0F000000, 0x0F001000), (0x09000000, 0x09080000)]
# The clearing helper's two stores.
CLEAR_STORES = (0xA4D8, 0xA4E6)
# Task 8's dispatch table: six entries, and the longword after them, which offset 24 reads.
DISPATCH_TABLE, DISPATCH_ENTRIES = 0xA034, 7


class Run:
    """A case's run to one of its ends, with what it logged."""

    def __init__(self, bd, ends=ENDS):
        self.bd = bd
        allow(bd, CODE, WRITES)
        watch(bd, IO + MEMORY)
        self.entries = []

        def entry(b):
            self.entries.append((b.peek8(b.peek32(CURRENT)), len(b.log(binding.LOG_EXCEPTION))))
        self.exit = host.run_to(bd, ends, {pc: entry for pc in TASK_ENTRIES})
        self.cpu = bd.cpu()
        self.traps = len(bd.log(binding.LOG_EXCEPTION))
        writes = bd.log(binding.LOG_WRITE)
        self.clear_stores = [e.address for e in writes if e.pc in CLEAR_STORES]
        self.device_writes = [(e.address, e.size, e.value) for e in writes
                              if areas.inside(e.address, IO) and areas.inside(e.pc, INTERFACE)]
        self.io_reads = tally(accesses(bd, binding.LOG_READ))
        self.io_writes = tally(accesses(bd, binding.LOG_WRITE))
        self.visited = set(bd.coverage(0, 0x10000))


def cleared(case, result):
    bd = result.bd
    case.check(not any(bd.peek(INTERNAL[0], INTERNAL[1] - INTERNAL[0])), "the on-chip MPEG state clear")
    case.check(not any(bd.peek(BUFFER[0], BUFFER[1] - BUFFER[0])), "the buffer's MPEG state clear")
    expected = [0x0F00089C - 4 * i for i in range(24)] + [0x090753E8 - 4 * i for i in range(83)]
    case.check(len(result.clear_stores) == 107, f"107 longword stores: {len(result.clear_stores)}")
    case.check(result.clear_stores == expected, "the stores in descending order")


def device(case, result):
    case.check(result.device_writes == [(CARD_REGISTER, 2, 0x7FFF)],
               f"one word written to the card register: {result.device_writes}")


def handed_off(case, result):
    bd, c = result.bd, result.cpu
    case.check(result.exit == TASK5 and bd.peek32(CURRENT) == record(bd, 5) and bd.peek8(record(bd, 5) + 1) == 5,
               "task 5 current and running")
    case.check(c.r[15] == 0x0F000BA0 and c.sr == 0x20 and c.pr == 0x0ED2, "task 5's stack, SR and PR")
    r = record(bd, 8)
    case.check(bd.peek8(r + 1) == 1 and bd.peek8(r + 7) == 0 and bd.peek8(r + 6) == 0
               and bd.peek32(r + 8) == 0x0F000DD8 and bd.peek32(0x0F000DD8) == 0xA024
               and bd.peek32(0x0F000DDC) == 0x21, "task 8 waiting for a message, its dispatch and SR 0x21 saved")
    case.check(not result.visited & {0x1130, 0x0F72, 0x1B06, 0x9904},
               "no message taken or posted and no extension code run")


def task8_message(bd, word):
    """Task 8 resuming at the scheduler with one message in its mailbox."""
    bd.poke(record(bd, 8), bytes([8]))
    frame(bd, 8, 0x0F000DE0, 0xA024, 1)
    cpu = bd.cpu()
    cpu.r[13] = record(bd, 8)
    bd.set_cpu(cpu)
    bd.poke(record(bd, 8) + 7, bytes([1]))
    poke32(bd, mailbox(bd, 8), word)


def reset_through_waits(case, bd):
    fill(bd)
    start_cpu(bd)
    for start, end in areas.ranges("startup") + BESIDE:
        bd.add_code_range(start, end)
    bd.host_port_push(STARTUP_PORT_WORDS)
    host.run_to(bd, [FIRST_TASK], {STARTUP_CARD_TEST: answer_startup_card_test})
    result = Run(bd)
    handed_off(case, result)
    cleared(case, result)
    device(case, result)
    case.check(result.traps == 8 and len(result.entries) == 8, f"eight waits: {result.entries}")
    case.check(result.entries == [(ident, i) for i, ident in enumerate((1, 2, 4, 12, 13, 7, 9, 8))],
               "the tasks in the startup chain's order, a wait between each")
    case.check(bd.peek32(HEADS) == record(bd, 6), "task 6 at the ready chain's head")
    case.check(result.io_reads == 0 and result.io_writes == 2, "no device register read, one word written")
    c = result.cpu
    case.check(c.gbr == 0x05FFFF00 and c.r[14] == 0 and c.vbr == 0, "GBR, r14 and VBR as startup left them")
    return result


def clear_dirty_state(case, bd):
    entered(bd, 0xA4D0)
    fill(bd)
    before = bd.cpu()
    result = Run(bd)
    cleared(case, result)
    c = result.cpu
    case.check(result.exit == RETURN and c.pr == before.pr and c.r[15] == before.r[15], "the helper returned")
    ram, buffer = bd.peek(0x0F000000, 0x1000), bd.peek(0x09000000, 0x80000)
    case.check(all(b == 0xA5 for i, b in enumerate(ram) if not 0x840 <= i < 0x8A0), "nothing else cleared on chip")
    case.check(all(b == 0xA5 for i, b in enumerate(buffer) if not 0x752A0 <= i < 0x753EC),
               "nothing else cleared in the buffer")
    case.check(all(c.r[n] == before.r[n] for n in range(1, 15) if n not in (11, 12)), "the other registers kept")
    case.check(c.r[0] == 0 and c.r[11] == 0x090752A0 and c.r[12] == 0x090752A0 and c.sr == before.sr | 1
               and c.gbr == before.gbr and c.vbr == before.vbr and c.mach == before.mach
               and c.macl == before.macl and result.io_reads == 0 and result.io_writes == 0,
               "r0, r11 and r12 used, T set, no device register accessed")
    return result


def declared_ready_task5(case, bd):
    entered(bd, 0xA010)
    bd.poke(record(bd, 8), bytes([8]))
    bd.poke(record(bd, 5), bytes([5]))
    poke32(bd, CURRENT, record(bd, 8))
    cpu = bd.cpu()
    cpu.r[15], cpu.sr, cpu.pr = 0x0F000DE0, 0x20, 0x13579BDF
    bd.set_cpu(cpu)
    frame(bd, 5, 0x0F000BA0, TASK5)
    poke32(bd, HEADS, record(bd, 5))
    bd.poke(INTERNAL[0], b"\xa5" * (INTERNAL[1] - INTERNAL[0]))
    bd.poke(BUFFER[0], b"\xa5" * (BUFFER[1] - BUFFER[0]))
    before = bd.cpu()
    result = Run(bd)
    handed_off(case, result)
    cleared(case, result)
    device(case, result)
    c = result.cpu
    case.check(result.traps == 1 and result.io_reads == 0 and result.io_writes == 2 and c.r[14] == before.r[14]
               and c.gbr == before.gbr and c.vbr == before.vbr, "one wait, one word written, r14, GBR and VBR kept")
    return result


def message_offset(index, target):
    def body(case, bd):
        entered(bd, 0x1118)
        task8_message(bd, 0x0850AB00 | index * 4)
        before = bd.cpu()
        result = Run(bd, ENDS | {target})
        c = result.cpu
        case.check(result.exit == target and c.r[11] == 0x0850AB00 | index * 4 and c.r[0] == index * 4,
                   "the message's low byte as the table offset, its other bytes not used")
        case.check(bd.peek32(mailbox(bd, 8)) == 0 and bd.peek8(record(bd, 8) + 7) == 0
                   and c.r[15] == 0x0F000DE0 and c.sr == 0x20 and c.pr == before.pr
                   and c.r[14] == before.r[14] and c.vbr == 0, "the message taken before the jump")
        case.check(result.io_reads == 0 and result.io_writes == 0, "no device register accessed")
        return result
    return body


def disc_hook(case, bd):
    entered(bd, 0x1118)
    task8_message(bd, 0x08071204)
    poke32(bd, 0x09075820, TARGET)
    result = Run(bd)
    case.check(result.exit == TARGET and result.cpu.r[11] == 0x08071204 and bd.peek32(mailbox(bd, 8)) == 0
               and 0xA024 not in result.visited and bd.peek8(0x0F0002FF) == 0,
               "the disc extension's task 8 word taken in place of the ROM's dispatch")
    return result


def run_rom(revision, context):
    suite = Suite(f"interface-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    targets = [int.from_bytes(image[DISPATCH_TABLE + 4 * n:DISPATCH_TABLE + 4 * n + 4], "big")
               for n in range(DISPATCH_ENTRIES)]
    # Each case: its name, where it starts and its body.
    cases = [("reset-through-eight-waits", "reset", reset_through_waits),
             ("clear-dirty-state", "0xa4d0", clear_dirty_state),
             ("entry-with-declared-ready-task5", "0xa010", declared_ready_task5)]
    cases += [(f"message-offset-{index * 4}", "0x1118", message_offset(index, target))
              for index, target in enumerate(targets)]
    cases.append(("task8-disc-hook-before-dispatch", "0x1118", disc_hook))
    for name, start, body in cases:
        case = suite.case(name)
        case.info["start"] = start
        bd = board(image, card_rom=CARD_ROM)
        try:
            result = body(case, bd)
            covered.update(result.visited)
            stray = stray_writes(bd, WRITES)
            case.check(not stray, f"a device register written outside the allowed ones: {stray[:4]}")
            pins.case(case, exitPc=f"{result.exit:08x}", instructions=bd.instructions, traps=result.traps)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        bd.close()
    interface_pcs = areas.pcs(INTERFACE)
    pins.total("distinctPcs", len(covered & interface_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(interface_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
