"""The states the firmware tests start from, and the devices' answers on the way through startup.

A test declares its start: the memory filled and the registers holding marker values, so a value the
firmware reads before it writes it shows in the result.
"""
from cdblock import binding, cdb105, host

from .common import board

MASK = 0xFFFFFFFF
# Where a routine entered on its own returns to: an address in the buffer RAM, a stop of its run.
RETURN = 0x09070000

# Where a pointer a case supplies leads: an address in the buffer RAM, a stop of its run.
TARGET = 0x09076000
# The current task's record pointer and the first ready chain's head, in the on-chip RAM.
CURRENT, HEADS = 0x0F0001D4, 0x0F0001D8

# Startup's interface data test sends two longwords through the transfer FIFO and reads them back
# as four words from the data port.
STARTUP_PORT_WORDS = (0xAA55, 0x55AA, 0xAA55, 0x55AA)
# The startup card test has written 0x6c to 0x0a100002, armed DMA channels 2 and 3 to move two words
# each on the card's data requests and enabled the captures. It waits from here, then reads the
# results.
STARTUP_CARD_TEST = 0xA3B8
# A card answers with data requests on both lines past the channels' two words, which leaves the
# capture flags set, and with its video interrupt.
STARTUP_CARD_REQUESTS = 3
# A card is in. Startup reads nothing of its ROM.
CARD_ROM = bytes(16)


def fill(bd, ram=0xA5, buffer=0xA5):
    """Fills the on-chip RAM and the buffer RAM."""
    bd.poke(0x0F000000, bytes([ram]) * 0x1000)
    bd.poke(0x09000000, bytes([buffer]) * 0x80000)


def start_cpu(bd, pc=None, pr=RETURN):
    """The CPU at a declared start: r0..r14 0xb1000000 + n, SP from the reset vectors and PC too
    unless pc names an entry, SR 0xf0, GBR and VBR values the firmware does not use, PR the return
    address."""
    cpu = bd.cpu()
    for n in range(15):
        cpu.r[n] = 0xB1000000 + n
    cpu.pc = bd.peek32(0) if pc is None else pc
    cpu.r[15] = bd.peek32(4)
    cpu.sr, cpu.pr, cpu.vbr, cpu.gbr, cpu.delay = 0xF0, pr, 0x12345678, 0x34567890, 0
    bd.set_cpu(cpu)


def poke32(bd, address, value):
    bd.poke(address, (value & MASK).to_bytes(4, "big"))


def set_registers(bd, **values):
    """Sets the CPU's registers by name, the general ones as r0 to r15."""
    cpu = bd.cpu()
    for name, value in values.items():
        if name[0] == "r" and name[1:].isdigit():
            cpu.r[int(name[1:])] = value
        else:
            setattr(cpu, name, value)
    bd.set_cpu(cpu)


def record(bd, ident):
    """A task's record, from the ROM's table of them."""
    return bd.peek32(0x1464 + 4 * ident)


def mailbox(bd, ident):
    """A task's mailbox, from the ROM's table of them."""
    return bd.peek32(0x1428 + 4 * ident)


def entered(bd, entry):
    """A routine entered on its own, on a new board with its memory clear: r0..r14 0xc1000000 + n,
    the stack at 0x0f000cb0, SR 0x3f3, PR the return address, the records of tasks 1, 2, 4, 7, 9,
    12 and 13 holding their IDs and task 1 current."""
    cpu = bd.cpu()
    for n in range(15):
        cpu.r[n] = 0xC1000000 + n
    cpu.pc, cpu.r[15], cpu.sr, cpu.pr, cpu.delay = entry, 0x0F000CB0, 0x3F3, RETURN, 0
    cpu.vbr, cpu.gbr, cpu.mach, cpu.macl = 0, 0x0F000300, 0x12345678, 0x98765432
    bd.set_cpu(cpu)
    for ident in (1, 2, 4, 7, 9, 12, 13):
        bd.poke(record(bd, ident), bytes([ident]))
    poke32(bd, CURRENT, record(bd, 1))


def frame(bd, ident, top, destination, kind=0):
    """A task's saved frame: its state byte, the frame below top, and in it the PC and SR 0x20."""
    p = record(bd, ident)
    bd.poke(p + 1, bytes([kind]))
    poke32(bd, p + 8, top - 8)
    poke32(bd, top - 8, destination)
    poke32(bd, top - 4, 0x20)


def answer_startup_card_test(bd, missing=0):
    """The card's side of the startup card test. missing holds the bits of the test's mask to
    leave out: 1 the register's readback, 2 the video data requests, 4 the video interrupt, 8 the
    audio data requests."""
    if missing & 1:
        bd.write(0x0A100002, 2, 0x006C ^ 1)
    if not missing & 2:
        bd.card_request(binding.CARD_VIDEO, STARTUP_CARD_REQUESTS)
    if not missing & 4:
        bd.card_interrupt(binding.CARD_VIDEO)
    if not missing & 8:
        bd.card_request(binding.CARD_AUDIO, STARTUP_CARD_REQUESTS)


def idle_board(image):
    """A board run from the declared start to the firmware's idle loop: a card in and passing the
    startup card test, the data port holding the four words of startup's interface data test."""
    bd = board(image, card_rom=CARD_ROM)
    fill(bd)
    start_cpu(bd)
    bd.host_port_push(STARTUP_PORT_WORDS)
    host.run_to(bd, [cdb105.IDLE], {STARTUP_CARD_TEST: answer_startup_card_test})
    return bd
