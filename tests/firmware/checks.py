"""What a test allows a run: the code it may execute, and the memory and the device registers it
may write. A run that leaves the code, or writes the on-chip RAM or the buffer RAM outside its
areas, ends with the board's error, which fails the case. The board does not hold writes to the
device registers to the areas: they are watched, so a case can count and order a run's accesses to
them, and a test fails a case whose run wrote a register outside them.

The allowances come in layers, each adding to the one before it: the tasks' setup first, then the
host's commands, group E, the disc check, the drive, playback, reads, data transfer, sector data, the
file system and the buffer. The sector correction's layer adds to sector data's, the subcode's to data
transfer's and the message services' to the commands' alone. A test names the layer it runs on.
"""
from cdblock import binding

from . import areas
from .state import RETURN, TARGET

# The device registers whose accesses a run logs: the SH7034's, the interface chip's and the card's.
IO = [(0x05FFFEC0, 0x06000000), (0x0A000000, 0x0A000020), (0x0A100000, 0x0A100022), (0x0A180000, 0x0A180002)]
# Where a run from the tasks' setup stops: task 8's entry, the return address, the scheduler with no
# task ready (0x10f4), two more of its ends (0x1164, 0x116c) and the supplied pointer's target.
STOPS = (0xA010, RETURN, 0x10F4, 0x1164, 0x116C, TARGET)
# The tasks' entries in the order startup's chain runs them, task 8's last.
TASK_ENTRIES = (0x63DC, 0x5E68, 0x56F8, 0x6990, 0x6FC8, 0x77B2, 0xBA46, 0xA010)
# The tasks' setup may run the scheduler's selection and dispatch beside its own code, and write the
# on-chip RAM, two parts of the firmware's state in the buffer RAM and HIRQ.
SETUP_BESIDE = [(0x10A8, 0x1106), (0x1118, 0x1130), (0x11AA, 0x11AE)]
SETUP_WRITES = [(0x0F000000, 0x0F001000), (0x09074210, 0x09074E10), (0x0907ADB0, 0x0907ADD0),
                (0x0A00001E, 0x0A000020)]

# The code a test puts in the buffer RAM for the tasks to run, and the disc extension's words that
# lead the tasks to it.
TASK_CODE, TASK_WORDS = (0x09076100, 0x09077000), (0x09075800, 0x09075840)

# Each layer: its name, its areas, the code it allows beside them and the memory it adds. A fifth
# entry names the layer it adds to, where that is not the one before it.
LAYERS = [
    # The whole scheduler. The MPEG state in the buffer RAM, the card register task 8 sets, the
    # interface chip's registers and what else the commands write.
    ("commands", ("task8", "task5", "task6", "commands"), areas.ranges("scheduler"),
     [(0x090752A0, 0x090753EC), (0x0A10001A, 0x0A10001C), (0x0A000004, 0x0A00000C), (0x0A00001A, 0x0A00001C),
      (0x05FFFF86, 0x05FFFF88), (0x09000000, 0x09000204), (0x09000210, 0x09000230), (0x05FFFEC2, 0x05FFFEC3),
      (0x05FFFF23, 0x05FFFF25), (0x0A000010, 0x0A000018)]),
    # The lock services. ITU4's TIER, TSR and GRA.
    ("group_e", ("group_e", "sector"), areas.ranges("locks"),
     [(0x0907ADD0, 0x0907ADD3), (0x05FFFF34, 0x05FFFF36), (0x05FFFF38, 0x05FFFF3A)]),
    # The header parser, the loaders and the payload decoder. The scramble buffer and frames, the
    # bit counter, the disc extension's buffer and the expansion area.
    ("disc", ("disc",), areas.ranges("header", "loaders", "decoder"),
     [(0x09077C0C, 0x0907AAE0), (0x0907ADD3, 0x0907ADD4), (0x09075800, 0x09077C00), (0x0907B000, 0x09080000)]),
    # SCR0, TDR0 and SSR0, TSR3, the PB6 output byte, IPRA..IPRD and the second TOC copy.
    ("drive", ("drive",), [],
     [(0x05FFFEC2, 0x05FFFEC5), (0x05FFFF25, 0x05FFFF26), (0x05FFFFC3, 0x05FFFFC4), (0x05FFFF84, 0x05FFFF8C),
      (0x09000200, 0x09000210)]),
    # The startup routines a restart calls. ITU0..2's TIER and TSR, TIOR4, DMAOR, CHCR0..3 and the
    # interface words 0x0a000002 and 0x0a00000c.
    ("playback", ("playback",), [(0x06BC, 0x06E4), (0x1058, 0x109C), (0x2388, 0x23B8)],
     [(0x05FFFF06, 0x05FFFF08), (0x05FFFF10, 0x05FFFF12), (0x05FFFF1A, 0x05FFFF1C), (0x05FFFF33, 0x05FFFF34),
      (0x05FFFF48, 0x05FFFF4A), (0x05FFFF4E, 0x05FFFF50), (0x05FFFF5E, 0x05FFFF60), (0x05FFFF6E, 0x05FFFF70),
      (0x05FFFF7E, 0x05FFFF80), (0x0A000002, 0x0A000004), (0x0A00000C, 0x0A00000E)]),
    # DAR0, TCR0, GRB4 and the sector slots.
    ("read", ("read",), [],
     [(0x05FFFF44, 0x05FFFF48), (0x05FFFF4A, 0x05FFFF4C), (0x05FFFF3A, 0x05FFFF3C), (0x09000230, 0x09074210)]),
    # SAR1, DAR1 and TCR1.
    ("transfer", ("transfer",), [], [(0x05FFFF50, 0x05FFFF58), (0x05FFFF5A, 0x05FFFF5C)]),
    ("sectordata", ("sectordata",), [], []),
    # The file system, the buffer commands and task 1's sector correction: code alone.
    ("filesystem", ("filesystem",), [], []),
    ("buffer", ("buffer",), [], []),
    ("correction", ("correction",), [], [], "sectordata"),
    # The ring of 32 subcode packs.
    ("subcode", ("subcode",), [], [(0x09074E10, 0x09075110)], "transfer"),
    # The lock services, the diagnostic trap's entry and the test's task code, which writes the
    # words that lead to it.
    ("messages", ("messages",), areas.ranges("locks") + [(0x1BF8, 0x1BFE), TASK_CODE], [TASK_WORDS], "commands"),
]


def layer(name):
    """The code and the writable memory of the layer named and of those it adds to."""
    layers, before = {}, None
    for this, own, beside, added, *base in LAYERS:
        layers[this] = (own, beside, added, base[0] if base else before)
        before = this
    code, writes = areas.ranges("tasks") + SETUP_BESIDE, list(SETUP_WRITES)
    while name is not None:
        own, beside, added, name = layers[name]
        code += areas.ranges(*own) + beside
        writes += added
    return code, writes


def allow(bd, code, writes):
    """Replaces what the board allows a run with code and writes."""
    bd.clear_checks()
    for start, end in code:
        bd.add_code_range(start, end)
    for start, end in writes:
        bd.add_write_area(start, end)


def watch(bd, ranges):
    for start, end in ranges:
        bd.add_watch(start, end)


def accesses(bd, kind, ranges=IO, start=0):
    """The logged accesses of one kind in ranges, from log index start."""
    return [e for e in bd.log(kind, start) if areas.inside(e.address, ranges)]


def stray_writes(bd, writes):
    """The logged writes to the device registers that no one of writes holds whole, each as its PC
    and its address."""
    def allowed(e):
        return any(start <= e.address and e.address + e.size <= end for start, end in writes)
    return [f"0x{e.pc:04x} to 0x{e.address:08x}" for e in accesses(bd, binding.LOG_WRITE) if not allowed(e)]


def stray_reads(bd, readable):
    """The logged reads with a byte outside readable, each as its PC and its address."""
    return [f"0x{e.pc:04x} at 0x{e.address:08x}" for e in bd.log(binding.LOG_READ)
            if not all(areas.inside(a, readable) for a in range(e.address, e.address + e.size))]


def tally(entries):
    """The bytes accessed."""
    return sum(e.size for e in entries)
