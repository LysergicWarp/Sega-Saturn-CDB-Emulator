"""A run's instructions, read back from the board's trace, for the cases that need the state an
instruction started with or a count of one kind of instruction.
"""
import os
import tempfile
from collections import namedtuple

# An instruction: its number since reset, its PC and opcode, the SR and SP it started with, and
# whether it sat in a delay slot.
Step = namedtuple("Step", "number pc opcode sr sp slot")

# LDC Rm,SR, LDC.L @Rm+,SR and RTE.
SR_LOADS = ((0xF0FF, 0x400E), (0xF0FF, 0x4007), (0xFFFF, 0x002B))


def traced(bd, run):
    """Calls run() with the board's trace open. Returns its value and the instructions executed."""
    handle, path = tempfile.mkstemp(suffix=".trace")
    os.close(handle)
    bd.trace_open(path)
    try:
        value = run()
        bd.trace_close()
        steps = []
        with open(path) as trace:
            next(trace)
            for line in trace:
                if not line.startswith("#"):
                    f = line.rstrip("\n").split("\t")
                    steps.append(Step(int(f[0]), int(f[1], 16), int(f[2], 16), int(f[3], 16), int(f[4], 16),
                                      f[-1] == "slot"))
    finally:
        bd.trace_close()
        os.unlink(path)
    return value, steps


def sr_loads(steps):
    """The instructions that load SR, after each of which the CPU may accept an interrupt its mask
    held off."""
    return sum(any(s.opcode & mask == value for mask, value in SR_LOADS) for s in steps)
