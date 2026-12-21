"""Reset to the idle loop on CDB104 and CDB105, the state the command tests start from.

One case runs from the declared start through startup and the tasks' setups to the idle loop, a
card in and passing the startup card test. Pinned: the instructions it takes, the CPU's registers at
the idle loop, and the SHA-1 of the on-chip RAM and of the buffer RAM there. A change that moves the
idle state shows here, apart from the tests that go on from it.
"""
import hashlib

from cdblock import cdb105
from cdblock.host import RunError

from .areas import REVISIONS
from .common import EmulatorError, Suite
from .pins import Pins
from .state import idle_board


def run_rom(revision, context):
    suite = Suite(f"idle-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    pins = Pins(suite, context.write_pins)
    case = suite.case("reset-to-idle")
    case.info["start"] = "reset"
    try:
        bd = idle_board(context.dumps.rom(revision))
        c = bd.cpu()
        registers = {f"r{n}": f"{c.r[n]:08x}" for n in range(16)}
        registers.update((name, f"{getattr(c, name):08x}") for name in ("pr", "sr", "gbr", "vbr", "mach", "macl"))
        case.check(c.pc == cdb105.IDLE, f"ended at 0x{c.pc:08x}, not the idle loop")
        pins.case(case, exitPc=f"{c.pc:08x}", instructions=bd.instructions, registers=registers,
                  ram=hashlib.sha1(bd.peek(0x0F000000, 0x1000)).hexdigest(),
                  buffer=hashlib.sha1(bd.peek(0x09000000, 0x80000)).hexdigest())
        bd.close()
    except (RunError, EmulatorError) as error:
        case.check(False, f"failed: {error}")
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in REVISIONS]
