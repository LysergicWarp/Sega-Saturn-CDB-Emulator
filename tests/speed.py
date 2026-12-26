"""python -m tests.speed: the time the emulator's library takes for an instruction, on fixed runs.

usage:
  python -m tests.speed [--dumps DIR] [--base LIB] [--repeats N] [RUN ...]

RUN is one of those below, all of them by default. Each has the clock on. The loops need no dump:
- ram-plain, buffer-plain: register instructions, in the on-chip RAM and in the buffer DRAM.
- ram-data, buffer-data: with two loads and two stores a pass, the data beside the code.
- ram-checked, buffer-checked: the same with 241 code ranges and 17 write areas declared, the loop's
  own last.

The firmware's runs need CDB105 in --dumps, the repository's dumps/ by default, and are skipped
without it. They go as python -m cdblock runs it, strict and with the host skipping the clock on at
the idle loop:
- idle: the idle loop with a silent drive and nothing skipped.
- read: a double speed read into the buffer, the host taking the sectors with 61.
- job: the decompress example's job, whose extension needs the binutils the firmware tests use.

Only the time inside the library's calls that run the board counts, not the Python between them. What
a call from Python costs counts with it, most in read, which makes one about every 13 instructions. A
run is repeated, and one repeat that executes other instructions or passes other cycles than the one
before it fails the run. The figure is the least of the repeats, in nanoseconds for an instruction, as
what disturbs a repeat only adds time. Each repeat has a new process: timings within one agree far
closer than those of two, so repeats in one process would all carry what that process adds.

--base names a second build of the library, such as the one a change starts from. Each repeat then
times both, one after the other. A run more than SLOWER percent slower than the base's gets a line of
its own after the table, which starts with "slower:". A base without one of the functions
cdblock/binding.py declares is not compared.

Exits with 1 when a run fails and with 2 when there is no library to load or no --dumps folder. A
slower run is no failure.
"""
import argparse
import importlib.util
import multiprocessing
import pathlib
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool

from cdblock import binding, cdb105, extension, strict
from cdblock.board import Board, EmulatorError
from cdblock.disc import Disc, Drive
from cdblock.host import EHST, MPED, Host, RunError

from .firmware.common import Dumps

REPOSITORY = pathlib.Path(__file__).resolve().parents[1]
EXAMPLES = REPOSITORY / "examples"
REPEATS = 16
SLOWER = 5
# The calls that run the SH-1, pass the clock or move the host's words. The others read or set the
# board's state, and cost more in the binding than in the library.
RUNNING = ("cdblock_run", "cdblock_run_from_stop", "cdblock_run_cycles", "cdblock_step", "cdblock_clock_advance",
           "cdblock_host_command", "cdblock_host_transfer")

LOOP_INSTRUCTIONS = 10_000_000
RAM, BUFFER = 0x0F000100, 0x09000000
# Where a loop's two longwords lie, past its code.
LOOP_DATA = 0x100
# ADD #1,R0. ADD R0,R1. XOR R1,R2. SHLL R2. SUB R0,R3. CMP/EQ R0,R1. BRA to the first. NOP.
PLAIN = (0x7001, 0x310C, 0x221A, 0x4200, 0x3308, 0x3100, 0xAFF8, 0x0009)
# MOV.L @R4,R0. ADD #1,R0. MOV.L R0,@R4. MOV.L @R5,R1. ADD R0,R1. MOV.L R1,@R5. BRA to the first.
# NOP. A load and a store at a longword address, and one of each at a word address.
DATA = (0x6042, 0x7001, 0x2402, 0x6152, 0x310C, 0x2512, 0xAFF8, 0x0009)
# The ranges declared before a checked loop's own: about as many code ranges as CDB105's profile
# declares, in the ROM, and write areas in the buffer, past the loops.
CODE_RANGES = [(start, start + 0x20) for start in range(0x1000, 0x1000 + 240 * 0x40, 0x40)]
WRITE_AREAS = [(start, start + 0x20) for start in range(0x09070000, 0x09070000 + 16 * 0x40, 0x40)]

SECTOR = 2048
IDLE_CYCLES = 40_000_000
READ_ROUNDS, READ_FRAME_ADDRESS, READ_SECTORS = 8, 1000, 120
CHECK_PARTITION, READ_PARTITION, ACCEPTED = 2, 0, 4
# The job puts its stream through filter 0 and files its output through filter 1, as
# examples/decompress.py does.
JOB_ROUNDS, JOB_BYTES = 4, 150_000
INPUT, OUTPUT, SLOTS = 0, 1, 200
JOB_ID, DONE = 1, 3


class Failure(Exception):
    pass


def expect(condition, what):
    if not condition:
        raise Failure(what)


class Timed:
    """The library, with the seconds spent inside its RUNNING calls added up."""

    def __init__(self, path):
        self._lib = binding.load(path)
        self.seconds = 0.0

    def __getattr__(self, name):
        function = getattr(self._lib, name)
        if name in RUNNING:
            function = self._timed(function)
        setattr(self, name, function)
        return function

    def _timed(self, function):
        def call(*arguments):
            start = time.perf_counter()
            try:
                return function(*arguments)
            finally:
                self.seconds += time.perf_counter() - start
        return call


def sample(size):
    """Bytes a compressor finds literals and near and far copies in, the same on every run."""
    out = bytearray()
    state = 1

    def random(most):
        nonlocal state
        state = (state * 1103515245 + 12345) & 0x7FFFFFFF
        return (state >> 16) % most

    while len(out) < size:
        if len(out) < 64 or random(5) == 0:
            out.extend(random(256) for _ in range(1 + random(6)))
        else:
            distance = 1 + random(min(len(out), 256 if random(3) else 6000))
            for _ in range(2 + random(30)):
                out.append(out[-distance])
    return bytes(out[:size])


def words(data):
    return [data[i] << 8 | data[i + 1] for i in range(0, len(data), 2)]


# A run takes the library and its inputs, brings a new board to its start and returns the board and
# the function to time.

def loop(lib, base, code, checked=False):
    # The reset vectors and a branch to itself, as the board needs a ROM.
    rom = bytearray(0x10000)
    rom[0:8] = (0x400).to_bytes(4, "big") + (0x0F001000).to_bytes(4, "big")
    rom[0x400:0x404] = bytes.fromhex("AFFE0009")
    board = Board(bytes(rom), flags=binding.CLOCK, lib=lib)
    if checked:
        for start, end in CODE_RANGES + [(base, base + 2 * len(code))]:
            board.add_code_range(start, end)
        for start, end in WRITE_AREAS + [(base + LOOP_DATA, base + LOOP_DATA + 8)]:
            board.add_write_area(start, end)
    board.poke(base, b"".join(op.to_bytes(2, "big") for op in code))
    cpu = board.cpu()
    cpu.pc, cpu.r[4], cpu.r[5] = base, base + LOOP_DATA, base + LOOP_DATA + 4
    board.set_cpu(cpu)

    def timed():
        reason, pc = board.run(LOOP_INSTRUCTIONS)
        expect(reason == binding.EXIT_BUDGET, f"exit {reason} at 0x{pc:08x}: {board.error()}")

    return board, timed


def booted(lib, rom, code=None):
    """CDB105 booted as python -m cdblock boots it, with a card's code or without."""
    board = Board(rom, card_rom=code.card if code else None, flags=binding.DEVICE_TIMING | binding.CLOCK, lib=lib)
    strict.apply(board, cdb105, code)
    host = Host(board, idle=cdb105.IDLE)
    host.boot()
    return board, host


def idle(lib, rom):
    board, _ = booted(lib, rom)

    def timed():
        reason, pc = board.run_cycles(IDLE_CYCLES)
        expect(reason == binding.EXIT_BUDGET, f"exit {reason} at 0x{pc:08x}: {board.error()}")

    return board, timed


def read(lib, rom, data):
    disc, sectors = Disc(rom), words(data)
    disc.write(READ_FRAME_ADDRESS, data)
    board, host = booted(lib, rom)
    drive = Drive(host)
    drive.insert(disc)
    result = drive.authenticate(CHECK_PARTITION).result & 0xFF
    expect(result == ACCEPTED, f"disc authentication result {result}")

    def timed():
        for _ in range(READ_ROUNDS):
            drive.read_sectors(READ_PARTITION, READ_FRAME_ADDRESS, READ_SECTORS)
            got = host.get(READ_PARTITION, 0, READ_SECTORS, len(sectors))
            host.command([0x6200, 0, READ_PARTITION << 8, 0xFFFF], EHST, "62 delete")
            expect(got == sectors, "the sectors read are not the disc's")

    return board, timed


def job(lib, rom, code, original, stream):
    put, filed = len(stream) // SECTOR, -(-len(original) // SECTOR)
    board, host = booted(lib, rom, code)
    host.load_card()
    host.activate_card()

    def timed():
        for _ in range(JOB_ROUNDS):
            host.put(INPUT, put, words(stream))
            host.command([0xAB01, JOB_ID, INPUT << 8 | OUTPUT, SLOTS - put], MPED, "AB decompress")
            report = host.command([0xAC00, 0, 0, 0], name="AC job report")
            expect(report[0] & 0xFF == DONE, f"AC answered {report}")
            got = host.get(OUTPUT, 0, filed, filed * SECTOR // 2)
            for partition in (INPUT, OUTPUT):
                host.command([0x6200, 0, partition << 8, 0xFFFF], EHST, "62 delete")
            output = b"".join(word.to_bytes(2, "big") for word in got)[:len(original)]
            expect(output == original, "the job's output is not the original")

    return board, timed


def job_inputs(rom):
    code = extension.from_code(EXAMPLES / "decompress-extension.s")
    spec = importlib.util.spec_from_file_location("prs", EXAMPLES / "prs.py")
    prs = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(prs)
    original = sample(JOB_BYTES)
    stream = prs.compress(original)
    return rom, code, original, stream.ljust(-(-len(stream) // SECTOR) * SECTOR, b"\0")


# Each loop's inputs, and each firmware run with what makes its inputs from the dump.
LOOPS = {
    "ram-plain": (RAM, PLAIN),
    "ram-data": (RAM, DATA),
    "ram-checked": (RAM, DATA, True),
    "buffer-plain": (BUFFER, PLAIN),
    "buffer-data": (BUFFER, DATA),
    "buffer-checked": (BUFFER, DATA, True),
}
FIRMWARE = {
    "idle": (idle, lambda rom: (rom,)),
    "read": (read, lambda rom: (rom, sample(READ_SECTORS * SECTOR))),
    "job": (job, job_inputs),
}
RUNS = [*LOOPS, *FIRMWARE]


def repeat(path, run, inputs):
    """One repeat: the instructions and cycles run and the seconds inside the library."""
    lib = Timed(path)
    board, timed = run(lib, *inputs)
    with board:
        instructions, cycles, seconds = board.instructions, board.cycles, lib.seconds
        timed()
        return board.instructions - instructions, board.cycles - cycles, lib.seconds - seconds


def measure(run, inputs, libraries, repeats):
    """For each library the run's instructions and cycles, and its nanoseconds for an instruction."""
    counts, least = [None] * len(libraries), [float("inf")] * len(libraries)
    order = list(enumerate(libraries))
    spawn = multiprocessing.get_context("spawn")
    for _ in range(repeats):
        for n, path in order:
            try:
                with ProcessPoolExecutor(1, mp_context=spawn) as process:
                    *done, seconds = process.submit(repeat, path, run, inputs).result()
            except (Failure, RunError, EmulatorError, BrokenProcessPool) as error:
                raise Failure(f"{path}: {error}") from error
            before = counts[n] or done
            expect(done == before, "{}: a repeat ran {:,} instructions in {:,} cycles, the one before it {:,} in "
                                   "{:,}".format(path, *done, *before))
            counts[n] = done
            least[n] = min(least[n], seconds)
        # Neither library always runs first.
        order.reverse()
    return [(*count, seconds * 1e9 / count[0]) for count, seconds in zip(counts, least)]


def report(name, figures):
    """Prints a run's line, the base's figures first in figures when there are two. Returns what to
    say of a run more than SLOWER percent slower than the base's, or None."""
    instructions, cycles, spent = figures[-1]
    line = f"{name:14} {instructions:12,} {cycles:12,}"
    if len(figures) == 1:
        print(f"{line} {spent:9.2f}", flush=True)
        return None
    base = figures[0]
    change = (spent / base[2] - 1) * 100
    print(f"{line} {base[2]:9.2f} {spent:9.2f} {change:+7.1f}%", flush=True)
    if base[:2] != figures[1][:2]:
        print(f"{'':14} {base[0]:12,} {base[1]:12,} on the base's library", flush=True)
    if change <= SLOWER:
        return None
    return f"{name} takes {change:.0f}% more time for an instruction than on the base, {spent:.1f} ns against {base[2]:.1f}"


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m tests.speed", description=__doc__.split("\n")[0])
    parser.add_argument("--dumps", type=pathlib.Path, default=REPOSITORY / "dumps")
    parser.add_argument("--base", type=pathlib.Path, metavar="LIB", help="a build of the library to compare with")
    parser.add_argument("--repeats", type=int, default=REPEATS)
    parser.add_argument("runs", nargs="*", metavar="RUN", help=", ".join(RUNS))
    args = parser.parse_args(argv)
    unknown = [name for name in args.runs if name not in RUNS]
    if unknown:
        parser.error(f"no run {', '.join(unknown)}: the runs are {', '.join(RUNS)}")
    if args.repeats < 1:
        parser.error("--repeats is at least 1")
    if not args.dumps.is_dir():
        parser.error(f"--dumps {args.dumps}: no such folder")
    libraries = [path.resolve() for path in (args.base, binding.library_path()) if path]
    for path in list(libraries):
        try:
            binding.load(path)
        except OSError as error:
            parser.error(f"{path}: {error}")
        except AttributeError as error:
            if path == libraries[-1]:
                raise
            print(f"nothing to compare, the base's library does not load: {error}", flush=True)
            libraries.remove(path)

    dumps = Dumps(args.dumps)
    columns = f"{'base ns':>9} {'ns':>9} {'change':>8}" if len(libraries) == 2 else f"{'ns':>9}"
    print(f"{'run':14} {'instructions':>12} {'cycles':>12} {columns}", flush=True)
    failed, slower = False, []
    for name in args.runs or RUNS:
        run, inputs = loop, LOOPS.get(name)
        if name in FIRMWARE:
            if "cdb105" not in dumps.roms:
                why = next(line for line in dumps.missing if line.startswith("cdb105.bin"))
                print(f"{name:14} skipped: {why}", flush=True)
                continue
            run, prepare = FIRMWARE[name]
            try:
                inputs = prepare(dumps.rom("cdb105"))
            except extension.ExtensionError as error:
                print(f"{name:14} skipped: {error}", flush=True)
                continue
        try:
            slower.append(report(name, measure(run, inputs, libraries, args.repeats)))
        except Failure as error:
            print(f"{name:14} failed: {error}", flush=True)
            failed = True
    for what in filter(None, slower):
        print(f"slower: {what}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
