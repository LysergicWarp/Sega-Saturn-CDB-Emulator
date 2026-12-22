"""python -m cdblock: runs a CD-block firmware dump, with card code, on the emulator.

usage:
  python -m cdblock --firmware DUMP [--extension CODE | --card ROM] [--disc SHEET | --disc-extension CODE]
                    [--trace FILE] [SCENARIO]

DUMP is a 64 KB CD-block ROM dump, any revision. CODE is extension code as .s, assembled with the
binutils CDBLOCK_BINUTILS names, the first of sh-elf- and sh2eb-elf- on PATH or the Dockerfile's in
build/binutils/, as .elf, or as a plain .bin, and payload.py encodes it into a card ROM. ROM is a card ROM already encoded, a known
card's included, loaded unchanged. SHEET is a cue sheet, read as cdblock.disc.Image reads one: the
disc put in the drive after the boot, for a known revision. --disc-extension takes disc extension
code in the same three forms, linked at 0x09075800, and puts it on a blank disc the firmware
accepts, whose header names it. A sheet's image carries its own, so the two do not combine.

A dump of one of the four known revisions, CDB104, CDB105, CDB106 and YGR022, named by its SHA-1,
runs with the strict checks and its profile. Any other dump runs lenient. The code of an extension
the disc's header names is declared as the disc goes in.

Without a scenario the run boots the firmware and, with card code, loads it through E0 subcode 1,
turns it on with 93 and asks 01 for the MPEG version it set. With a disc it first runs disc
authentication, E0 subcode 0 into partition 5, and prints E1's result: the firmware rejects E0
while a card is on, and an accepted disc clears a card's code. For a disc whose header names an
extension it then prints the CD block revision 01 gives and the link transfers the SH-1 missed
while the firmware took the extension. When 01 reports a card on a board without one, as after a
disc extension has installed card code, the run turns it on with 93 too. A scenario is a Python file
run with the booted board: host, board, extension, profile and drive are defined for it, drive the
cdblock.disc.Drive with the disc in it, or None without a disc.

The run prints a transcript: each step's command words and answer, the interrupt flags the SH-1
set, the words and sectors moved and the instructions it took. It exits with 1 when a step fails,
and with 0 whatever the result disc authentication ends with.
"""
import argparse
import hashlib
import pathlib
import runpy
import sys

from . import binding, cdb104, cdb105, cdb106, strict, ygr022
from . import extension as extensions
from .board import Board, EmulatorError
from .disc import FIRST, HEADER_SECTORS, Disc, Drive, Image, NotSupported, SheetError
from .host import Host, RunError, flag_names, words

# The known revisions, by SHA-1.
PROFILES = {profile.SHA1: profile for profile in (cdb104, cdb105, cdb106, ygr022)}
# Where --disc-extension puts the payload: after the sectors disc authentication reads for the
# header.
EXTENSION_FRAME_ADDRESS = FIRST + HEADER_SECTORS
# Bit 1 of the hardware flag 01 reports: an MPEG card is present.
CARD_PRESENT = 0x02
# The partition disc authentication reads into, and what the low byte of E1's result says.
CHECK_PARTITION = 5
CHECK_RESULTS = {0: "the drive was not ready, or the check ended before a Saturn header was found",
                 1: "the first track is not a data track", 2: "no Saturn header",
                 3: "a seek check or the sector checks failed", 4: "accepted"}


def transcript(host, out):
    print(f"{'step':18} {'sent':19}  {'answer':19}  {'flags set':30} {'words':>5} {'sectors':>7} "
          f"{'instructions':>12}", file=out)
    for step in host.steps:
        sent = words(step.sent) if step.sent else "-"
        print(f"{step.name:18} {sent:19}  {words(step.answer):19}  {flag_names(step.flags):30} {step.words:5} "
              f"{step.sectors:7} {step.instructions:12,}", file=out)


def default_run(host, extension):
    if extension is None:
        info = host.hardware_info()
        if not info["flag"] & CARD_PRESENT:
            return f"firmware ready, CD block version {info['version']}, no card"
        # No card is in the slot, so code the disc's extension installed set the bit.
        host.activate_card()
        return (f"firmware ready, CD block version {info['version']}, no card in the slot, the card code the disc "
                "installed turned on")
    status = host.load_card()
    info = host.hardware_info()
    if not info["mpeg"]:
        raise RunError(f"the card was not loaded: E1 card status {status[0]:04x} {status[1]:04x}, MPEG version 0")
    host.activate_card()
    info = host.hardware_info()
    return f"card code loaded and on, MPEG version {info['mpeg']}"


def check_disc(host, drive):
    """Disc authentication on the disc in drive, as a part of the result line. For a disc whose
    header names an extension, also the CD block revision 01 gives after it and the link transfers
    missed while the firmware took the extension."""
    check = drive.authenticate(CHECK_PARTITION)
    result = check.result & 0xFF
    line = f"disc authentication result {result} ({CHECK_RESULTS.get(result, 'unknown')})"
    if drive.named:
        revision = host.hardware_info()["revision"]
        line += f", CD block revision {revision:02x}, {check.missed} link transfers missed over the disc's extension"
    return line


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m cdblock", description=__doc__.split("\n")[0])
    parser.add_argument("--firmware", required=True, type=pathlib.Path, help="the CD-block ROM dump")
    code = parser.add_mutually_exclusive_group()
    code.add_argument("--extension", type=pathlib.Path, help="extension code: .s, .elf or .bin")
    code.add_argument("--card", type=pathlib.Path, help="a card ROM already encoded")
    discs = parser.add_mutually_exclusive_group()
    discs.add_argument("--disc", type=pathlib.Path, help="a cue sheet: the disc put in the drive after the boot")
    discs.add_argument("--disc-extension", type=pathlib.Path,
                       help="disc extension code: .s, .elf or .bin, on a blank disc put in the drive after the boot")
    parser.add_argument("--trace", type=pathlib.Path, help="write every instruction to this file")
    parser.add_argument("scenario", nargs="?", type=pathlib.Path)
    args = parser.parse_args(argv)
    out = sys.stdout

    try:
        rom = args.firmware.read_bytes()
        if len(rom) != 0x10000:
            raise extensions.ExtensionError(f"{args.firmware.name} is {len(rom)} bytes, a CD-block ROM is 65536")
        extension = (extensions.from_code(args.extension) if args.extension
                     else extensions.from_card(args.card) if args.card else None)
        disc = Image(args.disc, rom) if args.disc else None
        carried = None
        if args.disc_extension:
            carried = extensions.from_disc_code(args.disc_extension)
            disc = Disc(rom)
            disc.extension(carried, EXTENSION_FRAME_ADDRESS)
    except (OSError, extensions.ExtensionError, SheetError, NotSupported) as error:
        print(f"cdblock: {error}", file=sys.stderr)
        return 2
    try:
        lib = binding.load()
    except OSError as error:
        print(f"cdblock: the emulator library {binding.library_path()} did not load: build it with make, or "
              f"name one with CDBLOCK_LIB ({error})", file=sys.stderr)
        if args.disc:
            disc.close()
        return 2

    sha1 = hashlib.sha1(rom).hexdigest()
    profile = PROFILES.get(sha1)
    name = f"{profile.NAME}, its profile" if profile else "not a known revision"
    print(f"firmware  {args.firmware.name}, SHA-1 {sha1}, {name}", file=out)
    if extension:
        print(f"card      {extension.name}, {len(extension.code):#x} bytes of code, version byte {extension.code[0]}", file=out)
    if carried:
        print(f"disc      a blank disc with {carried.name}, {len(carried.code):#x} bytes of code, as its extension "
              f"at frame address {EXTENSION_FRAME_ADDRESS}", file=out)
    elif disc:
        tracks = len(disc.tracks)
        print(f"disc      {args.disc.name}, {tracks} track{'s' if tracks > 1 else ''}, the lead-out at frame address "
              f"{disc.lead_out:,}", file=out)

    board = Board(rom, card_rom=extension.card if extension else None, flags=binding.DEVICE_TIMING | binding.CLOCK,
                  lib=lib)
    if profile:
        print(f"checks    {strict.apply(board, profile, extension)}", file=out)
    else:
        board.set_lenient(True)
        print("checks    lenient: unmodeled reads logged as violations", file=out)
    if args.trace:
        board.trace_open(args.trace)
    host = Host(board, idle=getattr(profile, "IDLE", None))
    status, drive = 0, None
    try:
        host.boot()
        if disc:
            drive = Drive(host)
            drive.insert(disc)
        if args.scenario:
            runpy.run_path(str(args.scenario), init_globals={
                "host": host, "board": board, "extension": extension, "profile": profile, "drive": drive})
            result = f"{args.scenario.name} done"
        else:
            # The disc first: the firmware rejects E0 while a card is on.
            checked = f"{check_disc(host, drive)}, " if drive else ""
            result = checked + default_run(host, extension)
    except (RunError, EmulatorError, AssertionError) as error:
        result = f"failed: {error}"
        status = 1
    finally:
        board.trace_close()
        if args.disc:
            disc.close()
    print(file=out)
    transcript(host, out)
    violations = board.log(binding.LOG_VIOLATION)
    print(f"\n{result}. {board.instructions:,} instructions, {len(violations)} violations", file=out)
    for entry in violations[:20]:
        print(f"  violation at {entry.pc:08x}: {entry.text}", file=out)
    board.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
