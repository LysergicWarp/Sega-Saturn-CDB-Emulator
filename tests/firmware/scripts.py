"""The scripts as a reader runs them, through their command lines: ring.py on its example files and
make.py's sectors on CDB105, payload.py's card ROM and back, its report on card ROMs and its scan of
disc images the test builds. No emulator.

- positions.txt: each timer value's zone and column, as the file's comments give them, and the
  first seek target and check position of the first timer value.
- seeks.txt: three checks whose seeks pass and five that end with 3, as its comments say, with the
  two distances its comments give.
- make.py writes accepted.bin, short.bin and failing.bin, and full-check.txt scores them 3, 2 and
  1: the disc accepted, the sector checks passed without the seeks, and a check that ends with 3
  after the walk stopped at column 11. The sectors are deleted after.
- make.py with a timer value and counts names ring.py by its path. Its sectors score 2 as an
  image, and pass reads three of them from the file by sector index.
- ring.py fails a kept word of 8000 or above, refuses report bytes and addresses that do not
  parse, and reads a command file as UTF-8 with a byte order mark and as UTF-16.
- payload.py card, then uncard, gives back the code padded to whole blocks in a 512 KB card ROM.
- payload.py show on a card ROM built from code with three entries set: its length, check value,
  version, entry point and entries. With a dump whose byte at 0xf934 is 0 the ROM's entries fill
  the card's empty ones, and with 2 they replace the card's. A changed payload byte fails on the
  check value, and so do a zero length, a ROM that ends inside its payload and a dump of the wrong
  size. Code shorter than the entry table shows no table. Each known card in the dumps is named,
  with its code's version.
- payload.py scan on a folder of .iso files and cue sheets: no fields, a kept extension, +0x44
  zero, no entry, code that ends before +0x44, a check value that does not match, under two
  blocks, more than 255 sectors, an extent past the image, an address past the lead-out and one at
  it, a zero field of either kind, a first sector of mode 2, an image that ends inside the header
  scan, and a PREGAP before the first track of 5 frames, which moves the header to sector 5, and of
  15, which moves it out of the scan. A sheet of two files with a POSTGAP between them, and one of
  two tracks in a file, the second of mode 2 from its INDEX 00 after a PREGAP, each give a kept
  extension. A sheet with a track type it does not read, one naming a missing file and a missing
  path are not read. A .bin or .iso a sheet names counts once, through the sheet, and one no sheet
  names on its own. The summary counts each kind.
"""
import pathlib
import subprocess
import sys

from .common import CARDS, Suite

SCRIPTS = pathlib.Path(__file__).resolve().parents[2] / "scripts"
RING = SCRIPTS / "ring"
PAYLOAD = SCRIPTS / "payload" / "payload.py"
SECTORS = ("accepted.bin", "short.bin", "failing.bin")
CARD_ROM = 0x80000
SECTOR_SYNC = b"\x00" + b"\xff" * 10 + b"\x00"
# The frame address of the extension in the test's discs, 16 sectors after the header, and the
# addresses its code gives.
EXTENSION = 166
VBR, ENTRY = 0x09075800, 0x09075900


def script(case, work, path, *arguments):
    """Runs a script in the work folder. Returns what it printed, or None when it failed."""
    result = subprocess.run([sys.executable, str(path), *map(str, arguments)], cwd=work, capture_output=True,
                            text=True)
    if not case.check(result.returncode == 0, f"{path.name} exited {result.returncode}: {result.stderr.strip()[-300:]}"):
        return None
    return result.stdout


def fails(case, work, path, *arguments, message):
    """Runs a script that has to fail in the work folder, and looks for message in its error."""
    result = subprocess.run([sys.executable, str(path), *map(str, arguments)], cwd=work, capture_output=True,
                            text=True)
    case.check(result.returncode != 0 and message in result.stderr,
               f"{path.name} {arguments[-1]!r} exited {result.returncode}: {result.stderr.strip()[-300:]!r}, "
               f"expected a failure with {message!r}")


def has_lines(case, out, lines):
    for line in lines:
        case.check(line in out, f"no line {line!r}")


def check_positions(suite, work, dump):
    case = suite.case("ring.py positions.txt")
    out = script(case, work, RING / "ring.py", dump, RING / "positions.txt")
    if out is not None:
        has_lines(case, out, ("timer 0145: zone 5, column 20", "timer 0467: zone 7, column 0",
                              "timer ffff: zone 5, column 57", "timer 001a: zone 0, column 1",
                              "timer 0279: zone 12, column 39",
                              "  seek 0  57:35:00 (LBA 258,975)",
                              "  pass 0  68:14:20 (LBA 306,920), logo row 5"))


def check_seeks(suite, work, dump):
    case = suite.case("ring.py seeks.txt")
    out = script(case, work, RING / "ring.py", dump, RING / "seeks.txt")
    if out is not None:
        case.equal(out.count("The seeks pass"), 3, "checks whose seeks pass")
        case.equal(out.count("The check ends with 3"), 5, "checks that end with 3")
        has_lines(case, out, ("32,748 from 0004", "4,294,967,276 from fff0"))


def check_full(suite, work, dump):
    case = suite.case("make.py, then ring.py full-check.txt")
    try:
        if script(case, work, RING / "make.py", dump) is None:
            return
        out = script(case, work, RING / "ring.py", dump, RING / "full-check.txt")
        if out is not None:
            has_lines(case, out, ("score 3: the disc is accepted",
                                  "score 2: the sector checks pass. The seeks are not complete",
                                  "walk stopped at column 11",
                                  "score 1: fewer than two passes score. The check ends with 3"))
    finally:
        for name in SECTORS:
            (work / name).unlink(missing_ok=True)


def check_built(suite, work, dump):
    case = suite.case("make.py with a timer and counts, then ring.py on the image and on the file")
    ring = RING / "ring.py"
    try:
        out = script(case, work, RING / "make.py", dump, "0145", "built.bin", 106, 84, 85)
        if out is None:
            return
        case.check(str(ring) in out, "make.py's command does not name ring.py by its path")
        out = script(case, work, ring, dump, "-c", "timer 0145; image built.bin 68:14:20; pass; pass; pass")
        if out is not None:
            has_lines(case, out, ("84 good columns. Needs 85 to score",
                                  "score 2: the sector checks pass. The seeks are not complete"))
        out = script(case, work, ring, dump, "-c", "timer 0145; pass built.bin 0")
        if out is not None:
            has_lines(case, out, ("from built.bin at sector 0", "106 good columns. Scores"))
        fails(case, work, ring, dump, "-c", "timer 0145; pass built.bin 99999", message="out of range")
    finally:
        (work / "built.bin").unlink(missing_ok=True)


def check_commands(suite, work, dump):
    case = suite.case("ring.py's seek words, report bytes, addresses and command file encodings")
    ring = RING / "ring.py"
    out = script(case, work, ring, dump, "-c", "timer 0145; seek 8000; seek 8000")
    if out is not None:
        has_lines(case, out, ("which is read back sign-extended, more than 18. The check ends with 3",))
    fails(case, work, ring, dump, "-c", "timer 0145; seek 1000 zz", message="give all four or none")
    fails(case, work, ring, dump, "-c", "timer 0145; seek 1000 zz 00 00 00", message="zz is not hexadecimal")
    fails(case, work, ring, dump, "-c", "image none.bin 1:99:99", message="1:99:99 is not an LBA or MM:SS:FF")
    fails(case, work, ring, dump, "-c", "image none.bin -151", message="-151 is not an LBA or MM:SS:FF")
    commands = "timer 0145\nseek 1000\nseek 1012\n"
    for encoding in ("utf-8-sig", "utf-16"):
        name = f"commands-{encoding}.txt"
        (work / name).write_bytes(commands.encode(encoding))
        out = script(case, work, ring, dump, name)
        if out is not None:
            has_lines(case, out, ("timer 0145: zone 5, column 20", "18 from 1000"))


def check_payload(suite, work):
    case = suite.case("payload.py card, then uncard")
    # Not whole eight-byte blocks, so the padding shows.
    code = bytes(range(256)) * 9 + b"\x01\x02\x03"
    (work / "code.bin").write_bytes(code)
    if script(case, work, PAYLOAD, "card", "code.bin", "card.bin") is None:
        return
    if script(case, work, PAYLOAD, "uncard", "card.bin", "back.bin") is None:
        return
    case.equal(len((work / "card.bin").read_bytes()), CARD_ROM, "card ROM size")
    case.check((work / "back.bin").read_bytes() == code + bytes(-len(code) % 8),
               "the code decoded from the card ROM differs from the code padded to whole blocks")


def check_show(suite, work):
    case = suite.case("payload.py show")
    code = bytearray(0x200)
    code[0:2] = b"\x01\x01"
    code[4:8] = (0x0907B170).to_bytes(4, "big")
    for n, value in ((0, 0x0907B180), (6, 0x0907B190), (40, 0x0907B1A0)):
        code[8 + 4 * n:12 + 4 * n] = value.to_bytes(4, "big")
    (work / "show-code.bin").write_bytes(bytes(code))
    if script(case, work, PAYLOAD, "card", "show-code.bin", "show-card.bin") is None:
        return
    out = script(case, work, PAYLOAD, "show", "show-card.bin")
    if out is not None:
        has_lines(case, out, ("show-card.bin: not a known card ROM",
                              "  length       0x208, 64 blocks of code and the check value",
                              "  version      1, byte +1 1, entry point 0x0907b170",
                              "  entries      3 of 89 set",
                              "     0  command 90   0x0907b180",
                              "     6  command 96   0x0907b190",
                              "    40  stub 0xf82a  0x0907b1a0"))
        case.check("matches the trailer" in out, "no matching check value")
    dump = bytearray(0x10000)
    dump[0xF938:0xF940] = (0xA000).to_bytes(4, "big") + (0xA004).to_bytes(4, "big")
    counts = ("4 of 89 set as the known cards' entry point leaves them: "
              "2 the card's alone, 1 in both, 1 the ROM's alone")
    merges = ((0, ("not above the card's version", "     0  command 90   0x0907b180  card, over the ROM's")),
              (2, ("above the card's version, so every", "     0  command 90   0x0000a000  ROM, over the card's")))
    for byte, lines in merges:
        dump[0xF934] = byte
        (work / "show-dump.bin").write_bytes(bytes(dump))
        out = script(case, work, PAYLOAD, "show", "show-card.bin", "show-dump.bin")
        if out is not None:
            has_lines(case, out, (counts, "     1  command 91   0x0000a004  ROM",
                                  "     6  command 96   0x0907b190  card", *lines))
    card = bytearray((work / "show-card.bin").read_bytes())
    (work / "show-cut.bin").write_bytes(bytes(card[:0x100]))
    fails(case, work, PAYLOAD, "show", "show-cut.bin", message="before the payload's end at 0x20c")
    card[8] ^= 1
    (work / "show-broken.bin").write_bytes(bytes(card))
    fails(case, work, PAYLOAD, "show", "show-broken.bin", message="does not match the trailer")
    (work / "show-empty.bin").write_bytes(bytes(4))
    fails(case, work, PAYLOAD, "show", "show-empty.bin", message="encoded length 0x0 outside the loader's 1..0x5000")
    fails(case, work, PAYLOAD, "show", "show-card.bin", "show-code.bin", message="a CD-block dump is 65,536 bytes")
    (work / "show-short.bin").write_bytes(bytes(code[:0x100]))
    if script(case, work, PAYLOAD, "card", "show-short.bin", "show-short-card.bin") is None:
        return
    out = script(case, work, PAYLOAD, "show", "show-short-card.bin")
    if out is not None:
        has_lines(case, out, ("  the code ends at +0x100, before its entry table ends at +0x16c",))


def check_show_cards(suite, work, cards):
    for name, path in sorted(cards.items()):
        case = suite.case(f"payload.py show on card {name}")
        out = script(case, work, PAYLOAD, "show", path)
        if out is not None:
            case.check(f"({name})" in out.splitlines()[0], f"{name} not named: {out.splitlines()[0]!r}")
            case.check(f"  version      {2 if name == 'vcd' else 1}," in out, f"{name}'s code version")


def header(address=0, length=0):
    """A Saturn header's data bytes, with the extension's frame address and encoded length."""
    data = bytearray(2048)
    data[:16] = b"SEGA SEGASATURN "
    data[0x20:0x2A] = b"T-00001   "
    data[0xF8:0x100] = address.to_bytes(4, "big") + length.to_bytes(4, "big")
    return bytes(data)


def raw(data, mode=1):
    """A 2352-byte sector of mode 1, or of mode 2 form 1, around 2048 data bytes."""
    if mode == 1:
        return SECTOR_SYNC + bytes([0, 2, 0, 1]) + data + bytes(288)
    return SECTOR_SYNC + bytes([0, 2, 0, 2]) + bytes(8) + data + bytes(280)


def disc(first, extension=b""):
    """The data sectors of a disc: the header, 15 empty sectors, then the extension in whole sectors."""
    tail = [extension[i:i + 2048].ljust(2048, b"\0") for i in range(0, len(extension), 2048)]
    return [first] + [bytes(2048)] * 15 + tail


def sheet(folder, name, kind, sectors, pregap=None):
    (folder / f"{name}.bin").write_bytes(b"".join(sectors))
    gap = f"    PREGAP {pregap}\n" if pregap else ""
    (folder / f"{name}.cue").write_text(f'FILE "{name}.bin" BINARY\n  TRACK 01 {kind}\n{gap}    INDEX 01 00:00:00\n')


def line_for(out, name):
    return next((line for line in out.splitlines() if f"{name}: " in line), "")


def check_scan(suite, work):
    case = suite.case("payload.py scan")
    code = bytearray(0x100)
    code[0:4], code[0x3C:0x40], code[0x44], code[0x45] = VBR.to_bytes(4, "big"), ENTRY.to_bytes(4, "big"), 2, 1
    plain = {"kept": bytes(code), "stub": bytes(code[:0x40]),
             "noentry": bytes(code[:0x3C]) + bytes(4) + bytes(code[0x40:])}
    code[0x44] = 0
    plain["cleared"] = bytes(code)
    payloads = {}
    for name, data in plain.items():
        (work / f"scan-{name}.bin").write_bytes(data)
        if script(case, work, PAYLOAD, "encode", f"scan-{name}.bin", f"scan-{name}.payload") is None:
            return
        payloads[name] = (work / f"scan-{name}.payload").read_bytes()
    kept = payloads["kept"]
    broken = bytes([kept[0] ^ 1]) + kept[1:]
    folder = work / "discs"
    folder.mkdir(exist_ok=True)
    for path in folder.iterdir():
        path.unlink()
    # The extension of a disc() lies at frame address 166, and its lead-out at 167.
    isos = {"none": disc(header()), "far": disc(header(0x10000, len(kept)), kept),
            "zero": disc(header(EXTENSION, 0), kept), "zeroaddress": disc(header(0, len(kept)), kept),
            "broken": disc(header(EXTENSION, len(broken)), broken),
            "many": disc(header(EXTENSION, 256 * 2048 + 1), kept), "short": disc(header(EXTENSION, 3 * 2048), kept),
            "tiny": disc(header(EXTENSION, 8), kept), "edge": disc(header(167, len(kept)), kept),
            "brief": [bytes(2048)] * 3}
    for name in ("kept", "cleared", "stub", "noentry"):
        isos[name] = disc(header(EXTENSION, len(payloads[name])), payloads[name])
    for name, sectors in isos.items():
        (folder / f"{name}.iso").write_bytes(b"".join(sectors))
    sheet(folder, "sheet", "MODE1/2352", [raw(data) for data in disc(header(EXTENSION, len(kept)), kept)])
    sheet(folder, "video", "MODE2/2352", [raw(data, 2) for data in disc(bytes(2048))])
    sheet(folder, "gap5", "MODE1/2352", [raw(data) for data in disc(header(EXTENSION + 5, len(kept)), kept)],
          "00:00:05")
    sheet(folder, "gap15", "MODE1/2352", [raw(data) for data in disc(header())], "00:00:15")
    # Two files, the first with a POSTGAP of 2: the extension in the second at 150 + 16 + 2.
    (folder / "multi-a.bin").write_bytes(b"".join(raw(data) for data in disc(header(168, len(kept)))))
    (folder / "multi-b.iso").write_bytes(kept.ljust(2048, b"\0"))
    (folder / "multi.cue").write_text('FILE "multi-a.bin" BINARY\n  TRACK 01 MODE1/2352\n    INDEX 01 00:00:00\n'
                                      '    POSTGAP 00:00:02\nFILE "multi-b.iso" BINARY\n  TRACK 02 MODE1/2048\n'
                                      '    INDEX 01 00:00:00\n')
    # Two tracks in one file, the second of mode 2 from INDEX 00 at sector 16 after a PREGAP of 3:
    # the extension in its first sector at 150 + 16 + 3.
    first = [raw(data) for data in disc(header(169, len(kept)))]
    (folder / "tracks.bin").write_bytes(b"".join(first + [raw(kept.ljust(2048, b"\0"), 2), raw(bytes(2048), 2) * 2]))
    (folder / "tracks.cue").write_text('FILE "tracks.bin" BINARY\n  TRACK 01 MODE1/2352\n    INDEX 01 00:00:00\n'
                                       '  TRACK 02 MODE2/2352\n    PREGAP 00:00:03\n    INDEX 00 00:00:16\n'
                                       '    INDEX 01 00:00:18\n')
    (folder / "bad.cue").write_text('FILE "bad.bin" BINARY\n  TRACK 01 MODE2/2336\n    INDEX 01 00:00:00\n')
    (folder / "lost.cue").write_text('FILE "lost.bin" BINARY\n  TRACK 01 MODE1/2352\n    INDEX 01 00:00:00\n')
    (folder / "loose.bin").write_bytes(b"".join(raw(data) for data in disc(header())))
    out = script(case, work, PAYLOAD, "scan", "discs", "nowhere.iso")
    if out is None:
        return
    found = f"kept, 0x100 bytes: VBR {VBR:#010x}, entry {ENTRY:#010x}, +0x44 0x02, +0x45 0x01"
    for name, text in (("kept.iso", found), ("sheet.cue", found), ("gap5.cue", found), ("multi.cue", found),
                       ("tracks.cue", found),
                       ("cleared.iso", "+0x44 is 0, so the loader clears the code"),
                       ("broken.iso", "does not match the trailer"),
                       ("far.iso", "past the lead-out, taken as the image's end at frame address 167"),
                       ("edge.iso", "frame address 167 is not in the image, so scan stops there"),
                       ("short.iso", "frame address 167 is not in the image, so scan stops there"),
                       ("many.iso", "257 sectors, a count the loader keeps only the low byte of"),
                       ("tiny.iso", "under two blocks, so the decoder fails"),
                       ("stub.iso", "the code ends at +0x40, before +0x44"),
                       ("noentry.iso", "no entry, +0x3c is 0, +0x44 0x02"),
                       ("zero.iso", "extension fields 000000a6 00000000, one is zero so nothing loads"),
                       ("zeroaddress.iso", "extension fields 00000000 00000108, one is zero"),
                       ("video.cue", "sector 0 is mode 2, which ends the header scan"),
                       ("gap15.cue", "no Saturn header in 15 sectors"),
                       ("brief.iso", "the image ends after 3 sectors, with no Saturn header"),
                       ("bad.cue", "line 2: track type MODE2/2336 is not read"),
                       ("lost.cue", "lost.bin not found"),
                       ("nowhere.iso", "not found")):
        case.check(text in line_for(out, name), f"{name}: {line_for(out, name)!r}, expected {text!r}")
    case.check("header in sector 5" in line_for(out, "gap5.cue"), f"gap5.cue: {line_for(out, 'gap5.cue')!r}")
    case.check(line_for(out, "nowhere.iso") == "nowhere.iso: not found", "the path repeated in its own line")
    for name in ("none.iso", "loose.bin", "sheet.bin", "video.bin", "gap5.bin", "gap15.bin", "multi-a.bin",
                 "multi-b.iso", "tracks.bin"):
        case.check(not line_for(out, name), f"{name} printed without --all: {line_for(out, name)!r}")
    has_lines(case, out, ("24 discs: 16 with extension fields, 2 without, 3 with no Saturn header, 3 not read",))
    out = script(case, work, PAYLOAD, "scan", "--all", "discs")
    if out is not None:
        for name in ("none.iso", "loose.bin"):
            case.check("T-00001, header in sector 0, no extension" in line_for(out, name),
                       f"{name} with --all: {line_for(out, name)!r}")
        case.check(not line_for(out, "sheet.bin"), "sheet.bin, which sheet.cue names, printed on its own")


def run(context):
    suite = Suite("scripts")
    work = context.out / "scripts"
    work.mkdir(parents=True, exist_ok=True)
    check_payload(suite, work)
    check_show(suite, work)
    check_scan(suite, work)
    check_show_cards(suite, work, context.dumps.cards)
    for name in sorted(set(CARDS) - set(context.dumps.cards)):
        suite.skip(f"payload.py show on card {name}")
    if "cdb105" not in context.dumps.roms:
        suite.skip("ring.py and make.py: need cdb105.bin")
        return [suite]
    dump = context.dumps.roms["cdb105"]
    check_positions(suite, work, dump)
    check_seeks(suite, work, dump)
    check_full(suite, work, dump)
    check_built(suite, work, dump)
    check_commands(suite, work, dump)
    return [suite]
