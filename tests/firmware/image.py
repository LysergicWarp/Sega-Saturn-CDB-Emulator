"""Disc images in the cdblock package: cdblock.disc.Image, a disc read from a cue sheet, and python -m
cdblock --disc. The images are built here, in image/ under the output folder.

Without firmware, on the image as the drive's providers read it:

- A sheet of one MODE1/2048 track on an .iso: one data track from 150 and the lead-out at 150 plus
  the file's sectors, each sector with the sync pattern, its address, mode 1 and the file's bytes.
- A MODE1/2352 track and two AUDIO tracks from one file and from a file a track: the same tracks,
  lead-out and bytes. A MODE2/2352 track's sectors as the file holds them, form 1 and form 2.
- A pregap from INDEX 00 and one from PREGAP: the same Q, index 0 with the time counting down, the
  first read from the file and the second from frames no file holds, which move the tracks after
  them on. A pregap of the first track.
- FLAGS in the tracks' control/ADR bytes.
- The Q of every frame from 150 to the lead-out against the sheet, its CRC included, and subcode
  written over the image.
- Each sheet the image refuses, with the sheet's name and line in the message.

On CDB105, strict with no card, each case on a copy of one booted board:

- 02 returns the sheet's tracks and lead-out, FLAGS included, and E0 and E1 give result 4.
- 10 reads data sectors that match the file byte for byte, of a MODE1/2048, a MODE1/2352 and a
  MODE2/2352 track, the last a form 1 and a form 2 sector, each as long as its subheader makes it.
- On an ISO 9660 volume 70 reads the root, 72 gives its file count, 73 its files and 74 reads a
  file's sectors.
- An audio play gives the audio sink the file's bytes, and a play of index 2 starts at its frame.
- A read that runs from the data track into an audio track's pregap goes on as on a disc built by
  calls with the same tracks and pregap.
- Sectors written over an image are read in place of the file's, and a sector made unreadable
  comes with its decoder status.
- The tray opened and closed on another image gives that image's TOC and sectors, and closed on a
  disc built by calls that disc's alone.
- A state saved with an image of 10 sectors in the drive has the size of one saved with an image
  of 10,000, and a board that loads it reads the drive's own sectors.
- An image whose header names a disc extension, a loader header alone: the image gives what its
  header names, E0 and E1 give result 4 with the link transfers missed while the firmware decodes
  the extension counted, and 01 gives the extension's CD block revision. With the header's fields
  written over, the image names none.
- The command line: --disc prints disc authentication's result, with a card before the card's
  steps, and for the image with an extension the CD block revision and the transfers missed. A
  scenario finds the drive, and a refused sheet or an unknown revision ends the run before boot.
- The command line with an image whose extension is the bootstrap example: result 4, the example's
  CD block revision, the transfers missed and 93 for the card code the extension installed. This
  needs binutils.
"""
from cdblock import binding, strict
from cdblock import extension as extensions
from cdblock.disc import (AUDIO_TRACK, DATA, DATA_TRACK, EXTENSION_FIELDS, FIRST, IDENTIFIER, MAKER, PREGAP, PRODUCT,
                          SECTOR, SUBCODE, Disc, Drive, Image, Named, SheetError, sector)
from cdblock.host import DRDY, EFLS, PEND, REJECT, Host, RunError

from .common import PROFILES, EmulatorError, Suite, board
from .package import (BOOTSTRAP, BOOTSTRAP_REVISION, EXTENSION_RESULT, HARNESS_FLAGS, PLAY_OVERSHOOT, SECTOR_CYCLES,
                      cli_status, get_toc, idle_for, q_bytes, refuses, run_text, samples, take_words, toc)
from .pins import Pins

# The volume the suite builds: the descriptor 16 sectors in, where the firmware reads it at frame
# address 166, its terminator, the root directory and the files, name and bytes each.
VOLUME_SECTORS, DESCRIPTOR, ROOT, FILES_FROM = 64, 16, 18, 19
FILES = (("A.BIN;1", 5000), ("B.DAT;1", DATA), ("README.TXT;1", 100))
# E0 reads into CHECK_PARTITION.
CHECK_PARTITION = 5
# The bytes the host gets of a mode 2 form 2 sector.
FORM2 = 2324
# Disc authentication's ring starts at frame address 299,300.
RING = 299_300
# The music track of the audio case: its frames, its index marks, and the frames played of it.
MUSIC, INDEX_2, INDEX_3, PLAYED_FROM, PLAYED = 600, 200, 300, 20, 20
# The pregap case's read: from PREGAP_BEFORE sectors before the audio track's pregap to PREGAP_AFTER
# sectors into the track.
PREGAP_BEFORE, PREGAP_AFTER = 10, 40
# The state case's images.
SMALL, LARGE = 10, 10_000
# The extension case's image: the volume with a disc extension in the sector EXTENSION_SECTOR of
# its file. The extension is a loader header alone, 0x48 bytes: no vector table, entry or callback,
# and EXTENSION_REVISION in the byte at +0x44, which makes the loader keep it.
EXTENSION_SECTOR, EXTENSION_HEADER, EXTENSION_REVISION = 40, 0x48, 0xA5


def bcd(value):
    return value // 10 << 4 | value % 10


def msf(frames):
    """A frame count or frame address as a sheet writes a time."""
    return f"{frames // 4500:02}:{frames // 75 % 60:02}:{frames % 75:02}"


def bcd_msf(frames):
    return bytes([bcd(frames // 4500), bcd(frames // 75 % 60), bcd(frames % 75)])


def filler(n):
    """The data of sector n of a file: bytes that name it."""
    return f"sector {n}".encode().ljust(DATA, b"\0")


def both(value, size):
    """A number as ISO 9660 holds it, little-endian then big-endian."""
    return value.to_bytes(size, "little") + value.to_bytes(size, "big")


def record(extent, length, flags, identifier, unit=0, gap=0, system=b""):
    """An ISO 9660 directory record: the extent and the data length, a date, the file flags, the
    interleave's unit and gap, volume 1 and the identifier, padded to an even length, then the system
    use field."""
    body = (b"\0" + both(extent, 4) + both(length, 4) + bytes([96, 1, 1, 0, 0, 0, 0, flags, unit, gap]) + both(1, 2)
            + bytes([len(identifier)]) + identifier)
    body += b"\0" * (len(body) % 2 == 0) + system
    return bytes([1 + len(body)]) + body


def contents(name, size):
    return bytes((k * 7 + len(name) * 13 + size) & 0xFF for k in range(size))


def volume(header=True):
    """An .iso of VOLUME_SECTORS sectors with as much of ISO 9660 as the firmware reads: the primary
    volume descriptor with the root's record, the root directory and FILES. With header its first
    sector is a Saturn header, as the harness's own disc has it. Every other sector names itself.
    Returns the bytes and each file's name, extent and size."""
    held = [filler(n) for n in range(VOLUME_SECTORS)]
    if header:
        held[0] = (IDENTIFIER + MAKER + PRODUCT).ljust(DATA, b"\0")
    files, at = [], FILES_FROM
    for name, size in FILES:
        files.append((name, at, size))
        data = contents(name, size)
        for k in range(0, size, DATA):
            held[at] = data[k:k + DATA].ljust(DATA, b"\0")
            at += 1
    root = record(ROOT, DATA, 2, b"\0") + record(ROOT, DATA, 2, b"\1")
    root += b"".join(record(extent, size, 0, name.encode()) for name, extent, size in files)
    held[ROOT] = root.ljust(DATA, b"\0")
    descriptor = bytearray(DATA)
    descriptor[0:7] = b"\x01CD001\x01"
    descriptor[80:88] = both(VOLUME_SECTORS, 4)
    descriptor[128:132] = both(DATA, 2)
    descriptor[156:190] = record(ROOT, DATA, 2, b"\0")
    held[DESCRIPTOR] = bytes(descriptor)
    held[DESCRIPTOR + 1] = b"\xffCD001\x01".ljust(DATA, b"\0")
    return b"".join(held), files


def music(frames, seed=0):
    """An audio file of frames sectors, each with samples of its own."""
    return b"".join(samples(seed + n) for n in range(frames))


def put(folder, name, text, **files):
    """A sheet in folder with the files it names, name.ext=bytes each. Returns the sheet's path."""
    for file, data in files.items():
        (folder / file.replace("_", ".")).write_bytes(data)
    path = folder / name
    path.write_text(text, encoding="utf-8")
    return path


def track(number, kind, *lines):
    return f"  TRACK {number:02} {kind}\n" + "".join(f"    {line}\n" for line in lines)


def single(file, kind="MODE1/2048", *lines):
    """A sheet of one track on one file."""
    return f'FILE "{file}" BINARY\n' + track(1, kind, *lines or ("INDEX 01 00:00:00",))


def as_bytes(words):
    return b"".join(word.to_bytes(2, "big") for word in words)


def read(host, drive, partition, frame_address, count, length=DATA):
    """count sectors from frame_address through 10 into partition, as the host gets them with 61."""
    drive.read_sectors(partition, frame_address, count)
    return as_bytes(host.get(partition, 0, count, count * length // 2))


def check_layout(suite, rom, folder):
    """The tracks, the lead-out and the sectors of images, as the sector provider gives them."""
    case = suite.case("layout")
    data, _ = volume()
    image = Image(put(folder, "volume.cue", single("volume.iso"), volume_iso=data), rom)
    case.equal(image.tracks, [(FIRST, DATA_TRACK)], "the track of a MODE1/2048 sheet")
    case.equal(image.lead_out, FIRST + VOLUME_SECTORS, "its lead-out")
    for n in (0, DESCRIPTOR, VOLUME_SECTORS - 1):
        expected = (b"\0" + b"\xff" * 10 + b"\0" + bcd_msf(FIRST + n) + b"\1" + data[n * DATA:(n + 1) * DATA]
                    + bytes(SECTOR - 16 - DATA))
        case.check(image.sector_provider(FIRST + n, bytes(SECTOR)) == expected,
                   f"sector {n} of the .iso: not the sync pattern, its address, mode 1 and the file's bytes")
    case.check(image.sector_provider(FIRST - 1, bytes(SECTOR)) is None
               and image.sector_provider(FIRST + VOLUME_SECTORS, bytes(SECTOR)) is None,
               "a sector outside the file came from it")
    image.close()

    # A data track and two audio tracks, from one file and from a file a track.
    first = b"".join(sector(FIRST + n, data=filler(n)) for n in range(30))
    second, third = music(40), music(50, 1000)
    one = Image(put(folder, "three.cue", 'FILE "three.bin" BINARY\n' + track(1, "MODE1/2352", "INDEX 01 00:00:00")
                    + track(2, "AUDIO", f"INDEX 01 {msf(30)}") + track(3, "AUDIO", f"INDEX 01 {msf(70)}"),
                    three_bin=first + second + third), rom)
    each = Image(put(folder, "each.cue", "".join(f'FILE "each{n}.bin" BINARY\n' + track(n, kind, "INDEX 01 00:00:00")
                                                  for n, kind in ((1, "MODE1/2352"), (2, "AUDIO"), (3, "AUDIO"))),
                     each1_bin=first, each2_bin=second, each3_bin=third), rom)
    tracks = [(FIRST, DATA_TRACK), (FIRST + 30, AUDIO_TRACK), (FIRST + 70, AUDIO_TRACK)]
    held = first + second + third
    for image, what in ((one, "one file"), (each, "a file a track")):
        case.equal(image.tracks, tracks, f"the tracks from {what}")
        case.equal(image.lead_out, FIRST + 120, f"the lead-out from {what}")
        case.check(all(image.sector_provider(FIRST + n, bytes(SECTOR)) == held[n * SECTOR:(n + 1) * SECTOR]
                       for n in range(120)), f"a sector from {what} differs from the file's")
        image.close()

    # Mode 2 sectors, form 1 and form 2, the second with bytes up to its end.
    form1 = sector(FIRST, 2, 0x08, filler(0))
    form2 = sector(FIRST + 1, 2, 0x20)[:24] + bytes((k * 3 + 1) & 0xFF for k in range(SECTOR - 24))
    image = Image(put(folder, "mode2.cue", single("mode2.bin", "MODE2/2352"), mode2_bin=form1 + form2), rom)
    case.equal(image.tracks, [(FIRST, DATA_TRACK)], "the track of a MODE2/2352 sheet")
    case.check(image.sector_provider(FIRST, bytes(SECTOR)) == form1
               and image.sector_provider(FIRST + 1, bytes(SECTOR)) == form2, "a mode 2 sector differs from the file's")
    image.close()

    # FLAGS in the control/ADR bytes.
    image = Image(put(folder, "flags.cue", flags_sheet(), flags_bin=music(40)), rom)
    case.equal([control for _, control in image.tracks], [0x61, 0x11, 0x21, 0x91], "the control/ADR bytes with FLAGS")
    image.close()


def flags_sheet():
    """A data track with DCP on the volume, then audio tracks with PRE, with DCP and SCMS, which
    adds nothing, and with 4CH and PRE, ten frames each."""
    return ('FILE "volume.iso" BINARY\n' + track(1, "MODE1/2048", "FLAGS DCP", "INDEX 01 00:00:00")
            + 'FILE "flags.bin" BINARY\n' + track(2, "AUDIO", "FLAGS PRE", "INDEX 01 00:00:00")
            + track(3, "AUDIO", "FLAGS DCP SCMS", "INDEX 01 00:00:10")
            + track(4, "AUDIO", "FLAGS 4CH PRE", "INDEX 01 00:00:20"))


def pregap_sheets(folder):
    """Three sheets of the volume, an audio track of 100 frames and one of 50: the second track's
    pregap of two seconds read from its file, the same pregap of frames no file holds, and none."""
    gap, tail = music(PREGAP + 100), music(50, 2000)
    last = 'FILE "tail.bin" BINARY\n' + track(3, "AUDIO", "INDEX 01 00:00:00", "INDEX 02 00:00:20")
    start = 'FILE "volume.iso" BINARY\n' + track(1, "MODE1/2048", "INDEX 01 00:00:00")
    return (put(folder, "index0.cue", start + 'FILE "gap.bin" BINARY\n'
                + track(2, "AUDIO", "INDEX 00 00:00:00", f"INDEX 01 {msf(PREGAP)}") + last,
                gap_bin=gap, tail_bin=tail),
            put(folder, "pregap.cue", start + 'FILE "nogap.bin" BINARY\n'
                + track(2, "AUDIO", f"PREGAP {msf(PREGAP)}", "INDEX 01 00:00:00") + last, nogap_bin=gap[PREGAP * SECTOR:]),
            put(folder, "nopregap.cue", start + 'FILE "nogap.bin" BINARY\n' + track(2, "AUDIO", "INDEX 01 00:00:00")
                + last))


def modeled_q(image, frame_address):
    """The Q the sheet gives a frame, from the image's tracks, pregaps and index marks: the track
    whose pregap or frames hold it, the index, and the time left to the track's start or passed
    since it."""
    for number in range(len(image.tracks), 0, -1):
        start, control = image.tracks[number - 1]
        gap = image.pregaps.get(number, start - FIRST if number == 1 else 0)
        if frame_address >= start - gap:
            break
    if frame_address < start:
        index, relative = 0, start - 1 - frame_address
    else:
        marks = [mark for mark, at in image.indexes.get(number, {}).items() if at <= frame_address]
        index, relative = max(marks, default=1), frame_address - start
    return bytes([control, bcd(number), bcd(index)]) + bcd_msf(relative) + b"\0" + bcd_msf(frame_address)


def modeled_symbols(q):
    """A sector's symbols as a disc holds q: its ten bytes and their CRC, polynomial 1021 from 0 a
    bit at a time and inverted, in bit 6 of a symbol each, the other bits 0."""
    crc = 0
    for byte in q:
        for bit in range(7, -1, -1):
            crc = (crc << 1 ^ (0x1021 if (crc >> 15 ^ byte >> bit) & 1 else 0)) & 0xFFFF
    return bytes((byte >> bit & 1) << 6 for byte in q + (crc ^ 0xFFFF).to_bytes(2, "big") for bit in range(7, -1, -1))


def q_of(image, frame_address):
    """The Q the subcode provider gives a frame, empty where it gives none."""
    symbols = image.subcode_provider(frame_address, bytes(SUBCODE))
    return b"" if symbols is None else q_bytes(symbols)


def data_of(image, frame_address):
    """The data the sector provider gives a frame as a mode 1 sector, empty where it gives none."""
    return (image.sector_provider(frame_address, bytes(SECTOR)) or b"")[16:16 + DATA]


def check_q(suite, rom, folder):
    """Pregaps and the Q of every frame, as the subcode provider gives it."""
    case = suite.case("pregaps and the Q")
    with_index, with_pregap, without = (Image(sheet, rom) for sheet in pregap_sheets(folder))
    second = FIRST + VOLUME_SECTORS + PREGAP
    tracks = [(FIRST, DATA_TRACK), (second, AUDIO_TRACK), (second + 100, AUDIO_TRACK)]
    case.equal(with_index.tracks, tracks, "the tracks with INDEX 00: each at its INDEX 01")
    case.equal(with_pregap.tracks, tracks, "the tracks with PREGAP")
    case.equal(without.tracks, [(FIRST, DATA_TRACK), (second - PREGAP, AUDIO_TRACK), (second - PREGAP + 100, AUDIO_TRACK)],
               "the tracks without the pregap: 150 frames earlier after it")
    case.equal([with_index.lead_out, with_pregap.lead_out, without.lead_out], [second + 150, second + 150, second],
               "the lead-outs")
    for image, what in ((with_index, "INDEX 00"), (with_pregap, "PREGAP")):
        q = b"".join(q_of(image, frame) for frame in (second - PREGAP, second - 1))
        case.equal(q.hex(" "), "01 02 00 00 01 74 00 00 02 64 01 02 00 00 00 00 00 00 04 63",
                   f"the Q of the pregap from {what}, its first and last frame")
        case.equal(q_of(image, second).hex(" "), "01 02 01 00 00 00 00 00 04 64",
                   f"the Q at INDEX 01 after the pregap from {what}")
    gap = (folder / "gap.bin").read_bytes()
    case.check(all(with_index.sector_provider(second - PREGAP + n, bytes(SECTOR)) == gap[n * SECTOR:(n + 1) * SECTOR]
                   for n in range(PREGAP + 100)), "the pregap from INDEX 00 is not read from the file")
    case.check(all(with_pregap.sector_provider(second - PREGAP + n, bytes(SECTOR)) is None for n in range(PREGAP))
               and with_pregap.sector_provider(second, bytes(SECTOR)) == gap[PREGAP * SECTOR:(PREGAP + 1) * SECTOR],
               "a frame of the PREGAP came from a file, or the track's first did not")

    # Every frame from 150 to the lead-out, and none outside.
    for image, what in ((with_index, "INDEX 00"), (with_pregap, "PREGAP"), (without, "no pregap")):
        wrong = []
        for frame in range(FIRST, image.lead_out):
            if image.subcode_provider(frame, bytes(SUBCODE)) != modeled_symbols(modeled_q(image, frame)):
                wrong.append(frame)
        case.check(not wrong, f"{what}: the Q of {len(wrong)} frames differs from the sheet's, the first {wrong[:3]}")
        case.check(image.subcode_provider(FIRST - 1, bytes(SUBCODE)) is None
                   and image.subcode_provider(image.lead_out, bytes(SUBCODE)) is None,
                   f"{what}: a Q outside 150 to the lead-out")
    third = second + 100
    case.equal([q_of(with_index, frame)[:3].hex() for frame in (third - 1, third, third + 19, third + 20, third + 49)],
               ["010201", "010301", "010301", "010302", "010302"], "the track and index around an index mark")

    # Subcode written over the image: whole at index 1, and with the image's Q in bit 6 in a pregap.
    written = bytes([0xFF]) * SUBCODE
    with_index.write_subcode(second + 5, written)
    with_index.write_subcode(second - 5, bytes([0xBF]) * SUBCODE)
    with_index.providers()
    case.check(with_index.subcode_provider(second + 5, written) is None, "subcode written at index 1 was changed")
    merged = with_index.subcode_provider(second - 5, bytes([0xBF]) * SUBCODE)
    case.check(merged == bytes(symbol | 0xBF for symbol in modeled_symbols(modeled_q(with_index, second - 5))),
               "subcode written in a pregap: not its bits with the pregap's Q in bit 6")
    for image in (with_index, with_pregap, without):
        image.close()

    # A pregap of the first track, from PREGAP and from INDEX 00: the Q names track 1 at index 0.
    data, _ = volume()
    by_pregap = Image(put(folder, "first-pregap.cue", single("volume.iso", "MODE1/2048", f"PREGAP {msf(PREGAP)}",
                                                             "INDEX 01 00:00:00")), rom)
    by_index = Image(put(folder, "first-index0.cue", single("volume.iso", "MODE1/2048", "INDEX 00 00:00:00",
                                                            "INDEX 01 00:00:10")), rom)
    case.equal([by_pregap.tracks, by_pregap.lead_out], [[(FIRST + PREGAP, DATA_TRACK)], FIRST + PREGAP + VOLUME_SECTORS],
               "the track and lead-out with a PREGAP of the first track")
    case.equal([by_index.tracks, by_index.lead_out], [[(FIRST + 10, DATA_TRACK)], FIRST + VOLUME_SECTORS],
               "the track and lead-out with INDEX 00 in the first track")
    q = b"".join(q_of(by_pregap, frame) for frame in (FIRST, FIRST + PREGAP - 1))
    case.equal(q.hex(" "), "41 01 00 00 01 74 00 00 02 00 41 01 00 00 00 00 00 00 03 74",
               "the Q of the first track's pregap, its first and last frame")
    case.check(by_pregap.sector_provider(FIRST, bytes(SECTOR)) is None and data_of(by_pregap, FIRST + PREGAP) == data[:DATA],
               "the first track's PREGAP: a frame of it from the file, or the track's first not")
    case.check(data_of(by_index, FIRST) == data[:DATA] and q_of(by_index, FIRST + 9)[:6].hex() == "410100000000",
               "the first track's INDEX 00: its frames not from the file, or not index 0")
    by_pregap.close()
    by_index.close()


def check_refusals(suite, rom, folder):
    """Each sheet the image refuses, with the line its message names and a part of what it says."""
    case = suite.case("sheets refused")
    put(folder, "none.cue", "", data_iso=b"".join(filler(n) for n in range(20)), audio_bin=music(30))
    data, audio = 'FILE "data.iso" BINARY\n', 'FILE "audio.bin" BINARY\n'
    one = data + track(1, "MODE1/2048", "INDEX 01 00:00:00")
    sheets = [
        ("a file that is missing", 'FILE "gone.bin" BINARY\n' + track(1, "AUDIO", "INDEX 01 00:00:00"), 1,
         "gone.bin is missing"),
        ("another file type", 'FILE "audio.bin" WAVE\n' + track(1, "AUDIO", "INDEX 01 00:00:00"), 1, "BINARY"),
        ("another track type", data + track(1, "MODE2/2336", "INDEX 01 00:00:00"), 2, "MODE2/2336 track"),
        ("tracks out of order", one + audio + track(3, "AUDIO", "INDEX 01 00:00:00"), 5, "out of order"),
        ("a first track that is not track 1", data + track(2, "MODE1/2048", "INDEX 01 00:00:00"), 2, "out of order"),
        ("a track without INDEX 01", data + track(1, "MODE1/2048", "INDEX 00 00:00:00") + audio
         + track(2, "AUDIO", "INDEX 01 00:00:00"), 2, "track 1 has no INDEX 01"),
        ("a last track without INDEX 01", one + audio + track(2, "AUDIO"), 5, "track 2 has no INDEX 01"),
        ("tracks of two sector sizes in a file", one + track(2, "AUDIO", "INDEX 01 00:00:10"), 4,
         "2048-byte and of 2352-byte"),
        ("a file size that is no multiple", data + track(1, "MODE1/2352", "INDEX 01 00:00:00"), 1, "no multiple"),
        ("an index past its file's end", one + audio + track(2, "AUDIO", "INDEX 01 00:00:30"), 6,
         "past the end of audio.bin"),
        ("a second session", one + "REM SESSION 02\n" + audio + track(2, "AUDIO", "INDEX 01 00:00:00"), 4,
         "second session"),
        ("an image that reaches the ring",
         data + track(1, "MODE1/2048", "INDEX 01 00:00:00", f"POSTGAP {msf(RING - FIRST - 19)}"), 2, "299,300"),
        ("another command", one + "SESSION 2\n", 4, "SESSION is no command"),
        ("a time that is none", data + track(1, "MODE1/2048", "INDEX 01 00:00:75"), 3, "00:00:75 is not a time"),
        ("a file that starts after 00:00:00", data + track(1, "MODE1/2048", "INDEX 01 00:00:01"), 3, "start at 00:00:00"),
        ("indexes out of order",
         data + track(1, "MODE1/2048", "INDEX 01 00:00:00", "INDEX 03 00:00:05", "INDEX 02 00:00:08"), 5,
         "INDEX 02 is out of order"),
        ("an index outside a track", data + "INDEX 01 00:00:00\n", 2, "INDEX outside a track"),
        ("a track before any file", track(1, "AUDIO", "INDEX 01 00:00:00"), 1, "before any FILE"),
        ("a file without a track", one + audio, 4, "audio.bin holds no track"),
        ("a flag that is none", data + track(1, "MODE1/2048", "FLAGS DCP COPY", "INDEX 01 00:00:00"), 3,
         "FLAGS takes PRE, DCP, 4CH, SCMS, not COPY"),
        # A digit that is no number as a sheet writes one.
        ("a track number that is none", data + "  TRACK ² MODE1/2048\n", 2, "out of order"),
        ("a PREGAP after the indexes", data + track(1, "MODE1/2048", "INDEX 01 00:00:00", "PREGAP 00:02:00"), 4,
         "PREGAP comes once"),
    ]
    for what, text, line, said in sheets:
        name = f"refused-{''.join(c if c.isalnum() else '-' for c in what)}.cue"
        path = put(folder, name, text)
        try:
            Image(path, rom).close()
            case.check(False, f"{what}: taken")
        except SheetError as error:
            case.check(str(error).startswith(f"{name}, line {line}: ") and said in str(error), f"{what}: raised {error}")
    refuses(case, lambda: Image(put(folder, "empty.cue", "REM nothing\n"), rom), SheetError, "empty.cue: no track",
            "a sheet without a track")
    # The lead-out may lie where the ring starts.
    image = Image(put(folder, "to-the-ring.cue", data + track(1, "MODE1/2048", "INDEX 01 00:00:00",
                                                              f"POSTGAP {msf(RING - FIRST - 20)}")), rom)
    case.equal(image.lead_out, RING, "the lead-out of an image that ends where the ring starts")
    image.close()
    refuses(case, lambda: Image(folder / "volume.cue", bytes(0x10000)), RunError, "known revision",
            "an image for a dump of no known revision")


class Bench:
    """Copies of one booted board, a case's each, with their violations counted at its end."""

    def __init__(self, suite, rom):
        self.suite, self.rom, self.profile = suite, rom, PROFILES["cdb105"]
        self.base = board(rom, flags=HARNESS_FLAGS)
        strict.apply(self.base, self.profile, None)
        Host(self.base, idle=self.profile.IDLE).boot()

    def run(self, name, body):
        """A case: body gets it and a function that puts a disc into a new copy's drive, for the
        copy, its host and its drive."""
        case, boards = self.suite.case(name), []

        def start(disc):
            bd = self.base.clone()
            boards.append(bd)
            host = Host(bd, idle=self.profile.IDLE)
            drive = Drive(host)
            drive.insert(disc)
            return bd, host, drive

        try:
            body(case, start)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error!r}")
        for bd in boards:
            case.equal(len(bd.log(binding.LOG_VIOLATION)), 0, "violations")
            bd.close()


def check_toc(rom, folder):
    def body(case, start):
        image = Image(folder / "volume.cue", rom)
        _, host, drive = start(image)
        case.equal(get_toc(host), toc(image.tracks, image.lead_out), "the TOC of the volume's image")
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 4, "E1's result on the volume's image")
        image.close()
        image = Image(folder / "flags.cue", rom)
        _, host, drive = start(image)
        entries = get_toc(host)
        case.equal(entries, toc(image.tracks, image.lead_out), "the TOC of the image with FLAGS")
        case.equal([entry >> 24 for entry in entries[1:3]], [0x11, 0x21], "the control/ADR bytes of PRE and DCP in the TOC")
        image.close()
    return body


def check_read(rom, folder):
    def body(case, start):
        data, _ = volume()
        image = Image(folder / "volume.cue", rom)
        _, host, drive = start(image)
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 4, "E1's result")
        case.check(read(host, drive, 0, FIRST + FILES_FROM, 12) == data[FILES_FROM * DATA:(FILES_FROM + 12) * DATA],
                   "the sectors read of a MODE1/2048 track differ from the file's")
        image.close()

        image = Image(folder / "three.cue", rom)
        _, host, drive = start(image)
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result on the image without a header")
        case.check(read(host, drive, 0, FIRST + 4, 8) == b"".join(filler(n) for n in range(4, 12)),
                   "the sectors read of a MODE1/2352 track differ from the file's")
        image.close()

        # Mode 2 sectors. The firmware takes each sector's form from its subheader: the host gets
        # 2048 bytes of a form 1 sector and 2324 of a form 2 sector, both from byte 24.
        image = Image(folder / "mode2.cue", rom)
        held = (folder / "mode2.bin").read_bytes()
        _, host, drive = start(image)
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result on the mode 2 image")
        drive.read_sectors(0, FIRST, 2)
        got = as_bytes(host.get(0, 0, 2, (DATA + FORM2) // 2))
        case.check(got == held[24:24 + DATA] + held[SECTOR + 24:SECTOR + 24 + FORM2],
                   "the sectors read of a MODE2/2352 track differ from the file's, a form 1 and a form 2 sector")
        image.close()
    return body


def check_file_system(rom, folder):
    def body(case, start):
        data, files = volume()
        image = Image(folder / "volume.cue", rom)
        _, host, drive = start(image)
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 4, "E1's result")
        host.command([0x7000, 0, 1 << 8 | 0xFF, 0xFFFF], EFLS, "70 change directory")
        scope = host.command([0x7200, 0, 0, 0], name="72 get file system scope")
        case.equal([scope[0] & 0xFF, *scope[1:]], [0, len(files), 0x0100, 2],
                   "72: the root's file count, the last record flag and the first file ID")
        name = "73 get file info"
        answer = host.command([0x7300, 0, 0x00FF, 0xFFFF], DRDY, name)
        total = (answer[0] & 0xFF) << 16 | answer[1]
        case.equal(total, 6 * len(files), "73: words for the root's files")
        info = take_words(host, name, total)
        expected = [word for _, extent, size in files
                    for word in ((extent + FIRST) >> 16, (extent + FIRST) & 0xFFFF, size >> 16, size & 0xFFFF, 0, 0)]
        case.equal(info, expected, "73: each file's frame address and length")
        for k, (file, extent, size) in enumerate(files):
            sectors = -(-size // DATA)
            host.command([0x7400, 0, (2 + k) << 8, 2 + k], EFLS, f"74 read {file}")
            case.equal(host.command([0x5100, 0, (2 + k) << 8, 0], name="51 get sector number")[3], sectors,
                       f"74: sectors of {file} in its partition")
            got = as_bytes(host.get(2 + k, 0, sectors, sectors * DATA // 2))
            case.check(got == data[extent * DATA:(extent + sectors) * DATA], f"74: the sectors of {file} differ")
        image.close()
    return body


def check_audio(rom, folder):
    def body(case, start):
        held = music(MUSIC)
        sheet = put(folder, "music.cue", 'FILE "volume.iso" BINARY\n' + track(1, "MODE1/2048", "INDEX 01 00:00:00")
                    + 'FILE "music.bin" BINARY\n'
                    + track(2, "AUDIO", "INDEX 01 00:00:00", f"INDEX 02 {msf(INDEX_2)}", f"INDEX 03 {msf(INDEX_3)}")
                    + 'FILE "tail.bin" BINARY\n' + track(3, "AUDIO", "INDEX 01 00:00:00"), music_bin=held)
        image = Image(sheet, rom)
        bd, host, drive = start(image)
        played = []
        bd.set_audio_sink(lambda frame_address, raw, speed: played.append((frame_address, raw)))
        second = image.tracks[1][0]

        def play(cr, what):
            """A play through 10. Returns the sectors the sink got by two sector periods after PEND."""
            count = len(played)
            bd.host_clear_flags(0xFFFF & ~PEND)
            if host.command(cr, name="10 play")[0] >> 8 == REJECT:
                raise RunError(f"{what}: rejected")
            host.wait_for(PEND, what)
            idle_for(host, 2 * SECTOR_CYCLES, f"after {what}")
            return played[count:]

        def of_file(got):
            return all(raw == held[(at - second) * SECTOR:(at - second + 1) * SECTOR] for at, raw in got)

        first = second + PLAYED_FROM
        got = play([0x1080 | first >> 16, first & 0xFFFF, 0x0080, PLAYED], "the play of frames")
        case.equal([at for at, _ in got], list(range(first, first + PLAYED + PLAY_OVERSHOOT)), "the sectors played")
        case.check(of_file(got), "a sector played differs from the file's")
        mark = bd.log_count()
        got = play([0x1000, 2 << 8 | 2, 0x0000, 2 << 8 | 2], "the play of index 2")
        case.equal([at for at, _ in got], list(range(second + INDEX_2, second + INDEX_3 + PLAY_OVERSHOOT)),
                   "the sectors the play of index 2 played")
        case.check(of_file(got), "a sector of index 2 differs from the file's")
        texts = [e.text for e in bd.log(binding.LOG_DRIVE_COMMAND, mark)]
        case.check(texts and texts[0].endswith(f", index 2 of track 2 at {second + INDEX_2}"),
                   f"the play's log entry: {texts[:1]}")
        image.close()
    return body


def check_pregap(rom, folder):
    def body(case, start):
        data, _ = volume(header=False)
        sheet = put(folder, "crossed.cue", 'FILE "plain.iso" BINARY\n' + track(1, "MODE1/2048", "INDEX 01 00:00:00")
                    + 'FILE "gap.bin" BINARY\n' + track(2, "AUDIO", "INDEX 00 00:00:00", f"INDEX 01 {msf(PREGAP)}"),
                    plain_iso=data)
        image = Image(sheet, rom)
        second = image.tracks[1][0]
        first, count = second - PREGAP - PREGAP_BEFORE, PREGAP_BEFORE + PREGAP + PREGAP_AFTER
        before = data[-PREGAP_BEFORE * DATA:]
        # The same disc built by calls: the tracks, the pregap and the data track's last sectors.
        built = Disc(rom, header=None, tracks=image.tracks, lead_out=image.lead_out)
        built.pregap(2)
        built.write(first, before)

        def crossed(disc):
            """The read on disc: the drive commands the firmware sends, whether a report carried
            the pregap's index 0, the position it ends at and the sectors the host gets."""
            bd, host, drive = start(disc)
            result = drive.authenticate(CHECK_PARTITION).result & 0xFF
            mark = bd.log_count()
            drive.read_sectors(0, first, count)
            host.idle_until(lambda: bd.host_response()[0] >> 8 & 0x0F == 1, "the pause after the read")
            commands = [e.text.split(",")[0] for e in bd.log(binding.LOG_DRIVE_COMMAND, mark)]
            index0 = any(e.text.startswith("36 01 02 00") for e in bd.log(binding.LOG_DRIVE_REPORT, mark))
            position = bd.host_response()[1:]
            sectors = host.command([0x5100, 0, 0, 0], name="51 get sector number")[3]
            return result, commands, index0, position, sectors, as_bytes(host.get(0, 0, sectors, sectors * DATA // 2))

        on_image, on_built = crossed(image), crossed(built)
        case.check(on_image == on_built, "the read into the pregap went otherwise on the image than on the disc built "
                   f"by calls: {on_image[:5]}, {on_built[:5]}")
        result, commands, index0, position, sectors, got = on_image
        case.equal(result, 2, "E1's result")
        sent = [bytes.fromhex(command.replace(" ", "")) for command in commands]
        case.equal([command[0] for command in sent], [0x06, 0x06, 0x08], "the drive commands of the read")
        if len(sent) == 3:
            case.equal([int.from_bytes(sent[1][1:4], "big"), sent[1][4], sent[1][8], sent[1][10]], [second, 1, 2, 1],
                       "the frame address, index, track and speed of the play sent at the pregap")
        case.check(index0, "no report carried the pregap's Q, track 2 at index 0")
        case.equal(position, [AUDIO_TRACK << 8 | 2, 0x0100 | (first + count) >> 16, (first + count) & 0xFFFF],
                   "the position after the read")
        case.equal(sectors, PREGAP_BEFORE, "sectors in the partition")
        case.check(got == before, "the data track's sectors did not arrive")
        image.close()
    return body


def check_overlay(rom, folder):
    def body(case, start):
        data, _ = volume(header=False)
        image = Image(put(folder, "overlay.cue", single("plain.iso")), rom)
        written = b"written over the image".ljust(DATA, b"\0")
        image.write(FIRST + 30, written)
        image.unreadable(FIRST + 32, 1, 0x02)
        bd, host, drive = start(image)
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result")
        mark = bd.log_count()
        expected = data[28 * DATA:30 * DATA] + written + data[31 * DATA:36 * DATA]
        case.check(read(host, drive, 0, FIRST + 28, 8) == expected,
                   "not the file's sectors with the written one in its place")
        texts = {e.address: e.text for e in bd.log(binding.LOG_DRIVE_SECTOR, mark)}
        case.equal(texts.get(FIRST + 32), "status 0002", "the log's entry of the sector made unreadable")
        case.equal(texts.get(FIRST + 31), "", "the log's entry of the sector before it")
        image.close()
    return body


def check_tray(rom, folder):
    def body(case, start):
        data, _ = volume(header=False)
        first = Image(folder / "overlay.cue", rom)
        second = Image(put(folder, "other.cue", 'FILE "other.iso" BINARY\n' + track(1, "MODE1/2048", "INDEX 01 00:00:00")
                           + 'FILE "tail.bin" BINARY\n' + track(2, "AUDIO", "INDEX 01 00:00:00"),
                           other_iso=b"".join(filler(1000 + n) for n in range(40))), rom)
        built = Disc(rom, header=None)
        built.write(FIRST + 20, b"built by calls".ljust(DATA, b"\0"))
        _, host, drive = start(first)
        case.equal(get_toc(host), toc(first.tracks, first.lead_out), "the first image's TOC")
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result on the first image")
        case.check(read(host, drive, 0, FIRST + 20, 2) == data[20 * DATA:22 * DATA], "the first image's sectors differ")
        drive.open_tray()
        drive.change(second)
        drive.close_tray()
        case.equal(get_toc(host), toc(second.tracks, second.lead_out), "the second image's TOC")
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result on the second image")
        case.check(read(host, drive, 1, FIRST + 20, 2) == filler(1020) + filler(1021), "the second image's sectors differ")
        # A disc built by calls takes nothing from the image that left: its own sector, then one it
        # does not hold, which the second image's file does.
        drive.open_tray()
        drive.change(built)
        drive.close_tray()
        case.equal(get_toc(host), toc(built.tracks, built.lead_out), "the TOC of the disc built by calls")
        case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result on the disc built by calls")
        case.check(read(host, drive, 2, FIRST + 20, 2) == b"built by calls".ljust(DATA, b"\0") + bytes(DATA),
                   "the disc built by calls: not its own sector and an empty one")
        first.close()
        second.close()
    return body


def check_state(rom, folder):
    def body(case, start):
        sizes = {}
        for sectors in (SMALL, LARGE):
            name = f"state{sectors}"
            with open(folder / f"{name}.iso", "wb") as file:
                file.write(filler(0))
                file.truncate(sectors * DATA)
            image = Image(put(folder, f"{name}.cue", single(f"{name}.iso")), rom)
            bd, host, drive = start(image)
            case.equal(image.lead_out, FIRST + sectors, f"the lead-out of the image of {sectors} sectors")
            sizes[sectors] = len(bd.save())
            if sectors == SMALL:
                # A board that loads the state has the tracks and no image: it reads the drive's own
                # sector where the board that saved it reads the file's.
                case.equal(drive.authenticate(CHECK_PARTITION).result & 0xFF, 2, "E1's result")
                state = bd.save()
                other = board(rom, flags=HARNESS_FLAGS)
                strict.apply(other, PROFILES["cdb105"], None)
                other.drive_select_disc()
                other.load(state)
                loaded = Host(other, idle=PROFILES["cdb105"].IDLE)
                reader = Drive(loaded)
                reader.disc = image
                case.check(read(loaded, reader, 0, FIRST, 1) == bytes(DATA), "the board that loaded the state read the file")
                case.check(read(host, drive, 0, FIRST, 1) == filler(0), "the board that saved the state did not")
                case.equal(len(other.log(binding.LOG_VIOLATION)), 0, "violations on the board that loaded the state")
                other.close()
            image.close()
        case.equal(sizes[LARGE], sizes[SMALL], f"the state's bytes with an image of {LARGE:,} sectors in the drive")
        case.info["bytes"] = sizes[SMALL]
    return body


def extension_sheet(folder, name, payload):
    """The sheet name.cue of the volume with payload as the disc extension its header names."""
    data = bytearray(volume()[0])
    data[EXTENSION_FIELDS:EXTENSION_FIELDS + 8] = ((FIRST + EXTENSION_SECTOR).to_bytes(4, "big")
                                                   + len(payload).to_bytes(4, "big"))
    data[EXTENSION_SECTOR * DATA:EXTENSION_SECTOR * DATA + len(payload)] = payload
    return put(folder, f"{name}.cue", single(f"{name}.iso"), **{f"{name}_iso": bytes(data)})


def extension_image(folder):
    """The sheet of the volume with a loader header alone as its disc extension, and the extension's
    payload."""
    code = bytearray(EXTENSION_HEADER)
    code[0x44] = EXTENSION_REVISION
    payload = extensions.payload.encode(bytes(code))
    return extension_sheet(folder, "extension", payload), payload


def check_extension(rom, folder):
    def body(case, start):
        sheet, payload = extension_image(folder)
        named = Named(FIRST + EXTENSION_SECTOR, len(payload), [(extensions.DISC_LOAD, extensions.DISC_END)])
        image = Image(sheet, rom)
        case.equal(image.named_extension(), named, "the extension the image's header names")
        refuses(case, lambda: image.extension(extensions.DiscExtension("none", b"", payload, []), FIRST + 50),
                ValueError, "no header", "an extension put on an image")
        bd, host, drive = start(image)
        case.equal(drive.named, named, "the extension the drive found as the image went in")
        case.check(set(named.code_ranges) <= set(bd.code_ranges), "the extension's code not declared")
        check = drive.authenticate(CHECK_PARTITION)
        case.equal(check.result & 0xFF, 4, "E1's result")
        case.check(check.missed > 0, "no link transfer missed while the firmware decoded the extension")
        case.equal(host.hardware_info()["revision"], EXTENSION_REVISION, "the CD block revision 01 gives")
        case.info["missed"] = check.missed
        image.close()
        # The header's sector written over the image without its two fields.
        image = Image(sheet, rom)
        image.write(FIRST, IDENTIFIER + MAKER + PRODUCT)
        case.equal(image.named_extension(), None, "the extension named with the header written over")
        _, host, drive = start(image)
        check = drive.authenticate(CHECK_PARTITION)
        case.check(check.result & 0xFF == 4 and check.missed == 0, f"the check with the header written over: {check}")
        case.equal(host.hardware_info()["revision"], 0, "the CD block revision 01 gives without an extension")
        image.close()
        plain = Image(folder / "volume.cue", rom)
        case.equal(plain.named_extension(), None, "the extension the volume's image names")
        plain.close()
    return body


# Scenarios that find the drive with the image in it, and no drive without --disc.
WITH_DISC = """\
assert len(drive.disc.tracks) == 1 and drive.disc.lead_out == 214
assert drive.authenticate(5).result & 0xFF == 4
drive.read_sectors(0, 150, 1)
"""
WITHOUT_DISC = "assert drive is None\n"


def check_cli(suite, dumps, folder):
    case = suite.case("command line")
    firmware, sheet = dumps.roms["cdb105"], folder / "volume.cue"
    status, text, _ = cli_status(["--firmware", firmware, "--disc", sheet])
    case.check(status == 0 and "disc      volume.cue, 1 track, the lead-out" in text
               and "disc authentication result 4 (accepted), firmware ready" in text,
               f"an image: {status}, {text.strip()[-300:]}")
    status, text, _ = cli_status(["--firmware", firmware, "--disc", folder / "extension.cue"])
    said = f"disc authentication result 4 (accepted), CD block revision {EXTENSION_REVISION:02x}, "
    case.check(status == 0 and said in text and " link transfers missed over the disc's extension, firmware ready" in text,
               f"an image with a disc extension: {status}, {text.strip()[-300:]}")
    status, text, _ = cli_status(["--firmware", firmware, "--disc", folder / "overlay.cue"])
    case.check(status == 0 and "disc authentication result 2 (no Saturn header)" in text,
               f"an image without a header: {status}, {text.strip()[-300:]}")
    if "vcd" in dumps.cards:
        # The check comes first: the firmware rejects E0 while the card is on.
        status, text, _ = cli_status(["--firmware", firmware, "--card", dumps.cards["vcd"], "--disc", sheet])
        said = "disc authentication result 4 (accepted), card code loaded and on, MPEG version 2"
        case.check(status == 0 and said in text, f"an image and a card: {status}, {text.strip()[-300:]}")
    else:
        suite.skip("the command line with an image and a card: needs mpeg-card/vcd.bin")
    for name, scenario, arguments in (("with-disc.py", WITH_DISC, ["--disc", sheet]), ("without-disc.py", WITHOUT_DISC, [])):
        (folder / name).write_text(scenario)
        status, text, _ = cli_status(["--firmware", firmware, *arguments, folder / name])
        case.check(status == 0 and f"{name} done" in text, f"the scenario {name}: {status}, {text.strip()[-300:]}")
    refused = folder / "refused-a-second-session.cue"
    status, _, errors = cli_status(["--firmware", firmware, "--disc", refused])
    case.check(status == 2 and f"{refused.name}, line 4" in errors, f"a refused sheet: {status}, {errors.strip()}")
    status, _, errors = cli_status(["--firmware", firmware, "--disc", folder / "gone.cue"])
    case.check(status == 2 and "gone.cue" in errors, f"a sheet that is missing: {status}, {errors.strip()}")
    # CDB105 with two unused words changed and the checksum kept: no known revision.
    changed = bytearray(firmware.read_bytes())
    changed[0xD000:0xD008] = bytes.fromhex("fffffffe00000000")
    (folder / "unknown-firmware.bin").write_bytes(changed)
    status, _, errors = cli_status(["--firmware", folder / "unknown-firmware.bin", "--disc", sheet])
    case.check(status == 2 and "known revision" in errors, f"an image for an unknown dump: {status}, {errors.strip()}")


def check_bootstrap(suite, dumps, folder):
    """The bootstrap example as an image's extension, through the command line. The image carries the
    payload alone, so the run declares the whole disc extension area and the expansion area."""
    case = suite.case("cdb105 bootstrap disc extension from an image")
    try:
        carried = extensions.from_disc_code(BOOTSTRAP)
    except extensions.ExtensionError as error:
        case.check(False, str(error))
        return
    sheet = extension_sheet(folder, "bootstrap", carried.payload)
    text = run_text(case, "the run", ["--firmware", dumps.roms["cdb105"], "--disc", sheet])
    said = EXTENSION_RESULT.search(text)
    if case.check(said, f"result line: {text.strip()[-300:]}"):
        case.equal(int(said.group(1), 16), BOOTSTRAP_REVISION, "the CD block revision 01 gives")
        case.check(int(said.group(2)) > 0, "no link transfer missed over the extension")
        case.check("93 card on" in text, "93 not sent for the card code the image's extension installed")


def run(context):
    suite = Suite("image")
    if "cdb105" not in context.dumps.roms:
        suite.skip("every case: needs cdb105.bin")
        return [suite]
    rom = context.dumps.rom("cdb105")
    folder = context.out / "image"
    folder.mkdir(parents=True, exist_ok=True)
    check_layout(suite, rom, folder)
    check_q(suite, rom, folder)
    check_refusals(suite, rom, folder)
    try:
        bench = Bench(suite, rom)
    except (RunError, EmulatorError) as error:
        suite.case("boot").check(False, f"failed: {error}")
        return [suite]
    bench.run("cdb105 TOC and disc authentication", check_toc(rom, folder))
    bench.run("cdb105 sectors read", check_read(rom, folder))
    bench.run("cdb105 file system", check_file_system(rom, folder))
    bench.run("cdb105 audio and index", check_audio(rom, folder))
    bench.run("cdb105 pregap", check_pregap(rom, folder))
    bench.run("cdb105 written over an image", check_overlay(rom, folder))
    bench.run("cdb105 tray and image change", check_tray(rom, folder))
    bench.run("cdb105 state", check_state(rom, folder))
    bench.run("cdb105 disc extension", check_extension(rom, folder))
    bench.base.close()
    check_cli(suite, context.dumps, folder)
    if context.binutils:
        check_bootstrap(suite, context.dumps, folder)
    else:
        suite.skip("the bootstrap disc extension from an image: no sh-elf- or sh2eb-elf- binutils")
    pins = Pins(suite, context.write_pins)
    pins.total("cases", len(suite.cases))
    pins.close()
    return [suite]
