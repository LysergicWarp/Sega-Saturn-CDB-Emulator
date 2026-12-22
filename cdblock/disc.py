"""A disc in the drive, for firmware the harness has a profile for.

The drive is the library's disc drive: it answers the SH-1's link commands by itself on the board's
clock, a link frame with a report each sector period, or each 16.626 ms by default with the tray
open or no disc, the sectors of a read through the decoder input and DMA channel 0. The
host waits on what the SH-1 writes, skipping the clock on at the firmware's idle loop to the
board's next event, so the idle time it skips costs no instructions. While the drive reads, each
subcode frame it sends is such an event and costs one pass of the idle loop, 97 a sector besides
the sector itself. Nothing here names a firmware address, but the idle loop needs a profile: on
any other dump the disc operations are not supported.

By default the disc has one data track from 00:02:00 with a Saturn header at its first frame
address. Its tracks, their pregaps and index marks, the header's frame address, sectors that are
missing or unreadable and each sector's subcode can be set. A pregap or an index mark is the Q of
its sectors, which the drive reports: without one a track's reports start at index 1 and stay
there. It always holds disc authentication's ring at every check position, the sectors that
scripts/ring/make.py builds from the dump's own tables.
Which positions a check reads follows from the ITU4 count when the firmware recognizes the header,
so the ring is there for any count, as on a pressed disc. The drive answers each authentication
seek as Yabause's emulation does, with values that pass the seek checks, unless the disc has seek
answers of its own: failing, passing or scripted, below.

Little of the drive's behaviour comes from a real drive. Its reports follow what the firmware
accepts, its seek answers are Yabause's or the disc's own and its timing is the library's defaults
unless settings change it. How often a real drive sends link frames with a disc in, how far its
reports lag its sectors and whether a pressed disc holds these sectors at the check positions are
unknown.

The tray opens and closes, and the disc changes while it is open: open_tray, change and close_tray
below. Closed on an empty tray the drive looks for a disc for 3.2 s before it reports none, as a
JVC ENR-013A does. What a real drive reports after its tray closes on a disc, and what it obeys
while the tray is open or empty, is unconfirmed: here a tray closed on a disc reports paused from
its first link frame.

An Image is a disc read from a cue sheet. Its tracks, pregaps, index marks and lead-out come from
the sheet and its sectors from the sheet's files, which the drive reads through its sector provider
as it reaches them, so the image adds nothing to the board or to a saved state. Every frame from
00:02:00 to the lead-out holds a Q, as on a pressed disc, given through the subcode provider. A
sheet holds no subcode and no lead-out: the Q follows the sheet, R to W are zeros and the lead-out
starts where the last file ends. A pregap before track 1 never plays as audio, as no frame before
the first track does, unconfirmed.

A disc's header can name a disc extension, which Disc.extension puts on a disc built by calls and
an image carries in its own header. As the disc goes in, the drive declares the extension's code on
a board that has code ranges declared, and authenticate counts the link transfers the SH-1 misses
while the firmware decodes the extension and runs its entry with interrupts masked.
"""
import bisect
import hashlib
import pathlib
import re
from collections import namedtuple

from . import _scripts, binding
from .extension import DISC_END, DISC_LOAD, EXPANSION_END, LOAD, payload
from .host import EFLS, ESEL, PEND, REJECT, RunError

# make.py imports ring.py by its top-level name.
_ring = _scripts.load("ring", "ring")
_make = _scripts.load("ring", "make", ring=_ring)

SECTOR, DATA, SUBCODE = 2352, 2048, 96
FIRST = 150             # 00:02:00, the data track's first frame address
LAST = 449_999          # 99:59:74, the last frame address the drive reaches
LEAD_OUT = 283_800      # 63:04:00, the latest Sega's disc format standard allows
DATA_TRACK = 0x41       # the control/ADR byte of a data track: bit 6 data, ADR 1
AUDIO_TRACK = 0x01      # and of an audio track
DATA_BIT = 0x40
PREGAP = 150            # two seconds, a pregap's usual length
# The disc's Saturn header: the identifier, a third-party maker ID without a company code and a
# product number. Every other field is 00, so the header names no extension until Disc.extension
# sets its two fields: the extension's frame address, then its encoded length.
IDENTIFIER, MAKER, PRODUCT = b"SEGA SEGASATURN ", b"SEGA TP".ljust(16), b"T-0".ljust(10)
EXTENSION_FIELDS = payload.EXTENSION_FIELDS
# The sectors disc authentication reads for the header, from the first frame address on.
HEADER_SECTORS = payload.HEADER_SECTORS
# The extension a disc's header names: its first frame address, its encoded length and the ranges
# of its code once loaded, none for code the loader does not keep.
Named = namedtuple("Named", "frame_address length code_ranges")
# What Drive.authenticate gives: E1's result word, and the link transfers missed while the
# firmware took the disc's extension.
Check = namedtuple("Check", "result missed")
# The ring's grid: a check reads logo row zone + pass, for zones 0..12 and passes 0..2, in one of
# 70 columns. The special cases of zones 0 and 12, 42 frames for a low column in zone 0 and columns
# modulo 39 or 19 in zone 12, still land on its columns.
RING_ROWS, RING_COLUMNS = 15, 70
# The host status codes in the low bits of CR1's status byte: the drive paused, its tray open and
# its tray closed on no disc.
PAUSE, OPEN, NO_DISC = 1, 6, 7
# How the drive's log ends a command its open tray or its missing disc refused.
TRAY_REFUSALS = ("the tray open, not obeyed", "no disc, not obeyed")


class NotSupported(RunError):
    pass


def _on_disc(frame_address, count=1):
    """Refuses count frame addresses from frame_address on unless the drive reaches them all."""
    if not isinstance(frame_address, int) or not 0 <= frame_address <= LAST + 1 - count:
        raise ValueError(f"frame addresses lie from 0 to {LAST}, not {count} from {frame_address!r} on")


def sector(frame_address, mode=1, submode=0, data=b""):
    """A raw sector: sync, header and data. Mode 1 data starts at byte 16, mode 2 data after the
    subheader at byte 24, which holds submode twice. The rest is 00."""
    raw = bytearray(SECTOR)
    raw[1:11] = b"\xff" * 10
    raw[12:16] = _make.bcd_address(frame_address) + bytes([mode])
    start = 16
    if mode == 2:
        raw[16:24] = bytes([0, 0, submode, 0]) * 2
        start = 24
    raw[start:start + len(data)] = data
    return bytes(raw)


def q_symbols(q):
    """A sector's 96 subcode symbols with q, a Q's ten bytes, in the Q channel: bit 6 of each
    symbol, the most significant bit first, followed by the CRC as a disc holds it, inverted. The
    other bits are 0."""
    q = bytes(q)
    if len(q) != 10:
        raise ValueError(f"a Q is ten bytes before its CRC, not {len(q)}")
    crc = 0
    for byte in q:
        crc = (crc << 8 & 0xFFFF) ^ _CRC[crc >> 8 ^ byte]
    return b"".join(map(_BITS.__getitem__, q + (crc ^ 0xFFFF).to_bytes(2, "big")))


def _crc(byte):
    crc = byte << 8
    for _ in range(8):
        crc = (crc << 1 ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


# The Q's CRC, polynomial 1021 from 0, a byte at a time, and each byte as its eight symbols.
_CRC = [_crc(byte) for byte in range(256)]
_BITS = [bytes((byte >> (7 - k) & 1) << 6 for k in range(8)) for byte in range(256)]
_NOT_Q = int.from_bytes(b"\xbf" * SUBCODE, "big")


def _with_q(symbols, q):
    """A sector's symbols with q in bit 6 of each, their other bits kept."""
    kept = int.from_bytes(symbols, "big") & _NOT_Q
    return (kept | int.from_bytes(q_symbols(q), "big")).to_bytes(SUBCODE, "big")


class SeekAnswers:
    """Answers to the drive's ring seeks, each a report word and four report bytes.
    answer(n, frame_address) gives the nth seek this provider answers, retries counted, on every
    board it answers: a board's clone and a disc inserted again share the count. The firmware
    retries a seek answered with word 0 or ffff at a frame address further on. asked holds (frame
    address, word, bytes) for each seek answered."""

    def __init__(self):
        self.asked = []

    def __call__(self, frame_address):
        word, report = self.answer(len(self.asked), frame_address)
        self.asked.append((frame_address, word, tuple(report)))
        return word, report

    def answer(self, n, frame_address):
        raise NotImplementedError


class Always(SeekAnswers):
    def __init__(self, word, report):
        super().__init__()
        self.word, self.report = word, tuple(report)

    def answer(self, n, frame_address):
        return self.word, self.report


def failing():
    """Word 0 for every seek: the firmware tries the first seek three times, each 206 frames on,
    then gives up with result 3."""
    return Always(0, (0, 0, 0, 0))


def passing(word=0x1000, report=(0x40, 0x20, 0x40, 0x20)):
    """The same answer for every seek. The defaults pass the seek checks as CDB105 makes them:
    the words of a pair agree, and each second byte is half the first."""
    return Always(word, report)


class Scripted(SeekAnswers):
    """answers, (word, four bytes) each, in the order the drive takes the seeks."""

    def __init__(self, answers):
        super().__init__()
        self.answers = [(word, tuple(report)) for word, report in answers]

    def answer(self, n, frame_address):
        if n >= len(self.answers):
            raise RunError(f"ring seek {n} to frame address {frame_address}: "
                           f"the script has {len(self.answers)} answers")
        return self.answers[n]


class Disc:
    """What the drive reads. rom is the dump, whose tables give the ring sectors. header is the
    frame address of the Saturn header, None for none. tracks are (start frame address, control/ADR
    byte) pairs, numbered from 1, and lead_out the lead-out's first frame address. seeks answers the
    ring seeks, as Board.drive_disc_ring_provider takes it: None for Yabause's answers. logo gives
    the good columns of each logo row, out of 106: an int for every row, or a list of 15 counts, one
    a row. The bad columns spread across the row. CDB105 scores a pass from 85 good columns and
    accepts two scoring passes."""

    def __init__(self, rom, header=FIRST, tracks=((FIRST, DATA_TRACK),), lead_out=LEAD_OUT, seeks=None,
                 logo=_ring.LOGO_COLUMNS):
        known = _ring.REVISIONS.get(hashlib.sha1(rom).hexdigest())
        if known is None:
            raise NotSupported("the ring sectors need the check tables of a known revision")
        tables = _ring.Tables(rom, known[1])
        counts = [logo] * RING_ROWS if isinstance(logo, int) else list(logo)
        if len(counts) != RING_ROWS or not all(0 <= c <= _ring.LOGO_COLUMNS for c in counts):
            raise ValueError(f"logo is a count of 0 to {_ring.LOGO_COLUMNS} good columns, or {RING_ROWS} of them")
        self.header, self.tracks, self.lead_out, self.seeks, self.logo = header, list(tracks), lead_out, seeks, counts
        # (frame address, count, state, decoder status) in order, as the drive takes them.
        self.states = []
        self.sectors = {}
        self.subcodes = {}
        # Each pregap's frames by its track's number, and each track's index marks, {index: first
        # frame address}.
        self.pregaps = {}
        self.indexes = {}
        # The extension Disc.extension put on the disc.
        self._extension = None
        if header is not None:
            self.sectors[header] = sector(header, data=IDENTIFIER + MAKER + PRODUCT)
        for row in range(RING_ROWS):
            # Past the header the sectors of a row are the same at every position.
            bodies = [raw[16:] for raw in _make.build(tables, 0, row, _make.spread(counts[row]))]
            for grid_column in range(RING_COLUMNS):
                position = _ring.FIRST_POSITION + _ring.ZONE_FRAMES * row + _ring.COLUMN_FRAMES * grid_column
                for s, body in enumerate(bodies):
                    self.sectors[position + s] = _make.header(position + s) + body

    def write(self, frame_address, data, mode=1, submode=0):
        """Data in sectors from frame_address on, 2048 bytes each, the last padded with zeros.
        Returns the sectors written, at least one. The drive takes the disc's sectors as the disc
        goes in, at insert or change, so a write after it does not reach the drive."""
        count = max(1, -(-len(data) // DATA))
        _on_disc(frame_address, count)
        for k in range(count):
            self.sectors[frame_address + k] = sector(frame_address + k, mode, submode,
                                                     data[k * DATA:(k + 1) * DATA])
        return count

    def extension(self, extension, frame_address):
        """Puts a disc extension on the disc, as cdblock.extension.from_disc_code gives one: its
        payload in mode 1 sectors from frame_address on, and that frame address and the payload's
        length in the header's two fields. Returns the sectors written. A disc without a header of
        its own, as an Image is, raises ValueError: an image's header names its own."""
        if self.header is None:
            raise ValueError("the disc has no header of its own to name an extension in")
        count = self.write(frame_address, extension.payload)
        raw = bytearray(self.sectors[self.header])
        start = (16 if raw[15] == 1 else 24) + EXTENSION_FIELDS
        raw[start:start + 8] = frame_address.to_bytes(4, "big") + len(extension.payload).to_bytes(4, "big")
        self.sectors[self.header] = bytes(raw)
        self._extension = extension
        return count

    def _raw(self, frame_address):
        """The raw sector at frame_address, None where the disc holds none."""
        return self.sectors.get(frame_address)

    def _data(self, frame_address):
        """The mode byte and the 2048 data bytes the firmware takes from the sector at
        frame_address, None where the disc holds none."""
        raw = self._raw(frame_address)
        if raw is None:
            return None
        start = 16 if raw[15] == 1 else 24
        return raw[15], raw[start:start + DATA]

    def named_extension(self):
        """The extension the disc's Saturn header names, a Named, or None: the header as disc
        authentication finds it, in the mode 1 sectors from the first frame address on, with both
        of its extension fields set. The code's ranges are those of the extension Disc.extension
        put there, and the whole disc extension area for any other code the loader keeps: a payload
        whose check value matches, with a nonzero byte at +0x44."""
        for k in range(HEADER_SECTORS):
            found = self._data(FIRST + k)
            if found is None:
                continue
            if found[0] != 1:
                return None
            if found[1].startswith(IDENTIFIER):
                break
        else:
            return None
        header = found[1]
        frame_address = int.from_bytes(header[EXTENSION_FIELDS:EXTENSION_FIELDS + 4], "big")
        length = int.from_bytes(header[EXTENSION_FIELDS + 4:EXTENSION_FIELDS + 8], "big")
        if not frame_address or not length:
            return None
        collected = bytearray()
        for k in range(-(-length // DATA)):
            found = self._data(frame_address + k) if frame_address + k <= LAST else None
            if found is None:
                return Named(frame_address, length, [])
            collected += found[1]
        try:
            code, check, trailer = payload.decode_with_check(bytes(collected[:length]))
        except payload.PayloadError:
            return Named(frame_address, length, [])
        if check != trailer or len(code) < 0x45 or not code[0x44]:
            return Named(frame_address, length, [])
        written = self._extension
        if written is not None and code == payload.pad(written.code):
            return Named(frame_address, length, list(written.code_ranges))
        return Named(frame_address, length, [(DISC_LOAD, DISC_END)])

    def write_audio(self, frame_address, samples):
        """Audio in sectors from frame_address on, 2352 bytes each as the drive plays them: stereo
        pairs of 16-bit little-endian samples, left first, the last sector padded with silence.
        Returns the sectors written, at least one. Before the disc goes in, as write."""
        samples = bytes(samples)
        count = max(1, -(-len(samples) // SECTOR))
        _on_disc(frame_address, count)
        for k in range(count):
            self.sectors[frame_address + k] = samples[k * SECTOR:(k + 1) * SECTOR].ljust(SECTOR, b"\0")
        return count

    def write_subcode(self, frame_address, symbols):
        """The subcode of the sector at frame_address: its 96 symbols in disc order, R to W in the
        low six bits of each and the Q channel in bit 6. The drive sends each symbol whole, and its
        position reports carry the Q when the Q's CRC holds. A sector without any sends zeros and
        reports the Q built from the tracks. A missing or unreadable sector's subcode is sent and
        reported too. Before the disc goes in, as write."""
        _on_disc(frame_address)
        if isinstance(symbols, int):
            raise TypeError(f"a sector's subcode is {SUBCODE} symbols, not the number {symbols}")
        symbols = bytes(symbols)
        if len(symbols) != SUBCODE:
            raise ValueError(f"a sector's subcode is {SUBCODE} symbols, not {len(symbols)}")
        self.subcodes[frame_address] = symbols

    def pregap(self, track, frames=PREGAP):
        """Track number track, the second or a later one, gets a pregap: the frames before its
        start hold a Q that names the track at index 0, with its control/ADR byte and a relative
        time that counts down to zero in the last of them. The drive reports that Q there, and the
        track at index 1 from its start. A data track's pregap after an audio track holds the
        audio track's control/ADR byte up to its last two seconds, as the standard encodes it. The
        Q takes bit 6 of those sectors' symbols and leaves subcode written there its other bits.
        Before the disc goes in, as write."""
        if not 2 <= track <= len(self.tracks):
            raise ValueError(f"a pregap goes before track 2 to {len(self.tracks)}, not {track}")
        if not 0 < frames < self.tracks[track - 1][0] - self.tracks[track - 2][0]:
            raise ValueError(f"a pregap of {frames} frames does not fit in the track before track {track}")
        self.pregaps[track] = frames

    def _end(self, track):
        """The frame address after track number track: the next track's start, or the lead-out."""
        return self.tracks[track][0] if track < len(self.tracks) else self.lead_out

    def index(self, track, number, frame_address):
        """Track number track gets index number, 2 to 99, from frame_address on: the sectors from
        there to its next index mark, or to the track's end, hold a Q that names the track at that
        index, with its control/ADR byte and the time from the track's start. The drive reports
        that Q there, and goes to the index's first sector for a seek or play that asks for it. The
        marks of a track follow their numbers, each after the track's start, and a pregap takes the
        frames it covers. The Q takes bit 6 of those sectors' symbols and leaves subcode written
        there its other bits. Every sector from the mark to the track's end so holds subcode, which
        on a long track makes the disc slow to go in and a saved state large. Before the disc goes
        in, as write."""
        if not 1 <= track <= len(self.tracks):
            raise ValueError(f"an index mark goes in track 1 to {len(self.tracks)}, not {track}")
        if not 2 <= number <= 99:
            raise ValueError(f"an index mark is index 2 to 99, not {number}")
        if not self.tracks[track - 1][0] < frame_address < self._end(track):
            raise ValueError(f"index {number} at {frame_address} does not lie in track {track} after its start")
        marks = dict(self.indexes.get(track, {}))
        marks[number] = frame_address
        ordered = sorted(marks.items())
        if any(at >= later for (_, at), (_, later) in zip(ordered, ordered[1:])):
            raise ValueError(f"index {number} at {frame_address} does not follow the order of track {track}'s marks")
        self.indexes[track] = marks

    def _index_q(self, track, number, frame_address):
        """The Q of the sector at frame_address in track number track, at index number: the
        track's control/ADR byte, the time from its start and the absolute time."""
        start, control = self.tracks[track - 1]
        return (bytes([control, _make.bcd(track), _make.bcd(number)]) + _make.bcd_address(frame_address - start)
                + b"\0" + _make.bcd_address(frame_address))

    def _pregap_q(self, track, frame_address):
        """The Q of the sector at frame_address in the pregap of track number track: index 0 and
        the time left to the track's start. A data track's pregap after an audio track holds the
        audio track's control/ADR byte up to its last two seconds."""
        start, control = self.tracks[track - 1]
        if track > 1 and start - frame_address > PREGAP:
            before = self.tracks[track - 2][1]
            if control & DATA_BIT and not before & DATA_BIT:
                control = before
        return (bytes([control, _make.bcd(track), 0]) + _make.bcd_address(start - 1 - frame_address)
                + b"\0" + _make.bcd_address(frame_address))

    def subcode(self):
        """Each sector's subcode as the drive takes it: the symbols written, and the Q of the index
        marks and then the pregaps in bit 6."""
        merged = dict(self.subcodes)

        def put(frame_address, q):
            merged[frame_address] = _with_q(merged.get(frame_address, bytes(SUBCODE)), q)

        for track, marks in self.indexes.items():
            ordered = sorted(marks.items())
            for k, (number, first) in enumerate(ordered):
                last = ordered[k + 1][1] if k + 1 < len(ordered) else self._end(track)
                for frame_address in range(first, last):
                    put(frame_address, self._index_q(track, number, frame_address))
        for track, frames in self.pregaps.items():
            start = self.tracks[track - 1][0]
            for frame_address in range(start - frames, start):
                put(frame_address, self._pregap_q(track, frame_address))
        return merged

    def missing(self, frame_address, count=1):
        """count frames from frame_address on hold no sector: the drive passes them with nothing to
        read. A later missing or unreadable range wins where they overlap. Before the disc goes
        in, as write."""
        self.states.append((frame_address, count, binding.SECTOR_MISSING, 0))

    def unreadable(self, frame_address, count, status):
        """count frames from frame_address on hold sectors the decoder delivers with status as its
        decoder status. CDB105 reads 0x01, 0x02 and 0x04 as errors for mode 1, form 1 and form 2
        sectors, 0x20 for any. Before the disc goes in, as write."""
        self.states.append((frame_address, count, binding.SECTOR_UNREADABLE, status))

    def unreachable(self, frame_address, count):
        """count frames from frame_address on are a place the drive never finds: a seek there
        reports seeking until another command, and a read that reaches one loses its place the same
        way. Before the disc goes in, as write."""
        self.states.append((frame_address, count, binding.SECTOR_UNREACHABLE, 0))


class SheetError(ValueError):
    """A cue sheet the harness does not read, named with its line in the message."""


# A track type's sector size in its file and its control/ADR byte, and the bits FLAGS adds to it:
# none for SCMS.
TRACK_TYPES = {"MODE1/2352": (SECTOR, DATA_TRACK), "MODE2/2352": (SECTOR, DATA_TRACK),
               "MODE1/2048": (DATA, DATA_TRACK), "AUDIO": (SECTOR, AUDIO_TRACK)}
TRACK_FLAGS = {"PRE": 0x10, "DCP": 0x20, "4CH": 0x80, "SCMS": 0}
# Commands that change nothing of what the drive reads.
_PASSED = ("REM", "CATALOG", "ISRC", "TITLE", "PERFORMER", "SONGWRITER", "CDTEXTFILE")
_WORDS = re.compile(r'"([^"]*)"|(\S+)')
_TIME = re.compile(r"(\d+):([0-5]\d):([0-6]\d|7[0-4])$")


class _File:
    def __init__(self, line, name, path):
        self.line, self.name, self.path = line, name, path
        self.size = self.frames = None      # the sector size of its tracks, and its sectors
        self.last = -1                      # the time of its last index
        self.tracks = []


class _Track:
    def __init__(self, line, number, kind):
        self.line, self.number = line, number
        self.control = TRACK_TYPES[kind][1]
        self.pregap = self.postgap = None
        self.indexes = {}                   # each index's time in the file, in frames


def _read_sheet(sheet):
    """The files of a cue sheet with their tracks, as the sheet states them."""
    files, tracks = [], []
    file = track = None
    line = 0

    def refuse(what, at=None):
        raise SheetError(f"{sheet.name}, line {at or line}: {what}")

    def time(text):
        found = _TIME.match(text)
        if not found:
            refuse(f"{text} is not a time, MM:SS:FF")
        return (int(found[1]) * 60 + int(found[2])) * 75 + int(found[3])

    def digits(text):
        """Whether text is a number as a sheet writes one: isdigit alone takes digits int does not."""
        return text.isascii() and text.isdigit()

    def close(file_too=True):
        """The checks a track, and a file, wait with until the sheet goes on to the next."""
        if track is not None and 1 not in track.indexes:
            refuse(f"track {track.number} has no INDEX 01", track.line)
        if file_too and file is not None and not file.tracks:
            refuse(f"{file.name} holds no track", file.line)

    for line, text in enumerate(sheet.read_text(encoding="utf-8-sig", errors="surrogateescape").splitlines(), 1):
        words = [quoted or plain for quoted, plain in _WORDS.findall(text)]
        if not words:
            continue
        command, given = words[0].upper(), words[1:]
        if command == "REM" and len(given) > 1 and given[0].upper() == "SESSION" and given[1] not in ("1", "01"):
            refuse("a second session")
        if command in _PASSED:
            continue
        if command not in ("FILE", "TRACK", "INDEX", "PREGAP", "POSTGAP", "FLAGS"):
            refuse(f"{command} is no command the harness reads")
        if command != "FLAGS" and len(given) != (1 if command.endswith("GAP") else 2):
            refuse(f"{command} takes {'a time' if command.endswith('GAP') else 'two values'}")
        if command == "FILE":
            close()
            if given[1].upper() != "BINARY":
                refuse(f"a {given[1]} file: only BINARY files are read")
            path = sheet.parent / given[0]
            if not path.is_file():
                refuse(f"{given[0]} is missing")
            file, track = _File(line, given[0], path), None
            files.append(file)
            continue
        if command == "TRACK":
            close(False)
            if file is None:
                refuse("a TRACK before any FILE")
            kind = given[1].upper()
            if kind not in TRACK_TYPES:
                refuse(f"a {given[1]} track: the track types read are {', '.join(TRACK_TYPES)}")
            if not digits(given[0]) or int(given[0]) != len(tracks) + 1 or len(tracks) == 99:
                refuse(f"track {given[0]} is out of order: track {len(tracks) + 1} of at most 99 comes here")
            size = TRACK_TYPES[kind][0]
            if file.size is None:
                file.size, bytes_held = size, file.path.stat().st_size
                if bytes_held % size:
                    refuse(f"{file.name} holds {bytes_held:,} bytes, no multiple of its tracks' {size}-byte sectors",
                           file.line)
                file.frames = bytes_held // size
            elif file.size != size:
                refuse(f"{file.name} holds tracks of {file.size}-byte and of {size}-byte sectors")
            track = _Track(line, len(tracks) + 1, kind)
            file.tracks.append(track)
            tracks.append(track)
            continue
        if track is None:
            refuse(f"{command} outside a track")
        if command == "FLAGS":
            unknown = [flag for flag in given if flag.upper() not in TRACK_FLAGS]
            if unknown or not given:
                refuse(f"FLAGS takes {', '.join(TRACK_FLAGS)}, not {' '.join(unknown) or 'nothing'}")
            for flag in given:
                track.control |= TRACK_FLAGS[flag.upper()]
        elif command == "PREGAP":
            if track.pregap is not None or track.indexes:
                refuse("a PREGAP comes once, before the track's indexes")
            track.pregap = time(given[0])
        elif command == "POSTGAP":
            if track.postgap is not None or 1 not in track.indexes:
                refuse("a POSTGAP comes once, after the track's indexes")
            track.postgap = time(given[0])
        else:
            at = time(given[1])
            if not digits(given[0]) or int(given[0]) > 99:
                refuse(f"an index is 00 to 99, not {given[0]}")
            number = int(given[0])
            if track.postgap is not None or (track.indexes and number <= max(track.indexes)) or (
                    number > 1 and 1 not in track.indexes):
                refuse(f"INDEX {number:02} is out of order in track {track.number}")
            if at >= file.frames:
                refuse(f"INDEX {number:02} at {given[1]} lies past the end of {file.name}, "
                       f"which holds {file.frames:,} sectors")
            if at <= file.last or (file.last < 0 and at):
                refuse(f"INDEX {number:02} at {given[1]}: the indexes of a file start at 00:00:00 and "
                       "each lies after the one before it")
            file.last = track.indexes[number] = at
    close()
    if not tracks:
        raise SheetError(f"{sheet.name}: no track")
    return files


class Image(Disc):
    """A disc read from a cue sheet, for a known revision as any disc. sheet is the sheet's path,
    and each of its files lies relative to it, an absolute path as it is. seeks and logo are Disc's,
    and the ring's sectors lie at every check position as on any disc.

    The sheet's commands: FILE with BINARY, one or more. TRACK of MODE1/2352, MODE2/2352,
    MODE1/2048 or AUDIO, numbered from 1. INDEX, PREGAP, POSTGAP and FLAGS with PRE, DCP, 4CH and
    SCMS. REM, CATALOG, ISRC, TITLE, PERFORMER, SONGWRITER and CDTEXTFILE are passed over. Anything
    else raises SheetError with the sheet's name and line: a file that is missing, not BINARY or
    without a track, another track type or command, a command with another count of values, a
    time that is none, tracks out of order or more than 99, a track without INDEX 01, a command
    of a track outside one, a PREGAP or POSTGAP that is repeated or out of place, another flag, a
    file whose tracks differ in sector size or whose size is no multiple of it, indexes out of
    order, over 99 or past their file's end, a file whose first index is not at 00:00:00, a second
    session, and an image that reaches frame address 299,300, where the ring starts. A sheet
    without a track is refused by its name alone.

    - The first file's first sector lies at frame address 150, and each file follows the one
      before it. A track starts at its INDEX 01, and the lead-out where the last file ends, after
      the last track's POSTGAP.
    - The frames from a track's INDEX 00 to its INDEX 01 are its pregap, read from the file. A
      PREGAP adds frames no file holds before them and moves what follows on by its length, as a
      POSTGAP does after its track. Those frames read as the drive's own: a mode 1 header, or
      silence in an audio track.
    - An INDEX of 2 or more is an index mark, as Disc.index sets one.
    - Every frame from 150 to the lead-out holds a Q: in a pregap and from an index mark on the Q
      that Disc.pregap and Disc.index give, elsewhere its track at index 1. The Q of the first
      track's pregap names track 1 at index 0. Its frames never play as audio, as no frame before
      the first track does, unconfirmed: whether a real drive plays them is not known.
    - A sector of 2352 bytes passes as its file holds it, its header unchecked. A sector of a
      MODE1/2048 track gets the sync pattern, its frame address and mode 1. Its EDC and parity are
      zeros.
    - A data track's control/ADR byte is 41 and an audio track's 01. FLAGS adds 10 for PRE, 20 for
      DCP and 80 for 4CH, and nothing for SCMS.

    The drive reads the sectors and the Q through its sector and subcode providers as it reaches
    them: it sets them as the image goes in, in place of any the board had, and drops them as the
    image leaves. A state so holds nothing of the image's files, and a board that loads one has no
    providers until the image goes into its drive. What is written on the disc lies over the
    image: write, write_audio, missing, unreadable and unreachable as on any disc, and subcode
    written with write_subcode as on any disc too, whole outside the pregaps and index marks and
    with their Q in bit 6 inside them. The files are opened to read, never written, and stay open
    until close."""

    def __init__(self, sheet, rom, seeks=None, logo=_ring.LOGO_COLUMNS):
        sheet = pathlib.Path(sheet)
        tracks, pregaps, marks, extents = [], {}, {}, []
        at = FIRST
        for file in _read_sheet(sheet):
            for k, track in enumerate(file.tracks):
                first = min(track.indexes.values())
                end = min(file.tracks[k + 1].indexes.values()) if k + 1 < len(file.tracks) else file.frames
                at += track.pregap or 0
                extents.append((at, end - first, file.path, first, file.size))
                start = at + track.indexes[1] - first
                tracks.append((start, track.control))
                if track.number > 1 and start > at - (track.pregap or 0):
                    pregaps[track.number] = start - at + (track.pregap or 0)
                later = {number: at + time - first for number, time in track.indexes.items() if number > 1}
                if later:
                    marks[track.number] = later
                at += end - first + (track.postgap or 0)
                if at > _ring.FIRST_POSITION:
                    raise SheetError(f"{sheet.name}, line {track.line}: track {track.number} reaches frame address "
                                     f"{_ring.FIRST_POSITION:,}, where disc authentication's ring starts")
        super().__init__(rom, header=None, tracks=tracks, lead_out=at, seeks=seeks, logo=logo)
        self.sheet = sheet
        self.pregaps.update(pregaps)
        self.indexes.update(marks)
        # Each run of sectors a file holds: its first frame address, its frames, the file, its
        # first sector there and the sector size.
        self._firsts = [first for first, *_ in extents]
        self._files = {}
        try:
            for _, _, path, _, _ in extents:
                if path not in self._files:
                    self._files[path] = open(path, "rb")
        except OSError:
            self.close()
            raise
        self._extents = [(first, frames, self._files[path], sector_at, size)
                         for first, frames, path, sector_at, size in extents]
        self.providers()

    def close(self):
        """Closes the sheet's files. A drive that still holds the image then fails its next read."""
        for file in self._files.values():
            file.close()

    def subcode(self):
        """The symbols written. The Q of the image's frames reaches the drive through the subcode
        provider."""
        return dict(self.subcodes)

    def providers(self):
        """The image's providers, which take what is written on the disc as it is now: the drive
        calls this as the image goes in, so a write after that does not reach the drive."""
        self._written = frozenset(self.sectors)
        self._subcoded = frozenset(self.subcodes)
        self._starts = [start for start, _ in self.tracks]
        self._marks = {track: sorted((at, number) for number, at in marks.items())
                       for track, marks in self.indexes.items()}
        return self.sector_provider, self.subcode_provider

    def sector_provider(self, frame_address, raw):
        """The sector the image's files hold at frame_address, None for a sector written over it
        and where no file holds one."""
        if frame_address in self._written:
            return None
        return self._held(frame_address)

    def _raw(self, frame_address):
        """The sector written at frame_address, or else the one the image's files hold there."""
        raw = self.sectors.get(frame_address)
        return self._held(frame_address) if raw is None else raw

    def _held(self, frame_address):
        """The sector the image's files hold at frame_address, None where no file holds one."""
        k = bisect.bisect_right(self._firsts, frame_address) - 1
        if k < 0:
            return None
        first, frames, file, sector_at, size = self._extents[k]
        if frame_address >= first + frames:
            return None
        file.seek((sector_at + frame_address - first) * size)
        data = file.read(size)
        return data if size == SECTOR else sector(frame_address, data=data)

    def q(self, frame_address):
        """The Q of the sector at frame_address, its ten bytes before the CRC, and whether a pregap
        or an index mark gives it. None before frame address 150 and from the lead-out on, where
        the image holds none."""
        if not FIRST <= frame_address < self.lead_out:
            return None, False
        # The track holding the frame, 0 before the first track's start.
        track = bisect.bisect_right(self._starts, frame_address)
        if track < len(self._starts) and (
                track == 0 or frame_address >= self._starts[track] - self.pregaps.get(track + 1, 0)):
            return self._pregap_q(track + 1, frame_address), True
        marks = self._marks.get(track)
        k = bisect.bisect_right(marks, (frame_address, 99)) if marks else 0
        if k:
            return self._index_q(track, marks[k - 1][1], frame_address), True
        return self._index_q(track, 1, frame_address), False

    def subcode_provider(self, frame_address, symbols):
        """The symbols of the sector at frame_address with the image's Q in bit 6, None where the
        image holds no Q and for subcode written outside the pregaps and index marks."""
        q, marked = self.q(frame_address)
        if q is None or (not marked and frame_address in self._subcoded):
            return None
        return _with_q(symbols, q)


class Drive:
    """The disc drive on host's board. Without the host's idle loop each disc operation raises
    NotSupported. settings name fields of the drive configuration, as Board.drive_select_disc
    takes them."""

    def __init__(self, host, **settings):
        self.host, self.board = host, host.board
        self.settings = settings
        self.disc = None
        # The extension the disc's header named as the disc went in, a Named, or None.
        self.named = None

    def _ready(self, what, disc=True):
        if self.host.idle is None:
            raise NotSupported(f"{what}: disc operations need the firmware's idle loop from its profile, "
                               "and this firmware has none")
        if disc and self.disc is None:
            raise RunError(f"{what}: no disc in the drive")

    def _step(self, name, mark, start, tray=False, missed=None):
        """The step from log index mark, which fails on a link transfer the SH-1 missed or a
        command the drive did not obey: the firmware would retry either, hiding a link fault. A
        step of the tray passes the commands an open tray or a missing disc refused: the SH-1 sends
        what it was at until it has read the drive's report. missed is the count of missed
        transfers that fail the step, every one in the log from mark on unless given."""
        board = self.board
        if missed is None:
            missed = len(board.log(binding.LOG_LINK_MISSED, mark))
        if missed:
            raise RunError(f"{name}: the SH-1 missed a transfer of a link frame")
        refused = [e.text for e in board.log(binding.LOG_DRIVE_COMMAND, mark) if e.text.endswith("not obeyed")]
        if tray:
            refused = [text for text in refused if not text.endswith(TRAY_REFUSALS)]
        if refused:
            raise RunError(f"{name}: the drive did not obey {refused[0]}")
        sectors = len(board.log(binding.LOG_DRIVE_SECTOR, mark))
        return self.host._step(name, None, [], mark, start, sectors=sectors)

    # What the host sees.

    def _unload(self):
        """The disc leaves the drive. An image takes its providers along."""
        if isinstance(self.disc, Image):
            self.board.drive_disc_sector_provider(None)
            self.board.drive_disc_subcode_provider(None)
        self.disc = self.named = None

    def _declare(self, named):
        """On a board with code ranges declared, declares the code of the extension a disc names:
        its ranges, and with no card on the board the expansion area, where a disc extension's
        bootstrap installs card code. Code its entry puts anywhere else is the caller's to
        declare."""
        board = self.board
        if named is None or not named.code_ranges or not board.code_ranges:
            return
        ranges = named.code_ranges if board.card else named.code_ranges + [(LOAD, EXPANSION_END)]
        for start, end in ranges:
            if (start, end) not in board.code_ranges:
                board.add_code_range(start, end)

    def _load(self, disc):
        """The drive takes the disc's tracks, sectors, sector states, subcode and seek answers, and
        an image's providers in place of any the board had. The code of an extension the disc's
        header names is declared, as _declare has it."""
        board = self.board
        self._unload()
        self.named = disc.named_extension()
        self._declare(self.named)
        board.drive_disc_tracks(disc.tracks, disc.lead_out)
        for frame_address, raw in disc.sectors.items():
            board.drive_disc_sector(frame_address, raw)
        for frame_address, count, state, status in disc.states:
            board.drive_disc_sector_state(frame_address, count, state, status)
        for frame_address, symbols in disc.subcode().items():
            board.drive_disc_subcode(frame_address, symbols)
        board.drive_disc_ring_provider(disc.seeks)
        if isinstance(disc, Image):
            sectors, subcode = disc.providers()
            board.drive_disc_sector_provider(sectors)
            board.drive_disc_subcode_provider(subcode)
        self.disc = disc

    def _status(self, code, name, mark, start, tray=False):
        """The step that ends once the status in CR1 is code, as a Saturn reads it whenever the
        SH-1 idles."""
        board = self.board
        self.host.idle_until(lambda: board.host_response()[0] >> 8 & 0x0F == code, name)
        return self._step(name, mark, start, tray)

    def insert(self, disc):
        """The disc goes into the drive, which starts paused at frame address 150 whatever the
        tracks. The SH-1 reads the TOC and seeks to the first frame address, and the step ends once
        the status in CR1 is pause, as a Saturn reads it whenever the SH-1 idles. The drive is
        selected anew, which drops the providers the board had."""
        self._ready("insert", False)
        board = self.board
        mark, start = board.log_count(), board.instructions
        board.drive_select_disc(**self.settings)
        self._load(disc)
        self._status(PAUSE, "drive startup", mark, start)

    def open_tray(self):
        """The tray opens, the disc still in it, and the drive stops where it is. The SH-1 drops
        what it knew of the disc and sets DCHG, and the step ends once the status in CR1 is open."""
        self._ready("open tray", False)
        board = self.board
        mark, start = board.log_count(), board.instructions
        board.drive_disc_tray(True)
        return self._status(OPEN, "tray open", mark, start, True)

    def change(self, disc):
        """With the tray open, disc takes the place of what is in it, None for an empty tray. The
        drive keeps the sector and subcode providers the board was given, and its seek answers are
        the new disc's. An Image that leaves takes its providers along, and one that goes in sets
        its own."""
        self._ready("change", False)
        self.board.drive_disc_present(False)
        self._unload()
        if disc is not None:
            self._load(disc)
            self.board.drive_disc_present(True)

    def close_tray(self):
        """The tray closes. On a disc the drive starts as insert has it, and the step ends once the
        status in CR1 is pause. On an empty tray it ends once the status is no disc."""
        self._ready("close tray", False)
        board = self.board
        mark, start = board.log_count(), board.instructions
        board.drive_disc_tray(False)
        if self.disc is None:
            return self._status(NO_DISC, "tray closed", mark, start, True)
        return self._status(PAUSE, "drive startup", mark, start, True)

    def _missed(self, mark):
        """The link transfers missed from log index mark on, as two counts: those before the drive
        last read the first sector of the extension the disc names, and those from then on. With no
        such read every one is before."""
        board = self.board
        missed = board.log(binding.LOG_LINK_MISSED, mark)
        first = self.named.frame_address if self.named else None
        reads = [entry.cycle for entry in board.log(binding.LOG_DRIVE_SECTOR, mark) if entry.address == first]
        if not reads:
            return len(missed), 0
        before = sum(entry.cycle < reads[-1] for entry in missed)
        return before, len(missed) - before

    def authenticate(self, partition):
        """E0 subcode 0, the check reading into partition, then E1. The drive reads the header,
        makes the four seeks and reads the three passes, and the step ends when the SH-1 sets EFLS.
        Returns a Check: result is E1's result word, 4 in its low byte for an accepted disc, and
        missed the link transfers the SH-1 missed from the first sector of the disc's extension on.

        The firmware decodes an accepted disc's extension and calls its entry with interrupts
        masked, so the drive's strobes go unanswered meanwhile. Those do not fail the step. A
        transfer missed before the extension's first sector does, as any does on a disc that names
        no extension, where missed is 0. What a real drive does with a strobe left unanswered is
        unconfirmed: this one drops the byte and goes on with the link frame."""
        self._ready("E0 check disc")
        host, board = self.host, self.board
        board.host_clear_flags(0xFFFF & ~EFLS)
        answer = host.command([0xE000, 0, partition << 8, 0], name="E0 check disc")
        if answer[0] >> 8 == REJECT:
            raise RunError("E0 check disc: rejected")
        mark, start = board.log_count(), board.instructions
        host.wait_for(EFLS, "drive check")
        before, missed = self._missed(mark)
        self._step("drive check", mark, start, missed=before)
        return Check(host.command([0xE100, 0, 0, 0], name="E1 check result")[1], missed)

    def read_sectors(self, filter_number, frame_address, count):
        """30 connects the drive to filter_number and 10 plays count frames from frame_address. The
        step ends when the SH-1 sets PEND. The drive lands landing_frames before the frame address
        of the read the SH-1 sends and hands those sectors over too, so the step's sector count
        includes them."""
        self._ready("10 play")
        host, board = self.host, self.board
        host.command([0x3000, 0, filter_number << 8, 0], ESEL, "30 connect drive")
        board.host_clear_flags(0xFFFF & ~PEND)
        answer = host.command([0x1080 | frame_address >> 16, frame_address & 0xFFFF,
                               0x0080 | count >> 16, count & 0xFFFF], name="10 play")
        if answer[0] >> 8 == REJECT:
            raise RunError("10 play: rejected")
        mark, start = board.log_count(), board.instructions
        host.wait_for(PEND, "drive read")
        self._step("drive read", mark, start)
