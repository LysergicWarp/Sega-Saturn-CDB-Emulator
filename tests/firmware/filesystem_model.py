"""The discs the file system test reads, and a model of the table the firmware makes of a directory.

A disc holds as much of ISO 9660 as the firmware reads: the primary volume descriptor 16 sectors into
a track, which names the root directory, the directories and the files' data, in mode 1 sectors or in
mode 2 form 1 with the XA fields. The model makes the table from what the test put in a directory,
not from the bytes on the disc.
"""
from dataclasses import dataclass

from .bench import msf
from .image import record

DATA = 2048
# The table's records, 12 bytes each: the directory's own, its parent's and up to 254 files.
RECORD, RECORDS, FILES = 12, 256, 254
# XA attributes with the directory bit.
XA_DIRECTORY = 0x8D55
ROOT = 20


@dataclass
class Entry:
    """What a directory record states: the name, or \\0 for the directory itself and \\1 for its parent,
    the extent and the length. An interleaved file has a unit and a gap. The XA fields are the
    attributes, 0 on a disc without them, and the file number."""
    name: str
    directory: bool
    lba: int
    size: int = DATA
    unit: int = 0
    gap: int = 0
    attributes: int = 0
    number: int = 0

    def on_disc(self):
        """The record in the directory's sector."""
        xa = b""
        if self.attributes:
            xa = bytes(4) + self.attributes.to_bytes(2, "big") + b"XA" + bytes([self.number]) + bytes(5)
        return record(self.lba, self.size, 2 * self.directory, self.name.encode(), self.unit, self.gap, xa)

    def in_table(self):
        """The record in the firmware's table: the frame address, the length, the unit and the gap,
        the file number and an attribute byte, the directory flag in bit 1 and the XA attributes' high
        bits in 3 to 7."""
        attributes = 2 * self.directory | self.attributes >> 8 & 0xF8
        return ((self.lba + 150).to_bytes(4, "big") + self.size.to_bytes(4, "big")
                + bytes([self.unit, self.gap, self.number, attributes]))


@dataclass
class Directory:
    """A directory's records, and where each lies: its sector and its offset there."""
    lba: int
    sectors: int
    records: list
    places: list

    def window(self, first):
        """The firmware's table from file ID first: the table, its files, and the frame and the
        offset of the record after them, 0 and 0 at the directory's end."""
        n = len(self.records)
        count = max(0, min(FILES, n - first))
        table = b"".join(e.in_table() for e in self.records[:2] + self.records[first:first + count])
        table = table.ljust(RECORD * RECORDS, b"\0")
        if first + count >= n:
            return table, count, 0, 0
        sector, offset = self.places[first + count]
        return table, count, self.lba + 150 + sector, offset

    def last_sector(self, first):
        """The sector with the last record a window from first holds."""
        return self.places[min(first + FILES, len(self.records)) - 1][0]


class Disc:
    """A disc's data and its sectors' file numbers by frame address, and its directories by extent."""

    def __init__(self, mode=1):
        self.mode = mode
        self.data, self.numbers, self.directories = {}, {}, {}

    def volume(self, root, at=166):
        """The primary volume descriptor at a frame, with the root directory's record."""
        descriptor = bytearray(DATA)
        descriptor[0:7] = b"\x01CD001\x01"
        own = Entry("\0", True, root.lba, root.sectors * DATA).on_disc()
        descriptor[156:156 + len(own)] = own
        self.data[at] = descriptor

    def directory(self, lba, entries, parent=None, attributes=0):
        """A directory at lba: its own record, its parent's, then the entries, a record that would
        cross a sector's end in the next sector. parent is the parent's extent and sectors, none for a
        root, its own parent. The attributes are those of the first two records."""
        own = Entry("\0", True, lba, attributes=attributes)
        up = Entry("\1", True, *(parent or (lba, 0)), attributes=attributes)
        records, places, sector, offset = [own, up, *entries], [], 0, 0
        for e in records:
            n = len(e.on_disc())
            if offset + n > DATA:
                sector, offset = sector + 1, 0
            places.append((sector, offset))
            offset += n
        sectors = sector + 1
        own.size = sectors * DATA
        up.size = (parent[1] if parent else sectors) * DATA
        for k in range(sectors):
            self.data[lba + 150 + k] = bytearray(DATA)
        for e, (sector, offset) in zip(records, places):
            r = e.on_disc()
            self.data[lba + 150 + sector][offset:offset + len(r)] = r
        self.directories[lba] = Directory(lba, sectors, records, places)
        return self.directories[lba]

    def files(self, entries):
        """The data of the files among the entries, bytes that depend on the frame and the position.
        An interleaved file's cover its gaps too."""
        for e in entries:
            if e.directory:
                continue
            last = (e.size - 1) // DATA
            if e.unit:
                last = last // e.unit * (e.unit + e.gap) + last % e.unit
            for f in range(e.lba + 150, e.lba + 150 + last + 1):
                self.data[f] = bytes((i * 5 + f * 3 + 1) & 0xFF for i in range(DATA))
                self.numbers[f] = e.number

    def user_data(self, f):
        """Frame f's 2048 bytes, zeros where the disc holds none."""
        return bytes(self.data.get(f, bytes(DATA)))

    def sector(self, f):
        """The raw sector of frame f, with the sync, the header and in mode 2 a data subheader."""
        s = bytearray(0x930)
        s[1:11] = b"\xff" * 10
        s[12:16] = bytes([*msf(f), self.mode])
        at = 16
        if self.mode == 2:
            s[16:24] = bytes([self.numbers.get(f, 0), 0, 0x08, 0] * 2)
            at = 24
        s[at:at + DATA] = self.user_data(f)
        return s


def flat():
    """A mode 1 disc without XA fields. The root holds two directories and three files, GAMES a file,
    an interleaved file of unit 2 and gap 1 and the directory EMPTY, MOVIES 60 files over two
    sectors."""
    d = Disc()
    entries = [Entry("GAMES", True, 30), Entry("MOVIES", True, 31, 2 * DATA), Entry("A.BIN;1", False, 40, 5000),
               Entry("B.DAT;1", False, 50), Entry("README.TXT;1", False, 60, 100)]
    root = d.directory(ROOT, entries)
    d.volume(root)
    d.files(entries)
    games = [Entry("X.BIN;1", False, 70, 3 * DATA), Entry("I.STR;1", False, 80, 6 * DATA, 2, 1), Entry("EMPTY", True, 33)]
    parent = ROOT, root.sectors
    d.directory(30, games, parent)
    d.files(games)
    d.directory(33, [], (30, 1))
    d.directory(31, [Entry(f"M{i:03d}.DAT;1", False, 300 + i) for i in range(60)], parent)
    return d


def wide():
    """A mode 1 disc of directories at and past the table's 254 files. MID holds 300 files with
    records of 44 bytes, so record 255, the table's last, lies inside sector 5. In EDGE the first 24
    records have 82 bytes and record 255 is the last of sector 5, with padding after it. In EXACT
    record 255 has 68 bytes and ends at sector 5's end. LAST holds 254 files, as many as the table."""
    d, parent = Disc(), (ROOT, 1)

    def files(count, lba, long=0, exact=None):
        names = [f"F{i:03d}.BIN;1" for i in range(count)]
        names[:long] = ["L" * 38 + name for name in names[:long]]
        if exact is not None:
            names[exact] = "E" * 24 + names[exact]
        return [Entry(name, False, lba + i) for i, name in enumerate(names)]
    directories = {"MID": d.directory(30, files(300, 1000), parent),
                   "EDGE": d.directory(40, files(300, 2000, 24), parent),
                   "EXACT": d.directory(50, files(300, 3000, 24, 253), parent),
                   "LAST": d.directory(60, files(254, 4000), parent)}
    d.volume(d.directory(ROOT, [Entry(name, True, x.lba, x.sectors * DATA) for name, x in directories.items()]))
    return d


def xa():
    """An XA disc in mode 2 form 1 sectors. The root holds XADIR, with the XA attributes' directory
    bit, NODIR, with the ISO 9660 directory flag and XA attributes without that bit, ISODIR, with the
    flag and none of the attribute bits, S.STR, file number 1 and 4 sectors, and 300 more files."""
    d = Disc(mode=2)
    entries = [Entry("XADIR", True, 40, attributes=XA_DIRECTORY), Entry("NODIR", True, 41, attributes=0x0D55),
               Entry("ISODIR", True, 42, attributes=0x0555),
               Entry("S.STR;1", False, 50, 4 * DATA, attributes=0x2D55, number=1)]
    root = d.directory(ROOT, entries + [Entry(f"X{i:03d}.BIN;1", False, 100 + i, attributes=0x0D55) for i in range(300)],
                       attributes=XA_DIRECTORY)
    d.volume(root)
    d.files(entries)
    for lba in (40, 42):
        d.directory(lba, [Entry("Y.BIN;1", False, 60, attributes=0x0D55)], (ROOT, root.sectors), XA_DIRECTORY)
    return d


def two_sessions():
    """The flat disc in session 1 and a second session's track from 30150, whose volume descriptor at
    30166 names a root at 30050."""
    d = flat()
    entries = [Entry("NEW.BIN;1", False, 30060)]
    d.volume(d.directory(30050, entries), 30166)
    d.files(entries)
    return d
