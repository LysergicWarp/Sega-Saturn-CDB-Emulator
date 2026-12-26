"""The file system commands, 70 to 75, on CDB104 and CDB105, on a bench at the file system's layer.

- The drive is started through the link, and E0 on a disc without the Saturn identifier opens the
  delivery gate. The discs are ISO 9660 volumes the test builds (filesystem_model.py). Each read task 7
  asks for goes out as a drive command, and the drive then brings the disc's sectors one at a time.
- 70 with ffffff reads the volume descriptor and the root directory, with a file ID it changes to that
  directory, and 71 moves the table to another part of a directory. After each the table in the buffer
  RAM equals a model of it.
- 72 answers which files the table holds, 73 sends their records to the host, 74 reads a file's sectors
  into a partition, where 61 gets them, and 75 ends a read part way.
- Directories past the table's 254 files, XA fields in mode 2 sectors, an interleaved file, a second
  session, a closed gate and a disc without a volume descriptor.
- Two sectors that end before task 7 runs, and one that ends while it parses the one before: tasks 5
  and 7 are stopped at an address and the next sector arrives there.
- Task 7 with another message at its wake, the commands with the state of an abort in memory, and a
  partition's slots given back to an empty pool.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the words to the host and the responses, and the area's instructions the cases reach.
"""
from .bench import HIRQ, IDLE, drive_command, hex_words, partition, point, qpos, require, run_test
from .filesystem_model import DATA, FILES, RECORD, RECORDS, ROOT, flat, two_sessions, wide, xa
from .read import PAUSED, ReadBench, data
from .state import set_registers

FLAT, WIDE, XA, SESSIONS = flat(), wide(), xa(), two_sessions()
TABLE = 0x09074210
# Task 5 past a sector's completion. Task 7 where it wakes with a message, before it parses a
# directory's sector, past the last one the partition holds, and with the slot it asked the partition for.
COMPLETED, TASK7_WAKE, PARSING, PARSED, SLOT = 0x4896, 0x77C2, 0x7C64, 0x7D7E, 0x797A
# A partition's slots given back to the pool.
RELEASE = 0x5476
# What a sector's delivery posts to task 7, and the last one of a file.
NOTIFIED, LAST_NOTIFIED = 0x07040000, 0x07040001
# What task 7 writes to 0x0a00001e at a request's end.
EFLS = 0x200
ALL = 0xFFFFFF
# The steps of a request: the volume descriptor, the root, a change of directory, a file, and a
# directory read on from the table's end or from a record further on.
DESCRIPTOR, READ_ROOT, CHANGE, READ_FILE, READ_ON, SKIP = 1, 2, 3, 5, 0x14, 0x34


class FileSystemBench(ReadBench):
    """A bench that keeps the drive's report where it pauses."""

    def __init__(self, board):
        super().__init__(board, "filesystem")
        self.paused = PAUSED

    def posted(self, messages, why):
        """The messages posted since the last look, without task 5's own and what a read's sectors and
        its stop post to task 6."""
        self.posts[:] = [p for p in self.posts if p[1] >> 24 != 5 and p[1] not in (0x06050003, 0x06050001)]
        super().posted(messages, why)

    def taken(self, *messages):
        """How many of the messages were posted since the last look, which leaves the others."""
        n = len(self.posts)
        self.posts[:] = [p for p in self.posts if p[1] not in messages]
        return n - len(self.posts)


# The drive and its sectors.

def first_and_last(track):
    """The lead-in reports of the first and the last track."""
    return [[0x04, 0x41, 0, a, 0, 0, 0, 0, track, 0, 0] for a in (0xA0, 0xA1)]


LEAD_IN = [point(0x41, 0x01, 150), *first_and_last(1), point(0x41, 0xA2, 60000)]


def report(d, status, f):
    """The drive's report of frame f: track 1 from 150, and on the disc of two sessions track 2 from
    30150, after its index 0."""
    if d is SESSIONS and f >= 30000:
        return qpos(status, 0x41, 2, f >= 30150, f, 30150)
    return data(status, f)


def startup(b):
    b.start_drive(PAUSED, LEAD_IN)
    require(b.bd.peek32(0x09000068) == 0x41000096 and b.bd.peek8(0x09000000) == 1, "track 1 in the TOC, one session")


def start_sessions(b, sessions, home):
    """The drive started on a disc of more sessions, each session's lead-in reports in turn. After a
    B0 report every complete session asks for the next one, and the drive ends the TOC with status code
    9. The seek after the TOC goes to home, where the drive pauses."""
    bd = b.bd
    b.frame(PAUSED)
    for s, reports in enumerate(sessions):
        require(bd.peek8(0x0F0002A5) == 21 and b.staged()[0] == 0x03, "TOC wanted")
        if s:
            b.sends(drive_command(0x03, s + 1, speed=2), PAUSED, f"TOC of session {s + 1}")
        else:
            b.frame(PAUSED)
        for lead_in in reports:
            b.frame(lead_in)
    require(bd.peek8(0x0F00025F) & 0x80 and bd.peek8(0x0F0002A5) == 21, "TOC of one more session wanted")
    b.sends(drive_command(0x03, len(sessions) + 1, speed=2), PAUSED, "TOC of one more session")
    b.frame([0x94, 0x41, 0, 0x01, 0, 0, 0, 0, 0x00, 0x02, 0x00])
    require(bd.peek8(0x0F0002A5) == 22 and bd.peek32(0x0F0002A0) == home, f"TOC collected, seek to {home}")
    require(bd.peek32(0x09000068) == 0x41000096 and bd.peek8(0x09000000) == len(sessions), "sessions counted")
    b.paused = report(SESSIONS, 0x46, home)
    for _ in range(3):
        b.frame(b.paused)
    require(bd.peek8(0x0F0002A5) == 5 and bd.peek8(0x0F00028A) == 1, "paused")
    b.posts.clear()


def serve(b, d, target):
    """A read from target: 06 goes out from the frame before it, the drive reports reading there, two
    pulses lock the decoder and that frame's sector arrives first."""
    bd, before = b.bd, target - 1
    require(bd.peek8(0x0F0002A5) == 4 and bd.peek32(0x0F0002A0) == target, f"read staged for {target}")
    b.sends(drive_command(0x06, before >> 16, before >> 8 & 0xFF, before & 0xFF, speed=2), b.paused, f"read from {before}")
    b.frame(report(d, 0x36, before))
    require(bd.peek8(0x0F0002A5) == 12, "drive state 12")
    b.lock(0x411A)
    b.sector(d.sector(before))


def at(b, d, f):
    """The drive reports frame f, then its sector arrives, so the frame task 6 keeps and the one task 5
    sees agree."""
    b.frame(report(d, 0x36, f))
    b.sector(d.sector(f))


def notified(b, d, first, count):
    """Sectors that reach the partition, each posted to task 7."""
    for f in range(first, first + count):
        at(b, d, f)
        require(b.taken(NOTIFIED) == 1, f"the sector of {f} to task 7")


def open_gate(b, d, scan=150, home=150):
    """E0 subcode 0 for partition 5 on a disc without the Saturn identifier: the sectors from scan, the
    last session's first track, end the header scan with result 2, which leaves the delivery gate open.
    Task 6 then seeks back to home and pauses."""
    bd = b.bd
    b.host(0xE000, 0, 0x0500, 0)
    require(bd.peek8(0x0907ADCB) == 3 and bd.peek32(0x0F0002BC) == scan, "header scan requested")
    b.posted([0x07810008, 0x06070002], "E0 request")
    serve(b, d, scan)
    f = scan
    while f < scan + 15 and not b.taken(0x06070003):
        at(b, d, f)
        f += 1
    require(f - scan == (15 if d.mode == 1 else 1), f"the scan ends after {f - scan} sectors")
    b.host(0xE100)
    require(bd.peek16(0x0F000786) == 0x0002 and bd.peek8(0x0F000788) == 0xFF and bd.peek8(0x0F0007B0) == 0,
            "result 2, gate open")
    b.sends(drive_command(0x09, home >> 16, home >> 8 & 0xFF, home & 0xFF, speed=2), b.paused, f"seek back to {home}")
    b.frame(b.paused)
    b.frame(b.paused)
    require(bd.peek8(0x0F0002A5) == 5, f"paused at {home}")
    b.posts.clear()


# The commands.

def fs(b, command, fid=0, f=0, offset=0):
    """A file system command with its file ID, filter and offset. Returns the response."""
    return b.host(command << 8 | offset >> 16, offset & 0xFFFF, f << 8 | fid >> 16, fid & 0xFFFF)


def answered(b, command, fid, f, posts, why, offset=0):
    s = b.status_byte()
    require(fs(b, command, fid, f, offset)[0] >> 8 == s, f"{why}: {command:02x} answered")
    b.posted(posts, f"{why}: {command:02x}")


def refused(b, command, fid, f, status, why, offset=0):
    require(fs(b, command, fid, f, offset)[0] >> 8 == status, f"{why}: {command:02x}")
    b.posted([], f"{why}: nothing posted")


def all_wait(b, why):
    s = b.status_byte()
    for command in range(0x70, 0x75):
        refused(b, command, 2, 0, s | 0x80, f"{why}, waits")


def scope(b, files, first, end, why):
    """72: the table's files, its first file ID and whether it reaches the directory's end."""
    s = b.status_byte()
    require(fs(b, 0x72) == [s << 8, files, end << 8, first], f"{why}: 72")
    b.posted([], f"{why}: 72 posts nothing")


def counted(status, words):
    return [status << 8 | words >> 16, words & 0xFFFF, 0, 0]


def sent(b, blocks, end, task, why):
    """The armed transfers to the host, a block of bytes each, then 06, which answers the words and
    posts the end to the task."""
    n = len(b.host_words)
    for _ in blocks:
        b.dma_end()
    data_ = b"".join(blocks)
    require(hex_words(b.host_words[n:]) == data_.hex(), f"{why}: the words to the host")
    s = b.status_byte()
    require(b.host(0x0600) == counted(s, len(data_) // 2), f"{why}: 06 answers the words")
    b.posted([end], f"{why}: end to task {task}")


def info(b, fid, records, payload, why):
    """73: the records of the table's files or of one, for which task 7 takes the transfer lock."""
    bd = b.bd
    s = b.status_byte()
    require(fs(b, 0x73, fid) == counted(s | 0x40, len(records) * RECORD // 2), f"{why}: 73 answers the words")
    b.posted([0x07810000 | payload], f"{why}: 73 to task 7")
    require(b.lock_owner(3) == 7 and bd.peek8(0x0F00025B) == 1 and bd.peek8(0x0F000256) == 7,
            f"{why}: task 7 owns the transfer")
    sent(b, [b"".join(r.in_table() for r in records)], 0x07030001, 7, why)
    require(b.lock_owner(3) == 0 and bd.peek8(0x0F00025B) == 0 and bd.peek8(0x0F000256) == 0, f"{why}: lock free")


def get(b, d, f, frames, why):
    """61: the 2048 data bytes of each sector in partition f, through task 12."""
    require(len(partition(b, f)) == len(frames), f"{why}: the partition's sectors")
    s = b.status_byte()
    require(b.host(0x6100, 0, f << 8, 0xFFFF)[0] >> 8 == s | 0x40, f"{why}: 61 transfer request")
    b.posted([0x0C810061], f"{why}: get to task 12")
    sent(b, [d.user_data(n) for n in frames], 0x0C030001, 12, why)


# A request's reads and its end.

def requested(b, f, mode, number, first, count, notify, state, why):
    """The filter and the connections of a read: CD device 0 feeds filter f, whose true output feeds
    partition f, and the partition's end is connected with device 15. The emptied partition notifies
    task 7."""
    bd, r = b.bd, 0x0F000420 + 16 * f
    require([bd.peek8(r + i) for i in range(4)] == [mode, 0, number, 0] and bd.peek32(r + 4) == 0
            and bd.peek32(r + 8) == first and bd.peek32(r + 12) == count, f"{why}: filter record")
    require(bd.peek8(0x0F000690) == f and bd.peek(0x0F0005A0 + 4 * f, 4) == bytes([0x80, 0x8F, 0xA0 | f, 0xFF])
            and bd.peek8(0x0F00069F) == 0x20 | f, f"{why}: connections")
    require(not partition(b, f) and bd.peek8(0x0F000603 + 6 * f) == notify and bd.peek8(0x0F00078B) == 0,
            f"{why}: partition empty, notification")
    require(bd.peek8(0x0907ADCB) == 1 and bd.peek8(0x0F00076B) == state, f"{why}: disc state 1, state {state}")


def step(b):
    return b.bd.peek8(0x0F00076C)


def ended(b, f, state, why, before=()):
    """A request's end: 0x200 to 0x0a00001e, the state, step 0, disc state 0 and partition f's
    notification off. Task 6 sends the pause and the drive pauses."""
    bd = b.bd
    require(b.written(HIRQ)[-1:] == [EFLS], f"{why}: 0x200 to 0x0a00001e")
    require(bd.peek8(0x0F00076B) == state and step(b) == 0 and bd.peek8(0x0907ADCB) == 0
            and bd.peek8(0x0F000603 + 6 * f) == 0, f"{why}: state {state}, notification off")
    b.posted([*before, 0x06070001], f"{why}: pause to task 6")
    b.sends(drive_command(0x08, speed=2), b.paused, f"{why}: pause")
    b.frame(b.paused)
    require(bd.peek8(0x0F0002A5) == 5, f"{why}: paused")
    b.posts.clear()


def directory_ended(b, f, state, why, before=()):
    """The end of a directory's read also disconnects device 15 and empties partition f."""
    ended(b, f, state, why, before)
    require(b.bd.peek8(0x0F00069F) == 0xFF and b.bd.peek8(0x0F0005A1 + 4 * f) == 0xFF and not partition(b, f),
            f"{why}: device 15 free, partition empty")


def table_is(b, directory, first, why):
    """The table, the word with its first file ID and its files, 0 without files, and where the record
    after them is."""
    bd = b.bd
    table, files, frame, offset = directory.window(first)
    held = bd.peek(TABLE, RECORD * RECORDS)
    wrong = [i for i in range(RECORDS) if held[RECORD * i:RECORD * (i + 1)] != table[RECORD * i:RECORD * (i + 1)]]
    require(not wrong, f"{why}: table records {wrong[:4]}")
    require(bd.peek32(0x0F000758) == (first << 8 | files if files else 0), f"{why}: first file ID and files")
    require(bd.peek32(0x0F00075C) == frame and bd.peek16(0x0F000764) == offset, f"{why}: next record")


def read_directory(b, d, f, directory, first, count, delivered, table_first, why):
    """A directory's sectors, count of them from frame first. Those up to the last one the table needs
    arrive, the table then starts at file ID table_first and the request ends."""
    requested(b, f, 0x40, 0, first, count, 1, 1, why)
    serve(b, d, first)
    notified(b, d, first, delivered)
    table_is(b, directory, table_first, why)
    directory_ended(b, f, 2, why)


def whole_directory(b, d, f, directory, why):
    read_directory(b, d, f, directory, directory.lba + 150, directory.sectors, directory.last_sector(2) + 1, 2, why)


def read_root(b, d, f=0, home=150, lba=ROOT):
    """70 with ffffff for filter f: the volume descriptor 16 frames after home through a filter that
    passes every sector, then the root directory it names."""
    bd, r = b.bd, 0x0F000420 + 16 * f
    root = d.directories[lba]
    answered(b, 0x70, ALL, f, [0x07810000, 0x06070000], "root")
    require(bd.peek8(0x0F000772) == f and step(b) == DESCRIPTOR and bd.peek32(0x0F00074C) == 0, "volume descriptor wanted")
    require(bd.peek8(r) == 0 and bd.peek32(r + 8) == 0 and bd.peek32(r + 12) == 0 and bd.peek8(0x0F000603 + 6 * f) == 1
            and bd.peek8(0x0F000690) == f and bd.peek8(0x0907ADCB) == 1 and bd.peek8(0x0F00076B) == 0,
            "every sector through filter f")
    serve(b, d, home + 16)
    notified(b, d, home + 16, 1)
    require(bd.peek32(0x0F000760) == lba + 150 and bd.peek16(0x0F000766) == root.sectors and step(b) == READ_ROOT,
            "root found")
    b.posted([0x06070000], "root's read")
    whole_directory(b, d, f, root, "root")


def ready(b, d, f=0):
    """The drive started, the gate open and the root directory in the table."""
    startup(b)
    open_gate(b, d)
    read_root(b, d, f)


def change(b, d, fid, lba, why):
    """70 with a file ID, for filter 0."""
    bd = b.bd
    answered(b, 0x70, fid, 0, [0x07810001, 0x06070000], why)
    require(step(b) == CHANGE and bd.peek16(0x0F000768) == 0 and bd.peek8(0x0F00076D) == 0
            and bd.peek32(0x0F000758) == 0x200, f"{why}: directory wanted")
    whole_directory(b, d, 0, d.directories[lba], why)


def move_table(b, d, directory, fid, first, delivered, how, why):
    """71 where the file ID's record is still to be read, from sector first to the directory's end."""
    answered(b, 0x71, fid, 0, [0x07810002, 0x06070000], why)
    require(step(b) == how, f"{why}: step {step(b):02x}")
    # A file ID past the directory's end leaves the table as it was.
    table_first = fid if fid < len(directory.records) else 2
    read_directory(b, d, 0, directory, directory.lba + 150 + first, directory.sectors - first, delivered, table_first, why)


def end_alone(b, why):
    """A request that needs no read writes 0x200 to 0x0a00001e and leaves disc state 1."""
    bd = b.bd
    require(b.written(HIRQ)[-1:] == [EFLS] and bd.peek8(0x0907ADCB) == 1 and bd.peek8(0x0F00076B) == 2 and step(b) == 0,
            f"{why}: the end alone")


def moved_in_place(b, directory, fid, first, why):
    """71 where the table holds what it needs."""
    answered(b, 0x71, fid, 0, [0x07810002], why)
    end_alone(b, why)
    table_is(b, directory, first, why)


def read_file(b, d, f, fid, offset, frames, number, why):
    """74: the file's frames through a filter that passes them and the file number alone, with
    0x0f00034c counting them down. The last one is posted to task 7, which ends the request and leaves
    the sectors in partition f."""
    bd = b.bd
    answered(b, 0x74, fid, f, [0x07810006, 0x06070000], why, offset)
    requested(b, f, 0x41, number, frames[0], len(frames), 2, 2, why)
    require(bd.peek32(0x0F00034C) == len(frames) and step(b) == READ_FILE and bd.peek8(0x0F000770) == number,
            f"{why}: sectors to come")
    serve(b, d, frames[0])
    for n in frames:
        at(b, d, n)
        require(not b.taken(NOTIFIED) and b.taken(LAST_NOTIFIED) == (n == frames[-1]),
                f"{why}: posted at the last sector alone")
    require(bd.peek32(0x0F00034C) == 0, f"{why}: none to come")
    ended(b, f, 2, why)
    require(bd.peek8(0x0F00069F) == 0x20 | f, f"{why}: device 15 still connected")


# The cases.

def scope_and_file_info(b):
    """The root's 5 files from file ID 2, the end of the directory. 73 sends them all, one, or with ID
    0 the directory's own record."""
    records = FLAT.directories[ROOT].records
    ready(b, FLAT, 2)
    scope(b, 5, 2, True, "root")
    info(b, ALL, records[2:7], 5, "all")
    info(b, 3, records[3:4], 4, "ID 3")
    info(b, 0, records[:1], 4, "ID 0")
    refused(b, 0x73, 7, 0, 0xFF, "ID 7, past the files")


def read_files(b):
    """A.BIN, 5000 bytes in 3 sectors, from its start and from sector 2, then two files of one sector.
    An offset at the file's end and an ID past the files are refused after their sector count and index
    are written."""
    bd = b.bd
    ready(b, FLAT, 1)
    for fid, offset, frames, why in ((4, 0, [190, 191, 192], "A.BIN"), (4, 2, [192], "A.BIN from sector 2"),
                                     (6, 0, [210], "README.TXT"), (5, 0, [200], "B.DAT")):
        read_file(b, FLAT, 1, fid, offset, frames, 0, why)
        get(b, FLAT, 1, frames, why)
    refused(b, 0x74, 4, 1, 0xFF, "offset 3 of 3", 3)
    require(bd.peek32(0x0F00074C) == 3 and bd.peek8(0x0F00076E) == 4, "sectors and index kept")
    refused(b, 0x74, 9, 1, 0xFF, "ID 9")
    require(bd.peek8(0x0F00076E) == 0xFF, "index ff")
    refused(b, 0x74, 4, 24, 0xFF, "filter 24")


def change_directory(b):
    """To GAMES and MOVIES and back through file ID 1, the parent. ID 0, the directory itself, only
    ends the request. A file, an ID past the files and filter 24 are refused."""
    ready(b, FLAT)
    change(b, FLAT, 2, 30, "GAMES")
    change(b, FLAT, 1, ROOT, "parent")
    change(b, FLAT, 3, 31, "MOVIES")
    change(b, FLAT, 1, ROOT, "parent again")
    answered(b, 0x70, 0, 0, [0x07810001], "ID 0")
    end_alone(b, "ID 0")
    table_is(b, FLAT.directories[ROOT], 2, "table kept")
    refused(b, 0x70, 4, 0, 0xFF, "a file")
    refused(b, 0x70, 9, 0, 0xFF, "ID 9")
    refused(b, 0x70, 2, 24, 0xFF, "filter 24")


def read_interleaved(b):
    """I.STR, unit 2 and gap 1, from its sector 3: one unit and gap and one sector into the file, frame
    234. The read counts the file's 3 sectors left from there, so it holds a gap's sector and ends
    before the file's last."""
    ready(b, FLAT)
    change(b, FLAT, 2, 30, "GAMES")
    read_file(b, FLAT, 0, 3, 3, [234, 235, 236], 0, "I.STR from sector 3")
    get(b, FLAT, 0, [234, 235, 236], "I.STR from sector 3")


def abort(b):
    """75 with nothing to end, during a directory's read, which leaves state 0, and during a file's,
    which leaves state 2 and the sectors read. The other commands wait during a directory's read alone.
    From state 0 70 reads the root again, whose place is known."""
    bd = b.bd
    root = FLAT.directories[ROOT]
    ready(b, FLAT)
    answered(b, 0x75, 0, 0, [0x07810007], "nothing to end")
    require(b.written(HIRQ)[-1:] == [EFLS] and bd.peek8(0x0F00076B) == 2 and bd.peek8(0x0907ADCB) == 0, "the end alone")
    answered(b, 0x70, 2, 0, [0x07810001, 0x06070000], "GAMES")
    serve(b, FLAT, 180)
    all_wait(b, "directory's read")
    s = b.status_byte()
    require(fs(b, 0x75)[0] >> 8 == s, "75 answered")
    directory_ended(b, 0, 0, "directory's read", [0x07810007])
    for command in (0x72, 0x71, 0x70):
        refused(b, command, 2, 0, 0xFF, "state 0")
    answered(b, 0x70, ALL, 0, [0x07810000, 0x06070000], "root again")
    require(step(b) == READ_ROOT, "root's place known")
    whole_directory(b, FLAT, 0, root, "root again")
    answered(b, 0x74, 4, 0, [0x07810006, 0x06070000], "A.BIN")
    serve(b, FLAT, 190)
    at(b, FLAT, 190)
    scope(b, 5, 2, True, "during a file's read")
    s = b.status_byte()
    require(fs(b, 0x75)[0] >> 8 == s, "75 answered")
    ended(b, 0, 2, "file's read", [0x07810007])
    get(b, FLAT, 0, [190], "the sector read")


def gate_closed(b):
    """Without E0 the volume descriptor's sector disconnects the CD device and goes back to the pool,
    and task 7 never sees it."""
    startup(b)
    answered(b, 0x70, ALL, 0, [0x07810000, 0x06070000], "root")
    serve(b, FLAT, 166)
    at(b, FLAT, 166)
    require(not b.taken(NOTIFIED) and b.bd.peek8(0x0F000690) == 0xFF and not partition(b, 0) and step(b) == DESCRIPTOR,
            "dropped at the closed gate")
    s = b.status_byte()
    require(fs(b, 0x75)[0] >> 8 == s, "75 answered")
    ended(b, 0, 0, "descriptor's read", [0x07810007])


def no_volume_descriptor(b):
    """Frame 166 with a descriptor of another type ends the request with state 0."""
    d = flat()
    d.data[166][0] = 2
    startup(b)
    open_gate(b, d)
    answered(b, 0x70, ALL, 0, [0x07810000, 0x06070000], "root")
    serve(b, d, 166)
    notified(b, d, 166, 1)
    directory_ended(b, 0, 0, "no volume descriptor")
    require(b.bd.peek32(0x0F000760) == 0, "no root")
    refused(b, 0x72, 0, 0, 0xFF, "state 0")


def empty_directory(b):
    """EMPTY, with its own and its parent's record alone: no files from ID 0, and ID 0 still has its
    record."""
    ready(b, FLAT)
    change(b, FLAT, 2, 30, "GAMES")
    change(b, FLAT, 4, 33, "EMPTY")
    scope(b, 0, 0, True, "EMPTY")
    refused(b, 0x73, ALL, 0, 0xFF, "no files")
    info(b, 0, FLAT.directories[33].records[:1], 4, "ID 0")
    answered(b, 0x71, 2, 0, [0x07810002], "ID 2")
    end_alone(b, "ID 2")
    change(b, FLAT, 1, 30, "GAMES again")


def second_session(last_b0):
    """Session 1's B0 report gives the next session's start as 30000. E0 scans from 30150, the last
    session's first track. With a B0 in session 2 too, for a session at 50000, 0x09000214 keeps 30000:
    the drive pauses at 30150 and 70 reads session 2's volume descriptor. Without it 0x09000214 is 0 and
    70 reads session 1's."""
    def b0(*start):
        return [0x04, 0x45, 0, 0xB0, *start, 0, 0x79, 0, 0]

    def body(b):
        bd = b.bd
        sessions = [[b0(0x06, 0x40, 0x00), point(0x41, 0x01, 150), *first_and_last(1), point(0x41, 0xA2, 20000)],
                    [point(0x41, 0x02, 30150), *first_and_last(2), point(0x41, 0xA2, 40000)]]
        if last_b0:
            sessions[1].insert(0, b0(0x11, 0x06, 0x50))
        home = 30150 if last_b0 else 150
        start_sessions(b, sessions, home)
        require(bd.peek32(0x09000210) == (50000 if last_b0 else 30000)
                and bd.peek32(0x09000214) == (30000 if last_b0 else 0), "the two latest starts B0 gave")
        require(bd.peek8(0x09000001) == 1 and bd.peek8(0x09000002) == 2 and bd.peek32(0x090001F4) == 0x41010000
                and bd.peek32(0x090001F8) == 0x41020000 and bd.peek32(0x090001FC) == 0x41000000 | 40000,
                "session 1's first track, session 2's last track and lead-out")
        open_gate(b, SESSIONS, 30150, home)
        read_root(b, SESSIONS, 0, home, 30050 if last_b0 else ROOT)
    return body


def move_the_table(b):
    """71 on MID, whose table holds IDs 2 to 255. ID 400, past the directory, reads the rest without
    finding it. ID 280 is found there, in two sectors that both reach the partition before task 7 runs.
    ID 100, before the table's first, reads the directory from its start. IDs 0 and 1, those the table
    holds up to the directory's end and those past it only end the request."""
    mid = WIDE.directories[30]
    require(mid.sectors == 7 and mid.places[255][0] == mid.places[256][0] == 5, "ID 256 in sector 5, after the table's last")
    ready(b, WIDE)
    change(b, WIDE, 2, 30, "MID")
    scope(b, FILES, 2, False, "MID")
    move_table(b, WIDE, mid, 400, 5, 2, SKIP, "ID 400")
    answered(b, 0x71, 280, 0, [0x07810002, 0x06070000], "ID 280")
    require(step(b) == SKIP and b.bd.peek32(0x0F000750) == 256, "ID 280: read on from ID 256")
    requested(b, 0, 0x40, 0, 185, 2, 1, 1, "ID 280")
    serve(b, WIDE, 185)
    # 186's sector arrives with task 5 stopped past 185's completion. The drive reports 186 first, so the
    # frames task 6 compares agree after both.
    b.frame(data(0x36, 186))
    b.dma0(WIDE.sector(185))
    b.deferred(at=COMPLETED)
    b.dma0(WIDE.sector(186), at=COMPLETED)
    b.deferred()
    require(b.taken(NOTIFIED) == 2, "both sectors to task 7")
    table_is(b, mid, 280, "ID 280")
    directory_ended(b, 0, 2, "ID 280")
    move_table(b, WIDE, mid, 100, 0, 7, SKIP, "ID 100")
    for fid, first in ((110, 110), (110, 110), (1, 110), (0, 110), (400, 110)):
        moved_in_place(b, mid, fid, first, f"ID {fid}")
    refused(b, 0x71, 2, 24, 0xFF, "filter 24")


def move_and_read_on(b):
    """71 with an ID the table holds, more of the directory left to read: the records from it move to
    the table's start and task 7 reads on after the last."""
    ready(b, WIDE)
    change(b, WIDE, 2, 30, "MID")
    move_table(b, WIDE, WIDE.directories[30], 50, 5, 2, READ_ON, "ID 50")


def full_at_a_sector_end(b):
    """The table full at a sector's end: EDGE's next record starts sector 6 after padding, EXACT's after
    a record that ends the sector, and LAST has none."""
    edge, exact = (WIDE.directories[lba] for lba in (40, 50))
    require(edge.places[255] == (5, 1980) and edge.places[256] == (6, 0), "EDGE: 24 bytes of padding after ID 255")
    require(exact.places[255] == (5, DATA - 68) and exact.places[256] == (6, 0), "EXACT: ID 255 ends sector 5")
    ready(b, WIDE)
    change(b, WIDE, 3, 40, "EDGE")
    scope(b, FILES, 2, False, "EDGE")
    change(b, WIDE, 1, ROOT, "parent")
    change(b, WIDE, 4, 50, "EXACT")
    change(b, WIDE, 1, ROOT, "parent again")
    change(b, WIDE, 5, 60, "LAST")
    scope(b, FILES, 2, True, "LAST")


def stale_notification(b):
    """MID's second sector completes while task 7 parses the first. Task 7 takes it from the partition
    in the same run, and its message still waits: task 7 wakes for it with the partition empty and gets
    slot ff."""
    bd = b.bd
    mid = WIDE.directories[30]
    ready(b, WIDE)
    answered(b, 0x70, 2, 0, [0x07810001, 0x06070000], "MID")
    requested(b, 0, 0x40, 0, 180, mid.sectors, 1, 1, "MID")
    serve(b, WIDE, 180)
    b.frame(data(0x36, 181))
    b.dma0(WIDE.sector(180))
    b.deferred(at=PARSING)
    b.dma0(WIDE.sector(181), at=PARSING)
    b.deferred(at=PARSED)
    parsed = sum(sector < 2 for sector, _ in mid.places)
    require(bd.peek8(0x0F00076D) == parsed and not partition(b, 0), f"{parsed} records parsed in one run")
    b.run({SLOT}, from_stop=True)
    require(b.exit == SLOT and bd.cpu().r[1] == 0xFF and step(b) == 4 and not partition(b, 0), "the second message: slot ff")


def xa_directories(b):
    """70 takes XADIR by the XA attributes' directory bit and ISODIR by the ISO 9660 flag, and refuses
    NODIR, whose XA attributes have no directory bit."""
    ready(b, XA)
    change(b, XA, 2, 40, "XADIR")
    change(b, XA, 1, ROOT, "parent")
    refused(b, 0x70, 3, 0, 0xFF, "NODIR")
    change(b, XA, 4, 42, "ISODIR")
    change(b, XA, 1, ROOT, "parent again")


def directory_after_a_file(b):
    """74 on S.STR leaves file number 1 in the filter and a mode that compares it. 71 past the table
    reads on without setting the mode, so the directory's sectors, file number 0, fail the filter and
    the request stays open until 75."""
    root = XA.directories[ROOT]
    ready(b, XA, 1)
    read_file(b, XA, 1, 5, 0, [200, 201, 202, 203], 1, "S.STR")
    get(b, XA, 1, [200, 201, 202, 203], "S.STR")
    answered(b, 0x71, 280, 1, [0x07810002, 0x06070000], "ID 280")
    after = root.places[256][0]
    first = ROOT + 150 + after
    requested(b, 1, 0x41, 1, first, root.sectors - after, 1, 1, "ID 280")
    serve(b, XA, first)
    for f in range(first, ROOT + 150 + root.sectors):
        at(b, XA, f)
    require(not b.taken(NOTIFIED) and not partition(b, 1) and b.bd.peek8(0x0F00076B) == 1 and step(b) == SKIP,
            "no sector in partition 1, still reading")
    s = b.status_byte()
    require(fs(b, 0x75)[0] >> 8 == s, "75 answered")
    directory_ended(b, 1, 0, "ID 280", [0x07810007])


def abort_in_progress(b):
    """State 4, the abort's: every command waits and 75 is answered without a message."""
    ready(b, FLAT)
    b.bd.poke(0x0F00076B, b"\x04")
    refused(b, 0x70, ALL, 0, b.status_byte() | 0x80, "root")
    all_wait(b, "state 4")
    answered(b, 0x75, 0, 0, [], "state 4")


def task7_wakes(b, command, message, instead):
    """A command up to where task 7 wakes with its message, which another one replaces, then on to
    idle."""
    b.send(command << 8, 0, 0, 0, {TASK7_WAKE})
    require(b.exit == TASK7_WAKE and b.bd.cpu().r[11] == message, f"task 7 wakes with {message:08x}")
    set_registers(b.bd, r11=instead)
    b.run(from_stop=True)
    require(b.exit == IDLE, "idle")


def sector_in_state_2(b):
    """After 70 with ID 0 has left disc state 1, a sector's message in state 2 does nothing."""
    ready(b, FLAT)
    answered(b, 0x70, 0, 0, [0x07810001], "ID 0")
    task7_wakes(b, 0x75, 0x07810007, NOTIFIED)
    require(b.visited(0x795E) and EFLS not in b.written(HIRQ), "taken, no end")
    require(b.bd.peek8(0x0907ADCB) == 1 and b.bd.peek8(0x0F00076B) == 2, "state kept")


def transfer_end(payload):
    """06 after 73, its message to task 7 with a payload task 7 does not take: the transfer lock stays
    task 7's."""
    def body(b):
        ready(b, FLAT)
        s = b.status_byte()
        require(fs(b, 0x73, 2) == counted(s | 0x40, RECORD // 2), "73 answered")
        b.posted([0x07810004], "73 to task 7")
        b.dma_end()
        task7_wakes(b, 0x06, 0x07030001, 0x07030000 | payload)
        require(b.lock_owner(3) == 7 and b.bd.peek8(0x0F00025B) == 0, "lock kept")
    return body


def into_empty_pool(b):
    """The free pool's slots in partition 3, the pool empty and the buffer full: the partition's slots
    are the pool again, the buffer-full byte is cleared and the buffered sectors drop by their count."""
    bd = b.bd
    head, tail, count = bd.peek(0x0F000348, 3)
    require(count == 200 and not partition(b, 3), "200 free slots, partition 3 empty")
    bd.poke(0x0F000348, b"\xff\xff\x00\xff")
    bd.poke(0x0F000350, count.to_bytes(2, "big"))
    bd.poke(0x0F000612, bytes([head, tail, count]))
    bd.poke(0x0F000616, b"\x02\x03")
    set_registers(bd, r1=3)
    b.call(RELEASE, 7)
    require(bd.peek(0x0F000348, 4) == bytes([head, tail, count, 0]) and bd.peek16(0x0F000350) == 0,
            "the partition's slots are the pool, the byte cleared")
    require(not partition(b, 3) and bd.peek16(0x0F000612) == 0xFFFF and bd.peek16(0x0F000616) == 0xFFFF, "partition 3 empty")
    b.posted([], "nothing posted")


WAKE = f"reset, task 7's message changed at 0x{TASK7_WAKE:04x} on the way"
CASES = [
    ("change-directory-root", "reset", lambda b: ready(b, FLAT)),
    ("scope-and-file-info", "reset", scope_and_file_info),
    ("read-file", "reset", read_files),
    ("change-directory", "reset", change_directory),
    ("read-file-interleaved", "reset", read_interleaved),
    ("abort-file", "reset", abort),
    ("gate-closed", "reset", gate_closed),
    ("no-volume-descriptor", "reset", no_volume_descriptor),
    ("empty-directory", "reset", empty_directory),
    ("multi-session-last-b0", "reset", second_session(True)),
    ("multi-session-no-last-b0", "reset", second_session(False)),
    ("read-directory-windows", "reset", move_the_table),
    ("read-directory-inside", "reset", move_and_read_on),
    ("table-full-edges", "reset", full_at_a_sector_end),
    ("stale-sector-notification", "reset", stale_notification),
    ("xa-directories", "reset", xa_directories),
    ("read-directory-after-read-file", "reset", directory_after_a_file),
    ("state-4", "reset, the state changed on the way", abort_in_progress),
    ("sector-in-state-2", WAKE, sector_in_state_2),
    ("transfer-end-payload-0", WAKE, transfer_end(0)),
    ("transfer-end-payload-2", WAKE, transfer_end(2)),
    ("partition-empty-into-empty-pool", f"0x{RELEASE:04x}, the idle state changed", into_empty_pool),
]


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), hostWords=len(b.host_words),
                responses=[hex_words(r) for r in b.responses])


def run(context):
    return run_test(context, "filesystem", CASES, FileSystemBench, figures)
