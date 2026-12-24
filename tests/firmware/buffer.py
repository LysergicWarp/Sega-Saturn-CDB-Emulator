"""The buffer commands, groups 4 and 5 with 65 to 67, on CDB104 and CDB105, on a bench at the buffer
layer.

- The host puts whole sectors of chosen frames, modes and subheaders through a filter with 64 and
  words on DMA channel 1.
- Groups 4 and 5 set and read the filters, their connections and the partitions. Task 4 carries out
  the settings, the actual size of 52 and the frame search of 55. Task 13 copies and moves sectors for
  65 and 66.
- After each step the filters, connections, partitions, free pool and slots in memory equal a model
  the test changes the same way (buffer_model.py).
- A copy, a move and a size interrupted by another command: a task is stopped at an address and the
  host's command arrives there. The size counted under a move ends before a read past the buffer, where
  no device answers and the library ends the run.
- Tasks 4 and 13 entered at their wakes with a message and a request in memory.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered and the responses, and the area's instructions the cases reach.
"""
from .bench import HIRQ, IDLE, Bench, hex_words, require, run_test, slot
from .buffer_model import Model, sector
from .state import poke32
from .transfer import STOPS, end, lengths, open_transfer

# Tasks 4 and 13: where each waits for a message and where it wakes with one.
TASK4_WAIT, TASK4_WAKE, TASK13_WAIT, TASK13_WAKE = 0x5702, 0x5704, 0x6FD0, 0x6FD2
# Task 13 before a copy takes a slot, past a sector no filter passes and with a slot taken, and before
# a move unlinks its sectors, with them unlinked and before it delivers them.
COPY_BEFORE_TAKE, COPY_AFTER_SKIP, COPY_TAKEN = 0x70CE, 0x7098, 0x72C0
MOVE_BEFORE_UNLINK, MOVE_UNLINKED, MOVE_BEFORE_DELIVERY = 0x714E, 0x7174, 0x7196
# Task 4 before it reads a sector's mode for 52, and the lock release by a task that does not own it.
SIZE_READ, NOT_OWNER = 0x59CC, 0x12CC
# What task 4 writes to 0x0a00001e at the end of a setting, task 13 at the end of a copy or a move.
SETTING_DONE, COPY_DONE = 0x40, 0x100


class BufferBench(Bench):
    """A bench with the model of its buffer."""

    def __init__(self, board):
        super().__init__(board, "buffer", STOPS)
        self.model = Model()

    def compare(self, why):
        self.model.compare(self.bd, why)

    def resume(self):
        """The stopped task runs on to idle."""
        self.clear_device()
        self.run(from_stop=True)
        require(self.exit == IDLE, "idle")

    def wake4(self, message, first, second, stop=TASK4_WAIT):
        """Task 4 entered at its wake with a message, and the request it takes in memory."""
        bd = self.bd
        poke32(bd, 0x0F000738, first)
        poke32(bd, 0x0F00073C, second)
        bd.poke(0x0F000740, b"\x01")
        self.clear_device()
        return self.wake(4, TASK4_WAKE, message, stop)

    def wake13(self, message):
        self.clear_device()
        return self.wake(13, TASK13_WAKE, message, TASK13_WAIT)


# Commands with their answers and what they post and write to 0x0a00001e.

def rejected(b, *words, why):
    require(b.host(*words)[0] >> 8 == 0xFF, f"{why}: rejected")
    b.posted([], why)
    require(b.written(HIRQ) == [1], f"{why}: the answer alone")


def waits(b, *words, why):
    s = b.status_byte()
    require(b.host(*words)[0] >> 8 == s | 0x80, f"{why}: wait status")
    b.posted([], why)
    require(b.written(HIRQ) == [1], f"{why}: the answer alone")


def status(b, *words, first, second, why, at=IDLE):
    """An answer of the status byte over 24 bits, then a longword."""
    expected = [b.status_byte() << 8 | first >> 16, first & 0xFFFF, second >> 16, second & 0xFFFF]
    answer = b.host(*words, at=at)
    require(answer == expected, f"{why}: answer {hex_words(answer)}, expected {hex_words(expected)}")
    b.posted([], why)


def task4(b, cr1, cr2, cr3, cr4, why, request=None):
    """A command for task 4, which takes the request as the handler left it, the command's words by
    default, and writes 0x40 after the answer."""
    bd = b.bd
    s = b.status_byte()
    require(b.host(cr1, cr2, cr3, cr4)[0] >> 8 == s, f"{why}: cached response")
    b.posted([0x04810000 | cr1 >> 8], why)
    require(b.written(HIRQ) == [1, SETTING_DONE], f"{why}: 0x40 after the answer")
    first, second = request or (cr1 << 16 | cr2, cr3 << 16 | cr4)
    require(bd.peek8(0x0F000740) == 0 and bd.peek32(0x0F0006C0) == first and bd.peek32(0x0F0006C4) == second,
            f"{why}: request taken")
    require(b.lock_owner(11) == 0, f"{why}: sector lock free")


def task13(b, cr1, cr2, cr3, cr4, why):
    """A copy or a move by task 13, which writes 0x100 at its end, after an 8 for each delivery that
    filled the buffer."""
    s = b.status_byte()
    require(b.host(cr1, cr2, cr3, cr4)[0] >> 8 == s, f"{why}: cached response")
    b.posted([0x0D810000 | cr1 >> 8], why)
    expected, b.model.full = [1] + [8] * b.model.full + [COPY_DONE], 0
    require(b.written(HIRQ) == expected, f"{why}: 0x100 at the end, written {b.written(HIRQ)}")
    require(b.bd.peek8(0x0F000730) == 0 and b.lock_owner(11) == 0, f"{why}: task 13 done, lock free")
    b.compare(why)


def copy_error(b, value, why, at=IDLE):
    """67: 0, 1 after an error and ff while a copy or a move runs."""
    status(b, 0x6700, first=value << 16, second=0, why=why, at=at)


def cut(b, why):
    """A copy or a move that ended with the error bit."""
    require(b.written(HIRQ) == [COPY_DONE] and b.bd.peek8(0x0F000730) == 8, f"{why}: 0x100 and the error bit")
    b.compare(why)
    copy_error(b, 1, f"{why}: 67")


def put(b, f, *sectors):
    """Whole sectors through filter f: 64, each sector's words and 06, after which task 12 delivers
    the slots. The put length is 3."""
    m = b.model
    open_transfer(b, 0x6400, 0, f << 8, len(sectors))
    m.pair(0x88, f)
    run = m.take(sectors)
    for s in sectors:
        b.dma_end([s[i] << 8 | s[i + 1] for i in range(0, 0x930, 2)])
    end(b, len(sectors) * 0x498)
    delivered(b, run)
    b.compare(f"put through filter {f}")


def delivered(b, run):
    for n in run:
        b.model.deliver(n, 0x88)
    b.model.full = 0


def fill(b, f, n):
    """n slots through filter f without their words: task 12 has cleared the first 24 bytes of each."""
    open_transfer(b, 0x6400, 0, f << 8, n)
    b.model.pair(0x88, f)
    run = b.model.take([None] * n)
    end(b, 0)
    delivered(b, run)
    b.compare(f"{n} slots through filter {f}")


def touch(b, p):
    """61 from partition p ended before any word moves, which leaves 0x88 connected to its end."""
    open_transfer(b, 0x6100, 0, p << 8, 0xFFFF)
    end(b, 0)
    b.model.pair(0x88, 0x20 | p)


def connect_device(b, f):
    """30: the CD device's sectors into filter f."""
    require(b.host(0x3000, 0, f << 8, 0)[0] >> 8 == b.status_byte(), "30 answered")
    b.posted([0x05810030], "30 to task 5")
    b.model.pair(0x80, f)


def device_filter(b, f):
    require(b.host(0x3100)[2] >> 8 == f, f"31 answers {f:02x}")
    b.posted([], "31 posts nothing")


def file_filter(b, f, file):
    """Filter f set to pass one file of mode 2."""
    task4(b, 0x4200 | file, 0, f << 8 | file, 0, f"42 filter {f} file {file}")
    b.model.subheader(f, file, file, 0, 0)
    task4(b, 0x4401, 0, f << 8, 0, f"44 filter {f} mode 1")
    b.model.mode(f, 1)


def file_sector(f, file):
    return sector(f, 2, (file, 0, 8, 0))


# Group 4.

def filter_range(b):
    m = b.model
    b.compare("idle")
    status(b, 0x4100, 0, 0x0300, first=0, second=0x03000000, why="41 at idle")
    task4(b, 0x4000, 1000, 0x0300, 5, "40 filter 3")
    m.range(3, 1000, 5)
    b.compare("40 filter 3")
    status(b, 0x4100, 0, 0x0300, first=1000, second=0x03000005, why="41 filter 3")
    task4(b, 0x4012, 0x3456, 0x17AB, 0xCDEF, "40 filter 23")
    m.range(23, 0x123456, 0xABCDEF)
    b.compare("40 filter 23")
    status(b, 0x4100, 0, 0x1700, first=0x123456, second=0x17ABCDEF, why="41 filter 23")
    rejected(b, 0x4000, 0, 0x1800, 1, why="40 filter 24")
    rejected(b, 0x4100, 0, 0x1800, why="41 filter 24")
    b.compare("after the rejects")


def filter_subheader(b):
    m = b.model
    status(b, 0x4300, 0, 0x0500, first=0, second=0x05000000, why="43 at idle")
    task4(b, 0x4203, 0x2040, 0x0507, 0x2000, "42 filter 5")
    m.subheader(5, 7, 3, 0x2040, 0x2000)
    b.compare("42 filter 5")
    status(b, 0x4300, 0, 0x0500, first=0x032040, second=0x05072000, why="43 filter 5")
    task4(b, 0x42FF, 0xFFFF, 0x00FF, 0xFFFF, "42 filter 0")
    m.subheader(0, 0xFF, 0xFF, 0xFFFF, 0xFFFF)
    b.compare("42 filter 0")
    status(b, 0x4300, first=0xFFFFFF, second=0x00FFFFFF, why="43 filter 0")
    rejected(b, 0x4203, 0, 0x1800, why="42 filter 24")
    rejected(b, 0x4300, 0, 0x1800, why="43 filter 24")


def filter_mode(b):
    m = b.model
    task4(b, 0x4000, 1000, 0x0500, 5, "40 filter 5")
    m.range(5, 1000, 5)
    task4(b, 0x4203, 0x2040, 0x0507, 0x2000, "42 filter 5")
    m.subheader(5, 7, 3, 0x2040, 0x2000)
    task4(b, 0x445F, 0, 0x0500, 0, "44 filter 5 mode 5f")
    m.mode(5, 0x5F)
    b.compare("44 mode 5f")
    status(b, 0x4500, 0, 0x0500, first=0x5F0000, second=0x05000000, why="45 filter 5")
    task4(b, 0x4480, 0, 0x0500, 0, "44 filter 5 bit 7")
    m.mode(5, 0x80)
    b.compare("44 bit 7 clears the filter")
    for cr1 in (0x4500, 0x4100, 0x4300):
        status(b, cr1, 0, 0x0500, first=0, second=0x05000000, why=f"{cr1 >> 8:02x} after bit 7")
    task4(b, 0x4000, 1000, 0x0600, 5, "40 filter 6")
    m.range(6, 1000, 5)
    task4(b, 0x44C1, 0, 0x0600, 0, "44 filter 6 mode c1")
    m.mode(6, 0xC1)
    b.compare("44 mode c1 clears the filter")
    rejected(b, 0x4401, 0, 0x1800, why="44 filter 24")
    rejected(b, 0x4500, 0, 0x1800, why="45 filter 24")


def filter_connection(b):
    m = b.model
    lengths(b, 0xFF, 3)
    status(b, 0x4700, 0, 0x0300, first=0x0003FF, second=0x03000000, why="47 at idle")
    task4(b, 0x4601, 0x07FF, 0x0300, 0, "46 true output to 7")
    m.connect(3, 1, 7, 0xFF)
    b.compare("46 true output")
    status(b, 0x4700, 0, 0x0300, first=0x0007FF, second=0x03000000, why="47 partition 7")
    task4(b, 0x4602, 0xFF04, 0x0300, 0, "46 false output to 4")
    m.connect(3, 2, 0xFF, 4)
    b.compare("46 false output")
    status(b, 0x4700, 0, 0x0300, first=0x000704, second=0x03000000, why="47 partition 7, filter 4")
    status(b, 0x4700, 0, 0x0400, first=0x0004FF, second=0x04000000, why="47 filter 4 unchanged")
    task4(b, 0x4603, 0xFFFF, 0x0300, 0, "46 both disconnected")
    m.connect(3, 3, 0xFF, 0xFF)
    b.compare("46 ff ff")
    status(b, 0x4700, 0, 0x0300, first=0x00FFFF, second=0x03000000, why="47 none")
    rejected(b, 0x4601, 0x18FF, 0x0300, why="46 partition 24")
    rejected(b, 0x4602, 0xFF18, 0x0300, why="46 false output to filter 24")
    rejected(b, 0x4600, 0, 0x1800, why="46 filter 24")
    rejected(b, 0x4700, 0, 0x1800, why="47 filter 24")
    task4(b, 0x4600, 0x1818, 0x0300, 0, "46 no flags, outputs unchecked")
    b.compare("46 no flags")
    task4(b, 0x4603, 0x0304, 0x0300, 0, "46 both")
    m.connect(3, 3, 3, 4)
    b.compare("46 both")
    file_filter(b, 3, 1)
    put(b, 3, file_sector(1000, 1), file_sector(1001, 2), file_sector(1002, 1), sector(1003, 1))
    require(len(m.part[3]) == 2 and len(m.part[4]) == 2, "split between partitions 3 and 4")


def reset_selector(b):
    m = b.model

    def reset(flags, p=0):
        task4(b, 0x4800 | flags, 0, p << 8, 0, f"48 flags {flags:02x}")
        m.reset(flags, p)
        b.compare(f"48 flags {flags:02x}")

    def connect(why):
        task4(b, 0x4603, 0x0906, 0x0500, 0, f"46 filter 5 {why}")
        m.connect(5, 3, 9, 6)
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1))
    put(b, 5, sector(1002, 1))
    put(b, 7, sector(1003, 1))
    task4(b, 0x4000, 1000, 0x0200, 5, "40 filter 2")
    m.range(2, 1000, 5)
    task4(b, 0x4201, 0x0102, 0x0203, 0x0102, "42 filter 2")
    m.subheader(2, 3, 1, 0x0102, 0x0102)
    connect("first")
    connect_device(b, 0)
    device_filter(b, 0)
    touch(b, 2)
    b.compare("before 48")
    rejected(b, 0x4800, 0, 0x1800, why="48 partition 24")
    # Bits 0 and 1 name nothing, and with a flag set the partition is not checked.
    reset(0x03, 0x18)
    reset(0x00, 5)
    reset(0x08)
    reset(0x20)
    device_filter(b, 0xFF)
    reset(0x40)
    connect("again")
    reset(0x80)
    reset(0x10)
    reset(0x04)
    put(b, 2, sector(1004, 1))
    put(b, 9, sector(1005, 1))
    connect("once more")
    connect_device(b, 1)
    touch(b, 9)
    reset(0xFC)


# Group 5.

def buffer_information(b):
    status(b, 0x5000, first=200, second=0x180000C8, why="50 at idle")
    lengths(b, 0xFF, 3)
    put(b, 2, *(sector(1000 + i, 1) for i in range(5)))
    status(b, 0x5000, first=195, second=0x180000C8, why="50 after five")
    status(b, 0x5100, 0, 0x0200, first=0, second=5, why="51 partition 2")
    status(b, 0x5100, 0, 0x0300, first=0, second=0, why="51 partition 3")
    rejected(b, 0x5100, 0, 0x1800, why="51 partition 24")
    for cr1 in (0x4900, 0x4F00, 0x5700, 0x5F00):
        rejected(b, cr1, why=f"{cr1 >> 8:02x}")


def buffer_size_limit(b):
    b.bd.poke(0x0F00034A, bytes([202]))
    status(b, 0x5000, first=200, second=0x180000C8, why="50 with 202 free")


def actual_size(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 2, (0, 0, 0x08, 0)), sector(1002, 2, (0, 0, 0x20, 0)), sector(1003, 0),
        sector(1004, 3), sector(1005, 2, (0, 0, 0x28, 0)))
    status(b, 0x5300, first=0, second=0, why="53 at idle")
    touch(b, 2)
    task4(b, 0x5200, 0, 0x0200, 0xFFFF, "52 all", (0x52000000, 0x02000006))
    size = m.actual(2, 0, 6, 0)
    b.compare("52 all")
    require(size == 0x400 * 4 + 0x48A * 2, "two sectors of form 2")
    status(b, 0x5300, first=size, second=0, why="53 all")
    task4(b, 0x5200, 0xFFFF, 0x0200, 1, "52 last", (0x52000005, 0x02000001))
    status(b, 0x5300, first=m.actual(2, 5, 1, 0), second=0, why="53 last")
    task4(b, 0x5200, 1, 0x0200, 2, "52 two")
    status(b, 0x5300, first=m.actual(2, 1, 2, 0), second=0, why="53 two")
    touch(b, 2)
    for n in (1, 2, 3):
        lengths(b, n, 0xFF)
        task4(b, 0x5200, 0, 0x0200, 3, f"52 length {n}")
        b.compare(f"52 length {n} keeps the connection")
        status(b, 0x5300, first=m.actual(2, 0, 3, n), second=0, why=f"53 length {n}")
    rejected(b, 0x5200, 0, 0x1800, 1, why="52 partition 24")
    waits(b, 0x5200, 0, 0x0300, 1, why="52 empty partition")
    waits(b, 0x5200, 0, 0x0200, 0, why="52 count 0")
    waits(b, 0x5200, 6, 0x0200, 1, why="52 position 6 of 6")
    waits(b, 0x5200, 4, 0x0200, 3, why="52 past the end")


def sector_info(b):
    lengths(b, 0xFF, 3)
    far = 4500 * 12 + 75 * 34 + 56
    put(b, 2, sector(1000, 1), sector(far, 2, (1, 2, 0x08, 0x11)), sector(1002, 2, (3, 4, 0x20, 0x22)))
    status(b, 0x5400, 0, 0x0200, first=1000, second=0, why="54 position 0")
    status(b, 0x5400, 1, 0x0200, first=far, second=0x01020811, why="54 position 1")
    status(b, 0x5400, 0xFFFF, 0x0200, first=1002, second=0x03042022, why="54 last")
    waits(b, 0x5400, 3, 0x0200, why="54 position 3 of 3")
    waits(b, 0x5400, 0, 0x0300, why="54 empty partition")
    rejected(b, 0x5400, 0, 0x1800, why="54 partition 24")
    b.compare("54 changes nothing")


def frame_search(b):
    bd = b.bd
    lengths(b, 0xFF, 3)
    put(b, 2, *(sector(f, 1) for f in (1000, 1003, 1001, 1005, 1002)))
    status(b, 0x5600, first=0, second=0, why="56 at idle")
    touch(b, 2)
    # The position asked for, the target and the position the search starts at.
    for position, target, start in ((0, 1003, 0), (0, 1004, 0), (0, 999, 0), (2, 1004, 2), (0xFFFF, 1010, 4), (4, 1005, 4),
                                    (0, 1005, 0)):
        why = f"55 from {position:04x} for {target}"
        task4(b, 0x5500, position, 0x0200 | target >> 16, target & 0xFFFF, why, (0x55000000 | start, 0x02000000 | target))
        frame, found = b.model.search(2, start, target)
        b.compare(why)
        require(bd.peek16(0x0F0006CE) == 2 and bd.peek16(0x0F0006D6) == 2, f"{why}: partition kept")
        status(b, 0x5600, first=found, second=0x02000000 | frame, why=f"{why}: 56")
    rejected(b, 0x5500, 0, 0x1800, why="55 partition 24")
    waits(b, 0x5500, 0, 0x0300, 1000, why="55 empty partition")
    waits(b, 0x5500, 5, 0x0200, 1000, why="55 position 5 of 5")


# 65 to 67.

def copy(b):
    bd, m = b.bd, b.model
    lengths(b, 0xFF, 3)
    put(b, 2, file_sector(1000, 1), file_sector(1001, 2), file_sector(1002, 1))
    copy_error(b, 0, "67 at idle")
    m.copy(2, 0, 3, 5)
    task13(b, 0x6505, 0, 0x0200, 0xFFFF, "65 into filter 5")
    require(bd.peek32(0x0F000728) == 0x65050000 and bd.peek32(0x0F00072C) == 0x02000003, "count ffff kept as 3")
    require(list(bd.peek(0x0F000731, 5)) == [m.part[2][2], 3, 0, 0x22, 5], "task 13's state at the end")
    copy_error(b, 0, "67 after the copy")
    file_filter(b, 6, 1)
    task4(b, 0x4602, 0xFF07, 0x0600, 0, "46 filter 6 false to 7")
    m.connect(6, 2, 0xFF, 7)
    m.copy(2, 0, 3, 6)
    task13(b, 0x6506, 0, 0x0200, 3, "65 into filter 6")
    require(len(m.part[6]) == 2 and len(m.part[7]) == 1, "file 1 to 6, file 2 to 7")
    file_filter(b, 8, 9)
    require(m.copy(2, 0, 3, 8) == 0, "no sector of file 9")
    task13(b, 0x6508, 0, 0x0200, 0xFFFF, "65 into filter 8")
    m.copy(2, 1, 1, 2)
    task13(b, 0x6502, 1, 0x0200, 1, "65 into partition 2 itself")
    copy_error(b, 0, "67 at the end")


def copy_move_checks(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1), sector(1002, 1))
    rejected(b, 0x6518, 0, 0x0200, 1, why="65 filter 24")
    rejected(b, 0x6618, 0, 0x0200, 1, why="66 filter 24")
    rejected(b, 0x6505, 0, 0x1800, 1, why="65 partition 24")
    waits(b, 0x6505, 0, 0x0300, 1, why="65 empty partition")
    waits(b, 0x6505, 0, 0x0200, 0, why="65 count 0")
    waits(b, 0x6505, 3, 0x0200, 1, why="65 position 3 of 3")
    waits(b, 0x6605, 2, 0x0200, 2, why="66 past the end")
    fill(b, 9, 195)
    status(b, 0x5000, first=2, second=0x180000C8, why="50 two free")
    waits(b, 0x6505, 0, 0x0200, 3, why="65 three of two free")
    m.copy(2, 0, 2, 5)
    task13(b, 0x6505, 0, 0x0200, 2, "65 two of two free")
    require(not m.pool and m.buffered() == 200, "buffer full")
    m.move(2, 0, 3, 6)
    task13(b, 0x6606, 0, 0x0200, 3, "66 in a full buffer")


def move(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, file_sector(1000, 1), file_sector(1001, 2), file_sector(1002, 1), file_sector(1003, 3))
    m.move(2, 1, 2, 6)
    task13(b, 0x6606, 1, 0x0200, 2, "66 into filter 6")
    require(b.bd.peek8(0x0F000731) == 0xFF, "no slot left")
    copy_error(b, 0, "67 after the move")
    file_filter(b, 8, 9)
    m.move(2, 1, 1, 8)
    task13(b, 0x6608, 0xFFFF, 0x0200, 1, "66 the last into filter 8, back to the pool")
    m.move(6, 0, 2, 3)
    task13(b, 0x6603, 0, 0x0600, 0xFFFF, "66 all of partition 6")


def move_full_buffer(b):
    fill(b, 0, 200)
    status(b, 0x5000, first=0, second=0x180000C8, why="50 none free")
    waits(b, 0x6501, 0, 0x0000, 1, why="65 without a free slot")
    b.model.move(0, 0, 200, 1)
    task13(b, 0x6601, 0, 0x0000, 0xFFFF, "66 everything")


def copy_into_device_filter(b):
    lengths(b, 0xFF, 3)
    connect_device(b, 0)
    device_filter(b, 0)
    put(b, 3, sector(1000, 1), sector(1001, 1))
    b.model.copy(3, 0, 2, 0)
    task13(b, 0x6500, 0, 0x0300, 0xFFFF, "65 into filter 0")
    device_filter(b, 0xFF)


# A copy, a move and a size with another command on the way.

def begin(b, cr1, position, count, at):
    """65 or 66 from partition 2, stopped at an address of task 13."""
    s = b.status_byte()
    require(b.host(cr1, position, 0x0200, count, at)[0] >> 8 == s, f"{cr1:04x} answered")
    b.posted([0x0D810000 | cr1 >> 8], "request to task 13")


def meanwhile(b, *words, at):
    """A command for task 4 or 12 while task 13 is stopped, back at the stop at its end."""
    b.host(*words, at=at)
    task = 0x0C if words[0] >> 8 == 0x62 else 0x04
    b.posted([task << 24 | 0x810000 | words[0] >> 8], f"{words[0]:04x} to task {task}")


def copy_pool_exhausted(b):
    """64 takes every free slot while a copy of three has taken one: one copy is made."""
    bd, m = b.bd, b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1), sector(1002, 1))
    begin(b, 0x6505, 0, 3, COPY_TAKEN)
    m.pairs(2, 5)
    first, = m.take([m.bytes[m.part[2][0]]])
    cpu = bd.cpu()
    require(bd.peek8(0x0F000730) == 2 and cpu.r[1] == first and cpu.r[2] == m.part[2][0], "stopped with a slot taken")
    copy_error(b, 0xFF, "67 while copying", COPY_TAKEN)
    free = len(m.pool)
    open_transfer(b, 0x6400, 0, 0x0900, free, COPY_TAKEN)
    m.pair(0x88, 9)
    run = m.take([None] * free)
    b.resume()
    m.deliver(first, 0x89)
    require(b.written(HIRQ) == [COPY_DONE] and bd.peek8(0x0F000730) == 8, "0x100 with the error bit")
    copy_error(b, 1, "67 error")
    end(b, 0)
    delivered(b, run)
    b.compare("one copy, then the put")


def copy_cut_after_copy(b):
    """62 cuts the copy's connection after the first sector's bytes: its slot goes back."""
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1), sector(1002, 1))
    begin(b, 0x6505, 0, 3, COPY_TAKEN)
    m.pairs(2, 5)
    first, = m.take([m.bytes[m.part[2][0]]])
    meanwhile(b, 0x6200, 2, 0x0200, 1, at=COPY_TAKEN)
    m.erase(2, 2, 1)
    b.resume()
    m.pool.append(first)
    cut(b, "no copy")


def copy_cut_before_take(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1))
    begin(b, 0x6505, 0, 2, COPY_BEFORE_TAKE)
    m.pairs(2, 5)
    meanwhile(b, 0x4808, at=COPY_BEFORE_TAKE)
    m.reset(8, 0)
    b.resume()
    cut(b, "nothing taken")


def copy_cut_after_skip(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, file_sector(1000, 2), file_sector(1001, 9))
    file_filter(b, 5, 9)
    begin(b, 0x6505, 0, 2, COPY_AFTER_SKIP)
    m.pairs(2, 5)
    meanwhile(b, 0x4820, at=COPY_AFTER_SKIP)
    m.reset(0x20, 0)
    b.resume()
    cut(b, "the passing sector not copied")


def move_cut(b):
    """62 cuts the move's connection once its two sectors are unlinked: both go to the pool."""
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, *(sector(1000 + i, 1) for i in range(4)))
    begin(b, 0x6606, 1, 2, MOVE_BEFORE_DELIVERY)
    m.pairs(2, 6)
    run = m.unlink(2, 1, 2)
    meanwhile(b, 0x6200, 0, 0x0200, 1, at=MOVE_BEFORE_DELIVERY)
    m.erase(2, 0, 1)
    b.resume()
    m.pool.extend(run)
    require(b.bd.peek8(0x0F000731) == 0xFF, "no slot left")
    cut(b, "the unlinked sectors in the pool")
    require(len(m.part[2]) == 1 and not m.part[6], "one sector left, none moved")


def move_run_gone(b):
    m = b.model
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1))
    begin(b, 0x6606, 0, 2, MOVE_BEFORE_UNLINK)
    meanwhile(b, 0x6200, 0, 0x0200, 0xFFFF, at=MOVE_BEFORE_UNLINK)
    m.erase(2, 0, 2)
    b.resume()
    m.pairs(2, 6)
    cut(b, "nothing moved")


def size_during_move(b):
    """52 of three sectors while a move has unlinked two: task 4 waits for the lock, then counts past
    the partition's end, where the link byte ff names a slot outside the buffer."""
    bd = b.bd
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1), sector(1002, 1))
    begin(b, 0x6606, 1, 2, MOVE_UNLINKED)
    require(b.lock_owner(11) == 0x0D, "task 13 holds the sector lock")
    meanwhile(b, 0x5200, 0, 0x0200, 3, at=MOVE_UNLINKED)
    require(bd.peek8(b.record(4) + 1) == 6, "task 4 waits for the lock")
    b.run({SIZE_READ}, from_stop=True)
    r = bd.cpu().r
    require(b.exit == SIZE_READ and r[1] == 0xFF and r[2] == slot(0xFF) and r[3] == 2,
            f"slot ff next, two sectors left to count: r1 {r[1]:08x} r2 {r[2]:08x} r3 {r[3]:08x}")
    require(r[5] == 0x400, "one sector counted")
    require(b.lock_owner(11) == 4 and bd.peek8(0x0F00060E) == 1, "task 4 holds the lock, partition 2 has one sector")


def self_loop_cut(b):
    bd, m = b.bd, b.model
    lengths(b, 0xFF, 3)
    file_filter(b, 1, 5)
    task4(b, 0x4602, 0xFF01, 0x0100, 0, "46 filter 1 false to 1")
    m.connect(1, 2, 0xFF, 1)
    b.compare("filter 1 its own false output")
    require(bd.peek8(0x0F0005A4) == 0x61 and bd.peek8(0x0F0005A7) == 0x01, "source 0x61, false output 1")
    status(b, 0x4700, 0, 0x0100, first=0x000101, second=0x01000000, why="47 partition 1, filter 1")
    put(b, 1, file_sector(1000, 2), file_sector(1001, 5))
    require(bd.peek8(0x0F0005A4) == 0x88 and bd.peek8(0x0F0005A7) == 0xFF and len(m.part[1]) == 1 and m.pool[-1] == 2,
            "loop cut, file 2 back to the pool")
    status(b, 0x4700, 0, 0x0100, first=0x0001FF, second=0x01000000, why="47 no false output")


# Requests in memory, and tasks 4 and 13 entered at their wakes.

def pending_requests(b):
    """The commands for task 4 wait while it has not taken a request, 65 and 66 while task 13 has
    not."""
    bd = b.bd
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1))
    bd.poke(0x0F000740, b"\x01")
    for cr1 in (0x4000, 0x4200, 0x4400, 0x4600, 0x4801, 0x5200, 0x5500):
        waits(b, cr1, 0, 0x0200, 1, why=f"{cr1 >> 8:02x} pending")
    require(bd.peek32(0x0F000738) == 0, "the kept request unchanged")
    bd.poke(0x0F000740, b"\x00")
    bd.poke(0x0F000730, b"\x01")
    waits(b, 0x6505, 0, 0x0200, 1, why="65 pending")
    waits(b, 0x6605, 0, 0x0200, 1, why="66 pending")
    copy_error(b, 0xFF, "67 pending")
    for flags in (2, 4, 0x0A):
        bd.poke(0x0F000730, bytes([flags]))
        copy_error(b, 0xFF, f"67 with flags {flags}")
    b.compare("nothing changed")


def task4_messages(b):
    """Task 4 serves the settings of classes 81 and 07. Other messages take the request and do
    nothing."""
    bd, m = b.bd, b.model

    def wake(message, first, second, written):
        b.wake4(message, first, second)
        require(bd.peek8(0x0F000740) == 0 and bd.peek32(0x0F0006C0) == first and bd.peek32(0x0F0006C4) == second,
                f"{message:08x}: request taken, waiting again")
        require(b.written(HIRQ) == written, f"{message:08x}: writes to 0x0a00001e")
    for message in (0x04810041, 0x04810050, 0x04050040, 0x04070048, 0x04070052):
        wake(message, 0x40000064, 0x03000002, [])
    b.compare("nothing applied")
    wake(0x04070040, 0x40000064, 0x03000002, [SETTING_DONE])
    m.range(3, 100, 2)
    wake(0x04070042, 0x42010001, 0x04050000, [SETTING_DONE])
    m.subheader(4, 5, 1, 0x0001, 0)
    wake(0x04070044, 0x44010000, 0x04000000, [SETTING_DONE])
    m.mode(4, 1)
    wake(0x04070046, 0x46010000, 0x04000000, [SETTING_DONE])
    m.connect(4, 1, 0, 0xFF)
    b.compare("the settings of class 07")


def task4_requests(b):
    """Requests the commands do not make: 52 of no sectors and with get length 4 release the lock
    without holding it, a 52 and a 55 past the partition's end find nothing."""
    bd = b.bd
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1))
    for length, count in ((0, 0), (4, 1)):
        bd.poke(0x0F0006D8, bytes([length]))
        cpu = b.wake4(0x04810052, 0x52000000, 0x02000000 | count, NOT_OWNER)
        require(cpu.r[0] == 1 and b.lock_owner(11) == 0, f"52 of {count}, length {length}: not the lock's owner")
    bd.poke(0x0F0006D8, b"\x00")
    poke32(bd, 0x0F0006BC, 0x12345678)
    b.wake4(0x04810052, 0x52000003, 0x02000001)
    require(bd.peek32(0x0F0006BC) == 0 and b.written(HIRQ) == [SETTING_DONE], "52 past the end: size 0")
    b.model.clear(0x22)
    b.wake4(0x04810055, 0x55000003, 0x020003E8)
    require(bd.peek16(0x0F0006D4) == 0xFFFF and bd.peek32(0x0F0006D0) == 0xFFFFFF and bd.peek16(0x0F0006D6) == 2
            and b.written(HIRQ) == [SETTING_DONE], "55 past the end: ffff and ffffff")
    b.compare("buffer kept")


def task13_messages(b):
    bd = b.bd
    lengths(b, 0xFF, 3)
    put(b, 2, sector(1000, 1), sector(1001, 1))
    cpu = b.wake13(0x0D810067)
    require(cpu.r[11] == 0 and not b.written(HIRQ) and bd.peek8(0x0F000730) == 0, "67 not served, waiting again")
    poke32(bd, 0x0F000728, 0x66060000)
    poke32(bd, 0x0F00072C, 0x02000002)
    bd.poke(0x0F000730, b"\x01")
    cpu = b.wake13(0x0D030066)
    b.model.move(2, 0, 2, 6)
    require(cpu.r[11] == 0 and b.written(HIRQ) == [COPY_DONE] and bd.peek8(0x0F000730) == 0, "66 done, waiting again")
    b.compare("moved")


CHANGED = "reset, the idle state changed"
CASES = [
    ("filter-range", "reset", filter_range),
    ("filter-subheader", "reset", filter_subheader),
    ("filter-mode", "reset", filter_mode),
    ("filter-connection", "reset", filter_connection),
    ("reset-selector", "reset", reset_selector),
    ("buffer-information", "reset", buffer_information),
    ("actual-size", "reset", actual_size),
    ("sector-info", "reset", sector_info),
    ("fad-search", "reset", frame_search),
    ("copy", "reset", copy),
    ("copy-move-checks", "reset", copy_move_checks),
    ("move", "reset", move),
    ("move-full-buffer", "reset", move_full_buffer),
    ("copy-into-device-filter", "reset", copy_into_device_filter),
    ("copy-pool-exhausted", "reset", copy_pool_exhausted),
    ("copy-pairs-cut-after-copy", "reset", copy_cut_after_copy),
    ("copy-pairs-cut-before-take", "reset", copy_cut_before_take),
    ("copy-pairs-cut-after-skip", "reset", copy_cut_after_skip),
    ("move-pairs-cut", "reset", move_cut),
    ("move-run-gone", "reset", move_run_gone),
    ("size-during-move", "reset", size_during_move),
    ("self-loop-cut", "reset", self_loop_cut),
    ("pending-requests", CHANGED, pending_requests),
    ("task4-messages", f"0x{TASK4_WAKE:04x}, from the idle state", task4_messages),
    ("task4-requests", f"reset, task 4 entered at 0x{TASK4_WAKE:04x} on the way", task4_requests),
    ("task13-messages", f"reset, task 13 entered at 0x{TASK13_WAKE:04x} on the way", task13_messages),
    ("buffer-size-limit", CHANGED, buffer_size_limit),
]


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses])


def run(context):
    return run_test(context, "buffer", CASES, BufferBench, figures)
