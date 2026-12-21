"""Data transfers between the firmware and the host on CDB104 and CDB105, on a bench at the sector
data layer.

- The TOC with 02 and the Q record with 20: the drive is started through the link from the fed
  drive (the TOC from lead-in reports, a seek, a pause), the words move on DMA channel 1 from the
  host's side and 06 ends the transfer, whole or part way.
- Sector transfers through task 12: 64 puts sectors through a filter and 61 gets them from a
  partition, at each sector length 60 sets and for each sector mode. 62 deletes sectors under a
  transfer, which ends it early or loses its connection.
- 06 during a put copies the words the host left in the FIFO, into the slot and on into the next.
- Pinned: where each case ends, its instructions from idle, the words moved to the host and taken
  from the FIFO and the responses, and the area's instructions the cases reach.
"""
from cdblock.host import RunError

from . import areas
from .bench import CHCR1, IDLE, SAR1, TCR1, Bench, Failure, bcd, require
from .checks import STOPS as SETUP_STOPS
from .common import EmulatorError, Suite
from .pins import Pins

# The message post's two diagnostic ends, beside the setup's stops.
STOPS = (set(SETUP_STOPS) - {0xA010}) | {IDLE, 0x1210, 0x1218}
TRANSFER = areas.ranges("transfer")


def msf(frame):
    return bcd(frame // 4500), bcd(frame % 4500 // 75), bcd(frame % 75)


def qpos(status, control, track, index, fad, start):
    r, a = msf(abs(fad - start)), msf(fad)
    return [status, control, bcd(track), bcd(index), *r, 0, *a]


def point(control, p, frame):
    return [0x04, control, 0, p, 0, 0, 0, 0, *msf(frame)]


# The disc the drive's reports describe: audio tracks 1 and 2 from frames 150 and 20000, data track 3 from 40000,
# lead-out 60000, one session.
PAUSED = qpos(0x46, 0x01, 1, 1, 150, 150)
LEAD_IN = [point(0x01, 0x01, 150), point(0x01, 0x02, 20000), point(0x41, 0x03, 40000),
           [0x04, 0x01, 0, 0xA0, 0, 0, 0, 0, 0x01, 0x00, 0x00], [0x04, 0x41, 0, 0xA1, 0, 0, 0, 0, 0x03, 0x00, 0x00],
           point(0x41, 0xA2, 60000)]


def startup(b):
    """The first report stages command 03 (read TOC), lead-in reports fill the TOC, the seek to
    frame 150 settles and the drive pauses there."""
    bd = b.bd
    b.frame(PAUSED)
    require(bd.peek8(0x0F0002A5) == 21 and bd.peek8(0x0F0002C4) == 0x03, "command 03 staged")
    b.frame(PAUSED)
    for report in LEAD_IN:
        b.frame(report)
    for _ in range(3):
        b.frame(PAUSED)
    require(bd.peek8(0x0F0002A5) == 5 and bd.peek8(0x0F00028A) == 1, "paused after startup")
    b.posted([0x07060001], "task 7 told the seek settled")
    b.clear_device()


def status_byte(b):
    """The status byte as 0x91a8 builds it: 0 while a command waits for its reply, 9 after a read
    error, otherwise byte 0 of the last status buffer."""
    bd = b.bd
    if bd.peek8(0x0F0002A6) & 0x28:
        return 0
    if bd.peek8(0x0F0002A7) & 8:
        return 9
    return bd.peek8(0x0F000274 if bd.peek8(0x0F00027C) else 0x0F00026C)


def answer(status, count):
    """06's answer: the status byte over the 24-bit word count."""
    return [status << 8 | (count >> 16) & 0xFF, count & 0xFFFF, 0, 0]


def state(b, owner, left, slot_, status, words):
    """Transfer state: owner, sectors left, current slot, status and words programmed."""
    bd = b.bd
    return (bd.peek8(0x0F000256) == owner and bd.peek8(0x0F000257) == left and bd.peek8(0x0F000258) == slot_
            and bd.peek8(0x0F00025A) == status and bd.peek32(0x0F000248) == words)


def slot(n):
    return 0x09000230 + 0x930 * n


def pool(b, n):
    """The next n slots of the free pool."""
    slots, p = [], b.bd.peek8(0x0F000348)
    for _ in range(n):
        slots.append(p)
        p = b.bd.peek8(0x0F000354 + p)
    return slots


def partition(b, p):
    """Partition p's slots in link order."""
    bd = b.bd
    slots, n = [], bd.peek8(0x0F000600 + 6 * p)
    for _ in range(bd.peek8(0x0F000602 + 6 * p)):
        slots.append(n)
        n = bd.peek8(0x0F000354 + n)
    return slots


def whole(frame, mode, submode=0):
    """A whole sector as the host writes it with put length 3: sync, the BCD header with the mode,
    for mode 2 a subheader with the submode in both copies, then bytes that depend on the frame."""
    s = bytearray(0x930)
    s[1:11] = b"\xff" * 10
    s[12:16] = bytes([*msf(frame), mode])
    for i in range(16, 0x930):
        s[i] = (i * 3 + frame) & 0xFF
    if mode == 2:
        s[16:24] = bytes([1, 0, submode, 0, 1, 0, submode, 0])
    return [s[2 * i] << 8 | s[2 * i + 1] for i in range(0x498)]


def words(tag):
    return [(tag + i) & 0xFFFF for i in range(0x400)]


def low_byte(b, address):
    return b.last_written(address) & 0xFF


# Sector transfers through task 12. 64 opens a put through filter f and 61 a get from partition p.
# Both answer with the transfer request bit and post 0c8100cc to task 12, which takes the transfer
# lock and starts the transfer. 06's end message 0c030001 lets task 12 finish it, free the lock and
# write 0x80 to 0x0a00001e.

def open_transfer(b, cr1, cr2, cr3, cr4):
    s = status_byte(b)
    w = b.command(cr1, cr2, cr3, cr4)
    require(w[0] >> 8 == s | 0x40, "transfer request in the status")
    b.posted([0x0C810000 | cr1 >> 8], "request to task 12")
    require(b.exit == IDLE and b.bd.peek8(0x0F000256) == 0x0C and b.bd.peek8(0x0F00025B) == 1,
            "task 12 owns the transfer")


def end(b, count):
    s = status_byte(b)
    w = b.command(0x0600)
    require(w == answer(s, count), f"06 answers {count:08x}")
    b.posted([0x0C030001], "end of transfer to task 12")
    bd = b.bd
    require(b.exit == IDLE and bd.peek8(0x0F000724) == 0 and bd.peek8(0x0F000725) == 0xFF
            and bd.peek8(b.record(3) + 2) == 0 and bd.peek8(0x0F000256) == 0, "task 12 done, lock free")
    h = b.written(0x0A00001E)
    require(h and h[-1] == 0x80, "0x80 to 0x0a00001e")


def lengths(b, get, put):
    """60: the get and put sector lengths, ff keeps one."""
    s = status_byte(b)
    require(b.command(0x6000 | get, put << 8)[0] >> 8 == s and b.exit == IDLE, "60 answered")
    b.posted([], "60 posts nothing")


def erase(b, p, position, count):
    """62 answers from the cached response, without the transfer request bit."""
    s = status_byte(b)
    require(b.command(0x6200, position, p << 8, count)[0] >> 8 == s and b.exit == IDLE, "62 answered")
    b.posted([0x0C810062], "delete to task 12")


def put(b, f, sectors):
    open_transfer(b, 0x6400, 0, f << 8, len(sectors))
    n = 0
    for w in sectors:
        b.dma_end(w)
        n += len(w)
    require(low_byte(b, 0x0A000002) == 9, "no sectors left: 9 to 0x0a000002")
    end(b, n)


def get(b, p, position, count):
    open_transfer(b, 0x6100, position, p << 8, count)


def toc_transfer_complete(b):
    """02 after startup: task 6 takes lock 03060000 and 0x23ba sends the TOC, 0xcc words from
    0x09000068, as type 0. DEI1 finds no sectors left, 06 answers 0xcc words and posts 06030001,
    and task 6 frees the lock."""
    bd = b.bd
    startup(b)
    s = status_byte(b)
    w = b.command(0x0200)
    require(w == [(s | 0x40) << 8, 0x00CC, 0, 0], "TOC size, transfer request")
    b.posted([0x0681000D], "TOC request")
    require(b.channel(0x09000068, 0x0A000000, 0xCC, 0x125D) and state(b, 6, 0, 0xFF, 0, 0xCC), "type 0 armed")
    require(b.written(0x0A000002) == [2, 0, 4], "0x0a000002 gets 2, 0, 4")
    h = b.written(0x0A00001E)
    require(len(h) >= 2 and h[-1] == 2, "2 to 0x0a00001e after the answer")
    toc = b.words(0x09000068, 0xCC)
    b.dma_end()
    require(b.host_words == toc, "the TOC words to the host")
    require(low_byte(b, 0x0A000002) == 8 and state(b, 6, 0, 0xFF, 0, 0xCC) and bd.peek16(CHCR1) == 0x1258,
            "DEI1: 8 to 0x0a000002, DE, TE and IE cleared")
    w = b.command(0x0600)
    require(w == answer(status_byte(b), 0xCC), "06 answers 0xcc words")
    b.posted([0x06030001], "end of transfer to task 6")
    require(bd.peek8(b.record(3) + 2) == 0 and bd.peek16(CHCR1) == 0x1258 and low_byte(b, 0x0A000002) == 8
            and bd.peek8(0x0F000256) == 0 and bd.peek8(0x0F00025B) == 0 and b.exit == IDLE,
            "lock free, channel off, no owner")


def toc_transfer_partial(b):
    """The host takes 0x40 words, then sends 06: TCR1 keeps 0x8c and the answer is 0x40 words."""
    bd = b.bd
    startup(b)
    b.command(0x0200)
    b.dma_words(0x40)
    require(bd.peek16(TCR1) == 0x8C and bd.peek32(SAR1) == 0x09000068 + 0x80, "0x40 words taken")
    w = b.command(0x0600)
    require(w == answer(status_byte(b), 0x40), "06 answers 0x40 words")
    b.posted([0x0681000D, 0x06030001], "TOC request, end of transfer")
    require(bd.peek8(b.record(3) + 2) == 0 and b.exit == IDLE, "lock free")


def subcode_q_transfer_complete(b):
    """20 type 0: the Q record's 5 words, then 06 answers 5."""
    startup(b)
    q = 0x09000226 if b.bd.peek8(0x0F000288) else 0x0900021A
    b.command(0x2000)
    require(b.channel(q, 0x0A000000, 5, 0x125D), "Q record armed")
    record = b.words(q, 5)
    b.dma_end()
    require(b.host_words == record, "the Q record to the host")
    w = b.command(0x0600)
    require(w == answer(status_byte(b), 5), "06 answers 5 words")
    b.posted([0x0681000C, 0x06030001], "Q request, end of transfer")


def end_without_transfer(b):
    """06 at reset idle with no transfer owner: the channel is switched off again, the answer is
    ffffff and nothing is posted."""
    w = b.command(0x0600)
    require(w == answer(status_byte(b), 0xFFFFFF), "06 answers ffffff")
    require(not b.posts and b.bd.peek16(CHCR1) == 0x1258 and b.exit == IDLE, "no message, channel off")


def put_then_get_by_mode(b):
    """Put length 3: four whole sectors through filter 3. At 06 task 12 delivers them into partition
    3. Get length 0 then sends mode 1 from +16, mode 2 form 1 and form 2 from +24 and mode 0 from
    +24, and 06 answers the sum."""
    bd = b.bd
    require(bd.peek8(0x0F0006D8) == 0 and bd.peek8(0x0F0006D9) == 0 and bd.peek8(0x0F00034A) == 200,
            "lengths 0, 200 free slots")
    lengths(b, 0xFF, 3)
    require(bd.peek8(0x0F0006D8) == 0 and bd.peek8(0x0F0006D9) == 3, "put length 3")
    run = pool(b, 4)
    sectors = [whole(1000, 1), whole(1001, 2, 0x08), whole(1002, 2, 0x20), whole(1003, 0)]
    open_transfer(b, 0x6400, 0, 0x0300, 4)
    require(b.channel(0x0A000000, slot(run[0]), 0x498, 0x435D) and state(b, 0x0C, 3, run[1], 0, 0x498)
            and bd.peek32(0x0F00024C) == 0x0F0005A0 + 12, "first slot armed from the host, connection byte of filter 3")
    require(b.written(0x0A000002) == [3, 1, 5], "0x0a000002 gets 3, 1, 5")
    for i in range(4):
        b.dma_end(sectors[i])
        if i < 3:
            require(b.channel(0x0A000000, slot(run[i + 1]), 0x498, 0x435D), f"slot {i + 1} armed")
    end(b, 4 * 0x498)
    require(partition(b, 3) == run, "the four slots in partition 3")
    for i in range(4):
        require(b.words(slot(run[i]), 0x498) == sectors[i], f"the host's words in slot {run[i]}")
    lengths(b, 0, 0xFF)
    spans = (b.words(slot(run[0]) + 16, 0x400) + b.words(slot(run[1]) + 24, 0x400)
             + b.words(slot(run[2]) + 24, 0x48A) + b.words(slot(run[3]) + 24, 0x400))
    get(b, 3, 0, 4)
    require(b.channel(slot(run[0]) + 16, 0x0A000000, 0x400, 0x125D) and state(b, 0x0C, 3, run[1], 0, 0x400)
            and bd.peek32(0x0F00024C) == 0x0F0005A0 + 12 + 1, "mode 1 from +16, connection byte of partition 3 + 1")
    b.dma_end()
    require(b.channel(slot(run[1]) + 24, 0x0A000000, 0x400, 0x125D) and state(b, 0x0C, 2, run[2], 0, 0x800),
            "mode 2 form 1")
    b.dma_end()
    require(b.channel(slot(run[2]) + 24, 0x0A000000, 0x48A, 0x125D) and state(b, 0x0C, 1, run[3], 0, 0xC8A),
            "mode 2 form 2")
    b.dma_end()
    require(b.channel(slot(run[3]) + 24, 0x0A000000, 0x400, 0x125D) and state(b, 0x0C, 0, 0xFF, 0, 0x108A), "mode 0")
    b.dma_end()
    require(low_byte(b, 0x0A000002) == 8 and bd.peek16(CHCR1) == 0x1258, "no sectors left: 8 to 0x0a000002, channel off")
    require(b.host_words == spans, "the four spans to the host")
    end(b, 0x108A)
    require(partition(b, 3) == run, "61 keeps the sectors")


def get_sector_lengths(b):
    """Get sector lengths 1, 2 and 3: 0x490 words from +16, 0x492 from +12, 0x498 from +0. 06 ends
    each get before a word moves and answers 0."""
    lengths(b, 0xFF, 3)
    s = pool(b, 1)[0]
    put(b, 0, [whole(1000, 1)])
    for length, offset, count in ((1, 16, 0x490), (2, 12, 0x492), (3, 0, 0x498)):
        lengths(b, length, 0xFF)
        get(b, 0, 0, 1)
        require(b.channel(slot(s) + offset, 0x0A000000, count, 0x125D) and state(b, 0x0C, 0, 0xFF, 0, count),
                f"get length {length}")
        end(b, 0)


def put_sectors(b):
    """Put length 0 over two slots through filter 1: task 12 connects 0x88 with filter 1 and clears
    each slot's first 24 bytes. The host's words go to +24, 0x400 words each."""
    bd = b.bd
    run = pool(b, 2)
    first, second = words(0x4000), words(0x6000)
    open_transfer(b, 0x6400, 0, 0x0100, 2)
    require(b.channel(0x0A000000, slot(run[0]) + 24, 0x400, 0x435D) and state(b, 0x0C, 1, run[1], 0, 0x400)
            and bd.peek32(0x0F00024C) == 0x0F0005A0 + 4, "first slot armed from the host, connection byte of filter 1")
    require(bd.peek8(0x0F000698) == 0x01 and bd.peek8(0x0F0005A4) == 0x88, "0x88 connected with filter 1")
    for s in run:
        require(b.words(slot(s), 12) == [0] * 12, "sync, header and subheader cleared")
    require(b.written(0x0A000002) == [3, 1, 5], "0x0a000002 gets 3, 1, 5")
    b.dma_end(first)
    require(b.channel(0x0A000000, slot(run[1]) + 24, 0x400, 0x435D) and state(b, 0x0C, 0, 0xFF, 0, 0x800),
            "second slot armed")
    b.dma_end(second)
    require(low_byte(b, 0x0A000002) == 9, "no sectors left: 9 to 0x0a000002")
    end(b, 0x800)
    require(partition(b, 1) == run and b.words(slot(run[0]) + 24, 0x400) == first
            and b.words(slot(run[1]) + 24, 0x400) == second, "both slots in partition 1")


def put_sector_lengths(b):
    """Put sector lengths 1, 2 and 3, one slot each through filter 0."""
    for length, offset, count in ((1, 16, 0x490), (2, 12, 0x492), (3, 0, 0x498)):
        lengths(b, 0xFF, length)
        s = pool(b, 1)[0]
        open_transfer(b, 0x6400, 0, 0x0000, 1)
        require(b.channel(0x0A000000, slot(s) + offset, count, 0x435D) and state(b, 0x0C, 0, 0xFF, 0, count),
                f"put length {length}")
        end(b, 0)
    require(b.bd.peek8(0x0F000602) == 3, "three slots in partition 0")


def put_end_copies_into_next_slot(b):
    """06 during a put with 2 words left in TCR1 and 7 in the FIFO: 2 finish the first slot, the next
    slot comes from the links and takes 5 more. 06 answers 0x405 words."""
    run = pool(b, 2)
    open_transfer(b, 0x6400, 0, 0x0100, 2)
    b.dma_words(0x3FE, [0x4000 + i for i in range(0x3FE)])
    b.port([0x7000 + i for i in range(7)])
    end(b, 0x405)
    require(b.port_taken() == 7 and b.words(slot(run[0]) + 24 + 0x7FC, 2) == [0x7000, 0x7001]
            and b.words(slot(run[1]) + 24, 5) == [0x7002 + i for i in range(5)],
            "two words end the first slot, five start the second")
    require(low_byte(b, 0x0A000002) == 8 and partition(b, 1) == run, "8 to 0x0a000002, both slots delivered")


def put_end_copies(port, copied):
    """06 with 10 words left and 8 in the FIFO copies six, the most one pass takes. 06 with 3 left
    and none in the FIFO copies none."""
    def body(b):
        s = pool(b, 1)[0]
        open_transfer(b, 0x6400, 0, 0x0100, 1)
        left = 10 if port else 3
        b.dma_words(0x400 - left, [0x4000 + i for i in range(0x400 - left)])
        if port:
            b.port([0x7000 + i for i in range(port)])
        end(b, 0x400 - left + copied)
        require(b.port_taken() == copied, "words copied")
        copies = b.words(slot(s) + 24 + 2 * (0x400 - left), copied)
        require(copies == [0x7000 + i for i in range(copied)], "copied words")
    return body


def get_chain_ends_early(b):
    """62 deletes positions 2 and 3 of the partition being sent, which ends the link after the second
    slot: the DEI1 after it finds no slot, sets status ff and no sectors left, and 06 answers
    ffffff."""
    bd = b.bd
    run = pool(b, 4)
    put(b, 3, [words(0x1000), words(0x2000), words(0x3000), words(0x4000)])
    get(b, 3, 0, 4)
    require(state(b, 0x0C, 3, run[1], 0, 0x400), "first slot armed")
    erase(b, 3, 2, 2)
    require(partition(b, 3) == run[:2] and bd.peek8(0x0F000354 + run[1]) == 0xFF and bd.peek8(0x0F0005AD) == 0x88,
            "positions 2 and 3 deleted, the link after the second slot ends")
    b.dma_end()
    require(state(b, 0x0C, 2, 0xFF, 0, 0x800), "second slot armed, none after it")
    b.dma_end()
    require(state(b, 0x0C, 0, 0xFF, 0xFF, 0x800) and low_byte(b, 0x0A000002) == 8, "status ff, no sectors left")
    end(b, 0xFFFFFF)


def get_connection_lost(b):
    """62 on partition 5 connects 0x88 with partition 5's end, which clears partition 3's end byte:
    the next DEI1 of the get from partition 3 finds a connection byte other than 0x88."""
    bd = b.bd
    run = pool(b, 2)
    put(b, 3, [words(0x1000), words(0x2000)])
    put(b, 5, [words(0x5000)])
    get(b, 3, 0, 2)
    erase(b, 5, 0, 0xFFFF)
    require(bd.peek8(0x0F0005AD) == 0xFF and bd.peek8(0x0F000698) == 0x25 and bd.peek8(0x0F000620) == 0,
            "0x88 now with partition 5's end, partition 5 empty")
    b.dma_end()
    require(state(b, 0x0C, 0, run[1], 0xFF, 0x400) and low_byte(b, 0x0A000002) == 8, "status ff, no sectors left")
    end(b, 0xFFFFFF)


def put_end_connection_lost(b):
    """62 during a put through filter 1 clears the filter's source byte. 06 with 2 words left and 3
    in the FIFO ends the first slot, then finds the connection byte changed and answers ffffff.
    Task 12 still connects 0x88 with filter 1 again and delivers both slots."""
    bd = b.bd
    put(b, 5, [words(0x5000)])
    run = pool(b, 2)
    open_transfer(b, 0x6400, 0, 0x0100, 2)
    b.dma_words(0x3FE, [0x1234] * 0x3FE)
    erase(b, 5, 0, 0xFFFF)
    require(bd.peek8(0x0F0005A4) == 0xFF, "filter 1's source cleared")
    b.port([0x7000, 0x7001, 0x7002])
    end(b, 0xFFFFFF)
    require(b.port_taken() == 2 and b.words(slot(run[0]) + 24 + 0x7FC, 2) == [0x7000, 0x7001],
            "the slot ended, no further word")
    require(partition(b, 1) == run and bd.peek8(0x0F000698) == 0x01 and bd.peek8(0x0F0005A4) == 0x88,
            "0x88 with filter 1 again, both slots delivered")


def get_start_without_sector(b):
    """Partition 3's record is emptied by the test when task 12 wakes with 61's request, at a stop
    on 0x699a. The slot lookup returns ff and the start has nothing to move: status ff, 8 to
    0x0a000002, 2 to 0x0a00001e and no DMA. 06 answers ffffff."""
    bd = b.bd
    put(b, 3, [words(0x1000)])
    chcr = bd.peek16(CHCR1)
    b.clear_device()
    b.command_interrupted = bd.cpu()
    bd.host_command([0x6100, 0, 0x0300, 1])
    b.run(extra={0x699A})
    require(b.exit == 0x699A and bd.cpu().r[11] == 0x0C810061, "task 12 woken with 61's request")
    bd.poke(0x0F000612, b"\xff\xff\x00")
    b.run(from_stop=True)
    require(b.exit == IDLE, "idle")
    b.posted([0x0C810061], "request to task 12")
    require(b.written(0x0A000002) == [8] and bd.peek16(CHCR1) == chcr and bd.peek8(0x0F00025A) == 0xFF,
            "status ff, no DMA")
    require(2 in b.written(0x0A00001E), "2 to 0x0a00001e")
    end(b, 0xFFFFFF)


CASES = [
    ("toc-transfer-complete", toc_transfer_complete),
    ("toc-transfer-partial", toc_transfer_partial),
    ("subcode-q-transfer-complete", subcode_q_transfer_complete),
    ("end-without-transfer", end_without_transfer),
    ("put-then-get-by-mode", put_then_get_by_mode),
    ("get-sector-lengths", get_sector_lengths),
    ("put-sectors", put_sectors),
    ("put-sector-lengths", put_sector_lengths),
    ("put-end-copies-into-next-slot", put_end_copies_into_next_slot),
    ("put-end-copies-six", put_end_copies(8, 6)),
    ("put-end-empty-interface", put_end_copies(0, 0)),
    ("get-chain-ends-early", get_chain_ends_early),
    ("get-connection-lost", get_connection_lost),
    ("put-end-connection-lost", put_end_connection_lost),
    ("get-start-without-sector", get_start_without_sector),
]


def run_rom(revision, context):
    suite = Suite(f"transfer-{revision}")
    if revision not in context.dumps.roms:
        suite.skip(f"every case: needs {revision}.bin")
        return suite
    image = context.dumps.rom(revision)
    pins = Pins(suite, context.write_pins)
    covered = set()
    for name, body in CASES:
        case = suite.case(name)
        case.info["start"] = "reset, a record changed on the way" if body is get_start_without_sector else "reset"
        try:
            b = Bench(image, "sectordata", STOPS)
        except (RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
            continue
        try:
            body(b)
        except (Failure, RunError, EmulatorError) as error:
            case.check(False, f"failed: {error}")
        stray = b.stray_writes()
        case.check(not stray, f"a device register written outside the layer's: {stray[:4]}")
        covered.update(b.bd.coverage(0, 0x10000))
        pins.case(case, exitPc=f"{b.exit:08x}", instructions=b.bd.instructions - b.start, hostWords=len(b.host_words),
                  portWords=b.port_taken(), responses=["".join(f"{w:04x}" for w in r) for r in b.responses])
        b.close()
    transfer_pcs = areas.pcs(TRANSFER)
    pins.total("distinctPcs", len(covered & transfer_pcs))
    pins.total("unvisitedPcs", [f"{p:08x}" for p in sorted(transfer_pcs - covered)])
    pins.close()
    return suite


def run(context):
    return [run_rom(revision, context) for revision in areas.REVISIONS]
