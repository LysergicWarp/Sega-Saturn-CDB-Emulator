"""The sector data commands 60 to 64 on CDB104 and CDB105, on a bench at the buffer layer, and the
tables that lead groups 6 and 7 to their handlers.

- 60 sets the sector lengths. 64 puts sectors from the host through a filter into its partition, 61
  gets them, 63 gets and deletes them and 62 deletes them, each through task 12, with the words on DMA
  channel 1 and 06 ending the transfer. At idle filter f's true output feeds partition f and the
  free pool holds 200 slots.
- The checks each command makes before it takes a request: the partition or filter, the position,
  the count, the free slots, and a request that task 12 has not taken or finished yet.
- Task 12's request kept in its state, a put that finds no slot, and a message it does not serve.
- Each command of groups 6 and 7 the other cases leave out, from the idle state to its handler.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the words moved to the host and the responses, and the area's instructions the cases
  reach.
"""
from .bench import HIRQ, IDLE, SAR1, Bench, hex_words, partition, pool, require, run_test, slot
from .transfer import STOPS, answer, end, erase, open_transfer, whole, words

# Task 12's wait for a message and where it wakes with one.
TASK12_WAIT, TASK12_WAKE = 0x6998, 0x699A


def task12(b, flags, first, count, connection):
    """Task 12's state: its flags at 0x0f000724, the first slot, the count and the connection end."""
    return list(b.bd.peek(0x0F000724, 4)) == [flags, first, count, connection]


def fill(b, f, n):
    """n sectors of put length 0 through filter f: 64, 0x400 words a slot, 06."""
    run = pool(b, n)
    open_transfer(b, 0x6400, 0, f << 8, n)
    for i in range(n):
        b.dma_end(words(0x1000 * (i + 1)))
    end(b, 0x400 * n)
    require(partition(b, f) == run, f"slots delivered into partition {f}")
    return run


def set_sector_length(b):
    bd = b.bd
    s = b.status_byte()

    def lengths():
        return list(bd.peek(0x0F0006D8, 2))
    require(lengths() == [0, 0], "lengths 0 at idle")
    require(b.host(0x6001, 0x0200)[0] >> 8 == s and lengths() == [1, 2], "get 1, put 2")
    require(b.written(HIRQ) == [0x40, 1], "0x40 to 0x0a00001e, then the answer")
    require(b.host(0x60FF, 0xFF00)[0] >> 8 == s and lengths() == [1, 2], "ff keeps both")
    require(b.host(0x6003, 0xFF00)[0] >> 8 == s and lengths() == [3, 2], "get 3")
    require(b.host(0x60FF, 0x0000)[0] >> 8 == s and lengths() == [3, 0], "put 0")
    require(b.host(0x6004, 0x0100)[0] >> 8 == 0xFF and lengths() == [3, 0], "get 4 rejected, put 1 not stored")
    require(b.written(HIRQ) == [1], "no 0x40 for a reject")
    require(b.host(0x60FF, 0x0400)[0] >> 8 == 0xFF and lengths() == [3, 0], "put 4 rejected")
    b.posted([], "60 posts nothing")


def put_into_filter(b):
    bd = b.bd
    b.host(0x60FF, 0x0300)
    run = pool(b, 4)
    sectors = [whole(1000, 1), whole(1001, 2, 0x08), whole(1002, 1)]
    open_transfer(b, 0x6400, 0, 0x0200, 3)
    require(bd.peek32(0x0F00071C) == 0x64000000 and bd.peek32(0x0F000720) == 0x02000003, "request kept")
    require(task12(b, 8, run[0], 3, 2), "task 12: put, first slot, count, filter 2")
    require(bd.peek8(0x0F000698) == 0x02 and bd.peek8(0x0F0005A8) == 0x88, "0x88 connected with filter 2")
    require(bd.peek8(0x0F00034A) == 197 and bd.peek8(0x0F000348) == run[3] and bd.peek8(0x0F000354 + run[2]) == 0xFF,
            "three slots taken, the run ends with ff")
    require(list(bd.peek(0x0F000257, 3)) == [2, run[1], 2], "transfer from the first slot")
    for s in run[:3]:
        require(b.words(slot(s), 12) == [0] * 12, "first 24 bytes cleared")
    for w in sectors:
        b.dma_end(w)
    end(b, 3 * 0x498)
    require(partition(b, 2) == run[:3] and bd.peek16(0x0F000350) == 3, "partition 2 holds the three slots")
    for s, w in zip(run, sectors):
        require(b.words(slot(s), 0x498) == w, f"the host's words in slot {s}")


def get_keeps_sectors(b):
    bd = b.bd
    run = fill(b, 2, 3)
    spans = [w for s in run for w in b.words(slot(s) + 24, 0x400)]
    open_transfer(b, 0x6100, 0, 0x0200, 0xFFFF)
    require(bd.peek32(0x0F00071C) == 0x61000000 and bd.peek32(0x0F000720) == 0x02000003, "count ffff kept as 3")
    require(task12(b, 2, run[0], 3, 0x22), "task 12: get, first slot, count, end 0x22")
    require(bd.peek8(0x0F000698) == 0x22 and bd.peek8(0x0F0005A9) == 0x88 and bd.peek8(0x0F0005A8) == 0xFF,
            "0x88 with partition 2's end")
    for _ in range(3):
        b.dma_end()
    require(b.host_words == spans, "three spans to the host")
    end(b, 0xC00)
    require(partition(b, 2) == run, "sectors kept")
    open_transfer(b, 0x6100, 0xFFFF, 0x0200, 1)
    require(bd.peek32(0x0F00071C) == 0x61000002 and bd.peek8(0x0F000725) == run[2]
            and bd.peek32(SAR1) == slot(run[2]) + 24, "position ffff is the last slot")
    end(b, 0)


def get_and_delete(b):
    bd = b.bd
    run = fill(b, 2, 4)
    spans = b.words(slot(run[1]) + 24, 0x400) + b.words(slot(run[2]) + 24, 0x400)
    open_transfer(b, 0x6300, 1, 0x0200, 2)
    require(task12(b, 4, run[1], 2, 0x22), "task 12: get and delete, first slot, count, end 0x22")
    require(partition(b, 2) == [run[0], run[3]] and bd.peek8(0x0F000354 + run[2]) == 0xFF
            and bd.peek16(0x0F000350) == 2, "positions 1 and 2 unlinked, the run ends with ff")
    b.dma_end()
    b.dma_end()
    require(b.host_words == spans, "both slots to the host")
    end(b, 0x800)
    require(bd.peek8(0x0F00034A) == 198 and bd.peek8(0x0F000349) == run[2] and bd.peek8(0x0F000354 + run[2]) == 0xFF,
            "the run back at the pool tail")


def delete(b):
    """62 under a put through filter 4: it releases its positions and clears the filter's source, so
    the put ends with status ff, and task 12 delivers both of its slots all the same."""
    bd = b.bd
    run = fill(b, 2, 3)
    put = pool(b, 2)
    open_transfer(b, 0x6400, 0, 0x0400, 2)
    erase(b, 2, 1, 0xFFFF)
    require(bd.peek32(0x0F000720) == 0x02000002 and partition(b, 2) == [run[0]] and bd.peek8(0x0F00034A) == 197
            and bd.peek8(0x0F0005B0) == 0xFF and bd.peek8(0x0F000698) == 0x22,
            "positions 1 and 2 released, filter 4's source cleared")
    require(task12(b, 8, put[0], 2, 4), "the put's state kept")
    b.dma_end(words(0x4000))
    require(bd.peek8(0x0F00025A) == 0xFF and bd.peek8(0x0F000257) == 0, "status ff at DEI1")
    end(b, 0xFFFFFF)
    require(partition(b, 4) == put and bd.peek8(0x0F000698) == 0x04 and bd.peek8(0x0F0005B0) == 0x88,
            "0x88 with filter 4 again, both slots delivered")
    erase(b, 2, 0, 1)
    require(list(bd.peek(0x0F00060C, 3)) == [0xFF, 0xFF, 0] and bd.peek8(0x0F00034A) == 198, "partition 2 empty")


def get_request_checks(b):
    bd = b.bd
    fill(b, 2, 3)
    s = b.status_byte()
    for cr1, cr2, cr3, cr4, status, what in (
            (0x6100, 0, 0x1800, 1, 0xFF, "partition 24"), (0x6100, 0, 0x0300, 1, s | 0x80, "empty partition"),
            (0x6100, 3, 0x0200, 1, s | 0x80, "position 3 of 3"), (0x6100, 0, 0x0200, 0, s | 0x80, "count 0"),
            (0x6100, 2, 0x0200, 2, s | 0x80, "run past the end"), (0x6100, 0, 0x0200, 4, s | 0x80, "four of three"),
            (0x6300, 3, 0x0200, 1, s | 0x80, "63 position 3 of 3")):
        require(b.host(cr1, cr2, cr3, cr4)[0] >> 8 == status and bd.peek8(0x0F00025B) == 0, what)
    b.posted([], "nothing posted")
    open_transfer(b, 0x6100, 0xFFFF, 0x0200, 1)
    require(bd.peek32(0x0F00071C) == 0x61000002 and bd.peek32(0x0F000720) == 0x02000001, "last position")
    end(b, 0)
    open_transfer(b, 0x6100, 1, 0x0200, 0xFFFF)
    require(bd.peek32(0x0F00071C) == 0x61000001 and bd.peek32(0x0F000720) == 0x02000002 and bd.peek8(0x0F000726) == 2,
            "the rest from position 1")
    end(b, 0)


def delete_request_checks(b):
    fill(b, 2, 1)
    s = b.status_byte()
    require(b.host(0x6200, 0, 0x1800, 1)[0] >> 8 == 0xFF, "partition 24")
    require(b.host(0x6200, 0, 0x0300, 1)[0] >> 8 == s | 0x80, "empty partition")
    require(b.host(0x6200, 1, 0x0200, 1)[0] >> 8 == s | 0x80, "position 1 of 1")
    b.posted([], "nothing posted")
    require(b.bd.peek8(0x0F00060E) == 1, "partition 2 kept")


def put_request_checks(b):
    s = b.status_byte()
    require(b.host(0x6400, 0, 0x1800, 1)[0] >> 8 == 0xFF, "filter 24")
    require(b.host(0x6400, 0, 0x0100, 0)[0] >> 8 == s | 0x80, "count 0")
    require(b.host(0x6400, 0, 0x0100, 201)[0] >> 8 == s | 0x80, "201 of 200")
    b.posted([], "nothing posted")
    require(b.bd.peek8(0x0F00025B) == 0 and b.bd.peek8(0x0F00034A) == 200, "no transfer opened, pool kept")


def put_fills_buffer(b):
    """A put of 200 slots empties the pool. Its delivery fills the buffer, and a 63 of one sector
    gives the empty pool its first slot back."""
    bd = b.bd
    open_transfer(b, 0x6400, 0, 0x0000, 200)
    require(bd.peek8(0x0F00034A) == 0 and bd.peek8(0x0F000348) == 0xFF and bd.peek8(0x0F000349) == 0xFF, "pool empty")
    end(b, 0)
    require(bd.peek8(0x0F000602) == 200 and bd.peek16(0x0F000350) == 200 and bd.peek8(0x0F00034B) == 0xFF,
            "200 buffered, buffer full")
    require(8 in b.written(HIRQ), "8 to 0x0a00001e")
    s = b.status_byte()
    require(b.host(0x6400, 0, 0x0100, 1)[0] >> 8 == s | 0x80, "64 waits for a free slot")
    first = bd.peek8(0x0F000600)
    open_transfer(b, 0x6300, 0, 0x0000, 1)
    end(b, 0)
    require(bd.peek8(0x0F00034A) == 1 and bd.peek8(0x0F000348) == first and bd.peek8(0x0F000349) == first
            and bd.peek8(0x0F00034B) == 0 and bd.peek8(0x0F000602) == 199,
            "one slot back into the empty pool, buffer-full byte cleared")


def busy_waits(b):
    """61, 63 and 64 wait while task 12's flags hold a transfer that is not over. 62 does not."""
    fill(b, 2, 2)
    for flag in (2, 4, 8):
        b.bd.poke(0x0F000724, bytes([flag]))
        for cr1 in (0x6100, 0x6300, 0x6400):
            s = b.status_byte()
            require(b.host(cr1, 0, 0x0200, 1)[0] >> 8 == s | 0x80, f"{cr1:04x} waits with flag {flag}")
    b.posted([], "nothing posted")
    erase(b, 2, 0, 1)
    require(b.bd.peek8(0x0F00060E) == 1 and b.bd.peek8(0x0F000724) == 8, "62 taken, flags kept")


def request_not_taken_waits(b):
    fill(b, 2, 1)
    b.bd.poke(0x0F000724, b"\x01")
    s = b.status_byte()
    for command in ((0x6100, 0, 0x0200, 1), (0x6200, 0, 0x0200, 1), (0x6400, 7, 0x0300, 5)):
        require(b.host(*command)[0] >> 8 == s | 0x80, f"{command[0]:04x} waits")
    b.posted([], "nothing posted")
    require(b.bd.peek32(0x0F00071C) == 0x64000000 and b.bd.peek32(0x0F000720) == 0x02000001,
            "fill's request still kept")


def put_without_slots(b):
    """The free pool is emptied when task 12 wakes with 64's request."""
    bd = b.bd
    s = b.status_byte()
    b.send(0x6400, 0, 0x0100, 1, {TASK12_WAKE})
    require(b.exit == TASK12_WAKE and bd.cpu().r[11] == 0x0C810064 and b.last_written(0x0A000010) >> 8 == s | 0x40,
            "task 12 woken with 64's request")
    bd.poke(0x0F000348, b"\xff\xff\x00")
    b.run(from_stop=True)
    require(b.exit == IDLE, "idle")
    b.posted([0x0C810064], "request to task 12")
    require(task12(b, 0, 0xFF, 1, 1) and b.lock_owner(3) == 0 and bd.peek8(0x0F000256) == 0, "no put, no lock")
    require(b.written(HIRQ) == [1, 0x80] and bd.peek8(0x0F00025B) == 1, "0x80 to 0x0a00001e, transfer byte set")
    bd.host_response()
    t = b.status_byte()
    require(b.host(0x0600) == answer(t, 0xFFFFFF), "06 answers ffffff")
    b.posted([], "no owner, no end message")


def task12_other_message(b):
    """Task 12 entered at its wake with a message for command 65, which it does not serve."""
    cpu = b.wake(12, TASK12_WAKE, 0x0C810065, TASK12_WAIT)
    require(cpu.r[11] == 0 and not b.posts, "back to the wait")


# The other commands of groups 6 and 7 from the idle state, their words 0. Each: the command, its
# handler and what the handler adds to the status, None for a reject.
HANDLERS = [(0x65, 0x6EFC, 0x80), (0x66, 0x6EFC, 0x80), (0x67, 0x6F38, 0), (0x70, 0x9478, None), (0x71, 0x9524, None),
            (0x72, 0x9566, None), (0x73, 0x95B8, None), (0x74, 0x9618, None), (0x75, 0x96C2, 0)]


def dispatch(command, handler, added):
    def body(b):
        s = b.status_byte()
        w = b.host(command << 8)
        require(b.visited(handler), f"handler 0x{handler:04x} reached")
        require(w[0] >> 8 == (0xFF if added is None else s | added) and (command != 0x67 or w == [s << 8, 0, 0, 0]),
                f"answer {w[0]:04x}")
        if command == 0x75:
            b.posted([0x07810007], "abort to task 7")
            require(b.written(HIRQ) == [1, 0x200], "0x200 to 0x0a00001e from task 7")
        else:
            b.posted([], "nothing posted")
    return body


def dispatch_reject(command):
    def body(b):
        require(b.host(command << 8)[0] >> 8 == 0xFF, "rejected")
        b.posted([], "nothing posted")
    return body


CHANGED = "reset, the idle state changed"
CASES = [
    ("set-sector-length", "reset", set_sector_length),
    ("put-into-filter", "reset", put_into_filter),
    ("get-keeps-sectors", "reset", get_keeps_sectors),
    ("get-and-delete", "reset", get_and_delete),
    ("delete", "reset", delete),
    ("get-request-checks", "reset", get_request_checks),
    ("delete-request-checks", "reset", delete_request_checks),
    ("put-request-checks", "reset", put_request_checks),
    ("put-fills-buffer", "reset", put_fills_buffer),
    ("busy-waits", CHANGED, busy_waits),
    ("request-not-taken-waits", CHANGED, request_not_taken_waits),
    ("put-without-slots", "reset, the free pool changed on the way", put_without_slots),
    ("task12-other-message", f"0x{TASK12_WAKE:04x}, from the idle state", task12_other_message),
]
CASES += [(f"dispatch-{command:02x}", "reset", dispatch(command, handler, added)) for command, handler, added in HANDLERS]
CASES += [(f"dispatch-reject-{command:02x}", "reset", dispatch_reject(command)) for command in (0x68, 0x76)]


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), hostWords=len(b.host_words),
                responses=[hex_words(r) for r in b.responses])


def run(context):
    return run_test(context, "sectordata", CASES, lambda board: Bench(board, "buffer", STOPS), figures)
