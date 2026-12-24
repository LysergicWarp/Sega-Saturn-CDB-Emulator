"""The sector buffer's routines and task 6's dispatch entered on their own, on CDB104 and CDB105, on a
bench at the layer of group E.

- Each case sets records and sector bytes in memory at the idle loop, then enters one routine on its
  task's stack, with PR the return address.
- Task 5's: a sector delivered through the filters, the completion of a queued sector, the decoder
  queue, MSF to frame address, the slot at a position of a partition, the release of a partition's
  slots, the free pool and the connections.
- Task 6's: the drive reports of the ring seek, and where each message goes from its dispatch in the
  drive's states.
- The setup takes its slots and fills its partitions through the firmware's own routines.
- Pinned: where each case ends, its instructions from idle, the exceptions entered and the messages
  posted, and the area's instructions the cases reach.
"""
from .bench import HIRQ, Bench, bcd, hex_messages, partition, require, run_test, slot
from .state import RETURN, poke32, set_registers
from .transfer import STOPS

# Task 5's routines.
DELIVER, COMPLETE, QUEUE_APPEND, QUEUE_TAKE, MSF_TO_FRAME = 0x4FA4, 0x4C52, 0x4BAE, 0x4BDA, 0x4E0C
POOL_TAKE, POOL_RETURN, PARTITION_SLOT, PARTITION_RELEASE = 0x4E98, 0x4ED4, 0x506C, 0x51BE
CONNECTION_CLEAR, CONNECTION_PAIR, CONNECTION_SET, CONNECTION_GET = 0x54F0, 0x5510, 0x5536, 0x55AE
# Task 6's report dispatch, its message dispatch and its wait.
REPORT_DISPATCH, TASK6_DISPATCH, TASK6_WAIT = 0x3B48, 0x2798, 0x2796
# The end of the CD device in a connection, and GBR in task 6.
DEVICE, TASK6_GBR = 0x80, 0x0F00025C
# The free pool's head, tail and count, then the buffer-full byte.
POOL = 0x0F000348


def poke8(b, address, *values):
    b.bd.poke(address, bytes(values))


def header(frame, mode):
    """A sector's header longword."""
    return bcd(frame // 4500) << 24 | bcd(frame % 4500 // 75) << 16 | bcd(frame % 75) << 8 | mode


def route(b, f, mode, start, count):
    """Filter f with a mode and a frame range, fed by the CD device, its true output to partition f."""
    record, connections = 0x0F000420 + 16 * f, 0x0F0005A0 + 4 * f
    poke8(b, record, mode)
    poke32(b.bd, record + 8, start)
    poke32(b.bd, record + 12, count)
    poke8(b, connections, DEVICE)
    poke8(b, connections + 2, 0xA0 | f, 0xFF)
    poke8(b, 0x0F000690, f)


def taken(b, head, subheader=0):
    """A slot from the free pool holding a raw sector with a header and a subheader."""
    b.call(POOL_TAKE, 5)
    n = b.bd.cpu().r[1]
    b.bd.poke(slot(n), b"\x00" + b"\xff" * 10 + b"\x00")
    poke32(b.bd, slot(n) + 12, head)
    poke32(b.bd, slot(n) + 16, subheader)
    return n


def delivering(b, frame, mode=1, subheader=0, source=DEVICE):
    """The registers of a delivery: a slot with a sector of the frame, and the end it comes from."""
    n = taken(b, header(frame, mode), subheader)
    set_registers(b.bd, r1=n, r2=source)
    return n


def filled(b, p, n):
    """n sectors from frame 150 delivered to partition p. Returns their slots."""
    route(b, p, 0x40, 150, n)
    slots = []
    for i in range(n):
        slots.append(delivering(b, 150 + i))
        b.call(DELIVER, 5)
    require(partition(b, p) == slots and not b.posts, f"{n} sectors in partition {p}")
    return slots


def partition_record(b, p):
    """Partition p's record: its head, tail and count, the notify bits and the cached position and
    slot."""
    return b.bd.peek(0x0F000600 + 6 * p, 6)


def link(b, n):
    return b.bd.peek8(0x0F000354 + n)


def pool_state(b):
    return tuple(b.bd.peek(POOL, 4))


def r1(b):
    return b.bd.cpu().r[1]


def entered(entry, task, setup, check, exits=()):
    """A case's body: the setup, the routine entered, then the check, which gets what the setup
    returned."""
    def body(b):
        made = setup(b)
        require(not b.posts, "nothing posted by the setup")
        b.clear_device()
        b.call(entry, task, exits)
        check(b, made)
    return body


CASES = []


def add(name, entry, task, setup, check, exits=()):
    CASES.append((name, f"0x{entry:04x}, from the idle state", entered(entry, task, setup, check, exits)))


# Delivery. Each: the case's name, filter 3's mode, the sector's frame, mode and subheader, the
# filter's file, channel, submode mask, coding mask, submode and coding, and whether the filter, with
# frames 150 to 164 in its range, passes the sector.
DELIVERIES = [
    ("deliver-in-range", 0x40, 157, 1, 0, (0, 0, 0, 0, 0, 0), True),
    ("deliver-first-frame", 0x40, 150, 1, 0, (0, 0, 0, 0, 0, 0), True),
    ("deliver-last-frame", 0x40, 164, 1, 0, (0, 0, 0, 0, 0, 0), True),
    ("deliver-below-range", 0x40, 149, 1, 0, (0, 0, 0, 0, 0, 0), False),
    ("deliver-past-range", 0x40, 165, 1, 0, (0, 0, 0, 0, 0, 0), False),
    ("deliver-mode-0-accepts-any-frame", 0x00, 4000, 1, 0, (0, 0, 0, 0, 0, 0), True),
    ("deliver-file-match", 0x41, 150, 2, 0x05018800, (5, 0, 0, 0, 0, 0), True),
    ("deliver-file-mismatch", 0x41, 150, 2, 0x06018800, (5, 0, 0, 0, 0, 0), False),
    ("deliver-channel-match", 0x02, 150, 2, 0x05018800, (0, 1, 0, 0, 0, 0), True),
    ("deliver-submode-mask", 0x04, 150, 2, 0x05018800, (0, 0, 0x0E, 0, 0x08, 0), True),
    ("deliver-submode-mismatch", 0x04, 150, 2, 0x05018400, (0, 0, 0x0E, 0, 0x08, 0), False),
    ("deliver-coding-mask", 0x08, 150, 2, 0x05018824, (0, 0, 0, 0x0F, 0, 0x04), True),
    ("deliver-reverse-mismatch-passes", 0x51, 150, 2, 0x06018800, (5, 0, 0, 0, 0, 0), True),
    ("deliver-reverse-match-fails", 0x51, 150, 2, 0x05018800, (5, 0, 0, 0, 0, 0), False),
    ("deliver-mode-1-sector-zero-subheader", 0x41, 150, 1, 0x05018800, (0, 0, 0, 0, 0, 0), True),
]


def delivery(mode, frame, sector_mode, subheader, fields, passes):
    def setup(b):
        route(b, 3, mode, 150, 15)
        poke8(b, 0x0F000420 + 16 * 3 + 2, *fields)
        poke8(b, 0x0F000600 + 6 * 3 + 3, 1)
        return delivering(b, frame, sector_mode, subheader)

    def check(b, n):
        if passes:
            require(r1(b) == 3 and tuple(partition_record(b, 3)[:3]) == (n, n, 1) and link(b, n) == 0xFF
                    and b.bd.peek16(0x0F000350) == 1, "appended to partition 3")
            require(b.posts == [(14, 0x07040000, 0x0F000104)] and b.traps() == 1, "notify bit 0 posts 07040000")
        else:
            require(r1(b) == 0xFF and not partition(b, 3) and pool_state(b)[1:3] == (n, 200), "returned to the pool's tail")
            require(not b.posts and b.traps() == 0, "nothing posted")
    return setup, check


for name, *fields in DELIVERIES:
    add(name, DELIVER, 5, *delivery(*fields))


def false_output_setup(b):
    route(b, 3, 0x40, 150, 15)
    route(b, 4, 0x00, 0, 0)
    poke8(b, 0x0F0005A0 + 4 * 3 + 3, 4)
    poke8(b, 0x0F000690, 3)
    return delivering(b, 200)


def false_output(b, n):
    require(r1(b) == 4 and partition(b, 4) == [n] and not partition(b, 3) and not b.posts,
            "filter 3's false output feeds filter 4")


def dropped(b, n):
    require(r1(b) == 0xFF and not partition(b, 3) and pool_state(b)[1:3] == (n, 200) and not b.posts,
            "returned to the pool's tail")


def source_16_setup(b):
    route(b, 3, 0x40, 150, 15)
    return delivering(b, 150, source=0x90)


def not_a_partition_setup(b):
    route(b, 3, 0x40, 150, 15)
    poke8(b, 0x0F0005A0 + 4 * 3 + 2, 0x98)
    return delivering(b, 150)


def countdown_setup(b):
    """Notify bit 1 with a count of two sectors, the first delivered."""
    route(b, 3, 0x40, 150, 15)
    poke8(b, 0x0F000600 + 6 * 3 + 3, 2)
    poke32(b.bd, 0x0F00034C, 2)
    delivering(b, 150)
    b.call(DELIVER, 5)
    require(b.bd.peek32(0x0F00034C) == 1 and not b.posts, "the first sector counts down")
    return delivering(b, 151)


def countdown(b, n):
    require(b.bd.peek32(0x0F00034C) == 0 and len(partition(b, 3)) == 2, "counted down to 0")
    b.posted([0x07040001], "the last sector")


add("deliver-false-output-chains", DELIVER, 5, false_output_setup, false_output)
add("deliver-source-16-rejected", DELIVER, 5, source_16_setup, dropped)
add("deliver-unconnected-device", DELIVER, 5, lambda b: delivering(b, 150), dropped)
add("deliver-true-output-not-partition", DELIVER, 5, not_a_partition_setup, dropped)
add("deliver-countdown-bit-1", DELIVER, 5, countdown_setup, countdown)


def last_free(queue_flags, messages):
    """The buffer's 200th sector: 8 to 0x0a00001e, and 06040001 with bit 6 of the queue's flags."""
    def setup(b):
        route(b, 3, 0x40, 150, 15)
        b.bd.poke(0x0F000350, (199).to_bytes(2, "big"))
        if queue_flags:
            poke8(b, 0x0F000319, queue_flags)
        return delivering(b, 150)

    def check(b, n):
        require(b.bd.peek16(0x0F000350) == 200 and pool_state(b)[3] == 0xFF, "200 buffered, the buffer-full byte")
        require(b.written(HIRQ) == [8] and len(b.device()) == 1, "8 to 0x0a00001e alone")
        b.posted(messages, "buffer full")
    return setup, check


add("deliver-fills-buffer", DELIVER, 5, *last_free(0, []))
add("deliver-fills-buffer-notifies-task6", DELIVER, 5, *last_free(0x40, [0x06040001]))


# The completion of the oldest queued sector, and the queue at 0x0f000314.

def completion(gate):
    def setup(b):
        route(b, 3, 0x40, 150, 15)
        poke8(b, 0x0F000600 + 6 * 3 + 3, 1)
        poke8(b, 0x0F000788, gate)
        b.call(POOL_TAKE, 5)
        b.call(QUEUE_APPEND, 5)
        poke32(b.bd, slot(0) + 12, header(160, 1))

    def check(b, _):
        bd = b.bd
        require(bd.peek8(0x0F000317) == 0 and bd.peek8(0x0F000316) == 2 and bd.peek8(0x0F000314) == 1, "slot 0 taken")
        require(bd.peek32(0x0F000340) == 161 and bd.peek32(0x0F0002AC) == 0x80000000 | 161 and b.written(HIRQ) == [4],
                "the next frame, 4 to 0x0a00001e")
        if gate == 0xFF:
            require(bd.peek8(0x0F000323) == 3 and partition(b, 3) == [0], "in partition 3")
            b.posted([0x07040000], "notify bit 0")
        else:
            require(bd.peek8(0x0F000323) == 0xFF and bd.peek8(0x0F000690) == 0xFF and bd.peek8(0x0F0005AC) == 0xFF
                    and pool_state(b)[1] == 0, "device disconnected, slot 0 back to the pool")
            b.posted([], "nothing posted")
    return setup, check


def two_queued(b, _):
    require(b.traps() == 0 and not b.device() and b.bd.peek8(0x0F000316) == 2, "two queued slots stay")


def take(times):
    def setup(b):
        for _ in range(times):
            b.call(QUEUE_TAKE, 5)
    return setup


def last_taken(b, _):
    require(r1(b) == 1 and b.bd.cpu().r[2] == 0 and tuple(b.bd.peek(0x0F000314, 3)) == (0xFF, 0xFF, 0)
            and link(b, 1) == 0xFF, "the queue empty")


def none_taken(b, _):
    require(r1(b) == 0xFFFFFFFF and b.bd.peek8(0x0F000316) == 0, "no slot from an empty queue")


add("completion-needs-three-queued", COMPLETE, 5, lambda b: None, two_queued)
add("completion-routes-head-slot", COMPLETE, 5, *completion(0xFF))
add("completion-blocked-while-0788-not-ff", COMPLETE, 5, *completion(0))
add("queue-take-last-slot", QUEUE_TAKE, 5, take(1), last_taken)
add("queue-take-empty", QUEUE_TAKE, 5, take(2), none_taken)


# MSF to frame address.

def msf_to_frame(msf, frame):
    def setup(b):
        set_registers(b.bd, r1=msf << 8 | 1, r5=0x55AA55AA)

    def check(b, _):
        require(r1(b) == frame and b.bd.cpu().r[5] == 0x55AA55AA, f"frame {frame}, r5 kept")
    return setup, check


for msf, frame in ((0x000200, 150), (0x000000, 0), (0x012345, 6270), (0x595974, 269999), (0x995974, 449999)):
    add(f"msf-{msf:06x}", MSF_TO_FRAME, 5, *msf_to_frame(msf, frame))


# The slot at a position of a partition, with five sectors in partition 6. Each: the case's name, the
# partition and the position asked for, and the sector whose slot it is, none for None.
POSITIONS = [("slot-position-0-head", 6, 0, 0), ("slot-position-ff-tail", 6, 0xFF, 4), ("slot-position-4-tail", 6, 4, 4),
             ("slot-position-2-walks", 6, 2, 2), ("slot-position-5-past-end", 6, 5, None),
             ("slot-empty-partition", 7, 0, None), ("slot-partition-24", 24, 0, None)]


def position_slot(p, position, index):
    def setup(b):
        slots = filled(b, 6, 5)
        set_registers(b.bd, r1=p, r2=position, r3=1)
        return slots

    def check(b, slots):
        require(r1(b) == (0xFF if index is None else slots[index]), "the slot by position")
        if index == 2:
            require(tuple(partition_record(b, 6)[4:]) == (2, slots[2]), "the position and slot cached")
    return setup, check


def cached_setup(b):
    slots = filled(b, 6, 5)
    for position in (2, 3, 1, 1):
        set_registers(b.bd, r1=6, r2=position)
        b.call(PARTITION_SLOT, 5)
        require(r1(b) == slots[position], f"the slot at position {position}")
    set_registers(b.bd, r1=6, r2=3)
    return slots


def cached(b, slots):
    require(r1(b) == slots[3] and tuple(partition_record(b, 6)[4:]) == (3, slots[3]),
            "forward, backward and at the cached one")


def long_walk_setup(b):
    slots = filled(b, 8, 30)
    set_registers(b.bd, r1=8, r2=28)
    return slots


for name, p, position, index in POSITIONS:
    add(name, PARTITION_SLOT, 5, *position_slot(p, position, index))
add("slot-cursor-cache-sequence", PARTITION_SLOT, 5, cached_setup, cached)
add("slot-walk-past-25-links", PARTITION_SLOT, 5, long_walk_setup,
    lambda b, slots: require(r1(b) == slots[28], "28 links on"))


# The release of a run of five sectors in partition 6. Each: the case's name, the position and count
# asked for, and the run released.
RELEASES = [("release-whole-partition", 0, 0xFF, 0, 5), ("release-head-run", 0, 2, 0, 2), ("release-middle-run", 1, 2, 1, 2),
            ("release-tail-by-ff", 0xFF, 1, 4, 1), ("release-past-end-ignored", 3, 3, 0, 0)]


def release(position, count, first, n):
    def setup(b):
        slots = filled(b, 6, 5)
        set_registers(b.bd, r1=6, r2=position, r3=count)
        return slots

    def check(b, slots):
        left = slots[:first] + slots[first + n:]
        record = partition_record(b, 6)
        require(partition(b, 6) == left and b.bd.peek16(0x0F000350) == 5 - n and pool_state(b)[2] == 195 + n,
                "the run out of the partition")
        if not n:
            require(r1(b) == 0xFF, "no run")
            return
        last = slots[first + n - 1]
        require(pool_state(b)[1] == last and link(b, last) == 0xFF, "the run at the pool's tail")
        if left:
            require(record[1] == left[-1] and link(b, left[-1]) == 0xFF, "the partition's tail")
        else:
            require(all(record[i] == 0xFF for i in (0, 1, 4, 5)), "the partition's record empty")
    return setup, check


for name, *run_released in RELEASES:
    add(name, PARTITION_RELEASE, 5, *release(*run_released))


def freed(queue_flags, address, message):
    """Two sectors released into an empty pool, with task 6 or the queue held for a slot."""
    def setup(b):
        filled(b, 6, 2)
        poke8(b, POOL + 2, 0, 0xFF)
        poke8(b, 0x0F000319, queue_flags)
        poke32(b.bd, 0x0F0002AC, 0x80001234)
        set_registers(b.bd, r1=6, r2=0, r3=0xFF)

    def check(b, _):
        head, _, count, full = pool_state(b)
        require(count == 2 and head == r1(b) and full == 0, "two free slots, the buffer-full byte cleared")
        require(b.bd.peek32(address) == 0x1234, "the frame to go on from")
        b.posted([message], "a slot free again")
    return setup, check


def into_empty_pool_setup(b):
    poke8(b, POOL + 2, 0, 0xFF)
    poke8(b, 0x0F000319, 0x20)
    poke32(b.bd, 0x0F0002AC, 0x80000200)
    set_registers(b.bd, r1=7)


def into_empty_pool(b, _):
    require(pool_state(b)[:3] == (7, 7, 1) and link(b, 7) == 0xFF, "slot 7 the pool's one entry")
    require(b.bd.peek32(0x0F0002C0) == 0x200, "the frame to go on from")
    b.posted([0x06040000], "a slot free again")


def ignored(b, _):
    require(pool_state(b)[2] == 200 and not b.posts, "slot ff ignored")


add("release-into-empty-pool-posts-06040000", PARTITION_RELEASE, 5, *freed(0x20, 0x0F0002C0, 0x06040000))
add("release-into-empty-pool-posts-06050004", PARTITION_RELEASE, 5, *freed(0x02, 0x0F0002B4, 0x06050004))
add("pool-return-into-empty-pool", POOL_RETURN, 5, into_empty_pool_setup, into_empty_pool)
add("pool-return-ff-ignored", POOL_RETURN, 5, lambda b: set_registers(b.bd, r1=0xFF), ignored)


# Connections. Each: the case's name, the routine, its r1 and r2, bytes to put in filter 3's
# connections first, and what is left at an address.
CONNECTIONS = [
    ("connect-device-and-filter", CONNECTION_PAIR, 0x80, 3, None, {0x0F000690: 3, 0x0F0005AC: 0x80}),
    ("connect-filter-true-output-and-partition", CONNECTION_PAIR, 0x43, 0xA3, None, {0x0F0005AE: 0xA3, 0x0F0005AF: 0xFF}),
    ("clear-filter-false-output", CONNECTION_CLEAR, 0x63, 0, (0x0F0005AF, 0x04, 0x63), {0x0F0005AF: 0xFF, 0x0F0005B0: 0xFF}),
]
CONNECTIONS += [(f"connect-destination-{end:02x}", CONNECTION_SET, 0x63, end, None, {0x0F0005AF: kept})
                for end, kept in ((0xC5, 0xFF), (0x18, 0xFF), (0x90, 0xFF), (0xB7, 0xB7), (0x17, 0x17), (0x8F, 0x8F))]


def connection(end1, end2, before, after):
    def setup(b):
        if before:
            poke8(b, *before)
        set_registers(b.bd, r1=end1, r2=end2)

    def check(b, _):
        left = {address: b.bd.peek8(address) for address in after}
        require(left == after, f"connections left: {left}")
    return setup, check


def connection_read(end, value):
    def setup(b):
        poke8(b, 0x0F0005AC, 0x80, 0x21)
        set_registers(b.bd, r1=end)
    return setup, lambda b, _: require(r1(b) == value, "the connection read")


for name, entry, *connected in CONNECTIONS:
    add(name, entry, 5, *connection(*connected))
for end, value in ((0x90, 0xFF), (0xA3, 0xFF), (0x03, 0x80), (0x23, 0x21)):
    add(f"connection-read-{end:02x}", CONNECTION_GET, 5, *connection_read(end, value))


# Drive reports in drive state 0x21, where the ring seek to frame 0x049124 waits for its report. Each:
# the case's name, the drive state, the report's status, the seeks repeated, the report's word and
# position, and where the dispatch ends: the return, the seek again, the seek given up, the error of
# status code 1 or drive state 4's table.
SEEK_AGAIN, SEEK_GIVEN_UP, REPORT_ERROR, STATE_4 = 0x3788, 0x3750, 0x3BB6, 0x3BA0
SEEK_TARGET = 0x049124
REPORTS = [
    ("report-seek-done", 0x21, 0xB4, 0, 0x1234, SEEK_TARGET, RETURN),
    ("report-bit-2-clear", 0x21, 0xB0, 0, 0x1234, SEEK_TARGET, RETURN),
    ("report-other-position", 0x21, 0xB4, 0, 0x1234, SEEK_TARGET + 1, RETURN),
    ("report-word-0-retries", 0x21, 0xB4, 0, 0x0000, SEEK_TARGET, SEEK_AGAIN),
    ("report-word-ffff-retries", 0x21, 0xB4, 1, 0xFFFF, SEEK_TARGET, SEEK_AGAIN),
    ("report-third-retry-gives-up", 0x21, 0xB4, 2, 0x0000, SEEK_TARGET, SEEK_GIVEN_UP),
    ("report-status-1", 0x21, 0x14, 0, 0x1234, SEEK_TARGET, REPORT_ERROR),
    ("report-status-5-ignored", 0x21, 0x54, 0, 0x1234, SEEK_TARGET, RETURN),
    ("report-state-13-ignored", 0x13, 0xB4, 0, 0x1234, SEEK_TARGET, RETURN),
    ("report-state-4-table", 0x04, 0xB4, 0, 0x1234, SEEK_TARGET, STATE_4),
]


def report(name, state, status, retries, word, position, end):
    def setup(b):
        set_registers(b.bd, gbr=TASK6_GBR)
        poke8(b, 0x0F0002A5, state)
        poke32(b.bd, 0x0F0002A0, SEEK_TARGET)
        poke8(b, 0x0F0002FA, retries)
        poke8(b, 0x0F0002D0, status, *word.to_bytes(2, "big"), *position.to_bytes(3, "big"), 0x60, 0x40, 0x80, 0x30)

    def check(b, _):
        bd = b.bd
        require(b.exit == end, f"the report ends at 0x{b.exit:04x}")
        if name == "report-seek-done":
            require(b.posts == [(14, 0x07060002, 0x0F000108)] and bd.peek16(0x0F00027E) == word
                    and bd.peek16(0x0F0002EC) == 0x6040 and bd.peek16(0x0F0002EE) == 0x8030 and bd.peek8(0x0F0002A5) == 0x22,
                    "the report's words kept, drive state 0x22, task 7 told")
            return
        require(not b.posts and bd.peek16(0x0F00027E) == 0 and bd.peek8(0x0F0002A5) == state, "nothing kept or posted")
        if end == SEEK_AGAIN:
            require(bd.peek8(0x0F0002FA) == retries + 1 and bd.peek32(0x0F0002A0) == SEEK_TARGET + 206,
                    "the target 206 frames on")
        if end == SEEK_GIVEN_UP:
            require(bd.peek8(0x0F0002FA) == 2 and bd.peek32(0x0F0002A0) == SEEK_TARGET, "the target kept")
    return setup, check


for r in REPORTS:
    add(r[0], REPORT_DISPATCH, 6, *report(*r), exits={SEEK_AGAIN, SEEK_GIVEN_UP, REPORT_ERROR, STATE_4})


# Task 6's message dispatch. Each: the message, the drive state, whether the latest report's checksum
# matched, the report's status, and where the message goes.
MESSAGES = [
    (0x06070002, 0, 0, 0, TASK6_WAIT), (0x06810002, 0, 0, 0, TASK6_WAIT), (0x0681000C, 0, 0, 0, 0x35E4),
    (0x0681000D, 0, 0, 0, 0x360E), (0x06810000, 0, 0, 0, 0x2D06), (0x06030000, 0, 0, 0, 0x2866),
    (0x06070002, 17, 0, 0, 0x2B1E), (0x06070002, 19, 0, 0, 0x2C58), (0x06070002, 20, 0, 0, 0x2CF0),
    (0x06070002, 0x21, 0, 0, 0x2834),
    (0x06830000, 0, 1, 0x80, 0x2BD6), (0x06830000, 0, 1, 0x81, 0x2BC8), (0x06830000, 0, 1, 0x83, 0x2BEA),
    (0x06830000, 0, 1, 0x8C, 0x2BFA), (0x06830000, 0, 1, 0x20, 0x2BA0), (0x06830000, 0, 0, 0x80, TASK6_WAIT),
]


def message(value, state, valid, status, end):
    def setup(b):
        set_registers(b.bd, r11=value)
        poke8(b, 0x0F0002A5, state)
        poke8(b, 0x0F0002DB, valid)
        poke8(b, 0x0F0002D0, status)

    def check(b, _):
        cpu = b.bd.cpu()
        require(b.exit == end and cpu.gbr == TASK6_GBR and cpu.r[12] == value, f"the message goes to 0x{b.exit:04x}")
    return setup, check


for m in MESSAGES:
    value, state, valid, status, end = m
    name = f"task6-{value:08x}-state-{state}" + (f"-status-{status:02x}" if status else "")
    add(name + ("-checksum-failed" if status and not valid else ""), TASK6_DISPATCH, 6, *message(*m),
        exits={end for *_, end in MESSAGES})


def report_flags(before, command_byte, after):
    """A report in drive state 0 against the flags of a drive command waiting for its reply."""
    def setup(b):
        set_registers(b.bd, r11=0x06830000)
        poke8(b, 0x0F0002A6, before)
        poke8(b, 0x0F0002CF, command_byte)
    return setup, lambda b, _: require(b.exit == TASK6_WAIT and b.bd.peek8(0x0F0002A6) == after, "the waiting flags")


for before, command_byte, after in ((0x28, 0, 0x20), (0x20, 0, 0x00), (0x28, 1, 0x28), (0x08, 0, 0x08)):
    add(f"task6-report-flags-{before:02x}-cf-{command_byte}", TASK6_DISPATCH, 6, *report_flags(before, command_byte, after),
        exits={TASK6_WAIT})


def figures(b):
    return dict(traps=b.traps(), messages=hex_messages(b))


def run(context):
    return run_test(context, "sector", CASES, lambda board: Bench(board, "group_e", STOPS), figures)
