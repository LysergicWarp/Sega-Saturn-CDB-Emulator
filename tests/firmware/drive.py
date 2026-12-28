"""Task 6 and the drive link on CDB104 and CDB105, on a bench at the drive's layer.

- The link: whole frames and single strobes from the fed drive, with a wrong check byte, a last byte
  that asks for the frame again, COMSYNC low within a frame or high at its start, and interrupts the
  CPU must not take. The packets the SH-1 sends are compared with the command task 6 staged.
- Startup through the link: the TOC from lead-in reports up to the pause at frame 150, and a drive
  that starts with its tray open, closing, without a disc or with an error.
- Task 6 entered where it wakes with a message, on its stack, with the drive state, the flags and a
  report set in memory: the requests of task 7, the host, the sector buffer and task 5, the drive's
  reports in every drive state but the error state, the TOC of one session and of more, and the ring
  seek.
- The routines under them entered on their own: the staging of a command, the play range, the target
  and its track, the status words, the Q records, the periodic status with the pre-emphasis output, and
  the standby timer. Task 7 where it learns that the drive stopped.
- Each case gives the fields it sets, the fields expected after, the command staged, the messages
  posted and whether the standby timer was started. A field has the firmware documentation's name.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered and the messages posted, and the area's instructions the cases reach.
"""
from cdblock import binding

from .bench import (HIRQ, IDLE, RECEIVE, REPORT, STROBE, Bench, drive_command, drive_frame, hex_messages, point, qpos, require,
                    run_test)
from .playback import VERSION
from .read import data
from .sector import TASK6_DISPATCH, TASK6_GBR, TASK6_WAIT
from .state import MASK, RETURN, poke32, set_registers
from .transfer import STOPS

# Task 6's state, the address and the size of each field.
FIELDS = {
    # The drive state, the host status, the staged command's byte 11, and the four bytes of flags.
    "state": (0x0F0002A5, 1), "host": (0x0F00028A, 1), "pending": (0x0F0002CF, 1), "init_flags": (0x0F00025C, 1),
    "disc_flags": (0x0F00025F, 1), "command_flags": (0x0F0002A6, 1), "read_flags": (0x0F0002A7, 1),
    # The latest report's valid flag, the received sum and the byte count.
    "valid": (0x0F0002DB, 1), "sum": (0x0F000310, 1), "count": (0x0F000311, 1),
    # The frame the drive is sent to, the one it reports, and the offset of a read.
    "target": (0x0F0002A0, 4), "frame": (0x0F000294, 4), "offset": (0x0F0002A4, 1),
    # The host's request: its mode, positions and standby time. The play range, its repeats and the
    # frames it ends at.
    "play_mode": (0x0F00025D, 1), "first": (0x0F000264, 4), "last": (0x0F000268, 4), "standby": (0x0F000260, 2),
    "range_start": (0x0F000298, 4), "range_end": (0x0F00029C, 4), "repeats": (0x0F00028B, 1),
    "end_frame": (0x0F000284, 4), "start_frame": (0x0F0002DC, 4),
    # Task 7's request frame, and the ring seek's attempts, report word and report bytes a to d.
    "request": (0x0F0002BC, 4), "retries": (0x0F0002FA, 1), "word": (0x0F00027E, 2), "ab": (0x0F0002EC, 2),
    "cd": (0x0F0002EE, 2),
    # A read: its mode for task 5, the frame it starts at, the last one delivered and the one checked
    # against the target, where a retry and a held read go on, and the reports before the target.
    "read_mode": (0x0F00025E, 1), "read_from": (0x0F0002B8, 4), "delivered": (0x0F0002AC, 4), "reached": (0x0F0002B0, 4),
    "retry_from": (0x0F0002B4, 4), "read_on": (0x0F0002C0, 4), "reports": (0x0F000300, 2),
    # The position: control/ADR, track, index, the CD flag and the frames from the track's start.
    "control": (0x0F00028C, 1), "track": (0x0F00028D, 1), "index": (0x0F00028E, 1), "cd_flag": (0x0F00028F, 1),
    "in_track": (0x0F000290, 4),
    # The two status buffers and the two Q records, each with the byte that names the last one.
    "status_0": (0x0F00026C, 8), "status_1": (0x0F000274, 8), "last_status": (0x0F00027C, 1),
    "q_0": (0x09000218, 12), "q_1": (0x09000224, 12), "last_q": (0x0F000288, 1),
    # The request kept while the TOC is read, the session read and the counts of lead-in reports.
    "kept": (0x0F000280, 4), "session": (0x0F000289, 1), "lead_in": (0x0F0002E0, 4), "lead_in_bit_3": (0x0F0002E4, 4),
    "lead_in_other": (0x0F0002E8, 4), "byte_7": (0x0F0002FE, 1),
    # The TOC: the sessions, the first track of the first two, the entries, A0 to A2 with the copies
    # kept over the sessions, the A1 of the session before and the two latest session starts.
    "sessions": (0x09000000, 1), "first_of_1": (0x09000001, 1), "first_of_2": (0x09000002, 1),
    **{f"entry_{n}": (0x09000064 + 4 * n, 4) for n in range(6)},
    "a0": (0x090001F4, 4), "a1": (0x090001F8, 4), "a2": (0x090001FC, 4), "a0_copy": (0x09000200, 4), "a1_copy": (0x09000204, 4),
    "a2_copy": (0x09000208, 4), "a1_before": (0x0900020C, 4), "next_session": (0x09000210, 4), "last_session": (0x09000214, 4),
    # The first timer, and task 7's disc state, scan count, delivery gate and busy flag.
    "timer": (0x0F000220, 4), "disc_state": (0x0907ADCB, 1), "scan_left": (0x0907ADCE, 1), "gate": (0x0F000788, 1),
    "busy": (0x0F0007B0, 1),
    # The MPEG connection flags.
    "mpeg": (0x0F000894, 1),
}
NONE = MASK
STANDBY_TIMER = 0x06060000
# Task 6's routines the cases enter on their own.
STAGE, STAGED_READ_END, STATUS, PAUSE_TIMER = 0x4148, 0x418C, 0x28B0, 0x4012
# Where the standby timer is started, its time in r10 in units of 100 us.
TIMER_START = 0x4038
TRACK_OF_FRAME, STATUS_FROM_TARGET, STATUS_FROM_REPORT, STATUS_CODE, STATUS_RESET, STATUS_DELIVERED = (
    0x421E, 0x4300, 0x43C4, 0x44F4, 0x450A, 0x4558)
RANGE_CHECK, TARGET_STORE, START_FRAME, TRACK_FRAME = 0x32C4, 0x3530, 0x3510, 0x326A
REPEAT_NEXT, REPEAT_CHECK, POSITION_JUMP = 0x3DAC, 0x3DCC, 0x3DE2
MSF_FRAMES, BCD_BYTE, REPORT_FRAME, RING_SEEK_GIVEN_UP = 0x41B6, 0x41B0, 0x42BC, 0x3750
# Task 6 with a report in drive state 0, task 7 with a finished seek, and a transfer's start.
STATE_0, SEEK_FINISHED, TRANSFER = 0x2AF2, 0x8952, 0x23BA
# The restart of the other tasks, and where task 6 goes on after it.
RESTART, RESTARTED = 0x0D94, 0x2D3C
# Task 7 told that the drive stopped, and where it goes from there: a result, the request's end with
# the result kept, the header scan's next read and its end.
STOPPED, RESULT, REQUEST_END, SCAN_AGAIN, SCAN_END = 0x8494, 0x8BD0, 0x8BD4, 0x8D9A, 0x8780
SCR0, TDR0, SSR0, TIER3, TSR3 = 0x05FFFEC2, 0x05FFFEC3, 0x05FFFEC4, 0x05FFFF24, 0x05FFFF25
IPRA, IPRD, PBDR = 0x05FFFF84, 0x05FFFF8A, 0x05FFFFC3
DECODER_CONTROL = 0x0A00001A

# The drive's commands, 12 bytes as task 6 stages them.
NOTHING = bytes(12)
READ_TOC, OPEN, STOP, STANDBY = (drive_command(0x03, 1, speed=2), drive_command(0x0C, speed=0), drive_command(0x04, speed=0),
                                 drive_command(0x05, speed=0))
PAUSE, PAUSE_DATA = drive_command(0x08), drive_command(0x08, speed=2)


def play(f, speed=2):
    return drive_command(0x06, *f.to_bytes(3, "big"), speed=speed)


def seek(f, speed=2):
    return drive_command(0x09, *f.to_bytes(3, "big"), speed=speed)


def ring_seek(f):
    return drive_command(0x02, *f.to_bytes(3, "big"), speed=2)


def packet(command, answer):
    """The 13 bytes the SH-1 sends: a command, its check byte and the answer to the drive's, 0 for a
    frame with the right check byte."""
    return drive_frame(command[:11])[:12] + bytes([answer])


# The drive's reports.

AT_150, AT_160 = data(0x46, 150), data(0x46, 160)


def ring(status, word, frame, ab, cd):
    return [status, *word.to_bytes(2, "big"), *frame.to_bytes(3, "big"), *ab.to_bytes(2, "big"), *cd.to_bytes(2, "big"), 0]


def no_position(status):
    return [status] + [0] * 10


def lead_in(control, p, frame, status=0x04):
    return [status, *point(control, p, frame)[1:]]


def track_in_lead_in(control, p, track, disc_type=0):
    """A lead-in report of A0 or A1, with the first or the last track in BCD."""
    return [0x04, control, 0, p, 0, 0, 0, 0, track, disc_type, 0]


def wrong(report, last=0):
    """A frame whose check byte does not match, with its last byte."""
    frame = bytearray(drive_frame(report))
    frame[11] ^= 1
    frame[12] = last
    return bytes(frame)


# The fields a case starts from.

def toc(disc_type=0, **more):
    """Data tracks 1 to 3 from frames 150, 10000 and 20000, lead-out 300000."""
    return {"a0": 0x01010000 | disc_type << 8, "a1": 0x01030000, "a2": 0x01000000 | 300000, "entry_1": 0x41000096,
            "entry_2": 0x41000000 | 10000, "entry_3": 0x41000000 | 20000, **more}


def served(state, **more):
    """A drive state in which task 6 serves requests, with a disc in and host status 1."""
    return {"state": state, "host": 1, **toc(), **more}


def give(b, fields):
    for name, value in fields.items():
        address, size = FIELDS[name]
        b.bd.poke(address, value.to_bytes(size, "big"))


def field(b, name):
    address, size = FIELDS[name]
    return int.from_bytes(b.bd.peek(address, size), "big")


def holds(b, why="", **fields):
    differ = [f"{name} {field(b, name):x}, not {value:x}" for name, value in fields.items() if field(b, name) != value]
    require(not differ, f"{why}: {', '.join(differ)}" if why else ", ".join(differ))


def set_report(b, report):
    """The latest report, valid."""
    b.bd.poke(0x0F0002D0, bytes(report) + b"\1")


class DriveBench(Bench):
    """A bench that keeps the time each start of the standby timer asks for."""

    def __init__(self, board):
        super().__init__(board, "drive", STOPS)
        self.standby_times = []

    def events(self):
        events = super().events()
        events[TIMER_START] = lambda b: self.standby_times.append(b.cpu().r[10])
        return events

    def reports(self, n):
        """n drive reports to task 6 since the last look, and nothing else posted."""
        require(sum(m == REPORT for _, m, _ in self.posts) == n, f"{n} reports posted to task 6")
        self.posted([], "reports alone")

    def strobes(self, pairs, receive=True):
        """A frame as the drive's strobes, COMSYNC's level and the drive's byte each."""
        self.bd.drive_feed_strobes(pairs)
        return self.transfers(len(pairs), receive=receive)

    def stage(self, r1, r2, r3):
        """A command staged through task 6's routine, and the interrupted context put back."""
        interrupted = self.bd.cpu()
        set_registers(self.bd, r1=r1, r2=r2, r3=r3, gbr=TASK6_GBR)
        self.call(STAGE, 6)
        self.bd.set_cpu(interrupted)
        return self.staged()


CASES = []


def add(name, start, body):
    CASES.append((name, start, body))


# The link.

def wrong_check_byte(b):
    """The drive's report does not match its check byte: the SH-1 answers 01 and task 6 ignores the
    report."""
    sent = b.link(wrong(AT_160))
    require(b.exit == IDLE and b.visited(0x2B1A) and sent == packet(NOTHING, 1), "nothing to send, answer 01")
    require(b.bd.peek(0x0F0002D0, 11) == bytes(AT_160), "the report's bytes kept")
    holds(b, valid=0, sum=sum(AT_160) & 0xFF, count=0)
    require(not b.bd.peek8(SCR0) & 0x40, "the receive interrupt disabled")
    require(b.interrupts().count(STROBE) == 13 and b.interrupts().count(RECEIVE) == 1, "13 strobes, one receive")
    b.reports(1)


def right_check_byte(b):
    b.stops.add(STATE_0)
    require(b.link(drive_frame(AT_160)) == packet(NOTHING, 0) and b.exit == STATE_0, "answer 00, the report taken")
    holds(b, valid=1)
    b.reports(1)


def command_sent(b):
    """A staged command goes out in the next frame. The report of that frame clears the busy bit and the
    next one the reply bit."""
    command = b.stage(0x09012345, 0x11223344, 0x5566FF01)
    require(command == bytes([0x09, 0x01, 0x23, 0x45, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 1, 1]), "staged")
    holds(b, command_flags=0x28)
    require(b.link(wrong(AT_160)) == packet(command, 1), "the command sent")
    holds(b, pending=0, command_flags=0x20)
    require(b.link(wrong(AT_160)) == packet(NOTHING, 1), "nothing to send")
    holds(b, command_flags=0)
    b.reports(2)


def comsync_low_within(b):
    """COMSYNC low at the sixth strobe: the packet starts again, and the received sum, which holds the
    bytes before it, does not match."""
    command = b.stage(0x02012345, 0, 0xFF01)
    frame = drive_frame(AT_160)
    whole = [(k > 0, frame[k]) for k in range(13)]
    sent = b.strobes(whole[:4] + [(True, 0x5A)] + whole)
    require(sent == packet(command, 0)[:5] + packet(command, 1), "sent again from byte 0, answer 01")
    holds(b, valid=0)
    b.reports(1)


def comsync_high_at_start(b):
    """COMSYNC high at a frame's first strobe: the handler writes no byte, and SCI0 sends the one TDR0
    holds. The next frame carries the last command again and the one after it the staged one."""
    last = b.stage(0x09000096, 0, 0xFF01)
    require(b.link(wrong(AT_160)) == packet(last, 1), "a command sent")
    mark = b.bd.log_count()
    require(len(b.strobes([(True, 0x5A)], receive=False)) == 1, "one byte sent")
    require(not [e for e in b.device(mark) if e.kind == binding.LOG_WRITE and e.address == TDR0], "TDR0 not written")
    holds(b, count=0x80)
    command = b.stage(0x08000000, 0, 0xFF01)
    require(b.link(wrong(AT_160)) == packet(last, 1), "the last command again")
    holds(b, pending=1)
    require(b.link(wrong(AT_160)) == packet(command, 1), "the staged command sent")
    holds(b, pending=0)
    b.reports(3)


def last_byte_repeats(b):
    """A frame that ends with 01: the next one carries the same command, and the one after it the staged
    one."""
    last = b.stage(0x08000000, 0, 0xFF01)
    require(b.link(wrong(AT_160, last=1)) == packet(last, 1), "a command sent")
    holds(b, count=0x80)
    command = b.stage(0x09000096, 0, 0xFF01)
    require(b.link(wrong(AT_160)) == packet(last, 1), "the last command again")
    holds(b, pending=1)
    require(b.link(wrong(AT_160)) == packet(command, 1), "the staged command sent")
    b.reports(3)


def not_accepted(b):
    """A strobe with its interrupt disabled, then with SR's mask at its priority, and a received byte
    with its interrupt disabled: the CPU runs nothing."""
    bd = b.bd
    require(bd.peek16(IPRD) == 0x6666, "priority 6 for ITU3 and SCI0")
    bd.write(TIER3, 1, bd.peek8(TIER3) & ~2)
    bd.drive_feed_strobes([(False, 0)])
    require(bd.drive_turn() & 1 and bd.link_step() == 1, "a strobe")
    b.run()
    require(STROBE not in b.interrupts(), "not accepted with IMIEB clear")
    bd.write(TIER3, 1, bd.peek8(TIER3) | 2)
    set_registers(bd, sr=0x60)
    b.run()
    require(STROBE not in b.interrupts(), "not accepted at mask 6")
    bd.read(TSR3, 1)
    bd.write(TSR3, 1, 0xFD)
    set_registers(bd, sr=0x20)
    # A byte sent as the strobe's handler would start it, so the drive's is received.
    bd.write(SCR0, 1, bd.peek8(SCR0) & ~0x40)
    bd.write(TDR0, 1, 0)
    bd.read(SSR0, 1)
    bd.write(SSR0, 1, 0)
    require(bd.link_step() == 2 and bd.peek8(SSR0) & 0x40, "a byte received")
    b.run()
    require(RECEIVE not in b.interrupts() and bd.instructions == b.start, "not accepted with RIE clear, nothing run")


def ring_seek_through_link(b):
    """Task 7's ring seek: 02 goes out, the report of its frame is skipped, the drive seeks (b2) and
    then reports at the target (b6), which task 7 gets with the report word and bytes."""
    give(b, served(5, request=0x3F435))
    b.wake(6, TASK6_DISPATCH, 0x06070004, TASK6_WAIT)
    require(b.staged() == ring_seek(0x3F435), "02 staged")
    holds(b, state=0x21)
    require(b.link(drive_frame(AT_160)) == packet(ring_seek(0x3F435), 0) and b.exit == IDLE, "02 sent")
    holds(b, "its report skipped", command_flags=0x20)
    b.frame(ring(0xB2, 0x44F1, 0x3F435, 0x0909, 0x0909))
    holds(b, "seeking", state=0x21, command_flags=0, word=0)
    b.stops.add(SEEK_FINISHED)
    b.link(drive_frame(ring(0xB6, 0x44F1, 0x3F435, 0x0909, 0x0A0B)))
    require(b.exit == SEEK_FINISHED, "task 7 goes on")
    holds(b, state=0x22, word=0x44F1, ab=0x0909, cd=0x0A0B)
    b.posted([0x07060002], "the finished seek to task 7")


for case in (("link-wrong-check-byte", wrong_check_byte), ("link-valid-report", right_check_byte),
             ("link-command", command_sent), ("link-comsync-low-within-frame", comsync_low_within),
             ("link-comsync-high-at-start", comsync_high_at_start), ("link-last-byte-repeats", last_byte_repeats),
             ("link-interrupts-not-accepted", not_accepted), ("link-ring-seek", ring_seek_through_link)):
    add(case[0], "the idle state", case[1])


# Startup through the link.

def toc_to_pause(b):
    """Tracks 1 (data) and 2 (audio). The first report stages 03, the lead-in reports fill the TOC, the
    drive seeks to frame 150 and pauses there. The TOC and the Q record hold what the drive reported."""
    b.frame(AT_150)
    require(b.staged() == READ_TOC, "03 staged")
    holds(b, state=21, host=0, session=1)
    require(b.frame(AT_150) == packet(READ_TOC, 0), "03 sent")
    holds(b, "its report skipped", state=21, lead_in=0)
    reports = [lead_in(0x41, 0x01, 150), lead_in(0x01, 0x02, 45000), track_in_lead_in(0x41, 0xA0, 0x01),
               track_in_lead_in(0x01, 0xA1, 0x02), lead_in(0x41, 0xA2, 270000)]
    for i, report in enumerate(reports):
        holds(b, f"before lead-in report {i}", state=21, lead_in=i)
        b.frame(report)
    holds(b, state=22, lead_in=5, lead_in_bit_3=0, lead_in_other=5, session=2, target=150, command_flags=0xA8)
    holds(b, "the TOC", entry_1=0x41000000 | 150, entry_2=0x01000000 | 45000, a0=0x41010000, a1=0x01020000,
          a2=0x41000000 | 270000, entry_0=0x01000000 | 270000, sessions=1, first_of_1=1)
    require(b.staged() == seek(150) and b.frame(AT_150) == packet(seek(150), 0), "09 sent to frame 150")
    holds(b, "its report skipped", state=22)
    b.frame(AT_150)
    holds(b, "settled", state=11, frame=150)
    b.posted([0x07060001], "the disc's start to task 7")
    b.frame(AT_150)
    holds(b, "paused", state=5, host=1, timer=STANDBY_TIMER, command_flags=0xC0)
    last_status_is(b, 0x01004101, 0x01000096)
    q = b.bd.peek(0x09000226 if field(b, "last_q") else 0x0900021A, 10)
    require(q[:3] == bytes([0x41, 1, 1]) and int.from_bytes(q[6:], "big") == 150, "the Q record: track 1 index 1, frame 150")
    b.posted([], "nothing else")
    require(b.interrupts().count(RECEIVE) == 10, "ten frames")


def last_status_is(b, first, second):
    require(field(b, "status_1" if field(b, "last_status") & 1 else "status_0") == first << 32 | second, "the last status words")


def tray_opened_and_closed(b):
    """Status 80 at reset, then 82: the TOC is read in drive state 19, and its first report leads to 21."""
    b.frame(data(0x80, 160))
    holds(b, state=18, host=6)
    b.posted([0x07060000], "the disc gone to task 7")
    b.frame(data(0x82, 160))
    require(b.staged() == READ_TOC, "03 staged")
    holds(b, state=19)
    b.frame(data(0x82, 160))
    b.frame(lead_in(0x41, 0x01, 150))
    holds(b, state=21, entry_1=0x41000096, lead_in=1)
    b.posted([], "nothing else")


def first_status(status, posted, **after):
    def body(b):
        b.frame(data(status, 160))
        holds(b, **after)
        require(b.staged() == NOTHING, "nothing staged")
        b.posted(posted, "status")
    return body


add("startup-toc-to-pause", "reset", toc_to_pause)
add("startup-tray-opened-and-closed", "reset", tray_opened_and_closed)
add("startup-status-81", "reset", first_status(0x81, [0x07060000], state=17, host=0))
add("startup-status-83", "reset", first_status(0x83, [], state=20, host=7))
add("startup-status-8c", "reset", first_status(0x8C, [], state=0x99, host=10))


# Task 6 on its own.

def entered(name, entry, given, now=None, command=NOTHING, posted=(), at=RETURN, report=None, check=None, task=6, writes=None,
            **registers):
    """A case that enters task 6, or task 7, at an address on its stack. given and now are the fields
    before and after, command what is staged, posted the messages, at the end, writes what 0x0a00001e
    gets, and registers what the CPU enters with. A field that is not in now is not compared, but for
    the timer, which only starts where now has it."""
    now = {"timer": 0, **(now or {})}

    def body(b):
        if report is not None:
            set_report(b, report)
        give(b, given)
        set_registers(b.bd, **{"gbr": TASK6_GBR, **registers})
        b.clear_device()
        # A routine's return is no exit here, so that call checks the stack pointer there.
        b.call(entry, task, {at, TASK6_WAIT} - {RETURN})
        require(b.exit == at, f"0x{at:04x}, at 0x{b.exit:04x}")
        holds(b, **now)
        require(b.staged() == command, f"staged {b.staged().hex()}")
        b.posted(posted, "posted")
        if writes is not None:
            require(b.written(HIRQ) == writes, f"0x0a00001e: {[f'{w:x}' for w in b.written(HIRQ)]}")
        if check:
            check(b)
    add(name, f"0x{entry:04x}, from the idle state", body)


def on_message(name, message, given, now=None, command=NOTHING, posted=(), at=TASK6_WAIT, **more):
    """Task 6 awake with a message, up to its next wait."""
    entered(name, TASK6_DISPATCH, given, now, command, posted, at, r11=message, **more)


PAUSED = {"state": 5, "host": 1, "timer": STANDBY_TIMER}
SEEKING = {"state": 4, "host": 4}
AGAIN = {"state": 4, "host": 8}

# Task 7's requests.
on_message("task7-read", 0x06070002, served(5, request=150),
           dict(SEEKING, target=150, disc_flags=0x40, read_flags=0x20, range_end=0x00FFFFFF, end_frame=NONE, start_frame=NONE,
                read_mode=1, command_flags=0x28, status_1=0x0400410101000096, last_status=1,
                q_1=0xFFFF41010100000000000096, last_q=1), play(149))
on_message("task7-read-track-target", 0x06070002, served(5, request=0x01000301), dict(target=0x01000301), at=TRACK_FRAME,
           check=lambda b: require(b.bd.cpu().r[3] == 3 and b.bd.cpu().r[4] == 1, "track 3 index 1"))
on_message("task7-play-default-target", 0x06070000, served(5, request=0, range_start=0x1111, range_end=0x2222),
           dict(SEEKING, target=166, disc_flags=0, range_start=0, range_end=0), play(165))
on_message("task7-pause", 0x06070001, served(4, read_flags=0x2C), dict(PAUSED, read_flags=0, command_flags=0xE8), PAUSE)
on_message("task7-pause-while-reading", 0x06070001, served(4, read_flags=0x40), dict(state=10, read_flags=0), PAUSE,
           [0x05060003])
on_message("task7-pause-rw-play", 0x06070001, served(4, read_flags=0x02), dict(PAUSED, read_flags=0), PAUSE, [0x05060007])
on_message("task7-release", 0x06070003, served(0x22, disc_flags=0x40, read_flags=0x2C),
           dict(SEEKING, target=150, disc_flags=0, read_flags=0, control=0x41), seek(150))
on_message("task7-release-to-lead-out", 0x06070003, served(0x22, last_session=0x00FFFF69), dict(SEEKING, target=300000),
           seek(300000, 1))
on_message("task7-release-frame-0", 0x06070003, served(0x22, last_session=0xFFFFFF6A), dict(SEEKING, target=150), seek(150))
on_message("task7-ring-seek", 0x06070004, served(5, request=0x3F435, word=0x1234, retries=2, disc_flags=0x20),
           dict(state=0x21, target=0x3F435, retries=0, word=0, disc_flags=0x40, command_flags=0x28), ring_seek(0x3F435))
on_message("task7-second-ring-seek", 0x06070004, served(0x22, request=0x49124), dict(state=0x21, target=0x49124),
           ring_seek(0x49124))
on_message("task7-payload-5", 0x06070005, served(5), dict(state=5))
on_message("transfer-end", 0x06030001, served(5), dict(state=5),
           check=lambda b: require(b.visited(0x1250), "the transfer lock released"))
on_message("transfer-end-payload-0", 0x06030000, served(5), dict(state=5),
           check=lambda b: require(not b.visited(0x1250), "no lock released"))

# Where messages go that other cases follow further, payloads past a class's last and an unknown class.
for message, at in ((0x06040000, 0x37C4), (0x06040002, TASK6_WAIT), (0x06050004, 0x36DC), (0x06050005, TASK6_WAIT),
                    (0x06060000, 0x31C4), (0x06810001, 0x2D7A), (0x0681000E, 0x37C4), (0x0681000F, TASK6_WAIT),
                    (0x06020000, TASK6_WAIT)):
    on_message(f"message-{message:08x}", message, served(5), dict(state=5), at=at)


# The ring seek's reports, in drive state 0x21.

def seeking(**more):
    return served(0x21, target=0x3F435, request=0x3F435, disc_flags=0x40, **more)


# What a report writes to 0x0a00001e: SCDQ, after PEND where a pause finds the play range at its end.
STATUS_WRITTEN, RANGE_ENDED = [0x400], [0x10, 0x400]
on_message("ring-seek-finished", REPORT, seeking(), dict(state=0x22, word=0x44F1, ab=0x0909, cd=0x0A0B), posted=[0x07060002],
           report=ring(0xB6, 0x44F1, 0x3F435, 0x0909, 0x0A0B), writes=STATUS_WRITTEN)
for name, report, more in (
        ("ring-seek-still-seeking", ring(0xB2, 0x44F1, 0x3F435, 0, 0), {}),
        ("ring-seek-other-frame", ring(0xB6, 0x44F1, 0x3F436, 0, 0), {}),
        ("ring-seek-invalid-report", ring(0xB6, 0x44F1, 0x3F435, 0, 0), {"valid": 0}),
        ("ring-seek-command-waiting", ring(0xB6, 0x44F1, 0x3F435, 0, 0), {"command_flags": 0x28}),
        ("ring-seek-status-code-5", ring(0x56, 0x44F1, 0x3F435, 0, 0), {})):
    on_message(name, REPORT, seeking(**more), dict(state=0x21, word=0), report=report)
on_message("ring-seek-state-22", REPORT, dict(seeking(), state=0x22), dict(state=0x22, word=0),
           report=ring(0xB6, 0x44F1, 0x3F435, 0, 0))
on_message("ring-seek-word-0", REPORT, seeking(), dict(state=0x21, retries=1, target=0x3F435 + 206), ring_seek(0x3F435 + 206),
           report=ring(0xB6, 0, 0x3F435, 0, 0))
on_message("ring-seek-given-up", REPORT, seeking(retries=2), dict(SEEKING, disc_flags=0), seek(150), [0x07060003],
           report=ring(0xB6, 0xFFFF, 0x3F435, 0, 0))
entered("ring-seek-given-up-alone", RING_SEEK_GIVEN_UP, served(0x21, disc_flags=0x40), dict(SEEKING, disc_flags=0), seek(150),
        [0x07060003], r11=0)
on_message("disc-gone-during-ring-seek", REPORT, seeking(pending=1),
           dict(state=18, host=6, disc_flags=0, sessions=0xFF, entry_1=NONE, a0=NONE, target=0,
                status_1=0x06FFFFFFFFFFFFFF, last_status=1),
           posted=[0x07060003, 0x07060000], report=data(0x80, 160), writes=[0x20, 0x400])
for name, status, disc_flags, posted in (("status-83", 0x83, 0, []), ("status-8c-during-ring-seek", 0x8C, 0x40, [0x07060003]),
                                         ("status-code-1", 0x14, 0x40, [])):
    on_message(name, REPORT, dict(seeking(), disc_flags=disc_flags), dict(state=0x99, host=10, target=0), posted=posted,
               report=data(status, 160))


# The periodic status, after the host's read of the last response where read is set.

def periodic(name, given, prepare, check, read=True):
    given = {"status_1": 0x0141410101000096, "status_0": 0x0200410101000200, "last_status": 1, "busy": 0, **given}

    def body(b):
        give(b, given)
        if read:
            b.bd.host_response()
        prepare(b)
        set_registers(b.bd, gbr=TASK6_GBR)
        b.clear_device()
        b.call(STATUS, 6, {TASK6_WAIT})
        require(b.exit == TASK6_WAIT and b.written(HIRQ) == STATUS_WRITTEN, "0x400 to 0x0a00001e")
        check(b)
    add(name, f"0x{STATUS:04x}, from the idle state", body)


for name, given, words in (
        ("status-last-buffer", {}, [0x2141, 0x4101, 0x0100, 0x0096]),
        ("status-other-buffer", {"last_status": 0}, [0x2200, 0x4101, 0x0100, 0x0200]),
        ("status-busy", {"busy": 1}, [0x20FF, 0xFFFF, 0xFFFF, 0xFFFF]),
        ("status-command-waiting", {"command_flags": 0x08}, [0x2041, 0x4101, 0x0100, 0x0096]),
        ("status-read-error", {"read_flags": 0x08}, [0x29FF, 0xFFFF, 0xFFFF, 0xFFFF])):
    periodic(name, given, lambda b: None,
             lambda b, words=words: require(b.bd.host_response() == words, "the words to the host"))
periodic("status-response-not-read", {}, lambda b: b.bd.write(0x0A000010, 2, 0x1122),
         lambda b: require(b.bd.host_response()[0] == 0x1122, "CR1 kept"), read=False)

# The pre-emphasis output, PB6, before and after. The MPEG connection flags give it where they are set,
# and their bit 4 goes to 0x0a00001a, which each case gives the other value first. On a report with track
# 0 CDB105 leaves the output and CDB104 clears it.
for name, state, status, control, track, more, before, after, mpeg in (
        ("pre-emphasis-on", 6, 0x34, 0x11, 1, {}, 0, 1, 0),
        ("pre-emphasis-off", 12, 0x34, 0x01, 1, {}, 1, 0, 0),
        ("pre-emphasis-off-in-other-state", 5, 0x34, 0x11, 1, {}, 1, 0, 0),
        ("pre-emphasis-track-0", 6, 0x34, 0x11, 0, {}, 1, None, 0),
        ("pre-emphasis-without-position", 6, 0x30, 0x11, 1, {}, 0, 0, 0),
        ("pre-emphasis-command-waiting", 6, 0x34, 0x11, 1, {"command_flags": 0x20}, 0, 0, 0),
        ("pre-emphasis-mpeg-on", 5, 0x34, 0x01, 1, {}, 0, 1, 0x90),
        ("pre-emphasis-mpeg-off", 6, 0x34, 0x11, 1, {}, 1, 0, 0x10)):
    def output_before(b, report=(status, control, track, *bytes(8)), before=before, mpeg=mpeg):
        set_report(b, report)
        b.bd.write(PBDR, 1, before << 6)
        b.bd.write(DECODER_CONTROL, 2, b.bd.peek16(DECODER_CONTROL) & ~0x10 | ~mpeg & 0x10)

    def output_after(b, after=after, mpeg=mpeg):
        after = b.bd.peek16(VERSION) & 1 if after is None else after
        require(b.bd.peek8(PBDR) >> 6 & 1 == after, f"PB6 {after}")
        require(b.bd.peek16(DECODER_CONTROL) & 0x10 == mpeg & 0x10, "bit 4 of 0x0a00001a")
    periodic(name, dict(state=state, mpeg=mpeg, **more), output_before, output_after)

# A command staged with its registers, byte 10 from the flags and the track.
for name, given, r3, byte_10, byte_11 in (
        ("stage-double-speed-bit", dict(disc_flags=0x20, init_flags=0x10), 0xFF01, 2, 1),
        ("stage-single-speed-bit", dict(init_flags=0x10, read_flags=0x20, control=0x41), 0xFF01, 1, 1),
        ("stage-data-read-bit", dict(read_flags=0x20), 0xFF01, 2, 1),
        ("stage-data-track", dict(control=0x41), 0xFF01, 2, 1),
        ("stage-audio-track", dict(control=0x01), 0xFF01, 1, 1),
        ("stage-byte-11-zero", {}, 0, 0, 0),
        ("stage-byte-10-given", dict(control=0x41), 0x0001, 0, 1)):
    entered(name, STAGE, dict(given, pending=1), dict(disc_flags=0, command_flags=0x28),
            bytes([0x06, 0x00, 0x12, 0x34, 0x01, 0x02, 0x03, 0x04, 0x0A, 0x0B, byte_10, byte_11]),
            r1=0x06001234, r2=0x01020304, r3=0x0A0B0000 | r3)
for before, after, posted in ((0xC0, 0x00, [0x05060003]), (0x42, 0x02, [0x05060003]), (0x02, 0x00, [0x05060007]),
                              (0x21, 0x21, [])):
    entered(f"end-of-read-flags-{before:02x}", STAGED_READ_END, dict(read_flags=before), dict(read_flags=after), posted=posted)


# The registers a routine returns.

def returns(**registers):
    def check(b):
        cpu = b.bd.cpu()
        actual = {name: cpu.r[int(name[1:])] if name[0] == "r" else cpu.sr & 1 for name in registers}
        require(actual == registers, ", ".join(f"{name} {value:08x}" for name, value in actual.items()))
    return check


for name, disc_type, first, frame, track, offset in (
        ("track-of-frame-before-first", 0, 150, 100, 1, 50), ("track-of-frame-first", 0, 150, 150, 1, 0),
        ("track-of-frame-second", 0, 150, 12345, 2, 2345), ("track-of-frame-last", 0, 150, 299999, 3, 279999),
        ("track-of-frame-lead-out", 0, 150, 300000, 0xAA, 0), ("track-of-frame-past-lead-out", 0, 150, 300010, 0xAA, 10),
        ("track-of-frame-type-10-pregap", 0x10, 1000, 500, 1, 350),
        ("track-of-frame-type-10-below-150", 0x10, 1000, 100, 0x090001F6, 50),
        ("track-of-frame-type-10-first", 0x10, 1000, 1200, 1, 200)):
    entered(name, TRACK_OF_FRAME, toc(disc_type, entry_1=0x41000000 | first), check=returns(r1=track, r0=offset), r0=frame)

# The status words and the Q record from the target.
entered("status-from-track-target", STATUS_FROM_TARGET, toc(target=0x01000301, host=4),
        dict(frame=20000, in_track=0, track=3, index=1, status_1=0x0400410301004E20, last_status=1))
entered("status-from-lead-out", STATUS_FROM_TARGET, toc(target=300005, host=4), dict(track=0xAA, in_track=5, control=0x01))
entered("status-from-target-0", STATUS_FROM_TARGET, toc(target=0, host=4),
        dict(frame=150, track=1, status_1=0x0400410101000000))
entered("status-from-type-10-first-track", STATUS_FROM_TARGET, toc(0x10, entry_1=0x01000096, target=200),
        dict(control=0x41, track=1))
entered("status-second-buffers", STATUS_FROM_TARGET, toc(target=10005, host=3, last_q=1, last_status=1),
        dict(q_0=0xFFFF41020100000500002715, last_q=0, status_0=0x0300410201002715, last_status=0))
entered("status-code-stored", STATUS_CODE, dict(status_1=0x0141410101000096, last_status=1, host=3),
        dict(status_1=0x0341410101000096, last_status=1))
entered("status-reset", STATUS_RESET, dict(last_status=1, last_q=1, host=2),
        dict(status_0=0x02FFFFFFFFFFFFFF, last_status=0, q_0=(1 << 96) - 1, last_q=0))
for name, given, now, writes, times in (
        ("standby-timer-default", dict(read_flags=0x01), dict(timer=STANDBY_TIMER, command_flags=0x40, read_flags=0), [0x10],
         [1800000]),
        ("standby-timer-30-seconds", dict(standby=30), dict(timer=STANDBY_TIMER, command_flags=0x40), [], [300000]),
        ("standby-timer-running", dict(command_flags=0x40), dict(command_flags=0x40), [], [])):
    entered(name, PAUSE_TIMER, given, now, writes=writes,
            check=lambda b, times=times: require(b.standby_times == times, f"timer started with {b.standby_times}"))

# Task 7 told that the drive stopped: host status, disc state, read flags and what is left of the scan.
for name, host, disc_state, read_flags, left, at, r0, gate, after in (
        ("task7-stopped-disc-gone", 6, 5, 0, 0, RESULT, 0x11, 0xFF, 0),
        ("task7-stopped-extension-read", 1, 7, 0, 0, REQUEST_END, None, 0xFF, 0),
        ("task7-stopped-seeks", 1, 5, 0, 0, RESULT, 3, 0, 0),
        ("task7-stopped-requested", 1, 2, 0, 0, RESULT, 0, 0, 0),
        ("task7-stopped-scan", 1, 3, 0, 6, RESULT, 0, 0, 6),
        ("task7-stopped-scan-read-error", 1, 3, 0x08, 6, SCAN_AGAIN, None, 0xFF, 5),
        ("task7-stopped-scan-last-read-error", 1, 3, 0x08, 1, SCAN_END, None, 0xFF, 0)):
    now = dict(gate=gate, scan_left=after)
    if at == SCAN_AGAIN:
        now["request"] = 160
    entered(name, STOPPED, dict(host=host, disc_state=disc_state, read_flags=read_flags, scan_left=left, gate=0xFF), now, at=at,
            task=7, check=None if r0 is None else returns(r0=r0))


# Drive states 17 to 22, before the TOC is read: the message or the report's status, then the drive
# state, the host status, the command, the request kept and the messages after.
KEPT, GONE = 0x11111111, [0x07060000]
for name, state, message, after, host, command, kept, posted in (
        ("state-17-open", 17, 0x06810002, 17, 0, OPEN, KEPT, GONE),
        ("state-18-open", 18, 0x06810002, 18, 1, NOTHING, KEPT, []),
        ("state-18-play-kept", 18, 0x06810005, 19, 0, READ_TOC, 0x06810005, []),
        ("state-17-task7-play-kept", 17, 0x06070000, 19, 0, READ_TOC, 0x06070000, []),
        ("state-17-task7-read", 17, 0x06070002, 17, 1, NOTHING, KEPT, []),
        ("state-17-buffer-free", 17, 0x06040000, 17, 1, NOTHING, KEPT, []),
        ("state-21-open", 21, 0x06810002, 17, 0, OPEN, KEPT, GONE),
        ("state-21-seek-kept", 21, 0x06810006, 21, 1, NOTHING, 0x06810006, []),
        ("state-19-task7-play-kept", 19, 0x06070000, 19, 1, NOTHING, 0x06070000, []),
        ("state-22-task7-release", 22, 0x06070003, 22, 1, NOTHING, KEPT, []),
        ("state-20-play", 20, 0x06810005, 17, 0, OPEN, KEPT, GONE),
        ("state-20-task7-play", 20, 0x06070000, 17, 0, OPEN, KEPT, GONE),
        ("state-20-task7-read", 20, 0x06070002, 20, 1, NOTHING, KEPT, []),
        ("state-20-task5-retry", 20, 0x06050000, 20, 1, NOTHING, KEPT, [])):
    now = dict(state=after, host=host, kept=kept)
    if name in ("state-18-open", "state-21-seek-kept"):
        now["command_flags"] = 0
    on_message(name, message, served(state, kept=KEPT, command_flags=0x08), now, command, posted)
for name, state, status, after, host, command, kept, posted in (
        ("state-18-status-82", 18, 0x82, 19, 0, READ_TOC, KEPT, []),
        ("state-17-status-80", 17, 0x80, 18, 6, NOTHING, KEPT, []),
        ("state-18-status-81", 18, 0x81, 17, 0, NOTHING, KEPT, []),
        ("state-17-status-83", 17, 0x83, 20, 7, NOTHING, 0, []),
        ("state-17-status-8c", 17, 0x8C, 20, 7, NOTHING, 0, []),
        ("state-18-status-46", 18, 0x46, 21, 0, READ_TOC, KEPT, []),
        ("state-21-status-80", 21, 0x80, 18, 6, NOTHING, KEPT, GONE),
        ("state-21-status-81", 21, 0x81, 17, 0, NOTHING, KEPT, GONE),
        ("state-22-status-83", 22, 0x83, 20, 7, NOTHING, 0, []),
        ("state-21-status-8c", 21, 0x8C, 0x99, 10, NOTHING, KEPT, []),
        ("state-19-code-1", 19, 0x12, 21, 0, NOTHING, KEPT, []),
        ("state-21-code-4", 21, 0x46, 21, 1, NOTHING, KEPT, []),
        ("state-21-code-3", 21, 0x36, 0x99, 10, NOTHING, KEPT, []),
        ("state-21-code-5", 21, 0x56, 0x99, 10, NOTHING, KEPT, []),
        ("state-21-code-2", 21, 0x22, 21, 1, NOTHING, KEPT, []),
        ("state-20-code-4", 20, 0x46, 20, 1, NOTHING, KEPT, []),
        ("state-20-status-83", 20, 0x83, 20, 7, NOTHING, 0, [])):
    on_message(name, REPORT, served(state, kept=KEPT), dict(state=after, host=host, kept=kept), command, posted,
               report=data(status, 5000))
on_message("state-17-invalid-report", REPORT, served(17, kept=KEPT, valid=0), dict(state=17, host=1, kept=KEPT),
           report=data(0x46, 5000))
on_message("state-21-invalid-report", REPORT, served(21, kept=KEPT, valid=0), dict(state=21, host=1, kept=KEPT),
           report=data(0x04, 5000))


# The TOC, in drive state 21 with one lead-in report.

def collect(name, report, now, given=None, command=NOTHING):
    on_message(name, REPORT, dict({"state": 21, "session": 1}, **(given or {})), {"state": 21, **now}, command, report=report)


def session(a0, a1, *entries):
    """A0 and A1 with their copies, and the entries of tracks."""
    return {"a0": a0, "a0_copy": a0, "a1": a1, "a1_copy": a1, **{f"entry_{n}": value for n, value in entries}}


THREE_TRACKS = session(0x41010000, 0x41030000, (1, 0x41000096), (2, 0x41002710), (3, 0x41004E20))
LEAD_OUT = lead_in(0x41, 0xA2, 300000)
B0 = [0x04, 0x45, 0, 0xB0, 0x30, 0x00, 0x00, 0, 0x79, 0x00, 0x00]
collect("toc-track", lead_in(0x41, 0x01, 150)[:7] + [0x5A] + lead_in(0x41, 0x01, 150)[8:],
        dict(entry_1=0x41000096, byte_7=0x5A, lead_in=1, lead_in_bit_3=0, lead_in_other=1))
collect("toc-status-bit-3", lead_in(0x41, 0x01, 150, 0x0C), dict(lead_in=1, lead_in_bit_3=1, lead_in_other=0))
collect("toc-not-in-lead-in", data(0x04, 150), dict(lead_in=0, entry_1=NONE))
collect("toc-without-position", lead_in(0x41, 0x01, 150, 0x00), dict(lead_in=0, entry_1=NONE))
collect("toc-point-0", lead_in(0x41, 0x00, 150), dict(lead_in=1, entry_0=NONE))
collect("toc-adr-2", lead_in(0x42, 0x01, 150), dict(lead_in=1, entry_1=NONE))
collect("toc-a0", track_in_lead_in(0x41, 0xA0, 0x01, 0x20), dict(a0=0x41012000, a0_copy=0x41012000))
collect("toc-a0-first-copy-kept", track_in_lead_in(0x41, 0xA0, 0x01, 0x20), dict(a0=0x41012000, a0_copy=0x41050000),
        dict(a0_copy=0x41050000))
collect("toc-a1", track_in_lead_in(0x01, 0xA1, 0x12), dict(a1=0x010C0000, a1_copy=0x010C0000), dict(a1_copy=0x41050000))
collect("toc-a2", LEAD_OUT, dict(a2=0x410493E0, a2_copy=0x410493E0))
collect("toc-complete", LEAD_OUT, dict(state=22, target=150, sessions=1, first_of_1=1, session=2, entry_0=0x010493E0, offset=0),
        dict(THREE_TRACKS, offset=5), seek(150))
collect("toc-track-missing", LEAD_OUT, {}, session(0x41010000, 0x41030000, (1, 0x41000096), (3, 0x41004E20)))
collect("toc-last-track-below-first", LEAD_OUT, {}, session(0x41030000, 0x41020000, (2, 0x41000096), (3, 0x41004E20)))
collect("toc-without-a1", LEAD_OUT, {}, dict(a0=0x41010000))
collect("toc-without-a0", LEAD_OUT, {})
collect("toc-without-a2", lead_in(0x41, 0x03, 20000), dict(entry_3=0x41004E20),
        session(0x41010000, 0x41030000, (1, 0x41000096), (2, 0x41002710)))
collect("toc-b0", B0, dict(entry_0=355500, next_session=135000, last_session=0x1234, disc_flags=0x80), dict(next_session=0x1234))
collect("toc-b0-smaller-start", B0, dict(next_session=200000, last_session=0x1234, disc_flags=0x80),
        dict(next_session=200000, last_session=0x1234))
collect("toc-adr-5-other-point", B0[:3] + [0xB1] + B0[4:], dict(entry_0=NONE, disc_flags=0))
collect("toc-next-session", LEAD_OUT, dict(session=2, first_of_1=1, a1_before=0x41030000, a0=NONE, a1=NONE, a2=NONE,
                                           a0_copy=0x41010000),
        dict(THREE_TRACKS, disc_flags=0x80), drive_command(0x03, 2, speed=2))
collect("toc-second-session-complete", lead_in(0x41, 0xA2, 350000),
        dict(state=22, target=0x2000 + 150, first_of_2=4, sessions=2, a0=0x41010000, a1=0x41050000, a2=0x41000000 | 350000),
        dict(session=2, a0_copy=0x41010000, a1_before=0x41030000, last_session=0x2000, a0=0x41040000, a1=0x41050000,
             a1_copy=0x41050000, **{f"entry_{n}": 0x41000000 | 10000 * n for n in range(1, 6)}), seek(0x2000 + 150))
collect("toc-type-10-single-track", LEAD_OUT, dict(state=22, first_of_1=5),
        dict(session(0x41011000, 0x41010000), a1_before=0x4105FFFF), seek(150))
collect("toc-type-10-after-audio-track", LEAD_OUT, dict(state=22, first_of_1=6),
        dict(session(0x41011000, 0x41010000), a1_before=0x0105FFFF), seek(150))
collect("toc-type-10-track-missing", LEAD_OUT, {}, dict(session(0x41011000, 0x01010000), a1_before=0x4105FFFF))
collect("toc-end-reported", lead_in(0x41, 0x01, 150, 0x94),
        dict(state=22, a0=0x41010000, a2=0x410493E0, sessions=1, lead_in=0),
        dict(session=2, a0_copy=0x41010000, a1_copy=0x41030000, a2_copy=0x410493E0), seek(150))
collect("toc-starts-in-state-19", lead_in(0x41, 0x01, 150), dict(entry_1=0x41000096), dict(state=19))
on_message("state-22-settled", REPORT, served(22, command_flags=0x80), dict(state=11, frame=150), posted=[0x07060001],
           report=AT_150, writes=STATUS_WRITTEN)
on_message("state-22-kept-request-runs", REPORT, served(22, command_flags=0x80, kept=0x06810007, first=0x2000),
           dict(state=4, kept=0, target=0x2000), seek(0x2000), [0x07060001], report=AT_150)


# The host's requests, by their payload: the fields before and after, the command and the messages.

def on_request(name, payload, given, now, command=NOTHING, posted=(), **more):
    on_message(f"request-{name}", 0x06810000 | payload, given, now, command, posted, **more)


on_request("none", 1, served(5), dict(state=5, host=1))
on_request("play-tracks", 3, served(5, play_mode=0x02, first=0x0101, last=0x0301, repeats=3),
           dict(SEEKING, range_start=0x01000101, range_end=0x02000301, repeats=0, end_frame=NONE, track=1, index=1), play(149))
on_request("play-tracks-reversed", 3, served(5, first=0x0301, last=0x0101, repeats=3),
           dict(SEEKING, range_start=0x01000301, range_end=0x00000101, repeats=0, end_frame=NONE, track=3, index=1), seek(20000))
on_request("play-tracks-first-without-entry", 3, served(5, entry_2=NONE, first=0x0201, last=0x0301),
           dict(SEEKING, target=300000), seek(300000, 1))
on_request("play-frames", 4, served(5, play_mode=0x0F, first=0x1000, last=100, repeats=3),
           dict(SEEKING, range_start=0x1000, range_end=0x0F001064, repeats=0), play(0xFFF))
on_request("play-frames-end-kept", 4, served(5, play_mode=0x7F, first=0x1000, last=0xFFFFFF, range_end=0x03002000),
           dict(SEEKING, range_start=0x1000, range_end=0x03002000, repeats=0), play(0xFFF))
on_request("play-frames-from-0", 4, served(5, first=0, last=50, range_start=0x1111, repeats=3),
           dict(SEEKING, range_start=0, range_end=200, repeats=0), play(149))
on_request("play-frames-pregap", 4, served(5, entry_1=0x41000000 | 5000, first=150),
           dict(SEEKING, read_flags=0x20, end_frame=300000), play(149))
on_request("play-frames-close-to-track-1", 4, served(5, entry_1=0x41000000 | 2400, first=150), dict(SEEKING, read_flags=0),
           play(149))


def resumed(state=5, **more):
    """The range from 0x1000 to 0x3000, with the position kept and the drive's target inside it."""
    return served(state, **{"play_mode": 0xFF, "range_start": 0x1000, "range_end": 0x3000, "target": 0x2000, **more})


on_request("resume-inside", 5, resumed(), SEEKING, play(0x1FFF))
on_request("resume-playing", 5, resumed(6, host=3, command_flags=0x08), dict(state=6, host=3, command_flags=0))
on_request("resume-outside", 5, resumed(target=0x5000), PAUSED, PAUSE)
on_request("resume-new-limit", 5, resumed(play_mode=0x05, repeats=3), dict(SEEKING, range_end=0x05003000, repeats=0), play(0xFFF))
on_request("resume-seeking", 5, resumed(4, host=4), SEEKING, play(0x1FFF))
on_request("resume-stopped", 5, resumed(command_flags=0x01), SEEKING, play(0x1FFF))
on_request("resume-target-0", 5, served(4, host=4, play_mode=0xFF), dict(SEEKING, target=150), play(149))
on_request("seek-track", 6, served(5, first=0x0201), dict(SEEKING, target=0x01000201), seek(10000))
on_request("seek-frame", 7, served(5, first=0x1234), dict(SEEKING, target=0x1234), seek(0x1234))
on_request("seek-frame-0", 7, served(5, first=0), dict(SEEKING, target=150), seek(150))
on_request("seek-past-lead-out", 7, served(5, first=0x7FFFFF), dict(SEEKING, target=300000), seek(300000, 1))
on_request("pause-paused", 8, served(5), PAUSED, PAUSE)
on_request("pause-playing", 8, served(6, host=3, target=0x2000), PAUSED, PAUSE)
on_request("pause-seeking-frame", 8, served(4, host=4, target=0x2000), SEEKING, seek(0x2000))
on_request("pause-seeking-track", 8, served(4, host=4, target=0x01000201), SEEKING, seek(10000))
on_request("pause-held-read", 8, served(10, read_flags=0xC0), dict(state=10, host=1, read_flags=0), PAUSE, [0x05060003])
on_request("pause-reading-in-standby", 8, served(8, host=2, read_flags=0x40), dict(state=10, host=1, read_flags=0), PAUSE,
           [0x05060003])
on_request("pause-paused-reading", 8, served(5, read_flags=0x40), dict(PAUSED, read_flags=0), PAUSE, [0x05060003])
on_request("stop", 9, served(5, command_flags=0x44, read_flags=0x2C, target=0x2000),
           dict(state=9, host=2, target=0, command_flags=0xA9, read_flags=0), STOP)
on_request("scan-forward", 10, served(6, host=3, command_flags=0x80, target=0x2000), dict(state=7, host=5, command_flags=0xAC),
           drive_command(0x0A, 1))
on_request("scan-backward", 11, served(7, host=5, target=0x2000), dict(state=7, host=5, command_flags=0x3C), drive_command(0x0B))
on_request("scan-from-pause", 10, served(5, target=0x2000), dict(SEEKING, command_flags=0xAC), seek(0x2000))
on_request("scan-track-target", 10, served(5, command_flags=0x08, target=0x01000201), dict(state=5, host=1, command_flags=0x04))
on_request("scan-seeking", 10, served(4, host=4, command_flags=0x08, target=0x2000), dict(SEEKING, command_flags=0x04))
on_request("scan-past-range", 10, served(6, host=3, target=0x2000, range_end=0x1000), PAUSED, PAUSE)
on_request("open", 2, served(5), dict(state=17, host=0), OPEN, GONE)
on_request("open-during-disc-check", 2, served(5, disc_flags=0x40, range_start=0x1111, range_end=0x2222),
           dict(state=17, host=0, range_start=0, range_end=0, disc_flags=0), OPEN, [0x07060003, 0x07060000],
           check=lambda b: last_status_is(b, 0x00FFFFFF, NONE))


def before_restart(b):
    """Command 04's reset: the settings cleared, IPRA to IPRD kept on the stack and cleared, then the
    restart of the other tasks."""
    bd = b.bd
    sp = bd.cpu().r[15]
    require(bd.peek32(sp) == RESTARTED, "called from task 6")
    require(bd.peek32(sp + 8) == 0x14151617 and bd.peek32(sp + 12) == 0x10111213, "IPRA to IPRD on the stack")
    require(bd.peek(IPRA, 8) == bytes(8), "IPRA to IPRD cleared")


def reset_request(b):
    give(b, served(21, init_flags=0x12, play_mode=0x34, standby=0x1122, first=0x5555, last=0x6666, range_start=0x7777,
                   range_end=0x8888, repeats=3, command_flags=0xFF, read_flags=0xFF))
    for i in range(0, 8, 2):
        b.bd.write(IPRA + i, 2, (0x10 + i) << 8 | 0x11 + i)
    set_registers(b.bd, r11=0x06810000, gbr=TASK6_GBR)
    b.call(TASK6_DISPATCH, 6, {RESTART})
    before_restart(b)
    holds(b, init_flags=0, play_mode=0, standby=0, first=0, last=0, range_start=0, range_end=0, repeats=0, command_flags=0x28,
          read_flags=0x10)


def after_restart(host, pauses):
    """Task 6 goes on after the restart with what it kept on the stack: IPRC and IPRD, IPRA and IPRB, PR,
    GBR, r10 and r9."""
    def body(b):
        bd = b.bd
        give(b, served(5, host=host, command_flags=0x08))
        sp = bd.peek32(b.record(6) + 8) - 24
        for i, value in enumerate((0x21222324, 0x25262728, RETURN, TASK6_GBR, 0xA0A0A0A0, 0x90909090)):
            poke32(bd, sp + 4 * i, value)
        set_registers(bd, pc=RESTARTED, pr=0, gbr=0x05FFFF80, r15=sp, delay=0)
        b.clear_device()
        b.run({TASK6_WAIT})
        cpu = bd.cpu()
        require(b.exit == RETURN and cpu.r[15] == sp + 24 and cpu.gbr == TASK6_GBR, "the stack and GBR as they were")
        require(bd.peek32(IPRA) == 0x25262728 and bd.peek32(IPRA + 4) == 0x21222324, "IPRA to IPRD as they were")
        require(b.written(HIRQ) == [0xBC1], "0xbc1 to 0x0a00001e")
        if pauses:
            require(b.staged() == PAUSE, "08 staged")
            holds(b, **PAUSED)
        else:
            require(b.staged() == NOTHING and cpu.r[10] == 0xA0A0A0A0 and cpu.r[9] == 0x90909090, "r9 and r10 as they were")
            holds(b, host=host, command_flags=0, timer=0)
    return body


add("request-reset", f"0x{TASK6_DISPATCH:04x}, from the idle state", reset_request)
add("reset-after-restart", f"0x{RESTARTED:04x}, from the idle state", after_restart(1, True))
add("reset-after-restart-tray-open", f"0x{RESTARTED:04x}, from the idle state", after_restart(6, False))


def transfer_starts(address, words):
    def check(b):
        require(b.bd.cpu().r[11] == 0x03060000 and b.lock_owner(3) == 6, "task 6 holds the transfer lock")
        require(b.bd.peek32(0x0F000250) == address and b.bd.peek16(0x0F000254) == words, "address and words")
    return check


on_request("q-record", 12, served(5, last_q=0), {}, at=TRANSFER, check=transfer_starts(0x0900021A, 5))
on_request("second-q-record", 12, served(5, last_q=1), {}, at=TRANSFER, check=transfer_starts(0x09000226, 5))
on_request("toc", 13, served(5), {}, at=TRANSFER, check=transfer_starts(0x09000068, 0xCC))
on_message("standby-timer-expired", 0x06060000, served(5, command_flags=0x44), dict(state=8, host=2, command_flags=0x28), STANDBY)
on_message("standby-timer-not-running", 0x06060000, served(5), dict(state=5, host=1))

# The sector buffer full and free again during a read, and task 5's errors.
for name, message, before, after, range_end, command, state, posted in (
        ("buffer-free", 0x06040000, 0xC0, 0xC0, None, play(0x1004), 4, []),
        ("buffer-free-from-host", 0x0681000E, 0xC0, 0xC0, None, play(0x1004), 4, []),
        ("buffer-free-past-range-repeats", 0x06040000, 0xC0, 0, 0x02000800, play(0x3FF), 4, [0x05060003]),
        ("buffer-free-past-range", 0x06040000, 0xC0, 0, 0x00000800, PAUSE, 5, [0x05060003]),
        ("buffer-free-not-held", 0x06040000, 0x40, 0x40, None, NOTHING, 6, []),
        ("buffer-full", 0x06040001, 0x40, 0xC0, None, PAUSE, 10, [0x05060009]),
        ("buffer-full-already-held", 0x06040001, 0xC0, 0xC0, None, NOTHING, 6, []),
        ("buffer-full-not-reading", 0x06040001, 0, 0, None, NOTHING, 6, [])):
    given = served(6, read_flags=before, delivered=0x80001000, read_on=0x1005)
    if range_end is not None:
        given.update(range_start=0x400, range_end=range_end)
    now = dict(state=state, read_flags=after)
    if command == play(0x1004):
        now["read_mode"] = 6
    if state == 5:
        now["timer"] = STANDBY_TIMER
    on_message(name, message, given, now, command, posted)
for name, message, before, disc_flags, now, command, posted in (
        ("task5-retry", 0x06050000, 0x50, 0, dict(AGAIN, read_flags=0x14, offset=8, read_mode=2, target=0x1009), play(0x1010), []),
        ("task5-retry-without-position", 0x06050000, 0x40, 0, dict(AGAIN, read_flags=0x04, offset=0, read_mode=2, target=0x1009),
         play(0x1008), []),
        ("task5-payload-1", 0x06050001, 0x50, 0, dict(state=6, host=1, read_flags=0x50, offset=0), NOTHING, []),
        ("task5-read-error", 0x06050002, 0x64, 0, dict(state=10, host=1, read_flags=0x08, range_start=0x1111), PAUSE, []),
        ("task5-read-error-during-disc-check", 0x06050002, 0x64, 0x40, dict(state=10, host=1, read_flags=0x08, range_start=0),
         PAUSE, [0x07060003]),
        ("task5-position", 0x06050003, 0x50, 0, dict(state=6, host=1, read_flags=0x50, offset=8), NOTHING, []),
        ("task5-position-unknown", 0x06050003, 0x40, 0, dict(state=6, host=1, read_flags=0x40, offset=0), NOTHING, []),
        ("task5-resume", 0x06050004, 0x50, 0, dict(AGAIN, read_flags=0x14, offset=8, read_mode=8), play(0x1010), []),
        ("task5-retry-not-reading", 0x06050000, 0, 0, dict(state=6, host=1, read_flags=0, offset=0), NOTHING, []),
        ("task5-read-error-held", 0x06050002, 0xC0, 0, dict(state=6, host=1, read_flags=0xC0, offset=0), NOTHING, [])):
    on_message(name, message, served(6, read_flags=before, disc_flags=disc_flags, frame=0x1010, reached=0x1008, retry_from=0x1009,
                                     range_start=0x1111, range_end=0x2222), now, command, posted)


# The drive's reports in the drive states 4 to 12, each followed by the periodic status.

def on_report(name, state, report, given, now, command=NOTHING, posted=(), writes=STATUS_WRITTEN):
    on_message(name, REPORT, served(state, **given), now, command, posted, report=report, writes=writes)


def track_2(status, frame, control=0x41, index=1, start=10000):
    return qpos(status, control, 2, index, frame, start)


DELIVERY = [0x05060001]
ERROR = {"state": 0x99, "host": 10}
on_report("state-4-read-starts", 4, data(0x36, 150), dict(target=150, read_mode=1, read_flags=0x20),
          dict(state=12, read_flags=0x70, read_from=150, delivered=150, reached=0, frame=150, reports=0), posted=DELIVERY)
on_report("state-4-held-read-starts", 4, data(0x36, 150), dict(target=150, read_mode=6, read_flags=0xA0),
          dict(state=12, read_flags=0x70), posted=[0x05060006])
on_report("state-4-read-after-seek", 4, data(0x36, 150), dict(command_flags=0x80, read_flags=0x20), dict(state=12, frame=150))
on_report("state-4-read-without-position", 4, no_position(0x32), dict(target=150, read_mode=1, read_flags=0x20, frame=0x1234),
          dict(state=12, frame=0), posted=DELIVERY)
on_report("state-4-read-of-track-without-position", 4, no_position(0x32), dict(target=0x01000201, read_flags=0x20), dict(state=4))
on_report("state-4-play-without-position", 4, no_position(0x32), dict(control=0x01), dict(state=12))
on_report("state-4-play-with-rw", 4, track_2(0x34, 10000, 0x01), dict(control=0x01, init_flags=0x02),
          dict(state=12, read_flags=0x12), posted=[0x05060005])
on_report("state-4-play-audio-in-data-track", 4, track_2(0x34, 10000), dict(control=0x01, init_flags=0x02), dict(state=12))
on_report("state-4-play-data-in-audio-track", 4, qpos(0x34, 0x01, 1, 1, 5000, 150), dict(control=0x41), dict(state=12))
on_report("state-4-play-data", 4, data(0x36, 5000), dict(control=0x41, target=5000, read_mode=1), dict(state=12), posted=DELIVERY)
on_report("state-4-read-of-track", 4, track_2(0x36, 10000), dict(target=0x01000201, read_mode=1, read_flags=0x20),
          dict(state=12, target=10005, start_frame=10005, read_from=10005), posted=DELIVERY)
on_report("state-4-read-of-track-position-kept", 4, track_2(0x36, 10000),
          dict(target=0x01000201, read_mode=1, play_mode=0x80, start_frame=0x1234, read_flags=0x20),
          dict(state=12, start_frame=0x1234), posted=DELIVERY)
on_report("state-4-read-of-track-adr-2", 4, track_2(0x36, 10000, 0x42), dict(target=0x01000201, read_flags=0x20), dict(state=4))
on_report("state-4-seek-settled", 4, data(0x46, 5000), dict(command_flags=0x80), dict(state=11, frame=5000, read_flags=0x10))
on_report("state-4-seek-without-position", 4, no_position(0x40), dict(command_flags=0x80, frame=0x1234), dict(state=4, frame=0))
on_report("state-4-code-4-no-seek", 4, data(0x46, 5000), dict(frame=0x1234), dict(state=4, frame=0x1234))
on_report("state-4-code-2", 4, data(0x22, 5000), dict(command_flags=0x80), dict(state=4))
on_report("state-5-code-4", 5, data(0x46, 5000), {}, dict(state=5, host=1))
for state in (5, 6, 7, 10, 11, 12):
    on_report(f"state-{state}-code-1", state, data(0x12, 5000), {}, ERROR)
    on_report(f"state-{state}-code-2", state, data(0x22, 5000), {}, dict(state=state, host=1))

PLAYING = {"host": 3, "track": 1}
on_report("state-6-position", 6, data(0x34, 5001), dict(PLAYING, frame=5000),
          dict(state=6, frame=5001, target=5001, in_track=4851, status_1=0x0300410101001389, last_status=1))
for name, frame in (("state-6-jump-ahead", 6000), ("state-6-jump-back", 4990)):
    on_report(name, 6, data(0x34, frame), dict(PLAYING, frame=5000), dict(AGAIN, read_flags=0x14), play(5029))
on_report("state-6-jump-from-lead-out", 6, data(0x34, 6000), dict(frame=5000, track=0xAA), dict(state=6, frame=6000))
on_report("state-6-reading-without-position", 6, no_position(0x30), dict(target=0x2000, index=1, read_flags=0x40),
          dict(state=6, target=0x2000))
on_report("state-6-without-position", 6, no_position(0x30), dict(target=0x2000), dict(state=6, target=0x2000))
on_report("state-6-past-range", 6, data(0x34, 5001), dict(range_end=0x1000, frame=5000, track=1), dict(PAUSED, read_flags=0x10),
          PAUSE_DATA, writes=RANGE_ENDED)
on_report("state-6-past-range-repeats", 6, data(0x34, 5001), dict(range_start=0x800, range_end=0x03001000, frame=5000, track=1),
          dict(SEEKING, repeats=1), play(0x7FF))
on_report("state-6-audio-track-after-data", 6, track_2(0x34, 9900, 0x01, 0), dict(entry_2=0x01002710, frame=9899, track=1),
          dict(state=4, target=0x01000201, play_mode=0x80, track=2),
          bytes([0x06, 0, 0x27, 0x10, 0x01, 0, 0x4E, 0x20, 0x02, 0, 1, 1]))
on_report("state-6-data-track-after-audio", 6, track_2(0x34, 9900, 0x41, 0), dict(entry_1=0x01000096, frame=9899, track=1),
          dict(state=4, target=10000, play_mode=0x80), play(9999))
on_report("state-6-next-track-same-type", 6, track_2(0x34, 9900, 0x41, 0), dict(frame=9899, track=1), dict(state=6, index=0))
on_report("state-6-type-10-first-track", 6, qpos(0x34, 0x41, 1, 0, 500, 1000),
          dict(toc(0x10, entry_1=0x410003E8), frame=499, track=1), dict(state=4, play_mode=0x80), play(999))
on_report("state-6-before-first-track", 6, qpos(0x34, 0x41, 1, 0, 500, 1000), dict(a0=0x01020000, frame=499, track=1),
          dict(state=6))
on_report("state-6-first-track", 6, qpos(0x34, 0x41, 1, 0, 500, 1000), dict(frame=499, track=1), dict(state=6))
on_report("state-7-position", 7, data(0x54, 5000), dict(host=5, control=0x41), dict(state=7, host=5))
on_report("state-7-track-type-change", 7, data(0x54, 5000), dict(host=5, control=0x01), dict(state=7, host=5),
          drive_command(0x0A, speed=2))
on_report("state-7-past-range", 7, data(0x54, 5000), dict(control=0x41, range_end=0x1000), PAUSED, PAUSE_DATA,
          writes=RANGE_ENDED)
on_report("state-7-without-position", 7, no_position(0x50), {}, dict(state=7))
on_report("state-7-scan-ends", 7, data(0x46, 5000), dict(host=5), dict(PAUSED, command_flags=0xC0), writes=RANGE_ENDED)
on_report("state-8-code-4", 8, data(0x46, 5000), dict(host=2), dict(state=8, host=2))
on_report("state-9-code-4", 9, data(0x46, 5000), dict(host=2), dict(state=9, host=2))


def reading(read_flags, range_end):
    return dict(delivered=0x80001234, range_end=range_end, status_1=0x0400410101000096, last_status=1, read_flags=read_flags)


on_report("state-10-paused", 10, data(0x46, 5000), reading(0x40, 0),
          dict(PAUSED, target=0x1234, read_flags=0x40, status_0=0x0100410101001234, last_status=0))
on_report("state-10-past-range", 10, data(0x46, 5000), reading(0x40, 0x1000), dict(PAUSED, read_flags=0), posted=[0x05060003],
          writes=RANGE_ENDED)
on_report("state-10-held-repeats", 10, data(0x46, 5000), reading(0xC0, 0x02001000), dict(PAUSED, read_flags=0xC0))
on_report("state-10-not-held-repeats", 10, data(0x46, 5000), reading(0x40, 0x02001000), dict(PAUSED, read_flags=0),
          posted=[0x05060003])
on_report("state-10-not-reading", 10, data(0x46, 5000), reading(0, 0x1000), PAUSED, writes=RANGE_ENDED)


on_report("state-11-target-reached", 11, data(0x46, 5000), dict(frame=4999, target=5000), PAUSED)
on_report("state-11-before-target", 11, data(0x46, 5000), dict(frame=4990, target=6000), dict(state=11, host=1))
on_report("state-11-jump", 11, data(0x46, 5200), dict(frame=5000, target=6000), dict(AGAIN, read_flags=0x14), seek(5030, 1))
on_report("state-11-frame-counted-on", 11, no_position(0x40), dict(frame=5000, target=5001), dict(PAUSED, frame=5001))
on_report("state-11-frame-unknown", 11, no_position(0x40), dict(frame=0, target=5001), dict(state=11, frame=0))
on_report("state-11-scan-starts", 11, data(0x46, 5000), dict(frame=4999, target=5000, command_flags=0x84), dict(state=7, host=5),
          drive_command(0x0A, 1))
for name, report, before, index, now in (
        ("state-11-track-reached", track_2(0x46, 10000), 9999, 1, PAUSED),
        ("state-11-earlier-track", data(0x46, 9998), 9990, 1, dict(state=11)),
        ("state-11-later-track", qpos(0x46, 0x41, 3, 1, 20000, 20000), 19990, 1, PAUSED),
        ("state-11-earlier-index", track_2(0x46, 10000), 9999, 2, dict(state=11))):
    on_report(name, 11, report, dict(frame=before, target=0x01000201, track=2, index=index), now)
on_report("state-11-track-without-position", 11, no_position(0x40), dict(frame=10000, target=0x01000201, track=2, index=1),
          dict(state=11, frame=10001))
on_report("state-12-read-reaches-target", 12, data(0x36, 0x1000),
          dict(frame=0xFFF, target=0x1000, reached=0x1000, delivered=0x80001000, read_flags=0x40),
          dict(state=6, host=3, status_1=0x0380410101001000, last_status=1))
on_report("state-12-read-without-sector", 12, data(0x36, 0x1000), dict(frame=0xFFF, target=0x1000, reports=10, read_flags=0x40),
          dict(state=12, reports=11))
on_report("state-12-read-gives-up", 12, data(0x36, 0x1000), dict(frame=0xFFF, target=0x1000, reports=149, read_flags=0x40),
          dict(PAUSED, read_flags=0x18), PAUSE, [0x05060003])
on_report("state-12-read-gives-up-during-disc-check", 12, data(0x36, 0x1000),
          dict(frame=0xFFF, target=0x1000, reports=149, disc_flags=0x40, read_flags=0x40), dict(SEEKING, disc_flags=0), seek(150),
          [0x05060003, 0x07060003])
on_report("state-12-read-before-target", 12, data(0x36, 0xFF0), dict(frame=0xFEF, target=0x1000, reached=0xFF0, read_flags=0x40),
          dict(state=12))
on_report("state-12-play-reaches-target", 12, data(0x36, 5000), dict(frame=4999, target=5000), dict(state=6, host=3))
on_report("state-12-held-read-reaches-target", 12, data(0x36, 5000),
          dict(frame=4999, target=5000, delivered=0x80001388, read_flags=0xC0), dict(state=6, host=3))
on_report("state-12-jump", 12, data(0x36, 5200), dict(frame=5000, target=6000), dict(AGAIN, read_flags=0x14), play(5030, 1))


# The play range: its start and end, the target and the position, then whether the target is inside, in
# T, and r0, 1 where it lies before the start.
def in_range(name, range_start, range_end, target, inside, r0=0, **more):
    entered(f"range-{name}", RANGE_CHECK,
            toc(**{"range_start": range_start, "range_end": range_end, "target": target, "start_frame": NONE, "track": 1,
                   "index": 1, **more}),
            check=returns(t=1) if inside else returns(t=0, r0=r0))


in_range("during-disc-check", 0x1000, 0x3000, 0, True, disc_flags=0x40)
in_range("frames-inside", 0x1000, 0x3000, 0x2000, True)
in_range("frames-before", 0x1000, 0x3000, 0x0FFF, False, 1)
in_range("frames-at-end", 0x1000, 0x3000, 0x3000, False)
in_range("frames-from-0-before", 0, 0, 149, False, 1)
in_range("frames-from-0-inside", 0, 0, 150, True)
in_range("frames-to-lead-out", 0, 0, 300000, False)
in_range("frames-end-past-lead-out", 0x1000, 0x00FFFFFF, 299999, True)
in_range("frames-track-target", 0x1000, 0x3000, 0x01000201, True)
in_range("track-start-frame-before", 0x01000101, 0x301, 0x1FFF, False, 1, start_frame=0x2000)
in_range("track-start-frame-inside", 0x01000101, 0x301, 0x2000, True, start_frame=0x2000)
in_range("track-0-before", 0x01000000, 0, 149, False, 1)
in_range("track-0-inside", 0x01000000, 0, 150, True)
in_range("data-track-before", 0x01000201, 0, 9999, False, 1, control=0x41)
in_range("data-track-inside", 0x01000201, 0, 10000, True, control=0x41, track=2)
in_range("data-track-index-2", 0x01000202, 0, 10000, False, 1, control=0x41, track=2)
in_range("data-track-from-0-index-1", 0x01000001, 0, 149, False, 1, control=0x41)
in_range("data-track-past-last", 0x01000501, 0, 19999, False, 1, control=0x41, track=3)
in_range("audio-track-inside", 0x01000201, 0, 10000, True, control=0x01, track=2)
in_range("track-unknown-target-0", 0x01000201, 0, 0, False, 1, control=0x01, track=0)
in_range("track-unknown", 0x01000201, 0, 10000, True, control=0x01, track=0)
in_range("track-unknown-start-past-last", 0x01000501, 0, 25000, False, control=0x01, track=0)
in_range("track-unknown-end-past-last", 0x01000101, 0x901, 25000, False, control=0x01, track=0)
in_range("position-in-lead-out", 0x01000101, 0, 300010, False, control=0x01, track=0xAA)
in_range("tracks-before", 0x01000201, 0x301, 0x01000101, False, 1)
in_range("tracks-after", 0x01000101, 0x201, 0x01000301, False, track=3)
in_range("tracks-inside", 0x01000101, 0x301, 0x01000201, True, track=2)
in_range("tracks-end-index-0", 0x01000101, 0x200, 0x01000201, True, track=2, index=0x50)
in_range("tracks-start-past-last", 0x01000501, 0, 0x01000201, False, 1, track=2)
in_range("tracks-end-past-last", 0x01000101, 0x901, 0x01000301, True, track=3)
in_range("tracks-from-0", 0x01000000, 0x301, 0x01000101, True)
in_range("tracks-start-below-first", 0x01000101, 0x301, 0x01000201, True, a0=0x01020000, track=2)
in_range("tracks-end-below-first", 0x01000201, 0x101, 0x01000201, True, a0=0x01020000, track=2)

for name, position, target, first in (
        ("frame-0", 0, 150, 1), ("track-0", 0x01000000, 150, 1), ("frame", 0x1234, 0x1234, 1),
        ("past-lead-out", 400000, 300000, 1), ("index-0", 0x01000200, 0x01000201, 1),
        ("index-above-99", 0x010002A0, 0x01000263, 1), ("track-0-index-5", 0x01000005, 0x01000105, 1),
        ("track-past-last", 0x01000501, 0x01000301, 1), ("track-below-first", 0x01000101, 0x01000201, 2)):
    entered(f"target-{name}", TARGET_STORE, toc(a0=0x01000000 | first << 16), dict(target=target), check=returns(r0=target),
            r0=position)
for name, value, frame in (("0", 0, 0), ("below-150", 0x80, 150), ("bit-23", 0x801000, 0x1000)):
    entered(f"start-frame-{name}", START_FRAME, dict(first=value), check=returns(r0=frame))
for name, entry_2, entry_3, track, index, r0, r4, r8 in (
        ("data-index-1", 0x41002710, 0x41004E20, 2, 1, 10000, 0, 0),
        ("data-index-0", 0x41002710, 0x41004E20, 2, 0, 10000, 0, 0),
        ("data-index-2", 0x41002710, 0x41004E20, 2, 2, 10000, 0x02004E20, 2),
        ("audio-index-0", 0x01002710, 0x41004E20, 2, 0, 10000, 0x01004E20, 2),
        ("audio-last", 0x41002710, 0x01004E20, 3, 1, 20000, 0x010493E0, 3)):
    entered(f"track-frame-{name}", TRACK_FRAME, toc(entry_2=entry_2, entry_3=entry_3), check=returns(r0=r0, r4=r4, r8=r8), r3=track,
            r4=index)
for name, entry, limit, count, after, done in (
        ("next", REPEAT_NEXT, 3, 1, 2, 0), ("next-endless", REPEAT_NEXT, 15, 14, 14, 0), ("next-done", REPEAT_NEXT, 2, 2, 2, 1),
        ("check", REPEAT_CHECK, 3, 1, 1, 0), ("check-done", REPEAT_CHECK, 1, 1, 1, 1)):
    entered(f"repeat-{name}", entry, dict(range_end=limit << 24, repeats=count), dict(repeats=after, read_flags=done),
            check=returns(t=done))
for name, before, frame, jumped in (("back", 100, 99, 1), ("75-ahead", 100, 175, 0), ("76-ahead", 100, 176, 1)):
    entered(f"position-{name}", POSITION_JUMP, {}, check=returns(t=jumped), r9=before, r0=frame)
entered("msf-to-frames", MSF_FRAMES, {}, check=returns(r0=269999), report=[0] * 8 + [0x59, 0x59, 0x74], r3=0x0F0002D8)
entered("bcd-byte", BCD_BYTE, {}, check=returns(r0=99), report=[0] * 8 + [0x99, 0, 0], r3=0x0F0002D8)

# The frame of a report, and the position it gives: control/ADR, track, index, CD flag, the frames from
# the track's start and the target.
IN_LEAD_IN = [0x46, 0x41, 0, 0x01, 0x10, 0, 0, 0, 0x01, 0, 0]
for name, report, disc_flags, frame, read_flags in (
        ("adr-2", qpos(0x46, 0x42, 1, 1, 5000, 150), 0, 0x1234, 0),
        ("track-1", data(0x46, 5000), 0, 5000, 0x10),
        ("lead-in", IN_LEAD_IN, 0, 0, 0x10),
        ("lead-in-of-next-session", IN_LEAD_IN, 0x80, 45000, 0x10),
        ("lead-in-of-next-session-from-90-minutes", IN_LEAD_IN[:4] + [0x90] + IN_LEAD_IN[5:], 0x80, 0, 0x10)):
    entered(f"report-frame-{name}", REPORT_FRAME, dict(disc_flags=disc_flags, frame=0x1234),
            dict(frame=frame, read_flags=read_flags), report=report)
for name, report, read_flags, disc_flags, frame, control, track, index, cd_flag, in_track, target in (
        ("track-2", track_2(0x46, 10005), 0, 0, 10005, 0x41, 2, 1, 0, 5, 10005),
        ("lead-out", [0x46, 0x41, 0xAA, 0x01, 0, 0, 0x05, 0, 0x66, 0x40, 0x05], 0, 0, 300005, 0x41, 0xAA, 1, 0, 5, 300005),
        ("lead-in", [0x46, 0x41, 0, 0xA0, 0, 0, 0x05, 0, 0x01, 0, 0], 0, 0, 0, 0x41, 0, 0xA0, 0, 0, 0),
        ("index-9a", [0x46, 0x41, 0x01, 0x9A, 0, 0, 0x05, 0, 0, 0x02, 0x05], 0, 0, 155, 0x41, 1, 0x9A, 0, 5, 155),
        ("disc-check-past-lead-out", track_2(0x46, 10005), 0, 0x40, 300000, 0x29, 2, 1, 0, 5, 300000),
        ("reading", track_2(0x46, 10005), 0x40, 0, 10005, 0x41, 2, 1, 0x80, 5, 0x1234)):
    entered(f"status-from-report-{name}", STATUS_FROM_REPORT,
            toc(read_flags=read_flags, disc_flags=disc_flags, host=1, frame=frame, delivered=0x80001234),
            dict(control=control, track=track, index=index, cd_flag=cd_flag, in_track=in_track, target=target), report=report)
entered("status-from-report-without-position", STATUS_FROM_REPORT,
        dict(host=1, control=0x41, track=2, index=1, target=10005, in_track=5),
        dict(status_1=0x0100410201002715, last_status=1), report=no_position(0x40))
ADR_2 = [0x46, 0x42, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x11]
for name, host, read_flags, frame, in_track, target in (("playing", 3, 0, 101, 8, 101), ("paused", 1, 0, 100, 7, 100),
                                                        ("reading", 3, 0x40, 100, 7, 0x1234)):
    entered(f"status-from-report-adr-2-{name}", STATUS_FROM_REPORT,
            dict(host=host, read_flags=read_flags, frame=100, target=100, in_track=7, last_q=0, delivered=0x80001234),
            dict(last_q=1, frame=frame, in_track=in_track, target=target), report=ADR_2,
            check=lambda b: require(b.bd.peek(0x09000226, 10) == bytes(ADR_2[1:]), "the Q record"))
entered("status-from-report-adr-2-first-record", STATUS_FROM_REPORT, dict(last_q=1), dict(last_q=0), report=ADR_2,
        check=lambda b: require(b.bd.peek(0x0900021A, 10) == bytes(ADR_2[1:]), "the Q record"))
entered("status-from-sector", STATUS_DELIVERED, dict(status_1=0x0441410102000096, last_status=1, delivered=0x80001234, host=1),
        dict(status_0=0x0141410102001234, last_status=0, target=0x1234))
entered("status-from-sector-other-buffer", STATUS_DELIVERED,
        dict(status_0=0x0441410102000096, last_status=0, delivered=0x80001234, host=1),
        dict(status_1=0x0141410102001234, last_status=1, target=0x1234))


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), messages=hex_messages(b))


def run(context):
    return run_test(context, "drive", CASES, DriveBench, figures)
