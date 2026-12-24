"""The commands that work the drive, 01 to 04, 10 to 12 and 20, on CDB104 and CDB105, on a bench at the
sector data layer.

- The drive is started through the link from the fed drive: the TOC from lead-in reports, a seek to
  frame 150, a pause. Each command is then followed through task 6: the drive command it stages, the
  frame that sends it and the reports that bring the drive state and the host status on.
- 10 plays frames, tracks, the whole disc and the current range again, 11 seeks, pauses and stops, 12
  scans, 04 sets the drive's settings and restarts the tasks, 01 and 03 answer from memory, and 02
  and 20 open a transfer, started and ended without its words.
- The same commands before the drive reports, while the TOC is read and with the busy flag set, and
  the forms they reject.
- 61, 63, 64 and 73 through the gate that holds data commands back while a transfer is open.
- Two runs end before their command does: 20 type 1 at the subcode transfer it starts and 73 at its
  handler.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses, the messages posted and DMA channel 1's registers, and the area's
  instructions the cases reach.
"""
from .bench import (CHCR1, HIRQ, SAR1, TCR1, Bench, drive_command, hex_messages, hex_words, qpos, require,
                    run_test)
from .checks import TASK_ENTRIES
from .state import poke32
from .transfer import LEAD_IN, PAUSED
from .transfer import STOPS as TRANSFER_STOPS

# Where 20 type 1 starts the transfer of the subcode's packs.
SUBCODE_RW = 0x6354
STOPS = TRANSFER_STOPS | {SUBCODE_RW}
# The CD block version 01 answers: 0 in CDB104's ROM, 1 in CDB105's.
VERSION = 0x9290
# IPRA..IPRD, and what a restart leaves in ITU: TIOR4, the TIER of channels 0 to 2 and TIER4.
IPR, TIOR4, TIER0_2, TIER4 = 0x05FFFF84, 0x05FFFF33, (0x05FFFF06, 0x05FFFF10, 0x05FFFF1A), 0x05FFFF34


class PlaybackBench(Bench):
    """A bench that keeps the task entries a restart runs through, in order."""

    def __init__(self, board):
        super().__init__(board, "sectordata", STOPS)
        self.idle_ram = self.bd.peek(0x0F000000, 0x1000)
        self.entries = []

    def events(self):
        events = super().events()
        for pc in TASK_ENTRIES:
            events[pc] = lambda b: self.entries.append(b.peek8(b.peek32(0x0F0001D4)))
        return events

    def last_status(self):
        """The status buffer written last."""
        bd = self.bd
        p = 0x0F000274 if bd.peek8(0x0F00027C) & 1 else 0x0F00026C
        return bd.peek32(p), bd.peek32(p + 4)

    def to_task5(self):
        return [m for m in self.messages if m >> 24 == 5]


def audio(status, fad):
    """A report from the disc's audio tracks 1 and 2, index 1."""
    return qpos(status, 0x01, 1, 1, fad, 150) if fad < 20000 else qpos(status, 0x01, 2, 1, fad, 20000)


def sends(b, command, why):
    b.sends(command, PAUSED, why)


def check_toc(b):
    bd = b.bd
    require(bd.peek32(0x09000068) == 0x01000096 and bd.peek32(0x0900006C) == 0x01004E20
            and bd.peek32(0x09000070) == 0x41009C40 and bd.peek32(0x090001FC) == 0x4100EA60
            and bd.peek32(0x09000064) == 0x0100EA60, "the disc's three tracks, lead-out and session in the TOC")


def startup(b):
    b.start_drive(PAUSED, LEAD_IN)
    check_toc(b)
    require(b.bd.peek32(0x0F000220) == 0x06060000, "standby timer started")


def state(b):
    """The drive state and the host status."""
    return b.bd.peek8(0x0F0002A5), b.bd.peek8(0x0F00028A)


def restarted(b, why):
    """04's restart ran every task but 6 and 14 from its entry, each back at its wait as at idle."""
    bd = b.bd
    require(b.entries == [1, 2, 4, 12, 13, 7, 9, 8], f"{why}: tasks entered in the chain's order")
    before = b.idle_ram

    def same(address, size):
        return bd.peek(address, size) == before[address - 0x0F000000:address - 0x0F000000 + size]
    for ident in (1, 2, 4, 12, 13, 7, 9, 8, 5):
        r = b.record(ident)
        require(same(r, 32), f"{why}: record of task {ident}")
        require(same(bd.peek32(r + 8), 8), f"{why}: wait of task {ident}")
    require(all(bd.peek16(b.record(ident) + 2) == 0 for ident in (3, 11)), f"{why}: the locks of records 3 and 11 free")
    require(b.visited(0x0D94) and b.visited(0x1C46) and b.visited(0x2D3C), f"{why}: the restart ran and task 6 resumed")
    # What the SH-1 wrote: the reserved bits of TIOR and TIER read as 1.
    require(b.last_written(TIOR4) == 0 and all(b.last_written(a) == 0 for a in TIER0_2),
            f"{why}: the interrupts of ITU channels 0 to 2 disabled, TIOR4 0")
    require(bd.peek8(0x0F00025B) == 0, f"{why}: no transfer open")


def play_frames(b):
    """10 plays frames 1000 to 1299 of audio track 1 after startup: command 06, the drive reads (status
    34) and the target is reached (drive state 6, host status 3)."""
    bd = b.bd
    startup(b)
    first, second = b.last_status()
    w = b.host(0x1080, 1000, 0x0080, 300)
    require(w == [first >> 16 & 0xFF, first & 0xFFFF, second >> 16, second & 0xFFFF], "last status with status byte 0")
    b.posted([0x06810004], "play frames")
    require(bd.peek32(0x0F000298) == 1000 and bd.peek32(0x0F00029C) == 1300 and bd.peek32(0x0F000284) == 1300
            and bd.peek32(0x0F0002A0) == 1000, "range 1000 to 1300, target 1000")
    require(state(b) == (4, 4), "drive state 4, host status 4")
    sends(b, drive_command(0x06, 0, 0x03, 0xE8), "read from 1000")
    b.frame(audio(0x34, 1000))
    require(bd.peek8(0x0F0002A5) == 12 and bd.peek32(0x0F000294) == 1000, "drive state 12")
    b.frame(audio(0x34, 1075))
    require(state(b) == (6, 3), "target reached: drive state 6, host status 3")


# From the idle state, before the drive has reported.

def hardware_info(b):
    bd = b.bd
    info, s, version = bd.peek32(0x0F0002FC), b.status_byte(), bd.peek16(VERSION)
    w = b.host(0x0100)
    require(w == [s << 8, bd.peek8(0x0F00027D) << 8 | version, info >> 16, info & 0xFFFF], "hardware information")
    b.posted([], "no message")


def waits_for_drive(cr1):
    """02 and 03 before the drive reports a host status answer with the wait bit."""
    def body(b):
        s = b.status_byte()
        require(b.host(cr1)[0] >> 8 == s | 0x80 and b.bd.peek8(0x0F00025B) == 0, "wait status")
        b.posted([], "no message")
    return body


def play_dropped(b):
    bd = b.bd
    w = b.host(0x1080, 1000, 0x0080, 300)
    require(w[0] >> 8 == 0 and bd.peek8(0x0F0002A6) & 8, "status 0, bit 3 of 0x0f0002a6 set before the response")
    require(bd.peek32(0x0F000264) == 0x008003E8 and bd.peek32(0x0F000268) == 0x0080012C and bd.peek8(0x0F00025D) == 0,
            "positions and play mode stored")
    require(b.staged() == bytes(12) and bd.peek8(0x0F0002A5) == 0, "nothing staged in drive state 0")
    b.posted([0x06810004], "play request posted")


def keep_settings(b):
    bd = b.bd
    bd.poke(0x0F00025C, b"\x5a")
    bd.poke(0x0F000260, b"\x11\x11\x22\x33")
    b.host(0x0481, 0xFFFF, 0x0000, 0xFFFF)
    require(bd.peek8(0x0F00025C) == 0x5A and bd.peek32(0x0F000260) == 0x11112233, "settings kept")
    b.posted([0x06810008], "pause request")


def reject(*words):
    def body(b):
        require(b.host(*words)[0] >> 8 == 0xFF and b.bd.peek8(0x0F00025B) == 0, "rejected")
        b.posted([], "no message")
    return body


def busy_rejects(b):
    b.bd.poke(0x0F0007B0, b"\x01")
    require(b.host(0x1080, 1000, 0x0080, 300) == [0xFFFF] * 4, "rejected with the busy flag set")
    b.posted([], "no message")


def restart_at_idle(b):
    bd = b.bd
    ipr = bd.peek(IPR, 8)
    require(b.host(0x0401, 0x0000, 0x0000, 0x1234)[0] >> 8 == 0, "status 0")
    require(bd.peek32(0x0F000260) == 0 and bd.peek8(0x0F00025C) == 0,
            "the restart clears the settings at 0x0f000260, the CR4 bytes 04 stored included")
    b.posted([0x06810000], "reset request")
    restarted(b, "restart")
    require(bd.peek(IPR, 8) == ipr, "IPRA to IPRD restored")
    require(b.last_written(TIER4) == 4 and bd.peek32(0x0F000220) == 0, "ITU4's overflow alone enabled, no timers")
    require(b.written(HIRQ)[-1:] == [0x0BC1], "0x0bc1 to 0x0a00001e")
    require(not bd.peek8(0x0F0002A6) & 8 and b.staged() == bytes(12), "no drive command in host status 0")


# 10.

def play_audio(b):
    bd = b.bd
    play_frames(b)
    # The host reads the periodic status, so the next report writes another.
    bd.host_response()
    b.frame(audio(0x34, 1150))
    require([b.last_written(0x0A000010 + 2 * i) for i in range(4)] == [0x2300, 0x0101, 0x0100, 1150],
            "periodic status: play, track 1 index 1, frame 1150")
    b.frame(audio(0x34, 1225))
    require(bd.peek8(0x0F0002A5) == 6, "still inside the range")
    b.clear_device()
    b.frame(audio(0x34, 1300))
    require(state(b) == (5, 1) and bd.peek32(0x0F000220) == 0x06060000, "range ended: pause")
    require(0x0010 in b.written(HIRQ), "0x0010 to 0x0a00001e at the end of play")
    sends(b, drive_command(0x08), "pause")
    b.frame(audio(0x46, 1300))
    require(state(b) == (5, 1), "paused")
    b.posted([], "no other messages, none to task 5 for audio")


def play_current_range(b):
    bd = b.bd
    play_frames(b)
    for f in (1150, 1225, 1300):
        b.frame(audio(0x34, f))
    sends(b, drive_command(0x08), "pause")
    b.host(0x10FF, 0xFFFF, 0x00FF, 0xFFFF)
    b.posted([0x06810005], "play the current range")
    require(bd.peek32(0x0F000298) == 1000 and bd.peek32(0x0F0002A0) == 1000, "range kept, target at its start")
    sends(b, drive_command(0x06, 0, 0x03, 0xE8), "read from 1000 again")
    require(state(b) == (4, 4), "reading")


def play_tracks(b):
    bd = b.bd
    startup(b)
    b.host(0x1000, 0x0201, 0x0000, 0x0202)
    b.posted([0x06810003], "play tracks")
    require(bd.peek32(0x0F000264) == 0x0201 and bd.peek32(0x0F000268) == 0x0202 and bd.peek32(0x0F000298) == 0x01000201,
            "track positions")
    sends(b, bytes([0x06, 0, 0x4E, 0x20, 0x01, 0, 0x9C, 0x40, 0x02, 0, 1, 1]), "read track 2 index 1 up to track 3")
    b.frame(qpos(0x34, 0x01, 2, 1, 20000, 20000))
    require(bd.peek8(0x0F0002A5) == 12, "drive state 12")
    b.frame(qpos(0x34, 0x01, 2, 1, 20075, 20000))
    require(state(b) == (6, 3), "track and index reached: playing")
    b.frame(qpos(0x34, 0x01, 2, 2, 20150, 20000))
    require(bd.peek8(0x0F0002A5) == 6, "index 2 inside the range")
    b.frame(qpos(0x34, 0x01, 2, 3, 20225, 20000))
    require(state(b) == (5, 1) and b.staged()[0] == 0x08, "index 3 ends the range")


def play_data_track(b):
    bd = b.bd
    startup(b)
    b.host(0x1080, 40000, 0x0080, 150)
    b.posted([0x06810004], "play frames")
    sends(b, drive_command(0x06, 0, 0x9C, 0x3F, speed=2), "read from 39999, as data")
    b.frame(qpos(0x36, 0x41, 3, 1, 40000, 40000))
    require(bd.peek8(0x0F0002A5) == 12 and bd.peek8(0x0F0002A7) & 0x40 and bd.peek32(0x0F0002AC) == 0x80000000 | 40000
            and bd.peek32(0x0F0002B8) == 40000, "drive state 12, sectors from 40000 on asked of task 5")
    require(bd.peek16(0x0A00000A) == 0x10, "sector pulse enabled")
    r = b.record(5)
    require(b.to_task5() == [0x05060000] and bd.peek32(0x0F0000A4) == 0 and bd.peek8(r + 7) == 0
            and bd.peek8(r + 1) == 1, "task 5 takes 05060000 and waits again")


def play_kept_during_toc(b):
    bd = b.bd
    b.frame(PAUSED)
    b.frame(PAUSED)
    require(bd.peek8(0x0F0002A5) == 21, "reading the TOC")
    b.host(0x1080, 1000, 0x0080, 300)
    require(bd.peek32(0x0F000280) == 0x06810004 and not bd.peek8(0x0F0002A6) & 8, "request kept")
    for report in LEAD_IN:
        b.frame(report)
    check_toc(b)
    b.frame(PAUSED)
    b.frame(PAUSED)
    require(bd.peek32(0x0F000280) == 0 and bd.peek8(0x0F0002A5) == 4 and b.staged()[0] == 0x06,
            "kept request taken: read staged")
    b.posted([0x06810004, 0x07060001], "request, then task 7 told")


def play_whole_disc(b):
    bd = b.bd
    startup(b)
    b.host(0x1000)
    b.posted([0x06810004], "play frames")
    require(bd.peek32(0x0F000298) == 0 and bd.peek32(0x0F00029C) == 0 and bd.peek32(0x0F000284) == 60000
            and bd.peek32(0x0F0002A0) == 150, "range 0 to 0, end at the lead-out, target 150")
    sends(b, drive_command(0x06, 0, 0, 0x96), "read from 150")


def play_kept_frame_ends(b):
    """A start or an end of ffffff keeps the current range's."""
    bd = b.bd
    startup(b)
    b.host(0x1080, 1000, 0x0080, 300)
    b.host(0x10FF, 0xFFFF, 0x0080, 200)
    require(bd.peek32(0x0F000264) == 0x008003E8 and bd.peek32(0x0F000268) == 0x008000C8, "start from the range")
    require(bd.peek32(0x0F000298) == 1000 and bd.peek32(0x0F00029C) == 1200, "range 1000 to 1200")
    b.host(0x1080, 1100, 0x00FF, 0xFFFF)
    require(bd.peek32(0x0F000264) == 0x0080044C and bd.peek32(0x0F000268) == 0x00FFFFFF, "end kept")
    require(bd.peek32(0x0F000298) == 1100 and bd.peek32(0x0F00029C) == 1200, "range 1100 to 1200")
    b.posted([0x06810004] * 3, "three frame plays")
    require(b.staged() == drive_command(0x06, 0, 0x04, 0x4C), "read from 1100")


def play_kept_track_ends(b):
    bd = b.bd
    startup(b)
    b.host(0x1000, 0x0201, 0x0000, 0x0202)
    b.host(0x10FF, 0xFFFF, 0x0000, 0x0203)
    require(bd.peek32(0x0F000264) == 0x0201 and bd.peek32(0x0F000268) == 0x0203, "start from the range")
    b.host(0x1000, 0x0101, 0x00FF, 0xFFFF)
    require(bd.peek32(0x0F000264) == 0x0101 and bd.peek32(0x0F000268) == 0x0203, "end from the range")
    require(bd.peek32(0x0F000298) == 0x01000101 and bd.peek32(0x0F00029C) == 0x0203,
            "range track 1 index 1 to track 2 index 3")
    b.posted([0x06810003] * 3, "three track plays")


# 11 and 12.

def seek_frame(b):
    bd = b.bd
    startup(b)
    b.host(0x1180, 0x7530)
    b.posted([0x06810007], "seek to a frame")
    require(bd.peek32(0x0F000264) == 30000 and bd.peek32(0x0F0002A0) == 30000, "target")
    sends(b, drive_command(0x09, 0, 0x75, 0x30), "seek to 30000")
    b.frame(audio(0x46, 30000))
    require(bd.peek8(0x0F0002A5) == 11, "settled, drive state 11")
    b.frame(audio(0x46, 30000))
    require(state(b) == (5, 1) and b.last_status()[1] == 0x01007530, "paused at 30000")


def seek_track(b):
    bd = b.bd
    startup(b)
    b.host(0x1100, 0x0301)
    b.posted([0x06810006], "seek to a track")
    require(bd.peek32(0x0F0002A0) == 0x01000301, "the target a track and an index")
    sends(b, drive_command(0x09, 0, 0x9C, 0x40, speed=2), "seek to 40000")
    b.frame(qpos(0x46, 0x41, 3, 1, 40000, 40000))
    require(bd.peek8(0x0F0002A5) == 11, "settled")
    b.frame(qpos(0x46, 0x41, 3, 1, 40000, 40000))
    require(state(b) == (5, 1), "paused at track 3")


def pause_while_playing(b):
    play_frames(b)
    b.host(0x11FF, 0xFFFF)
    b.posted([0x06810008], "pause")
    require(state(b) == (5, 1), "paused")
    sends(b, drive_command(0x08), "pause")


def stop(b):
    startup(b)
    b.host(0x1100)
    b.posted([0x06810009], "stop")
    require(state(b) == (9, 2) and b.bd.peek32(0x0F0002A0) == 0, "stopped, host status 2")
    sends(b, drive_command(0x04, speed=0), "stop, byte 10 staged as 0")
    b.frame(audio(0x12, 150))
    require(state(b) == (9, 2), "reports ignored in drive state 9")


def scan_forward(b):
    bd = b.bd
    play_frames(b)
    b.host(0x1200)
    b.posted([0x0681000A], "scan forward")
    require(state(b) == (7, 5), "scanning")
    sends(b, drive_command(0x0A), "scan")
    b.frame(audio(0x54, 1200))
    require(bd.peek8(0x0F0002A5) == 7 and bd.peek32(0x0F000294) == 1200, "scan position")
    b.frame(audio(0x46, 1210))
    require(state(b) == (5, 1), "scan ended: paused")


def scan_backward(b):
    play_frames(b)
    b.host(0x1201)
    b.posted([0x0681000B], "scan backward")
    require(b.staged()[0] == 0x0B and b.bd.peek8(0x0F0002A6) & 0x10, "command 0b")


# 04 with the drive started.

def settings_while_playing(b):
    bd = b.bd
    play_frames(b)
    b.host(0x0400, 0x0030, 0x0000, 0x1234)
    b.posted([0x06810008], "pause")
    require(bd.peek32(0x0F000260) == 0x00301234 and bd.peek8(0x0F00025C) == 0, "settings stored")
    require(bd.peek8(0x0F0002A5) == 5 and b.staged()[0] == 0x08, "pause staged")


def restart_after_startup(b):
    bd = b.bd
    startup(b)
    b.host(0x0401)
    b.posted([0x06810000], "reset request")
    restarted(b, "restart after startup")
    require(state(b) == (5, 1) and b.staged()[0] == 0x08, "pause staged")
    require(bd.peek32(0x0F000220) == 0x06060000 and bd.peek32(0x0F000228) == 0, "standby timer started again")


# 02, 03 and 20.

def transfer_armed(b, source, count):
    """DMA channel 1 armed to send count words, task 6 the transfer's owner with its lock."""
    require(b.channel(source, 0x0A000000, count, 0x125D) and b.bd.peek8(0x0F000256) == 6 and b.lock_owner(3) == 6,
            f"channel 1 armed for {count} words, task 6 the owner and the lock's holder")


def transfer_over(b):
    require(b.lock_owner(3) == 0 and b.bd.peek16(CHCR1) == 0x1258 and b.bd.peek8(0x0F000256) == 0
            and b.bd.peek8(0x0F00025B) == 0, "lock free, channel off, no owner, no transfer open")


def toc_transfer_gate(b):
    startup(b)
    s = b.status_byte()
    require(b.host(0x0200) == [(s | 0x40) << 8, 0x00CC, 0, 0] and b.bd.peek8(0x0F00025B) == 1,
            "the TOC's size, transfer request, transfer open")
    b.posted([0x0681000D], "TOC request")
    transfer_armed(b, 0x09000068, 0xCC)
    require(b.host(0x0200)[0] >> 8 == s | 0x80, "02 waits")
    require(b.host(0x2000)[0] >> 8 == s | 0x80, "20 waits")
    b.posted([], "nothing posted")
    require(b.host(0x0600) == [b.status_byte() << 8, 0, 0, 0], "06 answers 0 words")
    b.posted([0x06030001], "end of transfer to task 6")
    transfer_over(b)


def toc_lock_freed_by_restart(b):
    startup(b)
    b.host(0x0200)
    b.host(0x0401)
    transfer_over(b)
    b.host(0x0200)
    b.posted([0x0681000D, 0x06810000, 0x0681000D], "requests")
    transfer_armed(b, 0x09000068, 0xCC)


def subcode_q_transfer(b):
    startup(b)
    s = b.status_byte()
    q = 0x09000226 if b.bd.peek8(0x0F000288) else 0x0900021A
    require(b.host(0x2000) == [(s | 0x40) << 8, 5, 0, 0] and b.bd.peek8(0x0F00025B) == 1, "5 words, transfer request")
    b.posted([0x0681000C], "Q request")
    transfer_armed(b, q, 5)


def subcode_rw(b):
    startup(b)
    b.send(0x2001, 0, 0, 0)
    require(b.exit == SUBCODE_RW, "type 1 at the transfer of the packs")


def session_info(b):
    startup(b)
    s = b.status_byte()
    require(b.host(0x0300) == [s << 8, 0, 0x0100, 0xEA60], "session 0: one session, the lead-out")
    require(b.host(0x0301) == [s << 8, 0, 0x0100, 0x0000], "session 1")
    require(b.host(0x0302) == [s << 8, 0, 0xFFFF, 0xFFFF], "session 2")
    b.posted([], "no message")


def session_info_missing_track(b):
    startup(b)
    poke32(b.bd, 0x09000068, 0xFFFFFFFF)
    poke32(b.bd, 0x09000214, 0x00001234)
    s = b.status_byte()
    require(b.host(0x0301) == [s << 8, 0, 0x0100, 0x1234], "first track over 0x09000214")


# 61, 63, 64 and 73 through their entries in groups 6 and 7. With a transfer open they answer with the
# wait status and post nothing. With none the gate calls the handler: 61 and 63 find partition 0 empty
# and wait, 64 opens a put for task 12. Each: the command, its entry and its handler.
GATED = [(0x61, 0x22E2, 0x689C), (0x63, 0x22E8, 0x689C), (0x64, 0x22EE, 0x68D0), (0x73, 0x22F4, 0x95B8)]


def gate_closed(command, entry, handler):
    def body(b):
        startup(b)
        b.host(0x0200)
        b.posted([0x0681000D], "TOC request")
        require(b.bd.peek8(0x0F00025B) == 1, "02 opened a transfer")
        s = b.status_byte()
        w = b.host(command << 8, 0, 0, 1)
        require(b.visited(entry) and not b.visited(handler), "handler not called")
        require(w[0] >> 8 == s | 0x80 and b.bd.peek8(0x0F00025B) == 1, "wait status")
        b.posted([], "nothing posted")
    return body


def gate_open(command, entry, handler):
    def body(b):
        bd = b.bd
        s = b.status_byte()
        if command == 0x73:
            b.send(command << 8, 0, 0, 1, {handler})
            require(b.exit == handler and b.visited(entry), "handler called through the gate")
            return
        w = b.host(command << 8, 0, 0, 1)
        require(b.visited(entry) and b.visited(handler), "handler called")
        if command == 0x64:
            require(w[0] >> 8 == s | 0x40 and bd.peek8(0x0F00025B) == 1 and bd.peek8(0x0F000256) == 0x0C,
                    "put opened for task 12")
            b.posted([0x0C810064], "put to task 12")
        else:
            require(w[0] >> 8 == s | 0x80 and bd.peek8(0x0F00025B) == 0, "wait status")
            b.posted([], "nothing posted")
    return body


CHANGED = "reset, the idle state changed"
CASES = [
    ("reset-01-hardware-info", "reset", hardware_info),
    ("reset-02-waits-for-drive", "reset", waits_for_drive(0x0200)),
    ("reset-03-waits-for-drive", "reset", waits_for_drive(0x0301)),
    ("reset-10-dropped-in-state-0", "reset", play_dropped),
    ("reset-04-keep-settings", CHANGED, keep_settings),
    ("reject-10-mixed-kinds", "reset", reject(0x1080, 1000, 0x0000, 0x0201)),
    ("reject-12-direction-2", "reset", reject(0x1202)),
    ("reject-13", "reset", reject(0x1300)),
    ("reject-21", "reset", reject(0x2100)),
    ("reject-20-type-2", "reset", reject(0x2002)),
    ("busy-rejects-10", CHANGED, busy_rejects),
    ("reset-04-restart-at-reset-idle", "reset", restart_at_idle),
    ("play-frames-audio", "reset", play_audio),
    ("play-resume-current-range", "reset", play_current_range),
    ("play-tracks-audio", "reset", play_tracks),
    ("play-data-track-read", "reset", play_data_track),
    ("play-kept-during-toc", "reset", play_kept_during_toc),
    ("seek-frame", "reset", seek_frame),
    ("seek-track", "reset", seek_track),
    ("seek-pause-while-playing", "reset", pause_while_playing),
    ("seek-stop", "reset", stop),
    ("scan-forward-while-playing", "reset", scan_forward),
    ("scan-backward-while-playing", "reset", scan_backward),
    ("init-settings-while-playing", "reset", settings_while_playing),
    ("init-reset-after-startup", "reset", restart_after_startup),
    ("toc-transfer-gate", "reset", toc_transfer_gate),
    ("toc-lock-freed-by-reset", "reset", toc_lock_freed_by_restart),
    ("subcode-q-transfer", "reset", subcode_q_transfer),
    ("subcode-rw-stops", "reset", subcode_rw),
    ("session-info", "reset", session_info),
    ("session-info-missing-track", "reset, the TOC changed on the way", session_info_missing_track),
    ("play-whole-disc", "reset", play_whole_disc),
    ("play-range-substitution-frames", "reset", play_kept_frame_ends),
    ("play-range-substitution-tracks", "reset", play_kept_track_ends),
]
for gated in GATED:
    CASES += [(f"data-{gated[0]:02x}-gate-closed", "reset", gate_closed(*gated)),
              (f"data-{gated[0]:02x}-gate-open", "reset", gate_open(*gated))]


def figures(b):
    channel = f"{b.bd.peek32(SAR1):08x} {b.bd.peek16(TCR1):04x} {b.bd.peek16(CHCR1):04x}"
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses],
                messages=hex_messages(b), channel1=channel)


def run(context):
    return run_test(context, "playback", CASES, PlaybackBench, figures)
