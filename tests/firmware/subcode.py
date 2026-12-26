"""The R-W subcode on CDB104 and CDB105, on a bench at its layer: the interrupt that collects it, task
2's decoding and 20 type 1, which sends the packs to the host.

- 04 turns the subcode on, and 10 plays the disc's audio track. Each frame is then IRQ7 with the
  decoder's flags, the symbol word and the timer's count. The two bits above the symbol are set.
- The stream is packs with both parities, swapped and interleaved as on a disc, with symbol errors,
  frames without an interrupt, late ones and block starts out of place (subcode_model.py).
- After each frame the handler's record, task 2's state, the ring of 32 packs and the results of each
  decoded pack equal the model's. The model leaves out a pack with a symbol of more than six bits, which
  frames during a decoding lead to: there the case takes the firmware's result and requires a failure.
- Frames that come while task 2 decodes: it is stopped before a pack's P parity, and they arrive there.
- Task 2 entered at its wake with a message.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses, the packs decoded and the ring's SHA-1, and the area's instructions the cases
  reach.
"""
import hashlib
from dataclasses import replace

from .bench import DECODER_ENABLES, IDLE, IRQ7, hex_words, qpos, require, run_test
from .read import ReadBench, subcode_play
from .rw import PACK, mul, p_parity
from .state import CURRENT
from .subcode_model import (BLOCK, FAILED, FRAME, INTERVAL, PACKS, START, Decoded, Model, Source, added, beyond,
                            decode_q, errors_at, failing, failures, index, looks_like, lose, p_syndromes, pack, power,
                            slot_of)

RING = 0x09074E10
# Task 2 where it waits for a message and wakes with one, before a pack's P parity and with both of its
# results stored.
TASK2_WAIT, TASK2_WAKE, BEFORE_P, DECODED = 0x5E72, 0x5E74, 0x5F40, 0x5F52
# A completed pack's message to task 2, and the longword that holds it until the deferred post.
PACK_DONE, DEFERRED = 0x02800010, 0x0F000240
# The timer's count before the first frame.
FIRST = 0x1000


class SubcodeBench(ReadBench):
    """A bench that keeps the packs task 2 decodes, with the model of its subcode."""

    def __init__(self, board):
        super().__init__(board, "subcode")
        self.decoded = []
        self.model = None
        self.time = FIRST

    def events(self):
        events = super().events()
        events[DECODED] = lambda b: self.decoded.append(Decoded(b.peek8(0x0F0006EC), *b.peek(0x0F0006F0, 2)))
        return events

    def posted(self, messages, why):
        """The messages posted since the last look, the packs' left out."""
        self.posts[:] = [p for p in self.posts if p[1] != PACK_DONE]
        super().posted(messages, why)

    def subcode(self, flags, symbol, at=IDLE):
        """A frame at the bench's time: IRQ7 returns to the interrupted context, idle or the stop at."""
        bd = self.bd
        before, start = bd.cpu(), bd.log_count()
        bd.decoder_subcode(0xC0 | symbol)
        bd.timer_counter(4, self.time)
        bd.decoder_flags(flags)
        require(flags & bd.peek16(DECODER_ENABLES), "subcode frame enabled")
        self.run({at})
        require(IRQ7 in self.interrupts(start) and self.exit == at, f"0x{at:04x} after the subcode frame")
        self.returned(before, "IRQ7")

    def takes(self, f, at=IDLE):
        """A frame of the stream for the firmware and the model. Returns whether it completed a pack."""
        self.time = (self.time + f.gap) & 0xFFFF
        self.subcode(f.flags, f.symbol, at)
        completed = self.model.takes(bool(f.flags & START), f.symbol, self.time)
        require(self.bd.peek32(DEFERRED) == PACK_DONE * completed, "a completed pack's message alone")
        return completed

    def agrees(self, why):
        """The handler's record, task 2's state, the ring and the decoded packs equal the model's."""
        bd, m = self.bd, self.model
        state, _, *record = bd.peek(0x0F0006DD, 7)
        require([state, *record] == [m.state, m.done, m.pack, m.symbol, m.frame, m.misses]
                and bd.peek32(0x0F0006E8) == m.last, f"{why}: the handler's record")
        require(list(bd.peek(0x0F0006EC, 3)) == [m.next, m.host, m.task], f"{why}: task 2's state")
        ring = bd.peek(RING, len(m.ring))
        require(ring == m.ring, f"{why}: ring bytes {[i for i, v in enumerate(ring) if v != m.ring[i]][:4]}")
        wrong = [pair for pair in zip(self.decoded, m.decoded) if pair[0] != pair[1]]
        require(not wrong and len(self.decoded) == len(m.decoded),
                f"{why}: {len(self.decoded)} decoded packs, the model's {len(m.decoded)}, differing {wrong[:2]}")

    def feed(self, frames, why):
        """Frames from idle. Task 2 takes each completed pack before the next one."""
        for i, f in enumerate(frames):
            if self.takes(f):
                self.deferred()
                self.model.run_task2()
            self.agrees(f"{why}, frame {i}")

    def ring_pack(self, slot):
        return list(self.bd.peek(RING + PACK * slot, PACK))


def subcode_on(b, waiting=None):
    """The subcode on at the play's first report, with the handler hunting, task 2 waiting and the ring
    clear. waiting(b) runs before the play goes out."""
    bd = b.bd
    subcode_play(b, waiting)
    require(bd.peek16(DECODER_ENABLES) == FRAME, "subcode frame enabled")
    b.model = m = Model()
    # The first block start seen after 0xfe locks nothing: the count goes to 0xff, then to 0.
    m.state, m.frame = m.HUNTING, 0xFE
    m.last = bd.peek32(0x0F0006E8)
    b.agrees("subcode on")


def waits(b, why):
    """20 type 1 with no pack for the host."""
    s = b.status_byte()
    require(b.model.command20() is None and b.host(0x2001) == [(s | 0x80) << 8, 0, 0, 0], f"{why}: WAIT")
    b.posted([], f"{why}: nothing posted")
    b.agrees(why)


def get_pack(b, why):
    """20 type 1: the flags and 12 words. Task 2 takes the transfer lock and arms channel 1 for the
    pack, the host takes the words, and 06 answers them and lets task 2 free the lock. Returns the
    model's answer."""
    bd = b.bd
    a = b.model.command20()
    require(a is not None, f"{why}: a pack for the host")
    s = b.status_byte()
    w = b.host(0x2001)
    require(w == [(s | 0x40) << 8, 12, 0, a.flags], f"{why}: answer {hex_words(w)}, flags {a.flags}")
    b.posted([0x02810000], f"{why}: to task 2")
    address = RING + PACK * a.slot
    require(b.channel(address, 0x0A000000, 12, 0x125D) and bd.peek32(0x0F000250) == address
            and bd.peek16(0x0F000254) == 12 and b.lock_owner(3) == 2, f"{why}: channel 1 armed, task 2's lock")
    n = len(b.host_words)
    b.dma_end()
    require(hex_words(b.host_words[n:]) == bytes(a.pack).hex(), f"{why}: the pack to the host")
    s = b.status_byte()
    require(b.host(0x0600) == [s << 8, 12, 0, 0], f"{why}: 06 answers 12 words")
    b.posted([0x02030001], f"{why}: end to task 2")
    require(b.lock_owner(3) == 0, f"{why}: lock free")
    b.agrees(why)
    return a


# The cases.

def clean(b):
    """20 waits while the play has not gone out, while the handler hunts and before the first pack is
    decoded. Two block starts lock the handler, and once it is at the ring's pack 9 task 2 decodes from
    pack 8. Seven blocks give 19 packs, the stream's own, and 20 sends the first three."""
    def before_play(b):
        require(b.host(0x2001) == [0x8000, 0, 0, 0] and b.bd.peek8(0x0F0002A6) & 0x28, "WAIT with status 0")
        b.posted([], "nothing posted")
    subcode_on(b, before_play)
    m = b.model
    waits(b, "hunting")
    require(not any(m.ring), "the ring clear")
    frames = Source().blocks(6)
    five = index(1, 25)
    b.feed(frames[:five], "locked")
    require(m.state == m.LOCKED and m.task == m.WAITING and m.pack == 5, "locked, task 2 waits for pack 9")
    waits(b, "before pack 9")
    b.feed(frames[five:], "streaming")
    require(m.pack == m.next == 27 and m.host == 8 and m.outside == 0, "caught up")
    require(b.decoded == [Decoded(slot_of(x), 0, 0) for x in range(1, 20)], "19 packs without an error")
    require(all(b.ring_pack(slot_of(x)) == pack(x) for x in range(1, 20)), "the stream's packs")
    for x in range(1, 4):
        a = get_pack(b, f"pack {x}")
        require(a.flags == 0 and a.pack == pack(x), f"pack {x} to the host")


def far_q():
    """The error at symbol 2 that, with 5 at symbol 0, gives the Q syndromes of one error past symbol
    3."""
    return next(e for e in range(1, 64) if decode_q(errors_at((0, 0x05), (2, e))) == FAILED
                and e != 0x05 and mul(e, power(1)) != mul(0x05, power(3)))


def corrections(b):
    """A pack for each way through the two parities: up to two errors at the pack's ends and between,
    at the swapped symbols too, and errors whose syndromes have a zero, are not one error's, or are
    those of errors outside the pack. In packs 16 to 20 the Q parity has errors where the P parity
    fails, or in a pack whose P parity covers them.

    Pack 15 has the syndromes of errors at the logs 40 and 35, which add up to 75. The firmware corrects
    symbols 15 and 19 instead, and the pack is no codeword afterwards but has no flag."""
    source = Source()
    source.errors = {
        1: errors_at((9, 0x15)), 2: failing(2, (6, 0x21), (10, 0x0C)), 3: errors_at((5, 0x0A), (17, 0x33)),
        4: errors_at((0, 0x2C)), 5: errors_at((22, 0x01)), 6: errors_at((1, 0x11), (3, 0x3F)),
        7: errors_at((0, 0x07), (23, 0x38)), 8: looks_like([1, 0, 0, 0]), 9: looks_like([0, 0, 0, 1]),
        10: looks_like(beyond((30, 0x05))), 11: looks_like([1, 1, 0, 0]), 12: looks_like(beyond((0, 0x05), (28, 0x11))),
        13: looks_like(beyond((30, 0x05), (25, 0x11))), 14: looks_like(beyond((45, 0x05), (25, 0x11))),
        15: looks_like(beyond((40, 0x05), (35, 0x11))), 16: failing(16, (0, 0x29), (1, 0x29)),
        17: failing(17, (0, 0x29), (1, mul(0x29, power(1)))), 18: failing(18, (0, 0x05), (2, far_q())),
        19: failing(19, (2, 0x1D))}
    twenty = added(pack(20), errors_at((1, 0x2A)))
    p_parity(twenty)
    source.replaced[20] = twenty
    results = [(1, 0), (FAILED, 0), (2, 0), (1, 0), (1, 0), (2, 0), (2, 0), *[(FAILED, 0)] * 7, (2, 0),
               *[(FAILED, FAILED)] * 3, (FAILED, 1), (0, 1)]
    subcode_on(b)
    b.feed(source.blocks(7), "streaming")
    require(b.model.pack == 31 and len(b.decoded) == 23, "23 packs decoded")
    require(b.decoded[:20] == [Decoded(slot_of(x + 1), *r) for x, r in enumerate(results)], f"results {b.decoded[:20]}")
    for x, (p, q) in enumerate(results, 1):
        require(bool(b.ring_pack(slot_of(x))[0] & FAILED) == bool((p | q) & FAILED), f"pack {x}'s flag")
    require(all(b.ring_pack(slot_of(x)) == pack(x) for x in (1, 3, 4, 5, 6, 7)), "packs 1 and 3 to 7 corrected")
    before, after = added(pack(15), source.errors[15]), b.ring_pack(slot_of(15))
    require([i for i in range(PACK) if before[i] != after[i]] == [15, 19] and any(p_syndromes(after))
            and b.model.outside == 1, "pack 15: symbols 15 and 19 changed, no codeword")
    require(b.ring_pack(slot_of(20)) == added(twenty, errors_at((1, 0x2A))), "pack 20: symbol 1 corrected by Q")
    a = get_pack(b, "pack 1")
    require(a.flags == 0 and a.pack == pack(1), "pack 1 corrected")
    a = get_pack(b, "pack 2")
    require(a.flags == 1 and a.pack[0] == 0x09, "pack 2 with the error flag, symbol 0 without its bit")


def lost_frames(b):
    """Frames without an interrupt leave the ring's old symbols, and the handler counts them at the
    next one: one frame in block 2, the two that end block 3, and fifteen in block 4, 5440 counts to the
    next. In block 5 one frame is 85 counts late and still counts as one. The P parity corrects the old
    symbols, two in packs 12 to 17."""
    frames = Source().blocks(6)
    late = index(5, 21)
    frames[late].gap, frames[late + 1].gap = INTERVAL + 85, INTERVAL - 85
    # From the last on, so that the places of the ones before hold.
    for _ in range(15):
        lose(frames, index(4, 40))
    lose(frames, index(3, 96))
    lose(frames, index(3, 96))
    lose(frames, index(2, 30))
    subcode_on(b)
    b.feed(frames, "streaming")
    require(b.model.pack == 27 and b.model.hunts == 0, "never hunting again")
    corrected = {**dict.fromkeys((3, 10, 11, 18), 1), **dict.fromkeys(range(12, 18), 2)}
    require(b.decoded == [Decoded(slot_of(x), corrected.get(x, 0), 0) for x in range(1, 20)], f"corrections {b.decoded}")
    require(all(b.ring_pack(slot_of(x)) == pack(x) for x in range(1, 20)), "the stream's packs")


def block_starts(b):
    """Two frames too many before block 2: its start comes at the handler's frame 2, which restarts the
    block. A start flag at frame 50 and one at frame 97 count as misses until the next start, and block 5
    without its flag counts nothing. Three in block 6, the third as a pack completes, make the handler
    hunt again without posting that pack, and block 7 locks it. The packs across the gap mix and fail,
    later ones do not. A frame 30 counts after the one before and one 20 frames after make it hunt
    again too."""
    frames = Source().blocks(14)
    for _ in range(19):
        lose(frames, index(12, 79))
    frames[index(11, 40)].gap = 30
    for block, k in ((6, 30), (6, 60), (6, 72), (4, 97), (3, 50)):
        frames[index(block, k)].flags |= START
    frames[index(5, 0)].flags &= ~START
    extra = frames[index(1, BLOCK - 1)]
    frames[index(2, 0):index(2, 0)] = [replace(extra), replace(extra)]
    third, close = index(6, 72) + 2, index(11, 40) + 2
    subcode_on(b)
    m = b.model
    b.feed(frames[:third], "to the third flag")
    require((m.restarts, m.missed, m.misses, m.pack) == (1, 4, 2, 26), "one restart, two misses cleared, two in block 6")
    decoded = len(m.decoded)
    b.feed(frames[third:third + 1], "the third flag")
    require((m.pack, m.state, m.frame, m.hunts) == (28, m.HUNTING, 0xFF, 1) and len(m.decoded) == decoded,
            "hunting, the pack not posted")
    b.feed(frames[third + 1:close], "locked again")
    require(m.hunts == 1 and m.state == m.LOCKED, "locked at block 7")
    decoded = len(m.decoded)
    require(failures(m.decoded) > 0 and failures(m.decoded[-4:]) == 0, "mixed packs fail, later ones do not")
    b.feed(frames[close:], "hunting twice more")
    require(m.hunts == 3 and m.state == m.LOCKED and len(m.decoded) > decoded, "locked again")


def late_interrupt(late):
    """One frame late and the next on time. 85 counts late is still one frame. 86 counts two: the
    symbols after it land one place on until the next block's start, at the handler's frame 1, and the
    packs that hold them fail."""
    def body(b):
        frames = Source().blocks(6)
        k = index(2, 30)
        frames[k].gap, frames[k + 1].gap = INTERVAL + late, INTERVAL - late
        subcode_on(b)
        b.feed(frames, "streaming")
        if late <= 85:
            require(failures(b.decoded) == 0 and b.model.restarts == 0, "one frame, no pack failed")
        else:
            require(failures(b.decoded) > 0 and b.model.restarts == 1, "two frames, packs failed, one restart")
    return body


def overrun(b):
    """39 packs without a 20. When the handler's pack comes 8 before the host's, the next ones overwrite
    it, and task 2 notes the overrun and goes on. 20 sends the host's pack with the flag, by then
    another one, and the host's place moves past the packs overwritten: the next 20 sends pack 9."""
    bd = b.bd
    subcode_on(b)
    m = b.model
    b.feed(Source().blocks(9), "streaming")
    require((m.pack, m.next, m.task, m.host) == (7, 7, m.OVERRUN, 8), "overrun, decoding goes on")
    buffer = bd.peek8(0x0F00027C)
    a = get_pack(b, "overrun")
    require(a.flags == 2 and a.slot == 8 and a.pack != pack(1) and m.host == 16, "the overrun flag, the host's place moved")
    b.frame(qpos(0x34, 0x01, 2, 1, 20001, 20000))
    require(bd.peek8(0x0F00027C) != buffer, "the other status buffer")
    a = get_pack(b, "after the overrun")
    require(a.flags == 0 and a.pack == pack(9), "pack 9")


def during_decoding(b):
    """A pack completes while task 2 is stopped before the P parity of the ring's pack 15. Task 2 goes on
    with 16, which is whole by then, and catches up. The message that waited then has it decode a full
    turn of the ring from 17. Packs 1 to 9, decoded and waiting for the host, are swapped once more and
    fail, and 20 sends pack 1 with the error flag. The packs being filled fail too, and again when whole,
    as symbol 0 keeps their bit."""
    bd = b.bd
    frames = Source().blocks(8)
    first = index(4, 0)
    subcode_on(b)
    m = b.model
    b.feed(frames[:first], "streaming")
    require(m.pack == m.next == 15, "caught up")
    decoded = len(m.decoded)
    require(b.takes(frames[first]), "pack 15 complete")
    b.deferred(at=BEFORE_P)
    require(bd.peek32(CURRENT) == b.record(2) and bd.peek8(0x0F0006EC) == 15, "task 2 at pack 15")
    for f in frames[first + 1:first + 25]:
        if b.takes(f, BEFORE_P):
            b.deferred(at=BEFORE_P)
            require(bd.peek32(CURRENT) == b.record(2), "task 2 goes on")
    require(m.pack == 17 and m.messages == 2, "two messages")
    b.run(from_stop=True)
    require(b.exit == IDLE, "idle after task 2")
    m.run_task2()
    b.agrees("a full turn")
    turn = m.decoded[decoded:]
    require([d.slot for d in turn] == [15, 16] + [(17 + i) % 32 for i in range(32)], "15 and 16, then the ring from 17")
    require(all((d.p | d.q) & FAILED for d in turn[2:] if 8 <= d.slot <= 16), "packs 1 to 9 fail")
    filling = [x for x in range(10, 18) if m.ring[PACK * slot_of(x)] & FAILED]
    require(filling, "packs being filled fail")
    a = get_pack(b, "pack 1 after the turn")
    require(a.slot == 8 and a.flags == 1 and a.pack != pack(1), "pack 1 with the error flag")

    def firmware_result(slot, s):
        """What symbols of eight bits give depends on the firmware's tables: its own result, a failure."""
        d = b.decoded[len(m.decoded)]
        require(d.slot == slot and (d.p | d.q) & FAILED, f"ring pack {slot} fails")
        s[:] = b.ring_pack(slot)
        return d
    m.unmodelled = firmware_result
    n = len(m.decoded)
    b.feed(frames[first + 25:], "the rest")
    for x in filling:
        d = next((d for d in m.decoded[n:] if d.slot == slot_of(x)), None)
        require(d and (d.p | d.q) & FAILED, f"pack {x} fails when whole")


def subcode_off(b):
    """A pause turns the subcode off: a frame raises no interrupt. 20 still sends the packs decoded, then
    waits."""
    bd = b.bd
    subcode_on(b)
    b.feed(Source().blocks(2), "streaming")
    require(b.model.pack == b.model.next == 11, "packs 1 to 3 decoded")
    b.host(0x11FF, 0xFFFF)
    b.posted([0x06810008, 0x05060007], "pause, subcode off")
    require(bd.peek16(DECODER_ENABLES) == 0 and bd.peek8(0x0F0006DD) == 0, "subcode frame not enabled")
    b.model.state = 0
    start = bd.log_count()
    bd.decoder_subcode(0xC0)
    bd.timer_counter(4, (b.time + INTERVAL) & 0xFFFF)
    bd.decoder_flags(FRAME | START)
    b.run()
    require(IRQ7 not in b.interrupts(start) and b.exit == IDLE, "no interrupt")
    for x in range(1, 4):
        require(get_pack(b, f"pack {x}").pack == pack(x), f"pack {x} to the host")
    waits(b, "caught up")


def other_state(b):
    """A frame in subcode state 3 keeps its flags and nothing else."""
    bd = b.bd
    subcode_on(b)
    bd.poke(0x0F0006DD, b"\x03")
    records, buffer = bytearray(bd.peek(0x0F0006DC, 0x34)), bd.peek(0x09000000, 0x80000)
    b.time = 0x2000
    b.subcode(FRAME | START, 5)
    records[2] = FRAME | START
    require(bd.peek(0x0F0006DC, 0x34) == records and bd.peek(0x09000000, 0x80000) == buffer and bd.peek32(DEFERRED) == 0,
            "the flags alone, nothing stored or posted")


def host_pack_waiting(b):
    """The host's request to task 2 in state 1 arms the pack of the host's place and leaves it there."""
    bd = b.bd
    bd.poke(0x0F0006ED, b"\x05\x01")
    b.wake(2, TASK2_WAKE, 0x02810000, TASK2_WAIT)
    require(b.channel(RING + PACK * 5, 0x0A000000, 12, 0x125D) and bd.peek(0x0F0006ED, 2) == b"\x05\x01",
            "ring pack 5 armed, the host's place kept")


def ignores(message):
    def body(b):
        before = b.bd.peek(0x0F000000, 0x1000)
        b.wake(2, TASK2_WAKE, message, TASK2_WAIT)
        require(b.bd.peek(0x0F000000, 0x1000) == before, "nothing changed")
        b.posted([], "nothing posted")
    return body


def after_a_read_error(b):
    """The read error's bit makes the status 9, and 20 still sends a pack."""
    bd = b.bd
    subcode_on(b)
    b.feed(Source().blocks(2), "streaming")
    bd.poke(0x0F0002A7, bytes([bd.peek8(0x0F0002A7) | 8]))
    require(get_pack(b, "pack 1").pack == pack(1), "pack 1 to the host")
    require(b.responses[-1][0] >> 8 == 9, "status 9")


WAKE = f"0x{TASK2_WAKE:04x}, from the idle state"
CASES = [
    ("subcode-clean", "reset", clean),
    ("subcode-corrections", "reset", corrections),
    ("subcode-lost-frames", "reset", lost_frames),
    ("subcode-block-starts", "reset", block_starts),
    ("subcode-late-interrupt-85", "reset", late_interrupt(85)),
    ("subcode-late-interrupt-86", "reset", late_interrupt(86)),
    ("subcode-overrun", "reset", overrun),
    ("subcode-frames-during-decoding", "reset", during_decoding),
    ("subcode-off", "reset", subcode_off),
    ("subcode-other-state", "reset, the subcode's state changed on the way", other_state),
    ("task2-host-pack-waiting", f"0x{TASK2_WAKE:04x}, the idle state changed", host_pack_waiting),
]
CASES += [(f"task2-ignores-{m:08x}", WAKE, ignores(m)) for m in (0x02030000, 0x02050001, 0x02820000)]
CASES.append(("subcode-status-error", "reset, the read error's bit set on the way", after_a_read_error))


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses],
                decodedPacks=len(b.decoded), ring=hashlib.sha1(b.bd.peek(RING, PACK * PACKS)).hexdigest())


def run(context):
    return run_test(context, "subcode", CASES, SubcodeBench, figures)
