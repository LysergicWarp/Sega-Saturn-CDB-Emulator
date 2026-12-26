"""Task 1's correction of data sectors on CDB104 and CDB105, on a bench at its layer.

- 04 sets the correction and the retries, and 10 reads data track 1 as in the read test. The sectors
  have their EDC and parity (correction_model.py), errors the test puts in, and the decoder's error
  status, so task 5 sends each to task 1.
- After each sector the slot's bytes, each pass's result and the result word equal the model's, and the
  sector is delivered, read again or ends the read.
- Later sectors and a pause arrive while task 1 is stopped at the end of its first P pass.
- Pinned: where each case ends, its instructions from idle, the interrupts accepted, the exceptions
  entered, the responses and each corrected sector's slot, result word and passes, and the area's
  instructions the cases reach.
"""
from .bench import IDLE, POST, drive_command, hex_words, require, run_test, slot
from .correction_model import (EXP, P_VECTORS, Q_VECTORS, corrected, damaged, form1, mode1, mul, past_the_end, q_parity,
                               syndromes, text, word)
from .read import (CORRECTION, PAUSED, QUEUE, STREAM, ReadBench, at, data, first_pass, held_sector, partition_is, play,
                   read_start, streaming)

# Task 1 where it waits for a message, and where its P and its Q pass return.
TASK1_WAIT, P_RETURN, Q_RETURN = 0x63DE, 0x64A0, 0x64BA
P_RESULT, Q_RESULT = 0x0F000719, 0x0F000718
# A slot from task 5 to task 1, and task 1's answer.
SENT, ANSWER = 0x01050010, 0x05010011
# What follows a correction: nothing but the delivery, another read of the sector or a read error.
DELIVERED, RETRIED, READ_ERROR = [], [0x06050000], [0x06050002]


class CorrectionBench(ReadBench):
    """A bench that keeps task 1's passes, each P or Q with its result, the result word at each of its
    answers, and each corrected sector's slot, result word and passes."""

    def __init__(self, board):
        super().__init__(board)
        self.passes, self.words, self.answers = [], [], []

    def events(self):
        events = super().events()
        post = events[POST]

        def answer(b):
            post(b)
            if self.posts[-1][1] == ANSWER:
                self.words.append(b.peek16(Q_RESULT))
        events[POST] = answer
        events[P_RETURN] = lambda b: self.passes.append(("P", b.peek8(P_RESULT)))
        events[Q_RETURN] = lambda b: self.passes.append(("Q", b.peek8(Q_RESULT)))
        return events


def answered(b, count):
    """Task 5 sent count slots to task 1, each answered before the next."""
    seen = [(task, m) for task, m, _ in b.posts if m in (SENT, ANSWER)]
    require(seen == [(5, SENT), (1, ANSWER)] * count, "each slot sent, then answered")


def modelled(b, n, s, pairs, passes, result):
    """Slot n after the correction of sector s, its passes and its result word. Returns the model's
    correction."""
    m = corrected(s, pairs)
    require(b.bd.peek(slot(n) + 12, 0x930 - 12) == m.sector[12:], f"slot {n}'s bytes")
    require(passes == m.passes, f"passes {text(passes)}, the model's {text(m.passes)}")
    require(result == m.word, f"result word {result:04x}, the model's {m.word:04x}")
    b.answers.append([n, f"{result:04x}", text(passes)])
    return m


def correct(b, f, s, pairs):
    """The sector of frame f arrives with the decoder's error bit for its mode, and task 1 corrects it."""
    bd = b.bd
    n = bd.peek8(QUEUE + 13)
    b.passes.clear()
    at(b, f, s, 0x0002 if s[15] == 2 else 0x0001)
    require(b.corrections[-1] == (SENT, n) and bd.peek32(0x0F000710) == slot(n) + 12
            and bd.peek32(0x0F000714) == int.from_bytes(s[12:16], "big"), "slot, header's address and saved header")
    answered(b, 1)
    return modelled(b, n, s, pairs, b.passes, b.words[-1])


def one_sector(errors, pairs, passes, end, make=mode1, whole=True):
    """The sector of frame 1000 with errors, up to pairs more passes allowed. The sector is whole again
    or not, and end is what follows. Sectors are read again without a limit, or in the case that ends
    with a read error not at all."""
    def body(b):
        streaming(b, 0, pairs << 8 | (0 if end is READ_ERROR else 0x80))
        s = make(1000)
        m = correct(b, 1000, damaged(s, errors), pairs)
        require(text(b.passes) == passes, f"passes {text(b.passes)}, expected {passes}")
        require((m.sector == bytes(s)) == whole, "whole again" if whole else "errors left")
        b.posted_beside((*STREAM, SENT, ANSWER), end, "after the correction")
        partition_is(b, [s] if end is DELIVERED else [])
        if end is RETRIED:
            require(b.flags() & 0x10, "retry flag")
        if end is READ_ERROR:
            require(b.state() == 0 and b.bd.peek8(0x0F00071A) == 0, "read stopped, no pair left")
    return body


def clean(b):
    """The error bit on a sector without an error."""
    s = mode1(1000)
    require(all(syndromes(s, v) == (0, 0) for v in P_VECTORS + Q_VECTORS), "every vector's parity")
    one_sector([], 0, "P00 Q00 P00", DELIVERED)(b)


# One error in each of ten P vectors: data in both bytes of a word, column 42 in both, both P parity
# rows, the EDC and a zero byte. One in each of eight Q vectors' parity, which no P vector holds.
SINGLE = [(word(1, 2, 0), 0x01), (word(3, 3, 1), 0x80), (word(5, 4, 1), 0x3C), (word(7, 5, 0), 0xFF),
          (word(24, 10, 0), 0x55), (word(25, 11, 1), 0x0F), (word(13, 42, 0), 0x9A), (word(14, 42, 1), 0x21), (2064, 0x44),
          (2071, 0x10), (q_parity(0, 0, 0), 0x11), (q_parity(1, 1, 0), 0x22), (q_parity(2, 0, 1), 0x33),
          (q_parity(3, 1, 1), 0x44), (q_parity(4, 1, 0), 0x55), (q_parity(5, 0, 0), 0x66), (q_parity(6, 1, 1), 0x77),
          (q_parity(7, 0, 1), 0x88)]
# Two errors in one P vector fail it. Each is alone in its Q vector.
PAIR = [(word(6, 20, 1), 0x04), (word(17, 20, 1), 0x0B)]
# Two columns of two errors, the inner two in one diagonal. The Q pass corrects the outer two and fails
# on the inner, which the second P pass corrects. The Q pass's failure stays in the result word unless
# one more Q pass finds nothing.
FOUR = [(word(3, 14, 0), 0x04), (word(9, 14, 0), 0x0B), (word(10, 15, 0), 0x12), (word(18, 15, 0), 0x19)]
# Nine errors in four columns, whole after one pair of passes whose Q pass still fails on diagonal 7.
NINE = [(word(1, 1, 0), 0x1D), (word(3, 39, 0), 0xDB), (word(5, 18, 0), 0x70), (word(8, 1, 0), 0xA3),
        (word(10, 18, 0), 0x97), (word(11, 29, 0), 0x3F), (word(19, 1, 0), 0xBF), (word(19, 29, 0), 0x36),
        (word(20, 39, 0), 0x82)]
# Three columns of two errors joined by diagonals 5 and 14, which each pass shortens from its ends.
CHAIN = [(word(2, 5, 0), 0x04), (word(10, 5, 0), 0x0B), (word(11, 6, 0), 0x12), (word(20, 6, 0), 0x19),
         (word(21, 7, 0), 0x20), (word(15, 7, 0), 0x27)]
# Two columns and two diagonals of two errors each, a closed cycle no pass corrects anything of.
CYCLE = [(word(4, 9, 0), 0x0A), (word(12, 9, 0), 0x1F), (word(13, 10, 0), 0x34), (word(5, 10, 0), 0x49)]
# The three failures, S0 = 0, S1 = 0 and an error past the vector's end: columns 30 to 32, each error
# alone in its diagonal, and the parity of diagonals 10 to 12.
FAILURES = [(word(1, 30, 0), 0x5A), (word(8, 30, 0), 0x5A), (word(2, 31, 1), 0x21), (word(9, 31, 1), mul(0x21, EXP[7])),
            (word(5, 32, 0), 0x5D), (word(12, 32, 0), past_the_end(P_VECTORS[32], 5, 0x5D, 12)),
            (q_parity(10, 0, 0), 0x33), (q_parity(10, 1, 0), 0x33), (q_parity(11, 0, 1), 0x44),
            (q_parity(11, 1, 1), mul(0x44, 2)), (q_parity(12, 0, 0), 0x71),
            (q_parity(12, 1, 0), past_the_end(Q_VECTORS[12], 43, 0x71, 44))]
# Mode 2 form 1: data, the EDC and both parities, and two errors in one P vector. The subheader has none,
# as task 5 reads a sector whose two copies differ again before any correction.
FORM1 = [(word(10, 2, 0), 0x02), (word(4, 6, 1), 0x9C), (2072, 0x40), (word(24, 30, 0), 0x13), (q_parity(9, 1, 1), 0x0E),
         *PAIR]


def bitmap(b):
    """Sectors 1001 and 1002 with errors and 1003 without arrive while task 1 corrects 1000. Task 5
    marks the first two in the bitmap at 0x0f0006a0 and completes none. After each answer the next marked
    slot goes to task 1, and all four reach partition 0 in order."""
    bd = b.bd
    streaming(b, 0, 0x0080)
    s = [mode1(f) for f in range(1000, 1004)]
    d = [damaged(s[0], [(word(2, 2, 0), 0x31)]), damaged(s[1], PAIR),
         damaged(s[2], [(q_parity(3, 0, 0), 0x5C), (word(8, 8, 1), 0x77)])]
    slots = [bd.peek8(QUEUE + 13)]
    b.passes.clear()
    first_pass(b, 1000, 0x0001, d[0])
    require(len(b.passes) == 1, "task 1 after its first P pass")
    for f in (1001, 1002):
        n = bd.peek8(QUEUE + 13)
        slots.append(n)
        held_sector(b, f, 0x0001, d[f - 1000])
        require(bd.peek8(0x0F0006A0 + n // 8) & 1 << n % 8, f"{f}'s slot marked")
    held_sector(b, 1003, 0, s[3])
    partition_is(b, [])
    require(bd.peek8(0x0F00071B) == slots[0], "task 1 on 1000")
    b.run(from_stop=True)
    require(b.exit == IDLE, "idle after the corrections")
    answered(b, 3)
    passes = list(b.passes)
    for n, sector, result in zip(slots, d, b.words):
        count = len(corrected(sector, 0).passes)
        modelled(b, n, sector, 0, passes[:count], result)
        del passes[:count]
    require(not passes and len(b.words) == 3, "three corrections' passes and result words")
    require(not any(bd.peek8(0x0F0006A0 + n // 8) & 1 << n % 8 for n in slots), "bitmap cleared")
    partition_is(b, s)


def stop(b):
    """A pause while task 1 corrects: task 5 stops the read and starts task 1 again, which waits and
    never answers. The next read's sector is corrected as usual."""
    bd = b.bd
    streaming(b, 0, 0x0080)
    s = mode1(1000)
    d = damaged(s, [(word(2, 2, 0), 0x31), *PAIR])
    b.passes.clear()
    first_pass(b, 1000, 0x0001, d)
    b.posts.clear()
    b.host(0x11FF, 0xFFFF)
    b.posted([0x06810008, 0x05060003, 0x06050001], "pause, then the read stops")
    r = b.record(1)
    require(b.visited(0x0E5C) and bd.peek8(r + 1) == 1 and bd.peek32(bd.peek32(r + 8)) == 0x63E0,
            "task 1 started again, waiting")
    require(len(b.passes) == 1 and b.state() == 0 and b.flags() & 0x0C == 0 and bd.peek8(QUEUE + 2) == 2,
            "no answer, read stopped")
    b.sends(drive_command(0x08, speed=2), PAUSED, "pause")
    b.frame(data(0x46, 1000))
    play(b, 1000, 3)
    read_start(b, 1000, 0)
    m = correct(b, 1000, d, 0)
    require(m.sector == bytes(s), "whole again")
    b.posted_beside((*STREAM, SENT, ANSWER), [], "delivered")
    partition_is(b, [s])


def no_slot(b):
    """Task 1 with slot ff goes back to its wait without an answer or a write."""
    bd = b.bd
    bd.poke(0x0F00071B, b"\xff")
    before = bd.peek(0x0F000000, 0x1000)
    b.wake(1, CORRECTION, SENT, TASK1_WAIT)
    require(bd.peek(0x0F000000, 0x1000) == before, "nothing written")
    b.posted([], "nothing posted")


CASES = [(name, "reset", body) for name, body in (
    ("correction-clean", clean),
    ("correction-single-errors", one_sector(SINGLE, 0, "P0a Q08 P00", DELIVERED)),
    ("correction-q-completes", one_sector(PAIR, 0, "P80 Q02 P00", DELIVERED)),
    ("correction-p-completes-no-pairs", one_sector(FOUR, 0, "P80 Q82 P02", RETRIED)),
    ("correction-p-completes-one-pair", one_sector(FOUR, 1, "P80 Q82 P02 Q00", DELIVERED)),
    ("correction-p-completes-last-pair", one_sector(NINE, 1, "P80 Q83 P82 Q82 P02", RETRIED)),
    ("correction-p-completes-two-pairs", one_sector(NINE, 2, "P80 Q83 P82 Q82 P02 Q00", DELIVERED)),
    ("correction-chain-no-pairs", one_sector(CHAIN, 0, "P80 Q82 P82", RETRIED, whole=False)),
    ("correction-chain-one-pair", one_sector(CHAIN, 1, "P80 Q82 P82 Q02 P00", DELIVERED)),
    ("correction-cycle-five-pairs", one_sector(CYCLE, 9, " ".join(["P80"] + ["Q80 P80"] * 6), READ_ERROR, whole=False)),
    ("correction-failed-vectors", one_sector(FAILURES, 0, "P80 Q86 P00", RETRIED, whole=False)),
    ("correction-mode2-form1", one_sector(FORM1, 0, "P84 Q03 P00", DELIVERED, form1)),
    ("correction-bitmap", bitmap),
    ("correction-stop", stop),
)]
CASES.append(("correction-slot-ff", f"0x{CORRECTION:04x}, the idle state changed", no_slot))


def figures(b):
    return dict(interrupts=b.accepted(), traps=b.traps(), responses=[hex_words(r) for r in b.responses], answers=b.answers)


def run(context):
    return run_test(context, "correction", CASES, CorrectionBench, figures)
