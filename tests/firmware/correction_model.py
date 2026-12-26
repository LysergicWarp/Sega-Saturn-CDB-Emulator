"""Data sectors as ECMA-130 lays them out, with their EDC and parity, and a model of the correction.

The 2340 bytes from the header on are 1170 words of two bytes, and each byte position of a word is
coded on its own over GF(2^8). A P vector is a column of the first 1118 words, taken as 26 rows of 43,
and a Q vector is a diagonal of them with two more words. Each vector ends in two parity bytes (Annex
A), which let a decoder correct one byte of it.
"""
from collections import namedtuple

from .bench import msf


def _field():
    """GF(2^8) with the field polynomial x^8 + x^4 + x^3 + x^2 + 1 and alpha = x: the powers of alpha,
    twice over, and the logarithms."""
    exp, log, x = [0] * 510, [0] * 256, 1
    for i in range(255):
        exp[i], log[x] = x, i
        x <<= 1
        if x & 0x100:
            x ^= 0x11D
    exp[255:] = exp[:255]
    return exp, log


EXP, LOG = _field()


def mul(a, b):
    return EXP[LOG[a] + LOG[b]] if a and b else 0


def div(a, b):
    return EXP[LOG[a] + 255 - LOG[b]] if a else 0


# Each vector as the offsets of its bytes in the raw sector, the parity last.
P_VECTORS = [[12 + 2 * (43 * m + column) + b for m in range(26)] for b in range(2) for column in range(43)]
Q_VECTORS = [[12 + 2 * ((44 * m + 43 * diagonal) % 1118) + b for m in range(43)]
             + [12 + 2 * (1118 + diagonal) + b, 12 + 2 * (1144 + diagonal) + b] for b in range(2) for diagonal in range(26)]


def word(row, column, b):
    """Byte b of the word in a row and a column: its P vector is the column, its Q vector the diagonal
    row - column, modulo 26."""
    return 12 + 2 * (43 * row + column) + b


def q_parity(diagonal, element, b):
    """Byte b of Q parity word 0 or 1 of a diagonal, in no P vector."""
    return 12 + 2 * (1118 + 26 * element + diagonal) + b


def syndromes(s, vector):
    """The sum of a vector's bytes, and their sum with element m of n weighted by alpha^(n - 1 - m).
    Both are 0 for a vector without errors."""
    s0 = s1 = 0
    for m, p in enumerate(vector):
        s0 ^= s[p]
        s1 ^= mul(s[p], EXP[len(vector) - 1 - m])
    return s0, s1


def _edc(data):
    """The CRC with P(x) = (x^16 + x^15 + x^2 + 1)(x^16 + x^2 + x + 1), least significant bit and byte
    first. The sectors carry it as part of what the parity covers. Nothing checks it: the test gives the
    decoder's error status, and the firmware goes by its result word alone."""
    c = 0
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = c >> 1 ^ (0xD8018001 if c & 1 else 0)
    return c.to_bytes(4, "little")


def _encode(s):
    """The P parity, then the Q parity, which covers it. With the parity bytes 0 a vector's syndromes
    are A and B, so p0 + p1 = A and alpha p0 + p1 = B."""
    for vector in P_VECTORS + Q_VECTORS:
        first, second = vector[-2:]
        s[first] = s[second] = 0
        a, b = syndromes(s, vector)
        s[first] = div(a ^ b, 3)
        s[second] = a ^ s[first]


def _header(fad, mode):
    s = bytearray(0x930)
    s[1:11] = b"\xff" * 10
    s[12:16] = bytes([*msf(fad), mode])
    return s


def mode1(fad):
    """A mode 1 sector: data, the EDC from the sync on, eight zero bytes and the parity."""
    s = _header(fad, 1)
    s[16:2064] = bytes((i * 7 + fad) & 0xFF for i in range(16, 2064))
    s[2064:2068] = _edc(s[:2064])
    _encode(s)
    return s


def form1(fad):
    """A mode 2 form 1 sector: a data subheader of file 1, data, the EDC from the subheader on and the
    parity, computed with the header 0."""
    s = _header(fad, 2)
    s[16:24] = bytes([1, 0, 0x08, 0] * 2)
    s[24:2072] = bytes((i * 5 + fad) & 0xFF for i in range(24, 2072))
    s[2072:2076] = _edc(s[16:2072])
    header = s[12:16]
    s[12:16] = bytes(4)
    _encode(s)
    s[12:16] = header
    return s


def damaged(s, errors):
    """The sector with errors, each an offset and what the byte there is off by."""
    s = bytearray(s)
    for p, e in errors:
        s[p] ^= e
    return s


def past_the_end(vector, m1, e1, m2):
    """The error at element m2 that, with error e1 at m1, gives the syndromes of one error past the
    vector's end: a failure, not a wrong correction."""
    n = len(vector)
    for e2 in range(1, 256):
        s0, s1 = e1 ^ e2, mul(e1, EXP[n - 1 - m1]) ^ mul(e2, EXP[n - 1 - m2])
        if s0 and s1 and LOG[div(s1, s0)] >= n:
            return e2
    raise ValueError("no such error")


def _pass(s, vectors):
    """One pass over the P or the Q vectors. One error of value S0 lies at the element whose weight is
    S1 / S0. Any other syndromes but two zeros are a failure. The result counts the corrections and has
    bit 7 set after a failure."""
    count = failed = 0
    for vector in vectors:
        s0, s1 = syndromes(s, vector)
        if not s0 and not s1:
            continue
        k = LOG[div(s1, s0)] if s0 and s1 else 255
        if k >= len(vector):
            failed = 0x80
            continue
        s[vector[len(vector) - 1 - k]] ^= s0
        count += 1
    return count | failed


# A corrected sector, the result word and the passes, each P or Q with its result.
Corrected = namedtuple("Corrected", "sector word passes")


def corrected(s, pairs):
    """Task 1's correction of a sector: P, Q and P, then while the last P pass found anything up to
    pairs more of Q and P, at most 5, ending at a pass that finds nothing. The result word is the last Q
    pass's result over the last P pass's. A mode 2 header is 0 in the meantime."""
    s = bytearray(s)
    header = s[12:16]
    if s[15] == 2:
        s[12:16] = bytes(4)
    passes = []

    def run(kind):
        passes.append((kind, _pass(s, P_VECTORS if kind == "P" else Q_VECTORS)))
        return passes[-1][1]
    for kind in "PQP":
        found = run(kind)
    for _ in range(min(pairs, 5)):
        found = found and run("Q") and run("P")
    if not any(s[12:16]):
        s[12:16] = header
    last = dict(passes)
    return Corrected(bytes(s), last["Q"] << 8 | last["P"], passes)


def text(passes):
    return " ".join(f"{kind}{result:02x}" for kind, result in passes)
