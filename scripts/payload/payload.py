#!/usr/bin/env python3
"""Encode and decode Saturn CD block extension payloads, build MPEG card ROMs, and show what the
firmware loads from a card ROM or a disc.

usage:
  payload.py encode INPUT OUTPUT
  payload.py decode INPUT OUTPUT
  payload.py card INPUT OUTPUT
  payload.py uncard INPUT OUTPUT
  payload.py show CARD [CDBLOCK]
  payload.py scan [--all] PATH...

encode turns plain data into a payload the firmware's decoder accepts: the encoded blocks and the
eight-byte check value. decode reverses it and fails when the check value does not match. Plain
data is padded with zeros to whole eight-byte blocks.

card writes a 512 KB card ROM for INPUT, plain extension code: the encoded length as a big-endian
longword, the payload, and zeros. The expansion loader accepts an encoded length of 1 to 0x5000
bytes, so the code can be up to 0x4ff8 bytes. uncard decodes the code from a card ROM, the known
cards' included.

show prints what the expansion loader makes of a card ROM: the encoded length, the check value, the
code's size and SHA-1, its version, its entry point and the entries its table sets, each with the
command or stub that jumps through it. The known cards and the two builds of their code are named
by SHA-1. With CDBLOCK, a CD-block dump, it gives the table as the known cards' entry point leaves
it, filled from the dump's ROM table.

scan looks for disc extensions in disc images: cue sheets, .iso files of 2048-byte sectors, raw
.bin files of 2352-byte sectors, and folders, searched for cue sheets and for the .iso and .bin
files no sheet names. It reads the Saturn header from the first 15 sectors at frame address 150, as
disc authentication does, and gives what the disc extension loader does with the header's
extension fields. The loader runs only for a disc that authentication accepts, which scan takes as
given. It takes the lead-out as the image's end, after a sheet's last POSTGAP, where a pressed
disc's may lie further on. It prints the discs with the fields set, with no header or not read,
and every disc with --all, then the count of each.

The block transform and its inverse are written from the decoder's equations, with no firmware
code. W, SB, U and P in the script's helpers are the equations' names, from the Conventions of the
firmware documentation's decoder guide:
https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/decoder.md#conventions

examples:
  payload.py card lifecycle-extension.bin lifecycle-card.bin
  payload.py uncard card.bin card-code.bin
  payload.py show card.bin cdb105.bin
  payload.py scan --all discs
"""

import argparse
import hashlib
import os
import re
import sys

MASK = 0xFFFFFFFF
CARD_ROM = 0x80000
CARD_PAYLOAD = 0x5000

# The known cards' ROMs by SHA-1, as the firmware documentation's card overview lists them, with
# their MAME set names.
CARDS = {
    "f7171b2a8f1c464696771941225c32d636b59349":
        "Sega Saturn Movie Card HSS-0119, one dot on the back, version 1.102 (ssmovie)",
    "2f5ebd434f6d5b82e93d03e5626007bd5380f652": "Sega Video CD Card MK-80310, version 1.105 (vcd)",
    "40f284e79f205728b72c7d7c0cf0bae0ade38f76":
        "Hitachi Video CD card, one dot on the front, version 1.009 (hivcd1d)",
    "88aa35e48e655540e87ebeae10220413a8feee81":
        "Hitachi Video CD card, two dots on the front, version 1.011 (hivcd2d)",
    "eaac576b8b5e79e7df5e3efd70275b220ff70d78": "Victor RG-VC1 Video CD Decoder, version 1.002 (jvcvc1)",
    "567f82a31d5f93676120d699869b3ca64995e167": "Victor RG-VC2 Twin Operator, version 2.000 (jvcvc2a)",
    "286f2c75b1a5bb9d7df23db9f0a381e61b1ac76c": "Victor RG-VC2 Twin Operator, version 2.001 (jvcvc2)",
    "bb6459da484864226616c5d45b779d4b1644c527": "Victor RG-VC20, version 3.000 (jvcvc20)",
}
# The two builds of the known cards' code, by SHA-1 of the decoded code.
BUILDS = {
    "74beb5ab13c72279f99fa82cbf5905c1b162b607": "version 1, on every known card but MK-80310",
    "b9bd40dea50a5ed00abed5c9cab5bcab6026293b": "version 2, on MK-80310",
}
ENTRY_TABLE = 8            # offset of the card code's entry table, entries 0 to 88
ENTRIES = 89
COMMAND_ENTRIES = 32       # entries 0 to 31, which commands 90 to AF jump through
STUBS = 0xF80A             # the stub for entry 32, then one each four bytes
CDBLOCK_ROM = 0x10000
ROM_TABLE = 0xF938         # the CD block's ROM table, at this address in every known revision
ROM_TABLE_BYTE = 0xF934    # the byte the known cards' entry point compares with the card's version

FIRST_FRAME = 150          # the frame address of the first file's first sector
HEADER_SECTORS = 15        # the sectors disc authentication reads for the Saturn header
SECTOR_DATA = 2048
SATURN_HEADER = b"SEGA SEGASATURN "
EXTENSION_FIELDS = 0xF8    # the extension's frame address, then its encoded length, in the header
TRACK_SECTORS = {"MODE1/2048": 2048, "MODE1/2352": 2352, "MODE2/2352": 2352, "AUDIO": 2352}


class PayloadError(Exception):
    pass


def rotl(v, n):
    return ((v << n) | (v >> (32 - n))) & MASK


def halves(v):
    """W: the two halfwords swapped."""
    return rotl(v, 16)


def low_bytes(v):
    """SB: the low two bytes swapped."""
    return (v & 0xFFFF0000) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF)


def high_bytes(v):
    """U: the high two bytes swapped."""
    return halves(low_bytes(halves(v)))


def product(v):
    """P: the low halfword times the high one, as MULU.W gives it."""
    return (v & 0xFFFF) * (v >> 16)


def pair_rotl(x, y, n):
    """The 64-bit pair x:y rotated left by n, 1 <= n < 32."""
    return (x << n | y >> (32 - n)) & MASK, (y << n | x >> (32 - n)) & MASK


def pair_rotr(x, y, n):
    """The 64-bit pair x:y rotated right by n, which undoes pair_rotl."""
    return (x >> n | y << (32 - n)) & MASK, (y >> n | x << (32 - n)) & MASK


def schedule(k):
    """The eight schedule words for remaining block count k.

    There is no key: the firmware reads its large constants from its own ROM. 0x48697461,
    0x6368692E, 0x69634B65, 0x79436970 and 0x6865722E are "Hita", "chi.", "icKe", "yCip" and "her."
    of the text Hitachi.PublicKeyCipher., and 0xE77F6203 and 0x40044804 are ROM words from its code.
    0x4DBEA1EC and 0xFFFFFD43 are computed from ROM words and code addresses, and the small ones are
    immediates.
    """
    s = [0] * 8
    s[0] = ((k + 0x6368692E) & MASK) ^ 0x4DBEA1EC
    q = (rotl(s[0], 3) + 0x17) & MASK
    s[1] = 0x48697461 ^ q ^ rotl((product(q) + 0x69634B65) & MASK, 8)
    q = rotl((s[1] + 1) & MASK, 1) ^ 0xE77F6203
    s[2] = s[0] ^ ((halves(q) + q) & MASK)
    q = (s[2] + 0x39) & MASK
    s[3] = s[1] ^ rotl(q, 2) ^ q
    q = (s[3] + 0x79436970) & MASK
    v = (rotl(q, 8) - q) & MASK
    q = ((low_bytes(v) + v) & MASK) ^ q
    s[4] = s[2] ^ ((high_bytes((product((q + 0x11) & MASK) + 1) & MASK) - 0x40044804) & MASK)
    q = ((s[4] << 1) + 1) & MASK
    s[5] = s[3] ^ (((q ^ low_bytes(q)) + 0x6865722E) & MASK)
    q = (s[5] + 0xFFFFFD43) & MASK
    q = rotl(q, 3) ^ q
    s[6] = s[4] ^ ((halves(q) + q) & MASK)
    q = (s[6] + 3) & MASK
    s[7] = s[5] ^ rotl(q, 1) ^ q
    return s


def decode_block(x, y, k):
    """The decoder's transform of one block for count k: the output pair and the intermediate pair
    its check value covers."""
    s = schedule(k)
    y ^= (rotl(x, 1) + x + 1) & MASK
    q = (y + s[0]) & MASK
    q = rotl(q, 2) ^ q
    x ^= (rotl(q, 4) - q) & MASK
    x, y = pair_rotl(x, y, 1)
    q = (x + s[1]) & MASK
    q = (halves(q) + q) & MASK
    q = rotl(q, 2) ^ q
    q = (q + s[2]) & MASK
    q = (rotl(q, 1) - q) & MASK
    y ^= rotl(q, 8) ^ (q | x)
    q = (low_bytes(y) + s[3]) & MASK
    x ^= rotl(q, 2) ^ (q & y)
    middle = x, y
    x = rotl(x, 1)
    y = rotl(y, 1) ^ x
    q = rotl(y, 3) ^ s[4]
    x ^= (high_bytes(q) + q) & MASK
    x, y = pair_rotl(x, y, 16)
    q = (x + s[5]) & MASK
    q = rotl(q, 9) ^ q
    q = (rotl(q, 2) - q) & MASK
    q = (q - 1 + s[6]) & MASK
    y ^= (halves(q) + (q | x)) & MASK
    q = (rotl(y, 1) + s[7]) & MASK
    x ^= y ^ rotl(product(q), 3)
    return (x, y), middle


def encode_block(x, y, k):
    """The inverse: from the wanted output pair for count k to the encoded pair, with the
    intermediate pair the decoder will reach."""
    s = schedule(k)
    q = (rotl(y, 1) + s[7]) & MASK
    x ^= y ^ rotl(product(q), 3)
    q = (x + s[5]) & MASK
    q = rotl(q, 9) ^ q
    q = (rotl(q, 2) - q) & MASK
    q = (q - 1 + s[6]) & MASK
    y ^= (halves(q) + (q | x)) & MASK
    x, y = pair_rotr(x, y, 16)
    q = rotl(y, 3) ^ s[4]
    x ^= (high_bytes(q) + q) & MASK
    y = rotl(y ^ x, 31)
    x = rotl(x, 31)
    middle = x, y
    q = (low_bytes(y) + s[3]) & MASK
    x ^= rotl(q, 2) ^ (q & y)
    q = (x + s[1]) & MASK
    q = (halves(q) + q) & MASK
    q = rotl(q, 2) ^ q
    q = (q + s[2]) & MASK
    q = (rotl(q, 1) - q) & MASK
    y ^= rotl(q, 8) ^ (q | x)
    x, y = pair_rotr(x, y, 1)
    q = (y + s[0]) & MASK
    q = rotl(q, 2) ^ q
    x ^= (rotl(q, 4) - q) & MASK
    y ^= (rotl(x, 1) + x + 1) & MASK
    return (x, y), middle


def words(data, at):
    return int.from_bytes(data[at:at + 4], "big"), int.from_bytes(data[at + 4:at + 8], "big")


def pair_bytes(pair):
    return pair[0].to_bytes(4, "big") + pair[1].to_bytes(4, "big")


def pad(data):
    """Zeros to whole eight-byte blocks."""
    return bytes(data) + bytes(-len(data) % 8)


def decode_with_check(encoded):
    """What the decoder computes for a payload of len(encoded) bytes: the output, the check value
    it reaches and the trailer it compares with. Bytes past the last whole block are ignored."""
    count = len(encoded) >> 3
    if count < 2:
        raise PayloadError("a payload needs at least two blocks, the data and the check value")
    out, a, b = bytearray(), 0, 0
    for i in range(count - 1):
        pair, middle = decode_block(*words(encoded, 8 * i), count - 1 - i)
        out += pair_bytes(pair)
        a ^= middle[0]
        b ^= middle[1]
    return bytes(out), (a, b), words(encoded, 8 * (count - 1))


def decode(encoded):
    out, check, trailer = decode_with_check(encoded)
    if check != trailer:
        raise PayloadError(f"check value {pair_bytes(check).hex()} does not match the trailer "
                           f"{pair_bytes(trailer).hex()}")
    return out


def encode(plain):
    """The payload for plain data, padded to whole blocks: the encoded blocks, then the check value."""
    plain = pad(plain)
    count = len(plain) // 8
    if not count:
        raise PayloadError("nothing to encode")
    out, a, b = bytearray(), 0, 0
    for i in range(count):
        pair, middle = encode_block(*words(plain, 8 * i), count - i)
        out += pair_bytes(pair)
        a ^= middle[0]
        b ^= middle[1]
    return bytes(out) + pair_bytes((a, b))


def card_rom(code):
    """A 512 KB card ROM for plain extension code."""
    payload = encode(code)
    if len(payload) > CARD_PAYLOAD:
        raise PayloadError(f"{len(code):#x} bytes of code encode to {len(payload):#x} bytes, past the "
                           f"loader's {CARD_PAYLOAD:#x}")
    rom = len(payload).to_bytes(4, "big") + payload
    return rom + bytes(CARD_ROM - len(rom))


def card_code(rom):
    """The plain code of a card ROM, as the expansion loader decodes it."""
    length = int.from_bytes(rom[:4], "big")
    if not 1 <= length <= CARD_PAYLOAD:
        raise PayloadError(f"encoded length {length:#x} outside the loader's 1..{CARD_PAYLOAD:#x}")
    return decode(rom[4:4 + length])


def longword(data, at):
    return int.from_bytes(data[at:at + 4], "big")


def sha1(data):
    return hashlib.sha1(data).hexdigest()


def entry_name(n):
    """The command or the stub that jumps through entry n."""
    if n < COMMAND_ENTRIES:
        return f"command {0x90 + n:02X}"
    return f"stub {STUBS + 4 * (n - COMMAND_ENTRIES):#06x}"


def card_lines(rom, dump=None):
    """What the expansion loader makes of a card ROM, line by line. With a CD-block dump, the entry
    table as the known cards' entry point leaves it. A ROM the loader keeps nothing of raises
    PayloadError after the lines that show why."""
    yield CARDS.get(sha1(rom), "not a known card ROM")
    length = longword(rom, 0)
    if not 1 <= length <= CARD_PAYLOAD:
        raise PayloadError(f"encoded length {length:#x} outside the loader's 1..{CARD_PAYLOAD:#x}")
    if len(rom) < 4 + length:
        raise PayloadError(f"the ROM ends at {len(rom):#x}, before the payload's end at {4 + length:#x}")
    code, check, trailer = decode_with_check(rom[4:4 + length])
    yield f"  length       {length:#x}, {(length >> 3) - 1} blocks of code and the check value"
    if check != trailer:
        raise PayloadError(f"check value {pair_bytes(check).hex()} does not match the trailer "
                           f"{pair_bytes(trailer).hex()}, so the loader keeps nothing")
    yield f"  check value  {pair_bytes(check).hex()}, matches the trailer"
    digest = sha1(code)
    build = f", the known cards' code {BUILDS[digest]}" if digest in BUILDS else ""
    yield f"  code         {len(code):#x} bytes, SHA-1 {digest}{build}"
    yield f"  version      {code[0]}, byte +1 {code[1]}, entry point {longword(code, 4):#010x}"
    end = ENTRY_TABLE + 4 * ENTRIES
    if len(code) < end:
        yield f"  the code ends at +{len(code):#x}, before its entry table ends at +{end:#x}"
        return
    card = [longword(code, ENTRY_TABLE + 4 * n) for n in range(ENTRIES)]
    if dump is None:
        yield f"  entries      {sum(map(bool, card))} of {ENTRIES} set"
        for n, value in enumerate(card):
            if value:
                yield f"    {n:2}  {entry_name(n):<12} {value:#010x}"
        return
    if len(dump) != CDBLOCK_ROM:
        raise PayloadError(f"a CD-block dump is {CDBLOCK_ROM:,} bytes, this one {len(dump):,}")
    byte = dump[ROM_TABLE_BYTE]
    rom_table = [longword(dump, ROM_TABLE + 4 * n) for n in range(ENTRIES)]
    # The entry point fills the card's table from the ROM table. When the ROM's byte is greater than
    # the card's version, every nonzero ROM entry replaces the card's. Otherwise each empty card
    # entry takes the ROM's.
    rom_first = byte > code[0]
    if rom_first:
        rule = "above the card's version, so every nonzero ROM entry replaces the card's"
    else:
        rule = "not above the card's version, so the ROM's entries fill the card's empty ones"
    yield f"  ROM table    byte {byte} at {ROM_TABLE_BYTE:#06x}, {rule}"
    rows, card_alone, both, rom_alone = [], 0, 0, 0
    for n, (mine, theirs) in enumerate(zip(card, rom_table)):
        card_alone += bool(mine) and not theirs
        both += bool(mine) and bool(theirs)
        rom_alone += bool(theirs) and not mine
        if (rom_first and theirs) or not mine:
            value, source, over = theirs, "ROM", ", over the card's" if mine else ""
        else:
            value, source, over = mine, "card", ", over the ROM's" if theirs else ""
        if value:
            rows.append(f"    {n:2}  {entry_name(n):<12} {value:#010x}  {source}{over}")
    yield (f"  entries      {len(rows)} of {ENTRIES} set as the known cards' entry point leaves them: "
           f"{card_alone} the card's alone, {both} in both, {rom_alone} the ROM's alone")
    yield from rows


class ImageError(Exception):
    pass


class Image:
    """A disc image from frame address 150 on: runs of frames, each (first frame, count, file, first
    sector in the file, sector size), and the lead-out where the last run ends. A run with no file
    holds the frames of a PREGAP or a POSTGAP."""

    def __init__(self, path):
        self.files = {}
        low = path.lower()
        if low.endswith(".cue"):
            self.runs, self.lead_out = sheet_runs(path)
        else:
            size = 2048 if low.endswith(".iso") else 2352
            if not os.path.isfile(path):
                raise ImageError("not found")
            count = os.path.getsize(path) // size
            self.runs, self.lead_out = [(FIRST_FRAME, count, path, 0, size)], FIRST_FRAME + count

    def sector(self, frame):
        """The mode byte and the 2048 data bytes the firmware takes from a frame, or None for a frame
        outside the image. A 2352-byte sector's data starts after 16 bytes for mode 1 and 24
        otherwise, and a 2048-byte sector is mode 1."""
        for first, count, path, start, size in self.runs:
            if not first <= frame < first + count:
                continue
            if path is None:
                return 1, bytes(SECTOR_DATA)
            if path not in self.files:
                self.files[path] = open(path, "rb")
            file = self.files[path]
            file.seek((start + frame - first) * size)
            raw = file.read(size)
            if len(raw) < size:
                return None
            if size == SECTOR_DATA:
                return 1, raw
            mode = raw[15]
            skip = 16 if mode == 1 else 24
            return mode, raw[skip:skip + SECTOR_DATA]
        return None

    def close(self):
        for file in self.files.values():
            file.close()
        self.files = {}


def frames(text, number):
    match = re.fullmatch(r"(\d+):(\d+):(\d+)", text)
    if not match:
        raise ImageError(f"line {number}: {text} is not MM:SS:FF")
    minutes, seconds, frame = map(int, match.groups())
    return (minutes * 60 + seconds) * 75 + frame


def sheet_runs(sheet):
    """The runs and the lead-out of a cue sheet's disc. The files follow each other from frame
    address 150, a track's PREGAP frames before its first index and its POSTGAP frames after its
    last sector."""
    files = []
    with open(sheet, encoding="utf-8-sig", errors="replace") as text:
        lines = text.read().splitlines()
    for number, line in enumerate(lines, 1):
        match = re.match(r'\s*FILE\s+(?:"([^"]*)"|(\S+))', line, re.I)
        if match:
            files.append((os.path.join(os.path.dirname(sheet), match.group(1) or match.group(2)), []))
            continue
        match = re.match(r"\s*TRACK\s+\d+\s+(\S+)", line, re.I)
        if match:
            if not files:
                raise ImageError(f"line {number}: a track before any file")
            kind = match.group(1).upper()
            if kind not in TRACK_SECTORS:
                raise ImageError(f"line {number}: track type {kind} is not read")
            files[-1][1].append({"size": TRACK_SECTORS[kind], "start": None, "pregap": 0, "postgap": 0})
            continue
        match = re.match(r"\s*(INDEX\s+\d+|PREGAP|POSTGAP)\s+(\S+)", line, re.I)
        if match:
            if not files or not files[-1][1]:
                raise ImageError(f"line {number}: {match.group(1).split()[0]} outside a track")
            track, value = files[-1][1][-1], frames(match.group(2), number)
            what = match.group(1).upper()
            if what.startswith("INDEX"):
                track["start"] = value if track["start"] is None else min(track["start"], value)
            else:
                track[what.lower()] = value
    if not any(tracks for _, tracks in files):
        raise ImageError("no track")
    runs, frame = [], FIRST_FRAME
    for path, tracks in files:
        if not tracks:
            continue
        if not os.path.isfile(path):
            raise ImageError(f"{os.path.basename(path)} not found")
        size = tracks[0]["size"]
        if any(track["size"] != size for track in tracks):
            raise ImageError(f"the tracks of {os.path.basename(path)} differ in sector size")
        sectors = os.path.getsize(path) // size
        starts = [track["start"] or 0 for track in tracks] + [sectors]
        if starts[0]:
            runs.append((frame, starts[0], path, 0, size))
            frame += starts[0]
        for i, track in enumerate(tracks):
            held = max(starts[i + 1] - starts[i], 0)
            if track["pregap"]:
                runs.append((frame, track["pregap"], None, 0, size))
                frame += track["pregap"]
            if held:
                runs.append((frame, held, path, starts[i], size))
                frame += held
            if track["postgap"]:
                runs.append((frame, track["postgap"], None, 0, size))
                frame += track["postgap"]
    return runs, frame


def extension_load(image, address, length):
    """What the disc extension loader does with an extension's frame address and encoded length."""
    if address > image.lead_out:
        return (f"the address is past the lead-out, taken as the image's end at frame address "
                f"{image.lead_out:,}, so nothing loads")
    count = -(-length // SECTOR_DATA)
    if count > 0xFF:
        return f"{count:,} sectors, a count the loader keeps only the low byte of, so scan stops there"
    collected = bytearray()
    for n in range(count):
        sector = image.sector(address + n)
        if sector is None:
            return f"frame address {address + n:,} is not in the image, so scan stops there"
        collected += sector[1]
    try:
        code, check, trailer = decode_with_check(bytes(collected[:length]))
    except PayloadError:
        return "under two blocks, so the decoder fails and nothing loads"
    if check != trailer:
        return (f"check value {pair_bytes(check).hex()} does not match the trailer "
                f"{pair_bytes(trailer).hex()}, so nothing loads")
    if len(code) < 0x46:
        return f"the check value matches, and the code ends at +{len(code):#x}, before +0x44"
    if not code[0x44]:
        return "the check value matches, and +0x44 is 0, so the loader clears the code"
    entry = longword(code, 0x3C)
    called = f"entry {entry:#010x}" if entry else "no entry, +0x3c is 0"
    return (f"kept, {len(code):#x} bytes: VBR {longword(code, 0):#010x}, {called}, "
            f"+0x44 {code[0x44]:#04x}, +0x45 {code[0x45]:#04x}")


def reason(error):
    """An error's text without the path, which the line already starts with."""
    if isinstance(error, OSError) and error.strerror:
        return error.strerror
    return str(error)


def disc_result(path):
    """A line for a disc, its header and what the disc extension loader does with the header's
    fields, and the disc's kind: "fields", "none" for a header without them, "no header" or
    "not read"."""
    try:
        image = Image(path)
    except (ImageError, OSError) as error:
        return reason(error), "not read"
    try:
        for i in range(HEADER_SECTORS):
            sector = image.sector(FIRST_FRAME + i)
            if sector is None:
                return f"the image ends after {i} sectors, with no Saturn header", "no header"
            mode, data = sector
            if mode != 1:
                ended = f"sector {i} is mode {mode}, which ends the header scan with no Saturn header"
                return ended, "no header"
            if data.startswith(SATURN_HEADER):
                break
        else:
            return f"no Saturn header in {HEADER_SECTORS} sectors", "no header"
        product_number = data[0x20:0x2A].decode("ascii", "replace").replace("\0", " ").strip()
        address, length = longword(data, EXTENSION_FIELDS), longword(data, EXTENSION_FIELDS + 4)
        where = f"{product_number}, header in sector {i}"
        if not address and not length:
            return f"{where}, no extension", "none"
        if not address or not length:
            fields = f"extension fields {address:08x} {length:08x}, one is zero so nothing loads"
            return f"{where}, {fields}", "fields"
        return (f"{where}, extension at frame address {address:,}, {length:#x} encoded bytes: "
                f"{extension_load(image, address, length)}"), "fields"
    except OSError as error:
        return reason(error), "not read"
    finally:
        image.close()


def discs(paths):
    """Each disc under the given paths: a path given, or in a folder the cue sheets and the .iso and
    .bin files no sheet there names."""
    for path in paths:
        if not os.path.isdir(path):
            yield path
            continue
        for root, folders, files in os.walk(path):
            folders.sort()
            named = set()
            for name in sorted(files):
                if not name.lower().endswith(".cue"):
                    continue
                try:
                    with open(os.path.join(root, name), encoding="utf-8-sig", errors="replace") as sheet:
                        lines = sheet.read().splitlines()
                except OSError:
                    lines = []    # the sheet's own line says why
                for line in lines:
                    match = re.match(r'\s*FILE\s+(?:"([^"]*)"|(\S+))', line, re.I)
                    if match:
                        named.add(os.path.normcase(os.path.join(root, match.group(1) or match.group(2))))
                yield os.path.join(root, name)
            for name in sorted(files):
                full = os.path.join(root, name)
                if name.lower().endswith((".iso", ".bin")) and os.path.normcase(full) not in named:
                    yield full


def scan(paths, everything):
    counts = {"fields": 0, "none": 0, "no header": 0, "not read": 0}
    for path in discs(paths):
        line, kind = disc_result(path)
        counts[kind] += 1
        if kind != "none" or everything:
            print(f"{path}: {line}")
    print(f"{sum(counts.values())} discs: {counts['fields']} with extension fields, {counts['none']} "
          f"without, {counts['no header']} with no Saturn header, {counts['not read']} not read")


def main():
    parser = argparse.ArgumentParser(
        usage=argparse.SUPPRESS, description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    actions = parser.add_subparsers(dest="action", required=True)
    for name in ("encode", "decode", "card", "uncard"):
        files = actions.add_parser(name)
        files.add_argument("input")
        files.add_argument("output")
    show = actions.add_parser("show")
    show.add_argument("card")
    show.add_argument("cdblock", nargs="?")
    disc = actions.add_parser("scan")
    disc.add_argument("--all", action="store_true")
    disc.add_argument("paths", nargs="+")
    args = parser.parse_args()
    # A path or a product number the console's code page cannot print is escaped, not an error.
    sys.stdout.reconfigure(errors="backslashreplace")
    if args.action == "scan":
        scan(args.paths, args.all)
        return
    if args.action == "show":
        try:
            with open(args.card, "rb") as f:
                rom = f.read()
            dump = None
            if args.cdblock:
                with open(args.cdblock, "rb") as f:
                    dump = f.read()
            lines = card_lines(rom, dump)
            print(f"{args.card}: {next(lines)}")
            for line in lines:
                print(line)
        except (PayloadError, OSError) as error:
            sys.exit(f"payload.py: {error}")
        return
    with open(args.input, "rb") as f:
        data = f.read()
    action = {"encode": encode, "decode": decode, "card": card_rom, "uncard": card_code}[args.action]
    try:
        result = action(data)
    except PayloadError as error:
        sys.exit(f"payload.py: {error}")
    with open(args.output, "wb") as f:
        f.write(result)
    print(f"{args.output}: {len(result)} bytes")


if __name__ == "__main__":
    main()
