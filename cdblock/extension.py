"""Extension code for a run. Card code: assembled from .s with the reader's binutils, read from
.elf or .bin, or decoded from a card ROM already encoded. payload.py builds the card ROM for the
others. Disc extension code: from .s, .elf or .bin the same way, encoded by payload.py into the
payload a disc holds.
"""
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
from collections import namedtuple

from . import _scripts

payload = _scripts.load("payload", "payload")

# The expansion loader decodes card code here, where the known cards' code is linked to run.
LOAD = 0x0907B000
CARD_ROM = payload.CARD_ROM

# name: what it came from. code: the plain code the loader will decode. card: the card ROM.
# code_ranges: where its instructions lie once loaded, as (start, end).
Extension = namedtuple("Extension", "name code card code_ranges")

# The disc extension loader decodes a disc's extension here, into the disc extension area, which
# ends before DISC_END. A bootstrap in a disc extension installs card code in the expansion area,
# from LOAD to EXPANSION_END.
DISC_LOAD, DISC_END = 0x09075800, 0x09077C00
EXPANSION_END = 0x09080000

# name, code and code_ranges as an Extension's. payload: the encoded bytes a disc holds.
DiscExtension = namedtuple("DiscExtension", "name code payload code_ranges")

# The assembler the Dockerfile builds for this platform, beside its linker.
BINUTILS = pathlib.Path(__file__).resolve().parents[1] / "build" / "binutils"
BUILT_ASSEMBLER = {"win32": BINUTILS / "windows" / "sh-elf-as.exe", "linux": BINUTILS / "linux" / "sh-elf-as"}.get(sys.platform)


class ExtensionError(Exception):
    pass


def elf_image(data):
    """A linked ELF file as objcopy -O binary gives it, from its lowest load address, with the
    address and the ranges of its executable sections."""
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 2:
        raise ExtensionError("not a 32-bit big-endian ELF file")
    (_, machine, _, _, phoff, shoff, _, _, phentsize, phnum, shentsize, shnum, _) = struct.unpack_from(">HHIIIIIHHHHHH", data, 16)
    if machine != 42:
        raise ExtensionError(f"ELF machine {machine}, not SuperH (42)")
    segments = []
    for i in range(phnum):
        kind, offset, _, paddr, filesz, _, _, _ = struct.unpack_from(">IIIIIIII", data, phoff + i * phentsize)
        if kind == 1 and filesz:
            if offset + filesz > len(data):
                raise ExtensionError("a loadable segment runs past the end of the file")
            segments.append((paddr, data[offset:offset + filesz]))
    if not segments:
        raise ExtensionError("no loadable segment")
    base = min(address for address, _ in segments)
    image = bytearray(max(address + len(content) for address, content in segments) - base)
    for address, content in segments:
        image[address - base:address - base + len(content)] = content
    ranges = []
    for i in range(shnum):
        _, _, flags, address, _, size, _, _, _, _ = struct.unpack_from(">IIIIIIIIII", data, shoff + i * shentsize)
        if flags & 0x4 and size:  # SHF_EXECINSTR
            ranges.append((address, address + size))
    return base, bytes(image), ranges


def binutils_prefix():
    """CDBLOCK_BINUTILS, the first of sh-elf- and sh2eb-elf- on PATH, or the binutils the Dockerfile
    built in build/binutils/."""
    prefix = os.environ.get("CDBLOCK_BINUTILS")
    if prefix:
        return prefix
    for candidate in ("sh-elf-", "sh2eb-elf-"):
        if shutil.which(candidate + "as"):
            return candidate
    if BUILT_ASSEMBLER and BUILT_ASSEMBLER.is_file():
        return str(BUILT_ASSEMBLER.parent / "sh-elf-")
    raise ExtensionError("no sh-elf- or sh2eb-elf- binutils on PATH or in build/binutils/, set CDBLOCK_BINUTILS to their prefix")


def assemble(source, prefix=None):
    """Assembles source for big-endian SH-1 and links it with the .ld beside it. Returns the ELF.
    A file the source includes is looked for in the source's folder."""
    script = source.with_suffix(".ld")
    if not script.exists():
        raise ExtensionError(f"{script.name} not found beside {source.name}: the linker script that places the code")
    prefix = prefix or binutils_prefix()
    with tempfile.TemporaryDirectory() as work:
        obj, elf = pathlib.Path(work) / "code.o", pathlib.Path(work) / "code.elf"
        include = str(source.parent)
        for command in ([f"{prefix}as", "--big", "--isa=sh", "-I", include, "-o", str(obj), str(source)],
                        [f"{prefix}ld", "--no-relax", "-T", str(script), "-o", str(elf), str(obj)]):
            try:
                result = subprocess.run(command, capture_output=True, text=True)
            except FileNotFoundError:
                raise ExtensionError(f"{command[0]} not found") from None
            if result.returncode:
                raise ExtensionError(f"{command[0]} failed:\n{result.stderr.strip()}")
        return elf.read_bytes()


def _code(path, load, runs, prefix):
    """The plain code of .s, .elf or .bin and the ranges of its executable sections, None for a
    .bin. An ELF file linked anywhere but load is refused: runs says what runs the code there."""
    suffix = path.suffix.lower()
    if suffix in (".s", ".elf"):
        elf = assemble(path, prefix) if suffix == ".s" else path.read_bytes()
        try:
            base, code, ranges = elf_image(elf)
        except (IndexError, struct.error):
            raise ExtensionError(f"{path.name}: the ELF file ends inside its headers") from None
        if base != load:
            raise ExtensionError(f"{path.name} is linked at {base:#010x}, {runs} at {load:#010x}")
        return code, ranges
    if suffix == ".bin":
        return path.read_bytes(), None
    raise ExtensionError(f"{path.name}: an extension is .s, .elf or .bin")


def from_code(path, prefix=None):
    """An extension from .s, .elf or .bin, its card ROM built by payload.py."""
    path = pathlib.Path(path)
    code, ranges = _code(path, LOAD, "the expansion loader runs card code", prefix)
    try:
        card = payload.card_rom(code)
    except payload.PayloadError as error:
        raise ExtensionError(f"{path.name}: {error}") from None
    return Extension(path.name, code, card, ranges or [(LOAD, LOAD + len(code))])


def from_disc_code(path, prefix=None):
    """A disc extension from .s, .elf or .bin, linked at DISC_LOAD, its payload encoded by
    payload.py. The ranges of plain code are the whole disc extension area. The disc extension
    loader checks no length, and neither does this."""
    path = pathlib.Path(path)
    code, ranges = _code(path, DISC_LOAD, "the disc extension loader runs a disc's code", prefix)
    try:
        encoded = payload.encode(code)
    except payload.PayloadError as error:
        raise ExtensionError(f"{path.name}: {error}") from None
    return DiscExtension(path.name, code, encoded, ranges or [(DISC_LOAD, DISC_END)])


def from_card(path):
    """An extension from a card ROM already encoded, loaded unchanged. Its code is decoded first, so
    a ROM the loader would refuse fails here."""
    path = pathlib.Path(path)
    rom = path.read_bytes()
    if not rom or len(rom) > CARD_ROM:
        raise ExtensionError(f"{path.name}: a card ROM is 1 byte to 512 KB, this is {len(rom)}")
    try:
        code = payload.card_code(rom)
    except payload.PayloadError as error:
        raise ExtensionError(f"{path.name}: {error}") from None
    return Extension(path.name, code, rom, [(LOAD, LOAD + len(code))])
