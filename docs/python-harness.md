# The Python harness

The `cdblock` package runs a firmware dump as a Saturn would, and drives the library through ctypes.
It needs nothing beyond Python's standard library. It loads the shared library from `build/`, or the
file that `CDBLOCK_LIB` names. The commands on this page run from the repository's top folder.

## Terms

- Extension: SH-1 code from outside the ROM that the firmware loads and runs, from a disc or, as a
  card extension, from the MPEG card's ROM.
- Payload: an extension as stored, encoded, ending in a check value the firmware's decoder tests.
- Expansion loader: the firmware's loader of a card extension. After the card checks pass it decodes
  the payload in the card's ROM into the expansion area at `0x0907b000` and calls its entry
  ([expansion extension loader](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#expansion-extension-loader)).
- Module: SH-1 code that the example `module-extension.s` installs and runs
  ([examples](../examples/README.md)).
- Scenario: a Python file run with the booted board.
- Profile: a known revision's module, such as `cdblock/cdb105.py`, with its code ranges and its idle
  loop as `IDLE`.

## The command line

```
python -m cdblock --firmware dumps/cdb105.bin --card dumps/mpeg-card/vcd.bin
```

It prints a transcript: each command and its answer, the interrupt flags the SH-1 set, the words and
sectors moved, and the instructions each step took.

Without a scenario it boots the firmware and sends host command `01` (Get Hardware Info). With card
code it first loads the code through `E0` (Authenticate Device) subcode 1 and turns it on with `93`
(Initialize MPEG), and `01` then gives the MPEG version.

| Option | What it does |
| --- | --- |
| `--firmware DUMP` | Names the CD-block dump to run |
| `--card ROM` | Puts a card ROM, already encoded, in the slot |
| `--extension CODE` | Encodes card code into a card ROM and puts it in the slot |
| `--disc SHEET` | Puts the disc of a cue sheet in the drive after the boot ([disc images](#disc-images)) |
| `--disc-extension CODE` | Puts disc extension code on a blank disc the firmware accepts, whose header names it ([disc extensions](#disc-extensions)) |
| `--trace FILE` | Writes every instruction the SH-1 runs to FILE |

A dump of CDB104, CDB105, CDB106 or YGR022, known by its SHA-1, runs strict with its profile: its
code ranges, and the idle loop where the host lets the clock skip ahead while the firmware waits. Any
other dump runs lenient ([checks](embedding.md#checks)).

### Extension code

`--extension` and `--disc-extension` take the code in three forms:

- `.s`, assembled with the binutils that `CDBLOCK_BINUTILS` names, the first of `sh-elf-` and
  `sh2eb-elf-` on PATH, or the Dockerfile's in `build/binutils/`.
- `.elf`.
- `.bin`.

Disc extension code is linked at `0x09075800`. `--disc-extension` does not combine with `--disc`,
whose image carries its own.

### Runs with a disc

With a disc and no scenario, the run makes disc authentication, `E0` subcode 0 into partition 5. It
prints the result `E1` gives with what it says.

- The check comes before the card's steps. The firmware rejects `E0` while a card is on, and an
  accepted disc clears a card's code
  ([lifecycle](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/lifecycle.md)).
- The run exits with 0 whatever that result, and with 1 when a step fails. It exits with 2 before the
  boot for a sheet the harness refuses or a dump of no known revision.
- When the disc names an extension, the run also prints the CD block revision that `01` gives after
  the check, and the link transfers the SH-1 missed.
- When that `01` reports a card on a board without one, the run sends `93` as it does for a card.

### The transcript

- `words` counts the words a transfer moved through the FIFO, on the `06` step that ends it.
- `sectors` on that step is the transfer's sector count as its command gave it. On a `cdblock.disc`
  drive step it is the sectors the drive handed over.

### Scenarios

A scenario finds these names already defined:

| Name | What it is |
| --- | --- |
| `host` | The `cdblock.host.Host` that booted the board |
| `board` | The board |
| `extension` | The card code given, or None |
| `profile` | The revision's profile module, or None |
| `drive` | The `cdblock.disc.Drive` with the disc of `--disc` or `--disc-extension` in it, or None |

The [examples](../examples/README.md) come with scenarios.

## The board from Python

`cdblock.board.Board` is the C API as a Python object. This boots CDB105 to its idle loop and reads
its answer to host command `01`:

```python
import pathlib

from cdblock import binding
from cdblock.board import Board

rom = pathlib.Path("dumps/cdb105.bin").read_bytes()
board = Board(rom, flags=binding.DEVICE_TIMING | binding.CLOCK)
board.add_stop(0x1BE6)                   # CDB105's idle loop
board.run(50_000_000)
board.host_command([0x0100, 0, 0, 0])    # host command 01
board.run(50_000_000, from_stop=True)
print([f"{word:04x}" for word in board.host_response()])
board.close()
```

`Board.save` returns the board's state as bytes, and `Board.load` takes them.

`cdblock.disc` puts a disc in the disc drive for a known revision, with disc authentication's ring
built from the dump's own tables. Its drive opens and closes the tray and changes the disc while it
is open. A track of its disc takes a pregap and index marks, each written as the Q of its sectors.

## Disc images

`cdblock.disc.Image` is a disc read from a cue sheet, for the harness's drive:

```python
from cdblock.disc import Drive, Image

drive = Drive(host)
drive.insert(Image("game.cue", rom))
```

- `Image(sheet, rom, seeks=None, logo=...)` is a `Disc`, for a known revision as any disc. Its
  tracks, pregaps, index marks and lead-out come from the sheet, and its Saturn header is the
  image's own.
- Disc authentication's ring lies at every check position, built from the dump's tables. `seeks` and
  `logo` work as on any disc.
- The files are opened to read, never written, and stay open until the image's `close`.

### The cue sheet

- `FILE` with `BINARY`, one or more. Each path is relative to the sheet, and an absolute one is taken
  as it is.
- `TRACK` of `MODE1/2352`, `MODE2/2352`, `MODE1/2048` or `AUDIO`, numbered from 1.
- `INDEX`, `PREGAP`, `POSTGAP` and `FLAGS`.
- `REM`, `CATALOG`, `ISRC`, `TITLE`, `PERFORMER`, `SONGWRITER` and `CDTEXTFILE` are passed over.

A second session, other image formats, subcode files and the lead-in's own Q are not read.

### Where things land on the disc

- The first file's first sector is frame address 150, and each file follows the one before it.
- A track starts at its `INDEX 01`. The lead-out is where the last file ends, after the last track's
  `POSTGAP`. A sheet holds no lead-out, so where the imaged disc's started is not known.
- The frames from `INDEX 00` to `INDEX 01` are the track's pregap, read from the file.
- A `PREGAP` adds frames no file holds before them, and moves what follows on by its length. A
  `POSTGAP` does the same after its track. Those frames read as the drive's own: a mode 1 header, or
  silence in an audio track.
- A `PREGAP` of the first track moves its file on from frame address 150, as any `PREGAP` does. With
  `PREGAP 00:02:00` there a disc's Saturn header lies at frame address 300, not 150, and disc
  authentication ends with result 2.
- An `INDEX` of 2 or more is an index mark.

### The Q and the sectors

- Every frame from 150 to the lead-out holds a Q, as on a pressed disc: its track's control/ADR byte,
  the track, the index, the time in the track and the absolute time. In a pregap the index is 0 and
  the time counts down, as `Disc.pregap` has it.
- A sheet holds no subcode. The Q follows the sheet, and R to W are zeros.
- A pregap of the first track holds the Q of track 1 at index 0. Its frames never play as audio, as
  no frame before the first track does in the disc drive. Whether a real drive plays them is
  unconfirmed.
- A data track's control/ADR byte is `41` and an audio track's `01`. `FLAGS` adds `10` for `PRE`,
  `20` for `DCP` and `80` for `4CH`, and nothing for `SCMS`.
- A sector of 2352 bytes passes as the file holds it, its header unchecked.
- A `MODE1/2048` sector gets the sync pattern, its frame address in BCD and mode 1. Its EDC and
  parity are zeros.

### Images and the board

- The sectors and the Q reach the drive through its sector and subcode providers as it reaches them.
  The drive sets the providers as the image goes in, in place of any the board had, and drops them as
  it leaves.
- An image therefore adds nothing to the board or to a saved state. A board that loads a state has no
  image until one goes into its drive.
- What a test writes on the disc lies over the image. `write`, `write_audio`, `write_subcode`,
  `missing`, `unreadable` and `unreachable` work as on any disc.
- Subcode written outside the pregaps and index marks stays whole. Inside them it takes their Q in
  bit 6.

### Sheets it refuses

`SheetError` refuses a sheet, with the sheet's name and line in the message:

- A file that is missing or holds no track, and another file type.
- Another track type or command, a command with another count of values, and a time that is not
  `MM:SS:FF`.
- Tracks out of order or more than 99, a `TRACK` before any `FILE`, and a track without `INDEX 01`.
- An `INDEX`, `PREGAP`, `POSTGAP` or `FLAGS` outside a track.
- A `PREGAP` that is repeated or comes after the track's indexes, and a `POSTGAP` that is repeated or
  comes before its `INDEX 01`.
- A `FLAGS` without a flag or with one other than `PRE`, `DCP`, `4CH` and `SCMS`.
- A file whose tracks differ in sector size or whose size is no multiple of it.
- Indexes out of order, over 99 or past their file's end, and a file whose first index is not at
  `00:00:00`.
- A second session.
- An image that reaches frame address 299300, where the ring starts.
- A sheet without a track, by the sheet's name alone.

## Disc extensions

A disc's Saturn header can name a disc extension: code the firmware reads from a disc it has
accepted, decodes into the disc extension area and calls
([disc extension loader](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#disc-extension-loader)).
The harness builds one from source, puts it on a disc and runs it with the strict checks:

```python
from cdblock import extension
from cdblock.disc import Disc, Drive

disc = Disc(rom)
disc.extension(extension.from_disc_code("examples/bootstrap-disc-extension.s"), 165)
drive = Drive(host)
drive.insert(disc)
check = drive.authenticate(5)
print(check.result & 0xFF, check.missed)
```

- `extension.from_disc_code(path)` takes the code as `.s`, `.elf` or `.bin`, linked at `0x09075800`,
  and encodes it with `payload.py`. An ELF file gives the ranges of its executable sections, and
  plain code the whole disc extension area, `0x09075800..0x09077bff`.
- `Disc.extension(extension, frame_address)` writes the payload in mode 1 sectors from
  `frame_address` on. It sets the header's two fields, the frame address and the encoded length. An
  `Image` takes none, as its header names its own.
- `Disc.named_extension()` gives what the header names, as the firmware finds it: the frame address,
  the encoded length and the code's ranges, none for a payload the loader does not keep.
  `Drive.named` has it for the disc in the drive.
- `Drive.authenticate` returns `result`, the word `E1` gives, and `missed`, the link transfers missed
  from the extension's first sector on.

[`examples/bootstrap-disc-extension.s`](../examples/README.md) is a disc extension that installs a
card extension with no card in the slot. It has a scenario for a board without a card and one for a
board with one.

### Declared code

- As a disc goes in, through `insert` or `change`, a board with code ranges declared gets the
  extension's too.
- With no card on the board the expansion area, `0x0907b000..0x0907ffff`, is declared with them. A
  disc extension's bootstrap installs card code there
  ([disc bootstrap](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/mechanisms.md#disc-bootstrap)).
- Code an entry puts anywhere else is the scenario's to declare, as `examples/module.py` declares a
  module's.

### Missed transfers

- The firmware decodes the extension and calls its entry with interrupts masked, so the SH-1 leaves
  the drive's strobes unanswered meanwhile. These missed transfers do not fail the step.
- A transfer missed before the extension's first sector does fail it, as any does on a disc that
  names no extension.
- The disc drive drops the byte and goes on with the link frame. What a real drive does with an
  unanswered strobe, and what the firmware takes from the link after them, are unconfirmed.

### With a card on the board

The disc is checked first and the card loaded after it. The expansion loader then calls the disc
extension's callback before the card's entry, when the disc extension's byte `+0x45` is above the
card code's `+1`
([expansion extension loader](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#expansion-extension-loader)).

## Payload and ring scripts

[`scripts/payload/payload.py`](../scripts/payload/payload.py) encodes and decodes extension payloads
and card ROMs.

- `show` gives what the expansion loader makes of a card ROM. With a CD-block dump it also gives the
  entry table as the known cards' entry point leaves it.
- `scan` reads the Saturn header of disc images as disc authentication does, and gives what the disc
  extension loader does with its extension fields. It takes the lead-out as the image's end, where a
  pressed disc's may lie further on.

In [`scripts/ring/`](../scripts/ring/), `ring.py` replays disc authentication's checks and `make.py`
builds the sectors they read. Both print positions as MM:SS:FF and as an LBA, the frame address less
150.
