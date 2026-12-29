# Sega Saturn CD block emulator

A C++ library with a C API that runs the firmware of the Saturn's CD block on an emulation of its
SH-1 board. A Saturn emulator can use it as its CD block, and a test can drive it event by event.

The CD block is the Saturn's CD-ROM subsystem. Its own CPU, an SH-1, sits between the Saturn's SH-2
and the optical drive. The SH-2 sends it commands, and its firmware runs the drive, buffers the
sectors and checks that a disc is genuine. Here the firmware itself does that work, so the library
reimplements none of its commands.

The library contains no firmware. You supply a dump of the CD block's ROM, and it runs any dump. The
four known revisions are CDB104, CDB105, CDB106 and YGR022.

## Status

- The US game library runs in a
  [fork of Beetle Saturn](https://github.com/LysergicWarp/beetle-saturn-libretro-cd-block-emulator)
  that uses the library as its CD block. Every game was tested to its menu, and a subset in game.
- The [CD-block SH-1 demo](https://github.com/LysergicWarp/Sega-Saturn-CDblock-SH1-Demo) runs in the
  same fork.
- Its timing is close to a console's, but not cycle exact:
  - Most custom firmware extensions run within 2% of the console's speed.
  - Single instructions run [2 to 4% fast](docs/clock.md#console-measurements), since DRAM
    refresh takes no cycles. DMA transfers take none either, so the gap can be wider while sectors
    move.
  - Most of the disc drive's timing is still a guess.
- Most hardware measurements were made on two Model 2 Saturns (VA8): a North American one, and a 
  Japanese one.
- With an MPEG card ROM the firmware loads and runs the card's SH-1 code. MPEG decoding is not
  modeled yet.

[What it does not model](docs/hardware-model.md#what-it-does-not-model) has the full list.

## Features

- The SH7034 CPU with its on-chip modules, exceptions and interrupts, and an optional clock that
  gives each instruction its cycles.
- The interface chip, the 512 KB buffer DRAM, the MPEG card connector and the serial line on the
  board's test pads.
- A disc drive with tracks, subcode, CD audio and a tray. The host serves the disc's sectors.
- Save states.
- Stops, watches, coverage, an instruction trace, and strict checks that end a run on a read of a
  register the library does not model.
- A Python harness that runs a dump as a Saturn would and reads cue sheets.

## Quick start

You need GNU Make, a C++20 compiler, Python, and a CDB105 dump at `dumps/cdb105.bin`
([dumps](dumps/README.md)). From this folder:

```
make
python -m cdblock --firmware dumps/cdb105.bin
```

The second command boots the firmware and prints a transcript of the boot and of host command `01`,
Get Hardware Info.

## Using it in an emulator

This boots the firmware with a disc image in the drive and asks it for its hardware info:

```c
#include <stdio.h>
#include <string.h>
#include "cdblock.h"

/* Called for each sector the drive reads. raw already holds what the drive would read without an
 * image. The image is one data track of 2352-byte sectors, the first at frame address 150. */
static int read_sector(void *user, uint32_t frame_address, uint8_t *raw)
{
    FILE *image = user;
    uint8_t sector[2352];

    if (frame_address >= 150 && fseek(image, (long)(frame_address - 150) * 2352, SEEK_SET) == 0 &&
        fread(sector, 1, sizeof sector, image) == sizeof sector)
        memcpy(raw, sector, sizeof sector);
    return 0;
}

/* rom is a 64 KB CD-block dump, and sectors the length of the image. */
int hardware_info(const uint8_t *rom, FILE *image, uint32_t sectors, uint16_t response[4])
{
    const cdblock_options options = {CDBLOCK_DEVICE_TIMING | CDBLOCK_CLOCK, NULL, 0};
    const cdblock_track track = {150, 0x41};              /* a data track */
    const uint16_t command[4] = {0x0100, 0, 0, 0};        /* host command 01 */
    cdblock_board *board = cdblock_create(rom, 65536, &options);
    int ok;

    if (!board)
        return -1;
    ok = cdblock_drive_select_disc(board, NULL) == 0 &&
         cdblock_drive_disc_tracks(board, &track, 1, 150 + sectors) == 0 &&
         cdblock_drive_disc_sector_provider(board, read_sector, image) == 0 &&
         cdblock_run_cycles(board, 20000000, NULL) != CDBLOCK_EXIT_ERROR; /* a second, for the boot */

    if (ok)
    {
        cdblock_host_clear_flags(board, 0xfffe); /* bit 0 is CMOK: the command is answered */
        cdblock_host_command(board, command);
        while (ok && !(cdblock_host_flags(board) & 1))
            ok = cdblock_run_cycles(board, 1000, NULL) != CDBLOCK_EXIT_ERROR;
    }
    if (ok)
        cdblock_host_response(board, response);
    else
        puts(cdblock_last_error(board));
    cdblock_destroy(board);
    return ok ? 0 : -1;
}
```

Real firmware needs `CDBLOCK_DEVICE_TIMING`, and the disc drive needs `CDBLOCK_CLOCK`. Both are off by
default.

[Embedding the library](docs/embedding.md) covers the rest: running on the host's time, the host's
registers, disc authentication, disc changes, CD audio and save states.

## Documentation

| Page | What it covers |
| --- | --- |
| [Embedding the library](docs/embedding.md) | Using the library as a Saturn emulator's CD block, its checks and its debugging calls |
| [`include/cdblock.h`](include/cdblock.h) | Each call's arguments, results and refusals |
| [Hardware model](docs/hardware-model.md) | What is modeled, what is not, and what is unconfirmed |
| [The clock](docs/clock.md) | The cycles of instructions, interrupts and timers, with the console's figures |
| [The disc drive](docs/disc-drive.md) | The drive's commands, reports, subcode, audio, tray and timing |
| [The Python harness](docs/python-harness.md) | The command line, cue sheets, disc and card extensions |
| [Examples](examples/README.md) | Card and disc extensions in SH-1 assembly |
| [Internals](docs/internals.md) | How the code fits together |
| [Building and testing](docs/testing.md) | Docker, MSVC, the tests and the speed bench |

The [firmware documentation](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation)
covers the firmware itself.

## Building

The library has no outside dependencies. It builds with GNU Make and a C++20 compiler (GCC 11 or
later, Clang 14 or later):

```
make                 # build/libcdblock.a and the shared library
make test            # the library's tests, which need no ROM
```

- On Windows build with MSYS2 or w64devkit, and run `make test SANITIZE=0`. The DLL links libstdc++
  and libgcc statically, so it loads without them.
- In a CMake project (3.16 or later), `add_subdirectory` gives the static library target `cdblock`,
  alias `cdblock::cdblock`, with `include/` public. It builds the library alone, without the
  Makefile's warning flags.
- [Building and testing](docs/testing.md) has the Docker image, for a machine without a toolchain, and
  the MSVC build.

## Licence

BSD-3-Clause ([LICENSE](LICENSE)). `src/cpu/instructions.cpp` derives from MAME and is
BSD-3-Clause under its authors' copyright ([MAME-NOTICE.txt](MAME-NOTICE.txt)). The manuals and the
other emulators whose models the library follows are credited in [CREDITS.md](CREDITS.md).
