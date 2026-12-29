# Embedding the library

How a Saturn emulator uses the library as its CD block. `include/cdblock.h` gives each call's
arguments, results and refusals.

A working host is the
[fork of Beetle Saturn](https://github.com/LysergicWarp/beetle-saturn-libretro-cd-block-emulator),
in
[`mednafen/ss/cdb_lle.c`](https://github.com/LysergicWarp/beetle-saturn-libretro-cd-block-emulator/blob/cd-block-emulator/mednafen/ss/cdb_lle.c).
"The fork" below is that file.

## Make the board

1. Create the board with the 64 KB CD-block ROM and both timing flags:

   ```c
   cdblock_options options = {CDBLOCK_DEVICE_TIMING | CDBLOCK_CLOCK, card_rom, card_rom_size};
   cdblock_board *board = cdblock_create(rom, 65536, &options);
   if (!board) puts(cdblock_last_error(NULL));
   ```

   - Real firmware needs `CDBLOCK_DEVICE_TIMING`. Without it a startup check fails: host command
     `01` answers with bit 7 of the hardware flag set, Sega's hardware error bit, and the firmware
     finds no card.
   - `CDBLOCK_CLOCK` lets the timers count, which the disc drive and the firmware's timeouts need.
   - `card_rom` is an MPEG card's ROM, or NULL with a size of 0 for an empty slot.

2. Choose the log entries to keep with `cdblock_log_kinds`. The log keeps every kind by default.
   Every word the SH-1 sends the host is an entry, and so is every strobe, interrupt request and
   change of the interrupt mask. The fork keeps `CDBLOCK_LOG_VIOLATION` alone.
3. Select the disc drive with `cdblock_drive_select_disc`. NULL gives the default timing.
4. Set the sector provider, the subcode provider and the audio sink. They stay through a reset and a
   state load, so a host sets them once.
5. Give the drive the disc's tracks ([serve the disc](#serve-the-disc)), before the board first runs.

A C program that links `build/libcdblock.a` links the C++ runtime too: `-lstdc++`, or link with
`g++`.

## Run it on the host's time

The board's clock counts the SH-1's 20 MHz cycles. Convert the time that passed for the host into
those cycles and run the board for that many:

```c
static int run_board(cdblock_board *board, uint64_t cycles)
{
    const uint64_t end = cdblock_clock_cycles(board) + cycles;

    while (cdblock_clock_cycles(board) < end)
    {
        const int reason = cdblock_run_cycles(board, end - cdblock_clock_cycles(board), NULL);
        const uint64_t now = cdblock_clock_cycles(board);

        if (reason == CDBLOCK_EXIT_ERROR)
            return -1; /* cdblock_last_error(board) says why */
        if (reason == CDBLOCK_EXIT_SLEEP && now < end)
        {
            const uint64_t next = cdblock_clock_next(board); /* 0 when nothing is scheduled */

            if (cdblock_clock_advance(board, next > 0 && next < end - now ? next : end - now) < 0)
                return -1;
        }
    }
    return 0;
}
```

- A run ends at the first instruction boundary where its budget has passed, so it can go past the
  budget by the rest of an instruction. Take those cycles off the next run.
- Catch the board up before each host access whose answer depends on it. A host that polls then sees
  each answer when the firmware gives it.
- The boot takes about 3.6 million instructions to the idle loop on each known revision.
- A host that knows the SH-1 is in its idle loop can skip to the next event instead of running the
  loop ([skipping idle time](clock.md#skipping-idle-time)). The loop is at `0x1be6` in CDB104 and
  CDB105, and at `0x1bf6` in CDB106 and YGR022.

When the host resets the CD block, call `cdblock_reset`. The tray and the disc stay as they are.

## Connect the host's registers

| SH-2 access | What the host does |
| --- | --- |
| Write CR1..CR3 | Keeps the words until CR4 is written |
| Write CR4 | Calls `cdblock_host_command` with all four words |
| Read CR1..CR4 | Calls `cdblock_host_response_word` for the one word. Reading CR4 marks the response read |
| Read HIRQ, the host interrupt flags | Calls `cdblock_host_flags` |
| Write HIRQ | Calls `cdblock_host_clear_flags` with the word written as `keep`: a 0 bit clears its flag |
| Read or write the HIRQ mask | Holds the mask itself. The CD block's interrupt is up while a flag in the mask is set |
| Read the data port | Calls `cdblock_host_transfer(board, 1, NULL, &word)` |
| Write the data port | Calls `cdblock_host_transfer(board, 1, &word, NULL)` |

The FIFO behind the data port holds six words, so it can be empty or full when the SH-2 reaches it.
`cdblock_host_fifo` gives the words it holds and the transfer control register, and moves nothing. A
host that can hold a bus access holds it until the FIFO can serve it. The fork cannot, so it runs the
board ahead until the FIFO can, and takes those cycles off the time after the access.

## Serve the disc

The library loads no disc image. The host gives the drive the track list, and serves the contents as
the drive reaches them:

- `cdblock_drive_disc_tracks` takes each track's start and control/ADR byte, and the lead-out.
- The sector provider is called for each sector the drive reads. It gets the 2352 bytes the drive
  would read there, and copies the image's raw sector over them. Where the image has no sector it
  leaves them as they are.
- The subcode provider gives a sector's 96 subcode symbols. An image without subcode needs none. The
  drive then builds the Q from the tracks, with no pregaps between them and no index above 1.

Positions are frame addresses. The first sector of a disc image is usually frame address 150
(00:02:00).

### The authentication ring

Disc authentication reads sectors past the lead-out, at frame addresses 299300 to 321349. A disc
image does not hold them, so the host makes them up in its sector provider:

- The firmware scrambles each sector's user data again and compares each byte with `a8` for a set bit
  of its logo, or with `59` for a clear one. A column of the logo passes with half its bytes
  matching.
- The fork's `WriteRingSector` fills the sector with data that scrambles to `a8` and `59` in turn,
  which passes every row.
- [`scripts/ring/make.py`](python-harness.md#payload-and-ring-scripts) builds the sectors from a
  dump's own tables instead.

The fork leaves the ring seeks to the drive's default answers.

## Change the disc

A disc changes while the tray is open:

1. `cdblock_drive_disc_tray(board, 1)` opens the tray.
2. `cdblock_drive_disc_present(board, 0)` takes the disc out, which clears its contents.
3. `cdblock_drive_disc_tracks` gives the new disc's tracks.
4. `cdblock_drive_disc_present(board, 1)` puts the new disc in.
5. `cdblock_drive_disc_tray(board, 0)` closes the tray.

Leave out steps 3 and 4 to close the tray on an empty drive.

The five calls can come one after another without a run between them. The drive reports the open tray
to the firmware in three link frames all the same
([the tray](disc-drive.md#what-the-drive-reports)).

The firmware can open the tray itself, with drive command `0c`. `cdblock_drive_disc_state` then shows
the tray open, and it stays open until the host closes it. The console's lid opens by hand, so the
fork closes the tray again at once.

## Take the CD audio

`cdblock_set_audio_sink` gives the board a sink for the interface chip's digital audio output to the
main board. The sink gets each audio sector the drive plays: 588 stereo pairs of 16-bit little-endian
samples, left first, with the drive's speed.

- The calls come a sector period apart, 75 a second at single speed. The board keeps no samples, so
  the host buffers them.
- A read at double speed that runs into audio gives its sectors at twice the rate. The fork leaves
  those out.
- The board applies no de-emphasis. PB6 is DEMP, which the firmware sets from the pre-emphasis bit of
  the track that plays.

[CD audio](disc-drive.md#cd-audio) on the drive's page says which sectors play.

## Save states

`cdblock_state_size`, `cdblock_state_save` and `cdblock_state_load` give a board's state as bytes and
take one back:

```c
size_t size = cdblock_state_size(board);
uint8_t *state = malloc(size);
cdblock_state_save(board, state, size);
/* the board runs on */
if (cdblock_state_load(board, state, size) != 0) puts(cdblock_last_error(board));
```

- A state takes about 530 KB, and about 1050 KB with an MPEG card, whose memory is 512 KB. The size
  follows what the board holds, so ask for it before each save.
- To load one into a new board, make the board as it was made for the save, and select the same drive
  with the same settings.
- The ROMs, the providers, the audio sink, the checks and the debugging setup are not in a state. A
  load leaves the board's own in place.
- A disc served through the providers adds little to a state.
- A refused state leaves the board as it was, not failed, with the reason in `cdblock_last_error`.

## Checks

A check that fails ends the run with `CDBLOCK_EXIT_ERROR`, and the board needs `cdblock_reset`. Until
then a failed board refuses runs, clock advances, bus accesses and device events, as the state the
error left is not a real board's. Queries still work, to see what happened, and so do the state
functions.

Always on:

- Unmapped accesses, and writes to the mask ROM or the card ROM. A real board goes on past these, but
  how is not known yet, so the board fails there rather than guess.
- Instruction fetches from anywhere but the mask ROM, the buffer, the RAM and a card's ROM. A fetch
  from the on-chip modules is an address error instead.
- Misaligned accesses, and longwords in the 8-bit module space, through `cdblock_bus_read` and
  `cdblock_bus_write`. The CPU's own are address errors.

Strict, unless `cdblock_set_lenient` is set:

- PCs outside the code ranges declared with `cdblock_add_code_range`.
- CPU and DMA writes to RAM and the buffer outside the areas declared with
  `cdblock_add_write_area`.
- Reads of registers the library does not model.
- Access widths the manual disallows, such as a word access to a byte-only ITU register.
- With device timing, data port writes while the FIFO is full.
- With the clock, an ITU channel started in a mode the library does not model.
- SCI0 transferring outside clocked synchronous mode on its internal clock.
- SCI1 sending or receiving in a mode the library does not model.
- With an MPEG card, a card memory command other than the five the firmware uses.

The first two are off while no range or area is declared. A lenient board logs each strict failure as
a violation and goes on. An unmodeled read then returns the register's last written value, or 0 for
the card's picture and indexed registers when the caller has set no word there.

## Drive it event by event

A test or a tool can raise the board's events itself. By default the board has no clock, and devices
act only when the caller raises their events. The CPU runs until a stop address, a write stop, a
budget of instructions or cycles, or a SLEEP with no interrupt to accept. Every run is then
reproducible, and the caller decides the timing of outside events.

Two board options act on their own. [Device timing](hardware-model.md#device-timing) lets the MPEG
card and the transfer FIFO act, counted in instructions. [The clock](clock.md) gives each instruction
its cycles and lets the timers count them.

With both on, this runs the firmware to its idle loop and sends it a host command:

```c
#include "cdblock.h"

/* rom is a 64 KB CD-block dump, and card_rom an MPEG card's ROM, or NULL with a size of 0. */
cdblock_options options = {CDBLOCK_DEVICE_TIMING | CDBLOCK_CLOCK, card_rom, card_rom_size};
cdblock_board *board = cdblock_create(rom, 65536, &options);
cdblock_add_stop(board, idle_pc); /* the firmware's idle loop, above */
if (cdblock_run(board, 50000000, NULL) != CDBLOCK_EXIT_STOP) puts(cdblock_last_error(board));
/* booted: CR1..CR4 read NUL CDBLOCK */

uint16_t command[4] = {0x0100, 0x0000, 0x0000, 0x0000}; /* host command 01, Get Hardware Info */
cdblock_host_command(board, command);       /* IRQ6, once the firmware has enabled it */
cdblock_run_from_stop(board, 1000000, NULL); /* steps off the stop, then runs to the next */
uint16_t response[4];
cdblock_host_response(board, response);
cdblock_destroy(board);
```

Each device's events have their own calls:

| Device | Calls |
| --- | --- |
| Host interface | `cdblock_host_*` |
| Decoder input | `cdblock_decoder_*` |
| Drive | `cdblock_drive_*`, `cdblock_link_*` |
| MPEG card | `cdblock_card_*` |
| Timers | `cdblock_timer_*` |
| TEST pad and SCI1's line | `cdblock_test_pad`, `cdblock_serial_*` |

An event raised at a stop is accepted before the next instruction, with two exceptions:

- The stop follows an LDC, STC, LDS or STS, or sits in a delay slot, where no interrupt is accepted.
  The instruction at the stop runs first.
- With the clock the interrupt controller decides first, and the instructions of its few cycles run
  ([interrupts](clock.md#interrupts-and-exceptions)).

## See what the firmware does

- Stops, write stops and `cdblock_step` end a run at a point of interest.
- `cdblock_add_watch` logs the CPU's and the DMA channels' accesses to a range. A DMA access has its
  own log kinds, and its entry names the channel.
- `cdblock_coverage` lists the PCs that have executed in a range.
- `cdblock_trace_open` writes a text trace, with a row for each instruction and each event.
- `cdblock_clone` makes a new board in another's state, to go on from one state more than once.
- The log records what devices see that the CPU does not report itself.

Each log entry carries the clock's cycle, 0 without the clock. Three kinds measure a run's waits:

- From a `CDBLOCK_LOG_LINK_STROBE` to the `CDBLOCK_LOG_LINK_SENT` after it: how late the SH-1
  answered the drive.
- From a `CDBLOCK_LOG_INTERRUPT_REQUEST` to the `CDBLOCK_LOG_INTERRUPT` of the same vector: how long
  the request waited.
- From one `CDBLOCK_LOG_INTERRUPT_MASK` to the next: a stretch with interrupts held off at a level,
  whether or not a request fell inside it.
