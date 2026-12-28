# Sega Saturn CD block emulator

The CD block is the Saturn's CD-ROM subsystem, with its SH-1 between the Saturn's SH-2 and the
optical drive. The SH-2 writes host commands to the interface chip's registers CR1..CR4 and reads
the answers there. The SH-1 sends the drive its commands over a serial link and takes its reports.
Sectors the drive reads pass through the decoder into the interface chip, and DMA channel 0 moves
them into the buffer DRAM. The firmware files them there until DMA channel 1 moves them out through
the chip's FIFO to the SH-2. An optional MPEG card adds its own ROM, registers and memory.

This is a C++ library with a C API that runs the CD block's firmware on an emulation of its SH-1
board: the SH7034 CPU with its on-chip modules, the buffer DRAM, the interface chip, the MPEG card
connector and the SH-1 side of the optical drive link. It contains no firmware and runs any CD-block
ROM dump the caller supplies.

- One board object behind a C API, built with no outside dependencies. A Saturn emulator can use it
  as its CD block, and a test can drive it event by event.
- The SH7034 follows the Renesas hardware and programming manuals, exceptions included: CPU and
  DMA address errors, user breaks, undefined code as illegal instructions, and the boundaries where
  no interrupt is accepted.
- It models all four DMA channels and the five timer channels, timer-requested transfers
  included, and both serial channels: the drive link and the serial line on the board's test pads.
- With an MPEG card ROM, the firmware loads the card's SH-1 code and runs it against the card's
  registers, memory, data requests and interrupts.
- The drive is a separate component on the serial link, as on the board. The included disc drive
  answers the firmware's link commands by itself and can take each sector it reads from the
  caller.
- Stops, write stops, watches, coverage and an instruction trace show what the firmware does.
- Strict checks end a run with an error on a read of a register the library does not model, and on
  code outside the ranges the caller declares.
- Behaviour the manuals leave open is marked unconfirmed where it applies.
- A Python harness ([`cdblock/`](#the-python-harness)) runs a dump as a Saturn would, with example
  card extensions, and [firmware tests](#firmware-tests) of the four known firmware revisions and
  eight MPEG cards run on dumps you supply.

It is not cycle accurate. With the clock an instruction and an exception's entry take the cycles of
their kind and of the memory they use, but DRAM refresh and DMA transfers take none, and the disc
drive's timing is a guess. MPEG decoding is not modeled, and the library loads no disc image: its
caller serves the disc ([what it does not model](#what-it-does-not-model)).

By default the board has no clock. Devices act only when the caller raises their events, and the
CPU runs until a stop address, a write stop, a budget of instructions or cycles, or a SLEEP with no
interrupt to accept. That makes every run reproducible and leaves the timing of outside events to
the caller. Two board options act on their own: [device timing](#device-timing) lets the MPEG card
and the transfer FIFO act, counted in instructions, and [the clock](#the-clock) gives each
instruction its cycles and lets the timers count them.

## Quick start

With GNU Make, a C++20 compiler and Python, and a CDB105 dump at `dumps/cdb105.bin`
([dumps/README.md](dumps/README.md)), from this folder:

```
make
python -m cdblock --firmware dumps/cdb105.bin
```

The second command boots the firmware and prints a transcript of the boot and of host command
`01`, Get Hardware Info. [Building](#building) covers Windows and Docker, [using it](#using-it) the
C API, and [the Python harness](#the-python-harness) the rest of `cdblock`.

## Terms

Most come from the firmware, which the
[firmware documentation](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation)
covers in full.

- Host: the Saturn's side of the interface chip, which sends commands.
- Host command: what the host writes to CR1..CR4, such as `01` (Get Hardware Info), `93`
  (Initialize MPEG) or `E0` (Authenticate Device).
- Drive command: byte 0 of what the SH-1 sends the drive over the link, such as `03` (Read TOC),
  `06` (Play) or `09` (Seek). Drive commands are numbered apart from host commands.
- CDB104, CDB105, CDB106 and YGR022: the four known firmware revisions. YGR022 is one chip that
  combines the interface chip, the SH-1 and CDB106's firmware.
- Task: one job of the firmware's small kernel, with its own stack. Task 6 runs the drive, and task
  14 is the idle loop.
- Extension: SH-1 code from outside the ROM that the firmware loads and runs, from a disc or, as a
  card extension, from the MPEG card's ROM.
- Payload: an extension as stored, encoded, ending in a check value the firmware's decoder tests.
- Expansion loader: the firmware's loader of a card extension. After the card checks pass it
  decodes the payload in the card's ROM into the expansion area at `0x0907b000` and calls its entry
  ([expansion extension loader](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#expansion-extension-loader)).
- Module:
  - An on-chip module is one of the SH7034's peripherals, such as the DMAC or an SCI, in the
    manual's term.
  - A module of `module-extension.s` is SH-1 code that extension installs and runs
    ([examples](examples/README.md)).
- Disc authentication: the firmware's check that a disc is a genuine Saturn disc, by special seeks
  and sector checks.
- Ring seek: drive command `02`, the seek disc authentication makes. The drive's report answers it
  with values the firmware compares.
- Ring: the frame addresses disc authentication's sector checks read. Published observations place
  a ring visible on the data side of Saturn discs around them. Whether the two are the same is
  unknown.
- Frame, in four senses:
  - A link frame is 13 transfers on the drive link.
  - A frame address is a position on the disc, 75 to the second. The distance between two is
    counted in frames.
  - A serial frame is one character on SCI1's line.
  - A small frame is 24 bytes of a sector, 98 to the sector.
- Status, in three senses:
  - A report's status is byte 0 of the drive's report.
  - Host status is the drive state the firmware gives the host, in Sega's numbering.
  - Decoder status is the word that comes with a sector.
- Turn: a drive's chance to act, for a drive that does not keep its own time. The caller gives it
  with `cdblock_drive_turn`, and the drive may start a link frame and hand a sector to the decoder
  input.

## How it fits together

`Board` is the library. The C API in `src/api/`, a file for each group of its functions, is a thin
layer over it, and each part below belongs to one board and reaches the others through it.

| Part | Holds | Reaches the board through |
| --- | --- | --- |
| `Board`, `src/board/board.h` | ROM, RAM, buffer DRAM, the address decode, coverage and the parts below | |
| `Sh1`, `src/cpu/` | CPU state, the instruction loop, exception and interrupt entry | `Sh1Port`: memory accesses and hooks at each instruction |
| `Pipeline`, `src/cpu/pipeline.h` | Each instruction's pipeline slots, and what its cycles depend on from the instructions before it | Called by the board |
| `Sh7034`, `src/sh7034/` | The on-chip modules and the clock's cycle count | A board pointer, for the DMAC's bus cycles, the link and checks |
| `Interface`, `Card`, `Link`, `SerialLine`, `src/board/` | The interface chip, the MPEG card, the running link frame, the far end of SCI1's line | A board pointer |
| `Drive`, `src/drive/` | The drive, silent, fed by the caller or the disc drive | Turns the caller gives, or `DrivePort` for a drive that keeps its own time |
| `RunControl`, `Logbook`, `src/board/` | Stops and the strict checks' ranges, the log and the trace | Called by the board |

Each part lists the fields of its [saved state](#states) once, in its `exchange`, and a `StateIo`
(`src/state.h`) writes them or reads them back.

One instruction, from the loop in `Sh1::run`:

1. `Sh1::before_instruction` calls `Board::boundary`, where `RunControl` says whether the run ends
   here. With device timing the card takes its tick there too.
2. A pending address error is taken, then the opcode is fetched. A user break on the fetch,
   undefined code or a branch in a delay slot is taken here too. Each of these enters its handler,
   and the loop starts again there.
3. `Board::executing` checks the PC against the declared code, counts the instruction, marks its
   coverage, writes the trace and passes the cycles of the slot it executes in.
4. PC moves on, to the branch destination in a delay slot, and `execute_one` dispatches to the
   handler. Its accesses reach `Board::load` and `Board::store`, which pass the cycles up to where
   the access acts and decode the address to a device.
5. `Board::completed` passes the cycles the instruction has left. The last states of a data access
   can fall beside the next instruction, whose cycles then cover them.
6. A device that changed an interrupt source asked for a check with `Sh1::request_check`. Outside a
   delay slot `Sh1::accept_interrupt` runs now, or one instruction later after LDC, STC, LDS or STS.
   With the clock a request the interrupt controller is still deciding on asks for the check again,
   at each boundary until one accepts it. `Board::entry_started` and `Board::entry_completed` pass
   the entry's cycles around its two pushes and its read of the vector.

Time passes in one place, `Board::advance`:

- Without the clock no cycles pass. Instructions are counted, and the card's ticks follow that
  count.
- With the clock an instruction's cycles pass in pieces: the slot it executes in as it starts, the
  cycles up to each data access before the access acts, and the rest once its handler has run. So a
  register the instruction reads shows the clock of that bus cycle. `Pipeline` passes the slots,
  with the bus cycles' states from the `Sh7034`. `cdblock_clock_advance` advances what the caller
  gives.
- Most advances only add to the cycle count, in `Sh7034::advance`. The ITU channels count when the
  clock reaches the first count that does more than add one to a TCNT, a compare match or an
  overflow. They also count before anything that changes a TCNT or what a channel counts by: a
  write to their registers but TIER and TSR, an input capture, and the caller's `cdblock_timer_*`
  calls. A TCNT read in between is the stored one plus the counts since.
- When the next device event falls inside the step, `Board::advance_events` runs the events in
  time order, with the timers brought up to each: SCI0's transfer end, SCI1's transmitter, the
  serial line's far end and the drive's `act`.
- A device that moves its next event calls `Board::events_moved`, and `advance` looks again.
- There are no threads: everything runs on the caller's.

A run ends in one of two ways:

- `Board::boundary` returns true, at a stop address, after a write stop, out of budget or in a
  SLEEP with nothing to accept. `Sh1::run` returns, and `Board::run` gives the exit reason.
- A failed check or the drive throws `std::runtime_error`. `Board::run` catches it, keeps the text
  and marks the board failed until its reset.

To read the code, start from `include/cdblock.h`, then:

1. `src/board/board.h`, for the parts and what each asks of the board.
2. `src/cpu/sh1.h`, `src/cpu/sh1.cpp` and the top of `src/cpu/instructions.cpp`, for the loop, and
   `src/cpu/pipeline.h` for an instruction's cycles.
3. `src/board/board.cpp`: `decode`, `bus_states`, `Board::run`, `Board::boundary`,
   `Board::executing`, `Board::completed` and `Board::advance_events`.
4. `src/sh7034/registers.h` and `src/sh7034/sh7034.h`, for the on-chip modules by name.
5. `src/board/link.h`, `src/drive/drive.h` and `src/drive/disc.h`, for the drive and its wire
   format.
6. `tests/emulator/program.h`, the small assembler the tests are written in.

## What it models

The CPU core's instruction handlers, dispatch and fetch/delay/execute loop derive from MAME's SH
interpreter (tag `mame0289`), in `src/cpu/instructions.cpp`. Around them the library implements
the SH7034's rules from the
[SH7032/SH7034 Hardware Manual](https://www.renesas.com/en/document/mah/sh7032-sh7034-hardware-manual)
(Renesas REJ09B0272, Rev. 7.00) and the SH-1/SH-2 Programming Manual. Section, table and figure
numbers in this README and in the sources are the Hardware Manual's unless they name the
Programming Manual. The CPU:

- Reset from vectors 0 and 1, with SR.I at 15 and VBR at 0.
- Interrupt acceptance:
  - The highest level among pending requests is accepted when it is above SR.I. Ties go in the
    default order of Table 5.3.
  - None is accepted in a delay slot, nor at the boundary right after LDC, STC, LDS or STS
    (Table 4.9).
  - On-chip requests and level-sensed IRQs stay pending while their source holds them. An
    edge-sensed IRQ is held once.
- General and slot illegal instructions, with the pushed PC of sections 4.5.3 and 4.5.4.
- Undefined code: every code outside the SH-1's forms in the Programming Manual's Table A.50.
  - That leaves out the nine SH-2 instructions the SH-1 lacks: BF/S, BT/S, BRAF, BSRF, DMULS.L,
    DMULU.L, DT, MAC.L and MUL.L.
  - It is refused at the fetch and never executes, so `cdblock_instructions`, coverage, the trace
    and the declared code check leave it out.
  - The manual lists no exception for these codes. That each of them traps on the chip is
    unconfirmed.
- Inside a delay slot, MOV.W, MOV.L and MOVA with `@(disp,PC)` take the branch destination + 2 as
  PC. Elsewhere it is their own address + 4 (Programming Manual 6.33 and 6.36).
- CPU address errors (Table 4.5): misaligned accesses, longwords in the 8-bit module space, and
  fetches from odd addresses or the on-chip modules.
  - Each is taken after its instruction, at the first boundary outside a delay slot and ahead of an
    interrupt there. It pushes the next instruction's address.
  - One raised while an address error's own exception stacks is ignored (section 4.8.3).
  - The access goes ahead as an aligned one at the address with its low bits cleared, byte by byte
    in the 8-bit module space. This is unconfirmed: the manual gives the bus cycle only for an
    address error while an exception stacks, which completes with the address unchanged and the data
    undefined (section 4.8.3).
- MACH as the SH-1 holds it: 10 bits, read with bit 9 in bits 31 to 10. LDS, LDS.L and
  `cdblock_set_cpu` keep bits 9 to 0 and copy bit 9 above them, and a state whose MACH is not so
  fails to load (Hardware Manual 2.1.3; Programming Manual 6.28).
- MAC.W's 42-bit result on the SH-1 when S is clear (Programming Manual 6.30).
- MAC.W with S set saturates in MACL, and an overflow either way sets MACH's bit 0. The bit stays
  until an LDS, a CLRMAC or a MAC.W with S clear changes MACH (Programming Manual 6.14, 6.30 and
  6.31). On a console with CDB106 both overflows set MACH from 0 to 1, and a sum in range left
  `0x155` as it was. Unconfirmed: that an overflow leaves MACH's other bits, as the manual's
  operation has it. The overflows measured started with MACH at 0.
- The address decode of section 8.3: A31..A28 are ignored, and A27 selects an area's 8- or 16-bit
  half. The mask ROM repeats through area 0, the on-chip modules through `0x05000000..0x05ffffff`
  and the on-chip RAM through `0x0f000000..0x0fffffff`.

On-chip modules:

- INTC: IPRA..IPRE and ICR, with IRQ6 and IRQ7 from the interface chip. NMI is tied high on the
  board.
- UBC: BARH, BARL, BAMRH, BAMRL and BBR break on CPU or DMA cycles, fetches or data, reads or
  writes and an operand size. The user break interrupt is level 15.
  - A break on a fetch is taken before that instruction, where an interrupt can be. When the fetch
    is an address error, the break follows the error's handling.
  - A break on data is taken after its instruction.
  - Fetches are checked an instruction at a time. The on-chip memories' paired fetches and the
    overrun fetches past a taken branch are left out, unconfirmed.
  - With the clock a break on data waits for the interrupt controller as an on-chip module's
    request does, unconfirmed. A break on a fetch does not.
- DMAC: all four channels, with their address modes, transfer sizes, TCR, TE with its
  read-before-clear rule, AE and NMIF, DEI, and fixed priority.
  - Requests come from DREQ0 and DREQ1 in dual and single address mode, from ITU IMIA0..IMIA3,
    whose transfer clears IMFA, and from auto-request.
  - On an ITU request, cycle steal moves one unit and burst mode the whole count. A burst that
    writes its own CHCR to another request source ends there, unconfirmed.
  - A word unit at an odd address is a DMA address error (Table 4.5). The unit completes, and SAR,
    DAR and TCR count it. Then AE stops every channel with TE not set, and the CPU takes vector 10,
    which ends SLEEP (sections 9.3.6 and 19.3.2). The unit's cycles at the address with its low bit
    cleared, and TE clear on the last unit, are unconfirmed.
- ITU: all five channels, with input capture on the edges TIOR selects, flags with their
  read-before-clear rule, and interrupts. A capture clears the counter when CCLR selects its
  register, and with buffer operation the register's last value moves to its buffer register.
  - With the clock: counting, compare matches with counter clear, overflows, buffer operation on
    channels 3 and 4, and PWM mode's compare registers.
  - Without it, the caller raises compare matches and overflows.
- SCI0: clocked synchronous transfers on its internal clock, for the drive link. A transfer in
  another mode is a strict check.
- SCI1: asynchronous and clocked synchronous serial frames on its internal clock, on the test pads
  ([the serial line](#the-serial-line)).
- Both SCIs have TDRE, RDRF, ORER and TEND, with RXI, TXI, TEI and ERI. They are identical on the
  chip (section 13.1). Here each models what the board does with it: the firmware runs SCI0 only as
  the clocked drive link, and SCI1 in both modes on the test pads.
- Ports: PB10 (TEST, or RxD1), PB2 (COMSYNC) and PA3 (the CS7 pin, tied high) as inputs, and the
  Port C pins.
- BSC and WDT: registers only, with the password write formats of sections 8.2.11 and 12.2.4.

Board devices, wired as the SH-1 board in the Saturn PAL service manual
([sources](CREDITS.md#documents)):

- Buffer DRAM: 512 KB at `0x09000000`.
- Interface chip, from `0x0a000000`:
  - CR1..CR4, with separate latches for the command and the response.
  - The command flags (`0x0a000004`) and their enables, which raise IRQ6.
  - The sector header, subcode sync and subcode block start flags (`0x0a000006`) and their enables,
    which raise IRQ7.
  - The host interrupt flags (`0x0a00001e`).
  - The FIFO the SH-1 reads at the data port (`0x0a000000`), and host transfers on DMA channel 1.
  - Sector bytes on DMA channel 0 with the decoder status (`0x0a00001c`), and the subcode symbol
    (`0x0a000018`).
- MPEG card:
  - Its ROM through CS6, repeating every 512 KB.
  - The status, picture and indexed registers, and the video and audio data ports.
  - The card memory behind `0x0a100030`. Its status always reads ready, unconfirmed: when a real
    card is busy is not known.
  - The card memory takes the five commands the firmware uses. The CD block's
    [memory check](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#card-memory)
    writes words with `0xfe00` and reads groups of four with `0xfa04`. The card's
    [jobs](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/mpeg-card/task-9.md#card-memory)
    read and write groups with `0xfa04` and `0xfe04`, and sectors with `0xfb00` and `0xff00`.
  - Data requests on TIOCA1 and TIOCA0, and interrupts on TIOCB2 (MPEG V IRQ) and TIOCA2 (MPEG A
    IRQ).
- Drive link: link frames as the drive's COMREQ strobes on TIOCB3, each with the COMSYNC level the
  drive sets, and their bytes through SCI0. A whole link frame is 13 transfers, COMSYNC low on the
  first.
- Test pads: TEST on TP3, grounded or released to its pull-up, and SCI1's line, with TxD1 on TP2,
  RxD1 on TP3 and SCK1 on TP1.
- PC0, a drive strap: tied low, or high with `CDBLOCK_PC0_HIGH`, as on CDB106 boards fitted with
  the 20-pin drive. CDB106 reads it at reset and writes `0x1100` rather than 0 to the interface
  chip's `0x0a00001a` when it is high
  ([drive strap](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/firmware-revisions.md#drive-strap)).
  What that register's bits 8 and 12 do is unknown, so it is plain storage here.

The drive is a separate component behind one interface (`src/drive/drive.h`), as the real drive is
a separate unit on the serial link. Three implementations come with the library:

- A silent drive, with no disc and no link frames.
- A drive the caller feeds with link frames or other sequences of strobes, and sectors. Which
  sequences other than whole link frames a real drive produces is unknown.
- [The disc drive](#the-disc-drive), which answers the link by itself on the clock.

## What it does not model

- DRAM refresh and the bus cycles of DMA transfers, which take no cycles
  ([the clock](#the-clock)). Without the clock, counters change only when the CPU or the caller
  writes them.
- Instructions fetched ahead. The clock counts a fetch in its pipeline slot, two instructions
  early, but the code is read as the instruction starts. So a store to one of the next two
  instructions changes what executes, where the chip has fetched them already.
- SLEEP executes once more as its wake-up's handler returns. That pass takes no cycles.
- A delayed branch to address 0. Its slot runs and execution falls through.
- Without device timing or the clock nothing happens unless the caller raises it.
- ITU external clocks, phase counting, synchronous operation and complementary or
  reset-synchronized PWM.
- The optical drive's own electronics, MPEG decoding, the A/D converter, the timer pulse output
  and the watchdog's counting.
- Disc images. The library loads none: its caller serves a disc's sectors and subcode through
  [the disc drive](#the-disc-drive)'s providers, as [the Python harness](#disc-images) does for a
  cue sheet.
- SCI0 in asynchronous mode, with an external clock, and receiving without transmitting. A transfer
  ends whole, so TDR's next byte and TEND come at its end, not as bit 7 goes out.
- SCI0 with TE cleared, which on the chip sets TDRE and TEND and holds TDRE at 1 (sections 13.2.6
  and 13.2.7), and with ORER set, which stops its transfers (sections 13.2.7 and 13.5). SCI1 models
  TE cleared.
- SCI1 with an external clock, in the 7-bit and multiprocessor formats, and receiving in clocked
  synchronous mode.
- A break on SCI1's line. With TP3 grounded, PB10 as RxD1 and the receiver on, the chip sees the
  line held low and sets FER (section 13.5). Here the far end's byte is logged as lost and no error
  flag is set.
- SCI and A/D requests to the DMAC, and with them the clearing of TDRE and RDRF by the transfers
  they start. Round-robin channel priority.

Some of the board's behaviour is unknown:

- The interface chip's `0x0a00000c` and `0x0a00001a` are plain storage.
- No register is known at `0x0a00000e`, which the firmware does not use. A read of it is a read of
  an unmodeled register.
- Bit 2 of the transfer control register (`0x0a000002`) reads clear while the FIFO holds words.
  Every other bit reads as written.
- The firmware's startup probe of the buffer, a word every `0x200` bytes, touches the two bytes
  past it at `0x09080000`. How the board decodes them is unknown, so it is a board option: two bytes
  of their own (the default) or a repeat of the buffer's first bytes.

With no MPEG card, reads from its windows and ROM return all ones, as a bus floating high would.
What a board without a card reads there is unconfirmed.

## Using it

```c
#include "cdblock.h"

/* rom is a 64 KB CD-block dump, and card_rom an MPEG card's ROM, or NULL with a size of 0. */
cdblock_options options = {CDBLOCK_DEVICE_TIMING | CDBLOCK_CLOCK, card_rom, card_rom_size};
cdblock_board *board = cdblock_create(rom, 65536, &options);
cdblock_add_stop(board, idle_pc); /* the firmware's idle loop, below */
if (cdblock_run(board, 50000000, NULL) != CDBLOCK_EXIT_STOP) puts(cdblock_last_error(board));
/* booted: CR1..CR4 read NUL CDBLOCK */

uint16_t command[4] = {0x0100, 0x0000, 0x0000, 0x0000}; /* host command 01, Get Hardware Info */
cdblock_host_command(board, command);       /* IRQ6, once the firmware has enabled it */
cdblock_run_from_stop(board, 1000000, NULL); /* steps off the stop, then runs to the next */
uint16_t response[4];
cdblock_host_response(board, response);
cdblock_destroy(board);
```

- The idle loop is `0x1be6` in CDB104 and CDB105, `0x1bf6` in CDB106 and YGR022. The Python
  harness's profiles, `cdblock/cdb105.py` and the others, give it as `IDLE`.
- Real firmware needs `CDBLOCK_DEVICE_TIMING`. Without it a startup check fails: `01` answers with
  bit 7 of the hardware flag set, Sega's hardware error bit, and the firmware finds no card.
- `CDBLOCK_CLOCK` lets the timers count, which the disc drive and the firmware's timeouts need.
- The boot takes about 3.6 million instructions to the idle loop on each known revision. A host
  waiting at the idle loop can skip the clock to the next event with `cdblock_clock_next` and
  `cdblock_clock_advance`, as the Python harness does.
- A C program that links `build/libcdblock.a` links the C++ runtime too: `-lstdc++`, or link with
  `g++`.

A working host exists: a
[fork of Beetle Saturn](https://github.com/LysergicWarp/beetle-saturn-libretro-cd-block-emulator)
uses the library as its CD block, in
[`mednafen/ss/cdb_lle.c`](https://github.com/LysergicWarp/beetle-saturn-libretro-cd-block-emulator/blob/cd-block-emulator/mednafen/ss/cdb_lle.c).
The [CD-block SH-1 demo](https://github.com/LysergicWarp/Sega-Saturn-CDblock-SH1-Demo) runs on it.

`include/cdblock.h` gives each call's arguments, results and refusals. In short:

- A run that starts on a stop returns at once from `cdblock_run`, unless an interrupt is accepted
  there first: the run then goes on from its handler. `cdblock_run_from_stop` steps off the stop.
- An event raised at a stop is accepted before the next instruction, unless the stop follows an
  LDC, STC, LDS or STS or sits in a delay slot, where no interrupt is accepted. Then the
  instruction at the stop runs first. With the clock the interrupt controller decides first, and
  the instructions of its few cycles run ([the clock](#the-clock)).
- `cdblock_run_cycles` takes its budget in cycles of the clock, for a host that gives the board
  its share of time. It ends at the first instruction boundary where the budget has passed.
- Device events: the host interface (`cdblock_host_*`), the decoder input (`cdblock_decoder_*`),
  the drive (`cdblock_drive_*`, `cdblock_link_*`), the MPEG card (`cdblock_card_*`), the timers
  (`cdblock_timer_*`), the TEST pad (`cdblock_test_pad`) and SCI1's line (`cdblock_serial_*`).
- `cdblock_peek` and `cdblock_poke` reach memory without side effects. `cdblock_bus_read` and
  `cdblock_bus_write` behave as the CPU's accesses, devices included.
- The log records what devices see that the CPU does not report itself: host interrupt flags set,
  link bytes sent, words reaching the card's ports, the disc drive's commands, reports and sectors,
  bytes SCI1 sent and bytes from its line it did not take, interrupts and exceptions entered, and
  the violations of a lenient run. `cdblock_add_watch` adds the CPU's accesses to a range.
- Each entry carries the clock's cycle as it was made, 0 without the clock. Three kinds give a
  run's waits their start and their bounds:
  - `CDBLOCK_LOG_LINK_STROBE`: each strobe of the drive, numbered within its link frame. The
    `CDBLOCK_LOG_LINK_SENT` after it is the SH-1's answer, so the two cycles give how late the
    answer came.
  - `CDBLOCK_LOG_INTERRUPT_REQUEST`: an interrupt request as it rises, with its vector and
    priority level. The `CDBLOCK_LOG_INTERRUPT` of that vector after it gives how long the request
    waited.
  - `CDBLOCK_LOG_INTERRUPT_MASK`: SR's interrupt mask as it changes, with the level before and
    after, so the entries bound every stretch with interrupts held off at a level, whether or not
    a request fell inside it.
- An entry an instruction makes carries the cycle the instruction has reached: past the slot it
  executes in, and past the data access that made the entry. A watched access to the ROM, the RAM or
  the buffer beside the next instruction carries the cycle the access starts at. An interrupt's
  entry and the mask entry that follows it carry the cycle of the boundary that accepted the
  interrupt, before the entry's own states. What those states log, a watched push or a request that
  rises in them, follows the two, so the log's cycles do not step back.
- A request is what the interrupt controller sees: a module's flag with its enable bit set, or an
  IRQ line as ICR senses it. A flag set while its enable is clear is logged as the enable is set,
  and a flag set again before it was cleared logs nothing. A source at priority level 0 is logged
  with level 0 and is never accepted (Hardware Manual, section 5.2, printed 70).
- The mask's entries come from `LDC Rm,SR`, `LDC.L @Rm+,SR`, `RTE` and an accepted interrupt,
  where the level changes. A reset, which sets the mask to 15, `cdblock_set_cpu` and
  `cdblock_state_load` log nothing.
- `cdblock_trace_open` writes a text trace: a row for each instruction as it starts, with the
  clock's cycle, and one for each log entry, interrupt, exception and the error that fails the
  board.
- `cdblock_log_kinds` chooses the kinds the log keeps. Every word the SH-1 sends the host is an
  entry, and so are every strobe, interrupt request and change of the mask, so a host that runs a
  game keeps only the kinds it reads. The trace still writes every kind.
- `cdblock_host_response_word` lets a host read the response registers one at a time.
- `cdblock_coverage` lists the PCs that have executed in a range, by canonical address.
- `cdblock_clone` makes a new board in another's state, so a caller can go on from one state more
  than once, mainly for tests that start from a booted board.
- `cdblock_state_save` and `cdblock_state_load` give a board's state as bytes and take one back,
  for a host's save states ([states](#states)).
- `cdblock_add_write_stop` ends a run after a CPU write to a range, for a caller that waits on what
  the SH-1 writes, as a host waits on CR1..CR4 and its interrupt flags.

## Device timing

`CDBLOCK_DEVICE_TIMING` lets two devices act on their own, counted in instructions, so that a
caller can write a command and wait for the answer with no event of its own.

- The MPEG card pulses its video and audio data requests, TIOCA1 and TIOCA0, every
  `CDBLOCK_CARD_PERIOD` instructions, as a card that always has room does. The firmware's checks of
  the card wait for these edges.
- After each reset the card's video interrupt on TIOCB2 falls once, one to two periods after ITU2
  is set to capture that edge. The firmware's startup check waits for it.
- The transfer FIFO holds `CDBLOCK_FIFO_WORDS` words for either direction. The interface requests
  DMA channel 1 while the transfer is enabled and the FIFO can serve it, with room toward the host
  or words from it.
- The SH-1 reads the FIFO at the data port, whichever side wrote it.
- `cdblock_host_transfer` moves the host's words through the FIFO rather than on channel 1
  directly.

Both are behavioural, since the card's timing and the FIFO's control bits are not documented. Ymir
gives the FIFO's depth. The timing stands still while the CPU sleeps, and the caller's other device
events work as without it.

The transfer control register (`0x0a000002`) sets the transfer up. In the emulator's model bit 2
enables it, bit 0 sets its direction from the host, and bit 1 resets the FIFO. The bits are
unconfirmed on a real chip.

With or without device timing, the FIFO keeps its last `CDBLOCK_FIFO_WORDS` words by position, as
Ymir and Yabause model the chip. This is unconfirmed on a real chip.

- The FIFO reset empties the FIFO and moves both positions back to the start, keeping the words.
- The SH-1's read of the empty FIFO gives the kept word at the read position and moves it on.
- The firmware resets the FIFO before each transfer, which drops the words a transfer the host
  ended early left behind.
- Its startup test of the interface resets the FIFO between sending four words and reading them
  back, so it reads them from storage.

A host that holds an access to the data port until the FIFO can serve it asks `cdblock_host_fifo`,
which moves no words.

## The clock

`CDBLOCK_CLOCK` gives the board a system clock, φ, counted in cycles from reset. Each instruction
takes its cycles, and `cdblock_clock_advance` adds cycles without instructions, as time that
passes while the CPU waits.

An instruction's cycles follow its kind and the memory it uses:

- Its cycles run from its execution to the next instruction's, in pipeline slots (Programming Manual
  7.2 and 7.3). An instruction executes in the slot that fetches the second instruction after it.
  Its data access falls in the next slot, beside the next instruction's execution and the fetch of
  the third (Programming Manual Figure 7.6).
- A slot takes the states of its longest stage, one at least. A data access and a fetch with a bus
  cycle split their slot, which takes the states of both (Programming Manual 7.2.3 and 7.4.1).
- An access to a register, on-chip or outside, acts at its end, but a read of an on-chip module's
  register takes its value in the first state of its last bus cycle. The console's figures below,
  read from TCNT0, fit that together with the interrupt controller's 2 states.
- The states up to there pass with the instruction that makes the access, and the instruction after
  it shows that many fewer, down to 0. Their sum is the same.
- A bus cycle takes the states the bus state controller's registers give as last written (Hardware
  Manual 8.2), so code that rewrites them is followed, and before the firmware's setup the reset
  values apply. A longword on a 16-bit bus is two cycles.

  | Access | States | With the CDB105 firmware's settings |
  | --- | --- | --- |
  | On-chip ROM and RAM | 1, 32 bits wide | 1 |
  | On-chip registers | 3 | 3 |
  | Interface chip and the card's registers | 1, and WCR3's long wait for areas 0 and 2 | 2 |
  | Card ROM | 1, and WCR3's long wait for area 6 | 5 |
  | Buffer DRAM, in the open row | The column cycle, 1 or 2 by WCR1 | 2 |
  | Buffer DRAM, another row | DCR's precharge of 1 or 2, 1 for the row and the column cycle | 5 |

- The DRAM has one open row, the row of the last access to it, of the size DCR sets: 512 bytes
  with the firmware's settings. With RAS down it stays open across accesses to other areas. With
  RAS up any other access closes it, and without burst operation every access is a full one.
- Code in the DRAM or the card ROM fetches each instruction. From the on-chip ROM and RAM a fetch
  at a longword address brings the next instruction with it, whose own fetch then has no bus cycle
  and splits no slot (Programming Manual 7.4.2 and 7.4.3).
- So in on-chip memory a load of on-chip data takes one state at a longword address and two at a
  word address. On a console code in the on-chip RAM with four loads took 12 cycles with the loads at
  longword addresses, as long as register arithmetic alone, and 16 with them at word addresses. The
  rules give the same.
- A branch executes before its destination is fetched. BT, BF and TRAPA have fetched the two
  instructions after them by then (Hardware Manual 6.5.2), and a delayed branch and RTE their delay
  slot's.
- An instruction that uses the register the one before it loaded executes after the load's data
  access. That costs a state where no fetch's bus cycle splits the slot already (Programming Manual
  7.5). One that only writes that register does not wait, and no instruction waits after an LDC.L.
  On a console a BT after an LDC.L into SR does not.
- MULS, MULU and MAC.W keep the multiplier for three states, and an instruction that reaches it
  sooner waits: another multiply, MAC.W, CLRMAC, or an LDS or STS of MACH or MACL (Programming
  Manual 7.7.2).
- On a console, code in the buffer DRAM took 2.09 cycles for register arithmetic, 6.24 for a BT
  that branches, 3.12 for MULS.W back to back, 10.2 for a word and 12.2 for a longword loaded from
  another row. The rules give 2, 6, 3, 10 and 12.
- From host command `00` to its CMOK flag the CDB105 firmware takes about 1.73 cycles an
  instruction, and IRQ6's handler starts 15 cycles after the command.

An interrupt waits for the interrupt controller, and its entry takes its cycles:

- The controller takes 2 states to decide on an on-chip module's request, NMI and the user break,
  and 3 on an IRQ (Hardware Manual Table 5.5). The CPU takes the decision as an instruction starts to
  decode, in the slot before it executes, and accepts the interrupt in that instruction's place
  (Programming Manual Figure 7.95), outside a delay slot and not after LDC, STC, LDS or STS.
- So the boundary that accepts a request comes after it by the controller's states and that slot's,
  one state where the code and its data are in on-chip memory: 3 cycles or more, 4 for an IRQ. In
  the DRAM the slot takes its fetch's states.
- A request that ends before that boundary enters no handler.
- The end of an entry is a boundary as well: a higher request decided by then is accepted before
  the handler's first instruction.
- The entry takes 9 slots: its two pushes, its read of the vector, the fetches of the handler's
  first two instructions, and four with no bus cycle. That is 9 cycles with the stack, the vector
  table and the handler in on-chip memory, one more than TRAPA (Programming Manual Figures 7.93 and
  7.95). Each access and fetch takes the states of its memory and moves the DRAM's open row. An
  address error's entry takes the same.
- An illegal instruction's entry takes TRAPA's slots, with the fetches of the two instructions after
  it (Programming Manual Figure 7.97).
- An entry that ends SLEEP takes 3 states more. In SLEEP a run passes the request's wait by itself.
- On a console ITU0's compare match A, under a loop in the on-chip RAM with the stack and the
  vector there, reached a handler in the buffer DRAM in 18 to 20 cycles by the handler's read of
  TCNT0, and in 21 out of SLEEP. Under a loop in the DRAM both took one cycle more, and the wait
  reached the whole of the loop's BF, 6 cycles when it branches: 19 to 24. A vector in the DRAM's
  open row added 3 cycles and one in another row 9.
- The loop in the on-chip RAM lost 35 cycles to that interrupt, whose handler ends in a load and
  RTE, and 33 to a TRAPA with the same handler. The loop in the DRAM lost 37 and 35. The rules give
  each of these and of the figures above.

What takes no cycles, and what is unconfirmed:

- DRAM refresh and the bus cycles of DMA transfers, which also leave the open row as they are.
- The 2 to 4% between the rules and the console's figures is not modeled. Refresh is the likely
  part.
- Unconfirmed: the multiplier's states but for MULS.W back to back, the access times of the MPEG
  card's registers and ROM, the precharge in RAS up mode and without burst operation, and the two
  bus cycles of a longword in the on-chip registers' 16-bit half and of a word in their 8-bit half.
- Unconfirmed: the state in which a read of an on-chip register takes its value, of which the
  manuals say nothing.
- Unconfirmed of a loaded register, where the Programming Manual (7.5, printed 175) has a wait: none
  for an instruction that only writes it, and none after an LDC.L for any but a BT after one into
  SR. The manual names ADDC there.
- Unconfirmed: no second access for TST.B, which Programming Manual Figure 7.75 draws for it as for
  AND.B, OR.B and XOR.B.
- Unconfirmed of an illegal instruction's entry: the fetch of the second instruction after it. The
  Programming Manual (printed 249) says that it depends on the illegal instruction, and not how.
- Unconfirmed of an interrupt: the wait of an IRQ and of a user break on data, a fetch from the code
  SLEEP leaves as it wakes, which is this model's reading of the cycle code in the DRAM adds there,
  the 3 states out of SLEEP for an address error, and a request accepted at the end of another's
  entry.

`cdblock_run_cycles` runs with a budget in cycles. `cdblock_run`, `cdblock_run_from_stop` and
`cdblock_step` keep theirs in instructions.

The timers and the devices on the clock:

- Each ITU channel started in TSTR counts φ, φ/2, φ/4 or φ/8 as its TCR selects. The prescaler
  is taken to run from reset, so a channel's first count comes at the next multiple of its
  divisor. The manual does not give the prescaler's phase.
- A compare match happens as TCNT leaves the value of GRA or GRB. The counter clears in its place
  when CCLR selects that register.
- TCNT wrapping past `0xffff` sets OVF. A compare clear at `0xffff` sets none, unconfirmed: the
  manual says so only for a clear by input capture.
- A flag is set at the cycle of its count, and its interrupt waits from there.
- The clock stands still while the CPU sleeps, until the caller advances it, but for the wait of a
  request that ends the SLEEP.
- A compare match the caller raises with `cdblock_timer_compare` sets TCNT to the register's value
  and its flag, without counter clear or buffer transfer. With the clock on, the next count then
  matches again.
- SCI1's serial frames take their bit times ([the serial line](#the-serial-line)).
- `cdblock_clock_next` gives the cycles until the next event that can raise an enabled interrupt,
  the disc drive's next action, or the end of the wait of a request above SR's mask: the interrupt
  controller's states and the decode stage's. A caller that knows the CPU is idle can advance by
  that much instead of running instructions. The library never decides that by itself. Each subcode
  frame of a read is a drive action, 98 a sector period, whether or not flag 5 is enabled.
- The Python harness runs the idle loop through an event 4 cycles off or nearer, which may be the
  end of such a wait, and skips to any other.
- A channel started with an external clock, in phase counting, synchronous operation, or
  complementary or reset-synchronized PWM counts nothing and is a strict check.

## The serial line

SCI1 reaches the board's test pads: TxD1 on TP2, SCK1 on TP1 and RxD1 on TP3, the pad of PB10 that
is also the TEST input. `cdblock_test_pad` grounds or releases TP3, and `CDBLOCK_TEST_LOW` grounds
it when the board is made. A reset leaves the pad as it is.

With TEST grounded at reset the firmware reports its self-tests on SCI1, then runs a small monitor
that reads and writes memory over the line, instead of starting its kernel
([serial monitor](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/structure.md#serial-monitor)).
The report goes out clocked synchronous at 50,000 bit/s, and the monitor runs asynchronous at about
9470 bit/s.

Sending:

- Clearing TDRE after it read 1 moves TDR into an idle shift register at once and sets TDRE
  again. The byte is logged with SMR1, BRR1 and SCR1. With TE clear, TDRE stays set.
- On the clock a serial frame takes its bits at the rate SMR1 and BRR1 set, from the formulas of
  section 13.2.8: a start bit, 8 data bits, the parity bit when set and one or two stop bits, or 8
  bits in clocked synchronous mode.
- At 20 MHz, BRR1 `0x41` gives 9470 bit/s asynchronous, 21120 cycles a serial frame. BRR1 99 gives
  50,000 bit/s synchronous, 3200 cycles.
- A byte written meanwhile goes into the shift register as the stop bit goes out, or bit 7 in
  clocked synchronous mode. With TDR empty, TEND sets there instead, and a byte written after that
  goes as the serial frame ends.
- Clearing TE ends the serial frame. Without the clock a serial frame ends as it starts.

Receiving:

- The line's far end sends with `cdblock_serial_send`, which needs the clock. Its bytes go back to
  back, each in SCI1's asynchronous format and at its rate as they stand when the byte starts.
- A byte reaches RDR1 at its stop bit's middle, while TP3 is released, PB10 is RxD1 and the
  receiver is on.
- RDRF still set makes it an overrun, and a set error flag holds reception off until it is cleared.
  A byte RDR1 does not take is logged with the reason.
- `cdblock_serial_pending` gives the bytes the far end has yet to deliver. A reset drops them.

Unconfirmed on a real board:

- How soon an idle shift register takes TDR, which the manual does not give.
- A byte written after the stop bit or bit 7 started waiting for the serial frame's end. The manual
  loads TDR when the transmitter is idle and does not say when that is after its TDRE check.
- TEND's exact moment. The manual's text sets it as the stop bit or bit 7 starts, and its figures
  13.6 and 13.15 draw it inside that bit.
- RDRF at the stop bit's middle. The manual latches each bit at its centre and does not say when
  RDRF follows.
- The receiver's conditions taken at the sample. A real receiver first has to see the start bit, so
  TP3, PBCR1 or RE changed during a serial frame may lose or spoil it.
- A far end at SCI1's rate and format. A real one runs at its own nominal rate and format.
- A change of mode or rate while TE is set taking effect from the next serial frame. The manual has
  TE and RE cleared first, so what an SCI does then is not documented.

## The disc drive

`CDBLOCK_DRIVE_DISC`, or `cdblock_drive_select_disc` with a configuration, selects a drive that
answers the SH-1's link commands by itself on the clock, so a Saturn emulator needs only to run the
board. It needs `CDBLOCK_CLOCK`, and takes no turns or link steps from the caller. Its disc has one
data track from 00:02:00 (frame address 150) to the lead-out at 63:04:00 (283800), the latest Sega's
Disc Format Standard Specifications allow. `cdblock_drive_disc_tracks` gives other tracks and
lead-out: up to 99 tracks, each with its start and control/ADR byte.

Link frames:

- While a disc turns, every sector period, 1/75 s at single speed and half that at double, the
  drive starts a link frame with its report. Its strobes come a fixed number of cycles apart.
- A stopped drive with a disc keeps the sector period, unconfirmed.
- With the tray open, the drive looking for a disc or without one, a link frame comes every
  `idle_frame_cycles`: 16.626 ms by default, as a JVC ENR-013A starts them.
- Link frames go on in every state, so the SH-1 can always send a command.
- The drive starts paused at frame address 150 at double speed. Its first link frame comes a sector
  period after it is selected or the board resets, or `idle_frame_cycles` after with the tray open
  or empty.
- SCI0's transfers take their bits at the rate SMR and BRR set, 3200 cycles a byte at the
  firmware's 50,000 bit/s.
- A transfer still running when the drive strobes again, or ends the link frame, is logged as
  missed. The drive's byte changed under it, so the SH-1 receives `ff` and its own byte leaves the
  link frame. A link frame short of a byte carries no command.

Drive commands, each taking effect when its link frame ends:

- `03` reads the TOC, `09` seeks and pauses, `06` plays, reading sectors on from its frame address,
  `02` is the ring seek, `08` pauses, `04` stops, and `0a` and `0b` scan forward and backward.
- `05` (standby) stops as `04` does, and `0c` (open tray) opens the tray, which stays open until
  the caller closes it. What the two do in a real drive is unknown, so both are unconfirmed.
- Byte 10 at 1 or 2 sets single or double speed. Whether a real drive takes the byte as its speed
  is unknown, so this is unconfirmed.
- A command with a bad sum is logged and not obeyed, as is any command while the tray is open and
  any but `0c` while the drive has no disc or looks for one. An unknown command fails the board.

Seeks and reads:

- Seeks, reads and ring seeks report seeking for a fixed latency first.
- They reach past the lead-out up to frame address 449999 (99:59:74). Disc authentication's ring,
  from 299300 to 321349, lies past the default lead-out.
- A read lands a few frames before its frame address, 4 by default, and reads on into it. It never
  lands below 0 or in an unreachable sector.
- A TOC read, pause, stop, scan or tray opening during a seek leaves the position where the seek
  started, unconfirmed.

A track's index:

- For a seek or play to a track's index the firmware sends `09` or `06` with the track's start in
  bytes 1 to 3, the index in byte 4, the next track's start (the lead-out after the last track) in
  bytes 5 to 7 and the track in byte 8, all binary
  ([seek, read and pause](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#seek-read-and-pause)).
  It does so for an audio track at any index and for a data track at an index above 1. For a data
  track at index 0 or 1 it sends the frame address alone.
- CDB105 takes its target reached once a report's track and index are at or past the ones it asked
  for
  ([following the position](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#following-the-position)).
- With an index above 1 the drive goes to the first sector from the frame address in bytes 1 to 3
  on whose Q, of ADR 1, holds the track and the index, or later ones as CDB105 compares them: a
  later index of the track, or a later track. So with indexes 2 and 4 a play of index 3 starts at
  index 4, and the next track's pregap counts as past any index.
- It looks no further than the frame address in bytes 5 to 7, and without a match goes there, or to
  the one in bytes 1 to 3 if bytes 5 to 7 do not lie past it. A play whose range ends in the asked
  track then ends at once, and a longer one plays on from the next track.
- The drive finds the index as it obeys the command, then seeks as to any frame address. A play
  lands before the index and plays from it, so the sectors on the way are not played.
- An unreachable sector on the way ends the search there, and the seek never arrives.
- A sector without subcode holds no index above 1, so on a disc without subcode such a command goes
  to the next track's start. A data track rarely holds one either, so there too. An index of 0 or
  1, and other bytes 4 to 9, change nothing.
- The log's entry for such a command ends with where the drive goes: `index 2 of track 2 at 20200`,
  `past index 3 of track 2 at 20400, Q track 02 index 04` or `no index 5 of track 2, to 20600`. A
  subcode provider that fails the search leaves `the search for index 2 of track 2 failed`.
- Unconfirmed: how a real drive finds an index, whether it takes a later index or track for the one
  asked for, what it reports and plays on the way, how long it takes (here as long as any seek),
  and what it does without a match.

Reports:

- The TOC lists each track's start, then points A0 with the first track and disc type 0, A1 with
  the last track and A2 with the lead-out, over and over. A0 carries the first track's control byte
  and A1 and A2 the last track's, unconfirmed.
- A position report carries the Q the disc holds at the position, the ten bytes after its status:
  control/ADR, track, index, the time in the track, a zero and the absolute time. The Q is bit 6 of
  the sector's 96 subcode symbols, with a CRC. The drive reports it while it plays, scans or holds
  a position, whatever its ADR.
- The disc's subcode so gives its pregaps and indexes: in a pregap the Q names the coming track at
  index 0 with a time that counts down to zero in the pregap's last frame. CDB105 takes a play
  that reaches index 0 of a track of the other kind up again from that track
  ([playing, scanning and pausing](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#playing-scanning-and-pausing)).
- A sector without subcode, or whose Q fails its CRC, reports a Q built from the tracks: the track
  holding the position, its control byte, index 1 and the time in the track. Past the lead-out the
  track is `aa`. Index 0 counts down only before the first track, to zero in the frame before its
  start, so a disc without subcode has no pregaps between its tracks.
- Unconfirmed: what a real drive reports for a Q it cannot read, whether it reports a Q whose ADR
  is not 1 as it reads it, which Q a paused drive reports (here the Q of the sector it holds, in
  every link frame), what the Q holds past the lead-out, and which sector's Q a report carries
  against the sector at the decoder input (here the report after a sector carries the next
  sector's).
- The ring seek answers as Yabause's drive emulation does: status `b6`, report word `44f1` and bytes
  `09 09 09 09`. A provider set with `cdblock_drive_disc_ring_provider` can answer each seek
  instead, given its target, or fail the board.

Sectors:

- While reading, each sector period hands the sector at the position to the decoder input with
  decoder status 0. The drive raises its header flag and moves it on DMA channel 0, then reports in
  the next link frame.
- A sector the caller did not write with `cdblock_drive_disc_sector` has only a mode 1 header, and
  an audio one is silence. Audio sectors reach the decoder input as data sectors do.
- `cdblock_drive_disc_sector_state` makes sectors missing, unreadable or unreachable. A missing
  sector reads as nothing, and an unreadable one comes with a decoder status the caller gives. At
  an unreachable one a seek never arrives and a read loses its place, both reporting seeking.
- A sector provider set with `cdblock_drive_disc_sector_provider` serves the disc's sectors from
  the caller, past the lead-out too, as a Saturn emulator serves its disc image. It gets the 2352
  bytes the drive would read, the written sector, the sync pattern and a mode 1 header or an audio
  sector's silence, and may
  change them or fail the board. Missing sectors ask nothing.

Subcode:

- Each sector period the drive reads, it sends the sector's
  [subcode block](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/subcode.md#frames)
  to the interface chip: 98 frames, evenly spaced over the period, 7350 a second at single speed.
- Each frame sets the symbol word (`0x0a000018`) and raises decoder flag 5. The first frame of a
  block raises flag 6 with it. IRQ7 follows the enables the firmware wrote.
- `cdblock_drive_disc_subcode` gives a sector its 96 symbols in disc order, R to W in the low six
  bits of each byte and the Q channel in bit 6. A sector without any sends zeros.
- Frames 0 to 95 carry the symbols, each byte whole. Frames 96 and 97, the sync frames, leave the
  last symbol in the word.
- The stream runs on data reads as on audio, and for missing and unreadable sectors too. It stops
  when the drive leaves the read: a pause, seek, stop or scan ends the block being sent.
- A subcode provider set with `cdblock_drive_disc_subcode_provider` serves the symbols from the
  caller, under the sector provider's rules. It is asked for each sector the drive reports a
  position in, a paused drive's too, for each block the drive starts, once for a sector it reports
  and then reads, and for each sector a search for an index looks at. A drive that holds a position
  asks once for it, and again after subcode is written, a provider is set, the tray closes, the
  board is reset or a search looks at other sectors. It is asked for missing sectors too. The Q it
  gives also says whether the drive plays the sector as audio.
- Bit 6 of each symbol is the Q channel, which the drive reports over the link. The symbols go to
  the interface chip whole. The P channel is not used.
- The fed drive sends no subcode. Its caller raises the flags and sets the symbol word.
- Unconfirmed: whether a real drive streams while paused, seeking or scanning, whether the
  interface chip sets flag 5 while its enable is clear, where a block's first frame falls against
  the sector's header flag (here at the same time), what the sync frames carry, and what the symbol
  word holds above the symbol.

CD audio:

- `cdblock_set_audio_sink` gives the board a sink for the interface chip's digital audio output to
  the main board. It is called once for each audio sector the disc drive plays, with the frame
  address, the sector's 2352 bytes and the drive's speed, 1 single or 2 double. The bytes are 588
  stereo pairs of 16-bit little-endian samples, left first.
- The calls come a sector period apart at that speed. A read at double speed that runs into audio
  plays it at twice the rate.
- A sector is audio when its Q has the data bit clear in the control byte. A sector without a Q the
  drive can read follows its track's control byte. The subcode provider's Q counts as the disc's.
- Only sectors from the first track's start to the lead-out are audio, whatever their Q, so disc
  authentication's ring stays data.
- A pregap follows its Q. In a long pregap before a data track, the part whose Q holds the audio
  track's control byte is audio.
- The bytes are the written sector's or the sector provider's, and silence for a sector with
  neither. An unreadable sector's bytes come as they are.
- The sectors a play lands on before its frame address are muted. A paused, stopped, seeking or
  scanning drive plays nothing, nor one that reads the TOC, and a missing sector gives no call.
- The play goes on until the drive obeys the next command. On the default settings the drive plays
  one sector past the end of a play that the CDB105 firmware ends with its pause.
- An audio sector reaches the decoder input as well. The CDB105 firmware starts no sector delivery
  for an audio play, so DMA channel 0 takes none of it and the samples do not pass through the SH-1.
- Each sector played is logged with the speed, with a sink or without: 75 entries a second at
  single speed, which `cdblock_log_kinds` leaves out for a host that does not read them.
- A nonzero return from the sink fails the board. The sink runs inside the call that ran the
  drive. It may read the board with `cdblock_peek` and `cdblock_clock_cycles` and must not change
  it.
- The sink is the board's. It stays through a reset and when another drive is selected, a clone
  calls it too, and a failed board takes another.
- The board keeps no samples and applies no de-emphasis. PB6 is DEMP, which the firmware sets from
  the pre-emphasis bit of the track that plays.
- The fed drive has no audio.
- Unconfirmed: whether an interface chip register gates or mutes the output (none does here),
  whether an audio sector reaches the decoder input, whether a real drive is silent while it scans,
  and where a real drive starts and ends its audio around a play.

The tray and the disc:

- The drive starts with its tray closed and a disc in. `cdblock_drive_disc_tray` opens and closes
  the tray, and drive command `0c` opens it too.
- An open tray stops the drive where it is. It hands over no more sectors or subcode, reports
  status `80` and obeys no command until the caller closes it.
- `cdblock_drive_disc_present` takes the disc out or puts one in, and fails while the tray is
  closed. Taking the disc out clears its contents: the tracks, back to the one data track, and the
  sectors, subcode and sector states given. The providers stay with the drive.
- What the caller gives after taking the disc out is the new disc's. Given without that, it adds
  to the disc that is in.
- Closing on a disc starts the drive as it starts when selected, paused at frame address 150 at
  double speed.
- Closing on an empty tray reports status `12` in two link frames, then `02` while the drive looks
  for a disc for `search_cycles`, 3.2 s by default, then `83`, as a JVC ENR-013A does. The drive
  obeys only `0c` through all of it.
- The link frame due when the tray opens or closes keeps its time. The ones after it follow the new
  state's period.
- Every opening is reported in three link frames at the least, where a real tray stays open far
  longer. A tray closed sooner still reports status `80` in them, obeys no command and starts with
  the link frame after. For the caller the tray is closed from the call on.
- `cdblock_drive_disc_state` returns whether the tray is open and whether a disc is in as two
  bits, as the caller's calls and `0c` left them, or -1 when the drive is not the disc drive.
- The tray and the disc are the caller's, so these calls work on a failed board too.
- The tray and the disc stay through the board's reset, an open tray open, and a clone has both.
  A drive closed on an empty tray reports `83` from its first link frame after the reset, during
  its search too.
- The CDB105 firmware answers status `80` by dropping what it knew of the disc, raising DCHG and
  giving the host status 6, OPEN. After a close on a disc it reads the TOC again. After one on an
  empty tray it sends `03` for the `12`, which the drive does not obey, holds host status 0 while
  the drive looks, and gives the host status 7, NODISC, for status `83`
  ([tray and disc states](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#tray-and-disc-states)).
- A play the host asks for while the tray is open makes the firmware send `03`, which the open
  drive does not obey. The firmware keeps the request and carries it out on the disc the tray
  closes on. By then it has connected the drive to no filter, so that play's sectors reach no
  partition.
- While the drive reports no disc, a request the host makes of the drive makes the firmware send
  `0c`, which opens the tray here: a play (`10`), `11` and `04` without its reset bit among them.
  The host status goes from 7 to 0 and, with the report of the open tray, to 6.
  `cdblock_drive_disc_state` shows the tray open, and the caller closes it again. `02` sends the
  drive nothing.
- The firmware takes no report from the staging of a drive command of its own until the link frame
  after the one that carries it
  ([report handling](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#report-handling)).
  An opening reported once or twice can fall to that, which is why the drive reports it three
  times: the firmware then sees a disc changed in one go with one such command on its way. Two of
  them in quick succession are not tested.
- A JVC ENR-013A sends zeros after the status in reports `80`, `83`, `12` and `02`, and reports an
  open tray from its first link frame after power-on, as this drive does. The two link frames of
  `12` and the defaults of `idle_frame_cycles` and `search_cycles` are that drive's, unconfirmed
  for others.
- Unconfirmed: whether a drive reports its open tray from its first link frame after a reset, and
  what one closed on an empty tray reports after a reset. Also the reports a real drive sends after
  its tray closes on a disc, their order and how long each lasts: here the first link frame after
  the close, or after the opening's three, already reports paused. And what a drive obeys with its
  tray open, without a disc or while it looks for one, and what `0c` does in a drive whose lid
  opens by hand.

The landing:

- A sector reaches DMA channel 0 as it arrives. The CDB105 firmware arms the channel only after the
  first two sectors of a read, and counts up to the frame address it asked for.
- The landing gives it those sectors. With `landing_frames` at 0 the first two sectors pass before
  the channel is armed, so it misses that address and sends the read again, giving the host status
  8, RETRY. It sends the retries from the same frame address, then from earlier ones, and the
  fourth try starts early enough to reach it
  ([ranges in theory](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#ranges-in-theory)).
- The default of 4 frames is the landing of Ymir's drive emulation, a guess for stability and
  speed. Where a real drive lands is unconfirmed.

The other reports follow what the firmware accepts. The timing defaults count the SH-1's 20 MHz
clock. `idle_frame_cycles` and `search_cycles` are a JVC ENR-013A's (above). The others are
guesses: 4000 cycles between strobes, above the 3548 that a byte's 3200 and the SH-1's answer 348
cycles after the strobe need, 1/15 s to seek, 15 frames a period while scanning, and a read landing
4 frames early. A real drive's other timing and answers are not confirmed. The log holds each command but 00, Null, and each report, sector and audio
sector. A link frame
the SH-1 did not answer in full carries no command, and the link logs the strobes it missed.

Not modeled: the drive's final byte asking for a repeat, which is always `00`, statuses `81` and
`82`, which this drive never sends, the TOC end report, a second session, the lead-in's own Q, and
the decoder's handling of audio and its status bits beyond the one the caller gives.

Bit 3 of a report's status, whose meaning is unknown, is always clear. Disc authentication sets its
30-track flag only for a TOC of exactly 30 tracks whose lead-in reports are at least a quarter with
the bit set and a quarter with it clear
([request](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/disc-authentication.md#request)).
Here the flag never sets, so a `SEGASYSTEM` disc never opens the any-ID gate that the flag adds to
its result
([classification](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/disc-authentication.md#classification)).

## States

`cdblock_state_size`, `cdblock_state_save` and `cdblock_state_load` give a board's state as bytes
and take one back, so a host can keep the CD block in its save states.

```c
size_t size = cdblock_state_size(board);
uint8_t *state = malloc(size);
cdblock_state_save(board, state, size);
/* the board runs on */
if (cdblock_state_load(board, state, size) != 0) puts(cdblock_last_error(board));
```

What a state holds:

- What a run depends on: the CPU, the RAM, the buffer, the on-chip modules, the interface chip, the
  MPEG card with its memory, the drive link, the serial line, the drive, the clock and the
  instruction count.
- The disc drive's disc: the tracks, the sectors, subcode and sector states given, the tray and
  whether a disc is in. A disc served through the providers adds little. The fed drive's state has
  the link frames and sectors still queued.
- A failed board's state loads as failed, with the text `cdblock_last_error` gave when it was saved.
  Loading the state of a board that had not failed ends a failure, as a reset does.

What it leaves out:

- The ROMs, `cdblock_set_lenient`, the stops, write stops, code ranges and write areas, the log with
  its kinds and watches, coverage, the trace, the drive's providers and the audio sink.
- A load leaves the board's own of each in place, so a host sets its providers and sink once.
- A board without a card has no card state. What `cdblock_card_memory`, `cdblock_card_push_status`,
  `cdblock_card_set_picture` and `cdblock_card_set_indexed` were given there is not saved.

The bytes:

- A state starts with its size and the CRC-32 of the rest. Then it names what it was saved from:
  the ROM and the card ROM by their CRC-32, the options and the drive with its settings.
- It takes about 530 KB, and about 1050 KB with an MPEG card, whose memory is 512 KB. The size
  follows what the board holds, so ask `cdblock_state_size` before each save.
- The bytes are the same on every platform, and a board that loads a state saves the same bytes
  again.

Loading:

- Make the board as it was made for the save, select the same drive with the same settings, then
  load.
- A load refuses a state whose size or CRC-32 does not fit its bytes, one saved from a board that
  differs in what the state names, and one with a field outside its range.
- A refused state leaves the board as it was, not failed, with the reason in `cdblock_last_error`.
- The range checks keep a made-up state from taking the board outside its memory and tables. They
  do not make it a state a run leads to: the board goes on from what it was given, as from memory
  contents a caller poked.
- A disc drive that holds a position does not ask the subcode provider again after a load: the
  state holds the subcode it took last.
- Save and load between calls, not inside a provider or the audio sink.

In the Python harness `Board.save` returns the bytes and `Board.load` takes them.

## Checks

Always on: unmapped accesses, writes to the mask ROM or the card ROM, instruction fetches from
anywhere but the mask ROM, the buffer, RAM and a card's ROM, and through `cdblock_bus_read` and
`cdblock_bus_write` misaligned accesses and longwords in the 8-bit module space. The CPU's are
address errors, as is a fetch from the on-chip modules. A real board goes on past an unmapped
access or a write to ROM, but how is not known yet, so the board fails there rather than guess.

Strict unless `cdblock_set_lenient` is set:

- PCs outside the code ranges the caller declares.
- CPU writes to RAM and the buffer outside the areas the caller declares.
- Reads of registers the library does not model.
- With device timing, data port writes while the FIFO is full.
- With the clock, an ITU channel started in a mode the library does not model.
- SCI0 transferring outside clocked synchronous mode on its internal clock.
- SCI1 sending or receiving in a mode the library does not model.
- Access widths the manual disallows, such as a word access to a byte-only ITU register.
- With an MPEG card, a card memory command other than the five the firmware uses.

A check with no ranges declared is off. A strict failure ends the run with `CDBLOCK_EXIT_ERROR`
and the board needs `cdblock_reset`. Lenient logs each as a violation, and an unmodeled read returns
the register's last written value, or 0 for the card's picture and indexed registers when the caller
has set no word there.

A failed board, by a check or a drive error, refuses runs, clock advances, bus accesses and device
events until its reset, as the state the error left is not a real board's. Queries still work, to
see what happened, and so do the state functions.

## Layout

| Folder | Holds |
| --- | --- |
| `include/`, `src/` | The library: the C API in `cdblock.h`, its functions in `api/`, the hardware in `cpu/`, `sh7034/`, `board/` and `drive/`, and the saved state's bytes in `state.h` |
| `tests/emulator/` | The library's tests, hand-encoded SH-1 programs that need no ROM (`make test`) |
| `cdblock/` | The [Python harness](#the-python-harness): the library's binding and the harness on it, with a profile for each known revision |
| `examples/` | Card extensions in SH-1 assembly and the scenarios that run them ([examples](examples/README.md)) |
| `scripts/` | `payload/payload.py`, the extension payload encoder and decoder, which also shows a card ROM's code and finds disc extensions in disc images, and `ring/`, which replays disc authentication's checks and builds the ring's sectors |
| `tests/firmware/` | The [firmware tests](#firmware-tests), on dumps you supply (`make firmware-test`) |
| `tests/speed.py` | The library's [speed](#speed) on fixed runs, alone or beside another build's (`make speed`) |
| `dumps/` | The dumps you supply ([dumps/README.md](dumps/README.md)) |

## Building

GNU Make and a C++20 compiler (GCC 11 or later, Clang 14 or later).

```
make                 # build/libcdblock.a and the shared library
make test            # the tests under AddressSanitizer, UBSan and libstdc++ assertions
make sanitized       # the shared library under the same sanitizers, in build/sanitized/
make firmware-test   # the shared library, then the firmware tests on the dumps in dumps/
make speed           # the shared library, then its time for an instruction on fixed runs
make format          # the C and C++ sources through clang-format 23, in place
```

Warnings are errors, with `-Wall -Wextra -Wpedantic`, the conversion and shadowing warnings and
more.

On Windows build with MSYS2 or w64devkit. The DLL links libstdc++ and libgcc statically, so it
loads without them. MinGW has no sanitizers: run `make test SANITIZE=0`.

The `Dockerfile` builds what the harness needs without a local toolchain, on x86-64:
`libcdblock.so` with GCC 14 and `cdblock.dll` with llvm-mingw into `build/`, and GNU binutils 2.47's
`as`, `ld` and `objcopy` for `sh-elf`, which assemble card code, into `build/binutils/linux/` and
`windows/`. The libraries link the C++ runtime statically. The Linux files need glibc 2.38 or
later, the Windows ones the Universal C Runtime of Windows 10 and later. On macOS build with
`make`.

```
docker build -t cdblock-build .
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build                            # Windows, PowerShell
```

The Windows build compiles and links the tests in `tests/emulator/` too, against llvm-mingw's
libc++, so code that builds with GCC's libstdc++ alone fails there. They do not run in the image.
`build-cdblock linux` or `build-cdblock windows` after the image's name builds one platform.

The image has clang-format too, so a `make format` needs no local copy:

```
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build make format   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build make format                            # Windows, PowerShell
```

The tests run in it the same way, under the sanitizers:

```
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build make test   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build make test                            # Windows, PowerShell
```

Its objects go to `build/sanitized/` in the mounted folder, where a sanitized build outside the
image would take them for its own. Run `make clean` before that build.

It has clang-tidy as well, with its checks in `.clang-tidy`. On Linux and in PowerShell alike:

```
docker run --rm -v "${PWD}:/src" cdblock-build sh -c 'clang-tidy --quiet src/*.cpp src/*/*.cpp tests/emulator/*.cpp -- -std=c++20 -Iinclude -DCDBLOCK_BUILD -stdlib=libstdc++ --gcc-install-dir=/usr/local/lib/gcc/x86_64-linux-gnu/14.4.0'
```

MSVC builds the library and the tests too, without Make, from Visual Studio's Developer PowerShell
opened for x64 (`-Arch amd64`), into `build/msvc/`. Warnings are errors at `/W4`, without C4310,
which a cast that takes a constant's low byte raises. The DLL links Microsoft's C and C++ runtime
statically.

```
$flags = '/nologo', '/std:c++20', '/permissive-', '/utf-8', '/EHsc', '/W4', '/wd4310', '/WX', '/O2', '/MP', '/D_CRT_SECURE_NO_WARNINGS', '/Iinclude'
New-Item -ItemType Directory -Force build\msvc\lib, build\msvc\tests | Out-Null
cl $flags /DCDBLOCK_BUILD /LD /Fobuild\msvc\lib\ /Febuild\msvc\cdblock.dll (Get-ChildItem src -Recurse -Filter *.cpp).FullName
cl $flags /Fobuild\msvc\tests\ /Febuild\msvc\tests.exe (Get-ChildItem tests\emulator -Filter *.cpp).FullName (Get-ChildItem build\msvc\lib -Filter *.obj).FullName
```

A CMake project (3.16 or later) can add this directory instead. `add_subdirectory` gives the static
library target `cdblock`, alias `cdblock::cdblock`, with `include/` public. It builds the library
alone, without the Makefile's warning flags.

The tests in `tests/emulator/` run hand-encoded SH-1 programs and need no ROM.

## The Python harness

The `cdblock` package drives the library through ctypes. It needs nothing beyond Python's standard
library. It loads the shared library from `build/`, or the file `CDBLOCK_LIB` names. The commands
here run from this folder.

`cdblock.board.Board` is the C API as a Python object. This boots CDB105 to its idle loop and reads
its answer to host command `01`, Get Hardware Info:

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

`python -m cdblock` runs a dump as a Saturn would and prints a transcript: each command and its
answer, the interrupt flags the SH-1 set, the words and sectors moved and the instructions each
step took.

```
python -m cdblock --firmware dumps/cdb105.bin --card dumps/mpeg-card/vcd.bin
```

- Without a scenario it boots the firmware and, with card code, loads it through host command `E0`
  (Authenticate Device) subcode 1, turns it on with `93` (Initialize MPEG) and asks `01` (Get
  Hardware Info) for the MPEG version. A scenario is a Python file run with the booted board
  ([examples](examples/README.md)). It finds `host`, the `cdblock.host.Host` that booted it,
  `board`, `extension`, the card code given or None, `profile`, the revision's profile module or
  None, and `drive`, the `cdblock.disc.Drive` with the disc of `--disc` or `--disc-extension` in it
  or None, already defined.
- `--disc SHEET` puts the disc of a cue sheet in the drive after the boot ([disc images](#disc-images)).
  Without a scenario the run then makes disc authentication, `E0` subcode 0 into partition 5, and
  prints the result `E1` gives with what it says. The check comes before the card's steps: the
  firmware rejects `E0` while a card is on, and an accepted disc clears a card's code
  ([lifecycle](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/lifecycle.md)).
  The run exits with 0 whatever that result, with 1 when a step fails, and with 2 before the boot
  for a sheet the harness refuses or a dump of no known revision.
- `--disc-extension CODE` puts disc extension code, in `--extension`'s three forms and linked at
  `0x09075800`, on a blank disc the firmware accepts, whose header names it
  ([disc extensions](#disc-extensions)). It does not combine with `--disc`, whose image carries its
  own. Without a scenario, a run whose disc names an extension also prints the CD block revision
  `01` gives after the check and the link transfers the SH-1 missed. When `01` then reports a card
  on a board without one, the run sends `93` as it does for a card.
- `--extension` takes card code as `.s`, assembled with the binutils `CDBLOCK_BINUTILS` names, the
  first of `sh-elf-` and `sh2eb-elf-` on PATH or the Dockerfile's in `build/binutils/`, as `.elf`
  or as `.bin`, and encodes it into a card ROM. `--card` takes a card ROM already encoded.
- `--trace FILE` writes every instruction the SH-1 runs to FILE.
- In the transcript, `words` counts the words a transfer moved through the FIFO, on the `06` step
  that ends it. `sectors` on that step is the transfer's sector count as its command gave it, and
  on a `cdblock.disc` drive step the sectors the drive handed over.
- A dump of CDB104, CDB105, CDB106 or YGR022, known by its SHA-1, runs strict with its profile: its
  code ranges, and the idle loop where the host lets the clock skip ahead while the firmware
  waits. Any other dump runs lenient.
- `cdblock.disc` puts a disc in the disc drive for a known revision, with disc authentication's
  ring built from the dump's own tables. Its drive opens and closes the tray and changes the disc
  while it is open. A track of its disc takes a pregap and index marks, each written as the Q of
  its sectors.

### Disc images

`cdblock.disc.Image` is a disc read from a cue sheet, for the harness's drive:

```python
from cdblock.disc import Drive, Image

drive = Drive(host)
drive.insert(Image("game.cue", rom))
```

- `Image(sheet, rom, seeks=None, logo=...)` is a `Disc`, for a known revision as any disc. Its
  tracks, pregaps, index marks and lead-out come from the sheet, and its Saturn header is the
  image's own. Disc authentication's ring lies at every check position, built from the dump's
  tables, and `seeks` and `logo` work as on any disc.
- The sheet's commands: `FILE` with `BINARY`, one or more, each path relative to the sheet and an
  absolute one as it is. `TRACK` of `MODE1/2352`, `MODE2/2352`, `MODE1/2048` or `AUDIO`, numbered
  from 1. `INDEX`, `PREGAP`, `POSTGAP` and `FLAGS`. `REM`, `CATALOG`, `ISRC`, `TITLE`, `PERFORMER`,
  `SONGWRITER` and `CDTEXTFILE` are passed over.
- The first file's first sector is frame address 150, and each file follows the one before it. A
  track starts at its `INDEX 01`, and the lead-out where the last file ends, after the last track's
  `POSTGAP`. A sheet holds no lead-out, so where the imaged disc's started is not known.
- The frames from `INDEX 00` to `INDEX 01` are the track's pregap, read from the file. A `PREGAP`
  adds frames no file holds before them and moves what follows on by its length, as a `POSTGAP`
  does after its track. Those frames read as the drive's own: a mode 1 header, or silence in an
  audio track.
- An `INDEX` of 2 or more is an index mark.
- Every frame from 150 to the lead-out holds a Q, as on a pressed disc: its track's control/ADR
  byte, the track, the index, the time in the track and the absolute time. In a pregap the index
  is 0 and the time counts down, as `Disc.pregap` has it. A sheet holds no subcode: the Q follows
  the sheet, and R to W are zeros.
- A pregap of the first track holds the Q of track 1 at index 0. Its frames never play as audio,
  as no frame before the first track does in the disc drive. Unconfirmed: whether a real drive
  plays them.
- A `PREGAP` of the first track moves its file on from frame address 150, as any `PREGAP` does.
  With `PREGAP 00:02:00` there a disc's Saturn header lies at frame address 300, not 150, and disc
  authentication ends with result 2.
- A data track's control/ADR byte is `41` and an audio track's `01`. `FLAGS` adds `10` for `PRE`,
  `20` for `DCP` and `80` for `4CH`, and nothing for `SCMS`.
- A sector of 2352 bytes passes as the file holds it, its header unchecked. A `MODE1/2048` sector
  gets the sync pattern, its frame address in BCD and mode 1. Its EDC and parity are zeros.
- The sectors and the Q reach the drive through its sector and subcode providers as it reaches
  them. The drive sets them as the image goes in, in place of any the board had, and drops them
  as it leaves. An image so adds nothing to the board or to a saved state, and a board that loads
  a state has no image until one goes into its drive.
- What a test writes on the disc lies over the image: `write`, `write_audio`, `write_subcode`,
  `missing`, `unreadable` and `unreachable` work as on any disc. Subcode written outside the
  pregaps and index marks stays whole, and inside them takes their Q in bit 6.
- The files are opened to read, never written, and stay open until the image's `close`.
- `SheetError` refuses a sheet, with the sheet's name and line in the message:
  - a file that is missing or holds no track, and another file type
  - another track type or command, a command with another count of values, and a time that is
    not `MM:SS:FF`
  - tracks out of order or more than 99, a `TRACK` before any `FILE`, and a track without
    `INDEX 01`
  - an `INDEX`, `PREGAP`, `POSTGAP` or `FLAGS` outside a track
  - a `PREGAP` that is repeated or comes after the track's indexes, and a `POSTGAP` that is
    repeated or comes before its `INDEX 01`
  - a `FLAGS` without a flag or with one other than `PRE`, `DCP`, `4CH` and `SCMS`
  - a file whose tracks differ in sector size or whose size is no multiple of it
  - indexes out of order, over 99 or past their file's end, and a file whose first index is not
    at `00:00:00`
  - a second session
  - an image that reaches frame address 299,300, where the ring starts
  - a sheet without a track, by the sheet's name alone
- A second session, other image formats, subcode files and the lead-in's own Q are not read.

### Disc extensions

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

- `extension.from_disc_code(path)` takes the code as `.s`, `.elf` or `.bin`, linked at
  `0x09075800`, and encodes it with `payload.py`. An ELF file gives the ranges of its executable
  sections, and plain code the whole disc extension area, `0x09075800..0x09077bff`.
- `Disc.extension(extension, frame_address)` writes the payload in mode 1 sectors from
  `frame_address` on and sets the header's two fields, the frame address and the encoded length.
  An `Image` takes none: its header names its own.
- `Disc.named_extension()` gives what the header names, as the firmware finds it: the frame
  address, the encoded length and the code's ranges, none for a payload the loader does not keep.
  `Drive.named` has it for the disc in the drive.
- As a disc goes in, through `insert` or `change`, a board with code ranges declared gets the
  extension's too. With no card on the board the expansion area, `0x0907b000..0x0907ffff`, is
  declared with them, where a disc extension's bootstrap installs card code
  ([disc bootstrap](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/mechanisms.md#disc-bootstrap)).
  Code an entry puts anywhere else is the scenario's to declare, as `examples/module.py` declares
  a module's.
- The firmware decodes the extension and calls its entry with interrupts masked, so the SH-1
  leaves the drive's strobes unanswered meanwhile. `Drive.authenticate` returns `result`, the word
  `E1` gives, and `missed`, the link transfers missed from the extension's first sector on. Those
  do not fail the step. A transfer missed before that sector does, as any does on a disc that
  names no extension.
- Unconfirmed: what a real drive does with a strobe left unanswered, and what the firmware takes
  from the link after them. The disc drive drops the byte and goes on with the link frame.
- With a card on the board the disc is checked first and the card loaded after it. The expansion
  loader then calls the disc extension's callback before the card's entry, when the disc
  extension's byte `+0x45` is above the card code's `+1`
  ([expansion extension loader](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#expansion-extension-loader)).
- [`examples/bootstrap-disc-extension.s`](examples/README.md) is a disc extension that installs a
  card extension with no card in the slot, with a scenario for a board without a card and one for
  a board with one.

[`payload.py`](scripts/payload/payload.py) encodes and decodes extension payloads and card ROMs.
`show` gives what the expansion loader makes of a card ROM, and with a CD-block dump the entry
table as the known cards' entry point leaves it. `scan` reads the Saturn header of disc images as
disc authentication does and gives what the disc extension loader does with its extension fields.
It takes the lead-out as the image's end, where a pressed disc's may lie further on.
In [`scripts/ring/`](scripts/ring/), `ring.py` replays disc authentication's checks and `make.py`
builds the sectors they read. Both print positions as MM:SS:FF and as an LBA, the frame address
less 150.

## Firmware tests

`make firmware-test` builds the shared library and runs `tests/firmware/` on the dumps in `dumps/`
([dumps/README.md](dumps/README.md)). It runs `python3`: give `PYTHON=python` where the interpreter
has that name, as on Windows.

- `decoder`: the firmware's payload decoder on 147 cases from its equations, on each revision.
- `encoding`: `payload.py` on the same cases, round trips, and each known card's code encoded back
  to the payload in its ROM, its length word and payload byte for byte.
- `scripts`: `ring.py` on its example files but `sectors.txt`, which needs a disc image, and
  `make.py`'s sectors, and `payload.py`'s card ROM and back, its `show` on a card ROM it builds and
  on each known card, and its `scan` on disc images the test builds, through their command lines.
- `package`: `python -m cdblock` on each revision with no card and with each card, sectors put and
  got, the lifecycle and module extensions as source, ELF, plain code and card ROM, the command
  line, the R-W subcode of an audio play through `20` (Get Subcode), an audio play's sectors at the
  audio sink, the tray opened, closed on
  another disc and closed on none, a disc changed in one go, a board booted without a disc or with
  its tray open, the host's requests in those states, reads that run into the pregap of a track
  of the other kind, plays and a seek to an index of an audio track, a state saved during a
  read and loaded into a new board, and a [disc extension](#disc-extensions): the bootstrap
  example as source, ELF and plain code through `--disc-extension` on each revision, its two
  scenarios, an instruction outside the code its disc declares, a link transfer missed before the
  extension and a disc with an extension put in through the tray.
- `authentication`: disc authentication on the disc drive at the edges of the drive timings the
  firmware accepts, and on discs that fail it.
- `image`: [disc images](#disc-images) the test builds: their tracks, sectors and Q against the
  sheet, each sheet refused, and on CDB105 the TOC and disc authentication, sectors read through
  `10`, an ISO 9660 volume's root and files through `70` to `74`, audio plays, a read into a
  pregap, sectors written over an image, a tray closed on another image, a saved state's size, an
  image whose header names a disc extension and `--disc` on the command line, there also with an
  image that carries the bootstrap example as its extension.

Twenty-five more run one area of the firmware's code each, with the events given by the test one at
a time. A run is allowed its area's code, and the memory and the device registers that code writes,
and each case's end and instruction count are pinned, with the area's instructions the cases
reach. Two are special cases: `startup` is held to its code alone, and `idle` has no area and
pins the state at the idle loop. A case's record says whether it runs from reset or enters a
routine at its address. They run on CDB104 and CDB105, which share a layout. CDB106 and YGR022
are left out: part of their code is at other addresses.

- `startup`: reset to the first task, to the serial monitor with TEST grounded, read faults at
  each of the self-tests' loads, each mask of the startup card test, the ROM sum and the task
  record setup.
- `idle`: reset to the idle loop, the state `messages` and the tests from `commands` on start from:
  the CPU's registers and the SHA-1 of the on-chip RAM and of the buffer RAM there.
- `locks`: the lock services, `TRAPA 0x2a` and `TRAPA 0x27`: a lock taken, released, asked for
  while held and released to a waiting task, and a TRAPA through a vector table VBR points at.
- `scheduler`: the selection from each ready chain, the requeue of the running task, the dispatch
  of a task in each state, and two tasks passing a lock between them.
- `messages`: the message services no ROM code calls: send and reply, post and raise, the lock
  attempt and `TRAPA 0x2c`, called by task code the test puts in the buffer RAM and compared with
  a model of the services at each call.
- `loaders`: the disc extension's preparation, collection and installation and the expansion
  extension's load from the card's ROM. The payload decoder's outcome is declared, except where
  it runs on a payload of zero bytes and turns it away.
- `header`: the disc header's parser: a header recognized or turned away, the saved ID, the
  retries, and the disc extension's preparation from the fields the parse keeps.
- `tasks`: the first seven tasks' setups after reset, a task's wait for a message and its resume
  with one, and the initializers the setups call.
- `task5`: task 5's setup with its accesses to the device registers, and the two routines of its
  queue.
- `task6`: task 6's setup with the first buffers of the buffer RAM, task 14's registers and the
  idle loop.
- `task8`: task 8's setup, its wait and the dispatch of a message through each entry of its
  table.
- `commands`: a host command through IRQ6's handler: `ff`, `05`, `00` with each form of the
  status, IRQ6 against the mask, and the handler's message post.
- `transfer`: the TOC through `02` and the Q record through `20` over DMA channel 1 with `06`
  ending the transfer, and sectors put with `64` and got with `61` at each sector length, with
  `62` deleting sectors under a transfer.
- `group_e`: `E0`, `E1` and `E2` from the idle state and with the drive's status, the TOC and the
  card's flags set, task 7's part of the disc check up to its sectors, its timeout, tasks 7 and 9's
  dispatches, and the timer services on ITU4.
- `sector`: a sector's delivery through the filters, the decoder queue, the slots of a partition,
  their release, the free pool and the connections, and task 6's ring seek reports and message
  dispatch, each routine entered on its own.
- `sectordata`: the sector lengths `60` sets, `61` to `64` through task 12, the checks each makes on a
  request, and the handlers groups 6 and 7 lead to.
- `buffer`: groups 4 and 5 with `65` to `67`: the filters, the connections and the partitions set,
  read and searched, sectors copied and moved, also with another command on the way, compared after
  each step with a model of the buffer. One case, `52` during a move, stops before the firmware reads
  past the buffer, where no device answers and the library ends the run ([checks](#checks)).
- `playback`: `01` to `04`, `10` to `12` and `20` with the drive started from its reports: each
  drive command, the drive states it goes through, and the gate that holds data commands back
  while a transfer is open.
- `read`: a data track read through sector pulses, DMA channel 0 and the decoder's status, with
  `30` to `32`: the delivery gate, the approach, retries, the forms of mode 2, a full buffer and
  sectors that arrive while task 1 corrects one.
- `filesystem`: `70` to `75` on ISO 9660 discs the test builds: the root through the volume
  descriptor, directories past the table's 254 files, XA fields, a second session, files read whole,
  from an offset and interleaved, and reads ended part way. The table is compared with a model.
- `correction`: task 1's correction of mode 1 and mode 2 form 1 sectors with their EDC and parity and
  errors the test puts in, each corrected slot, pass and result word compared with a model.
- `subcode`: the R-W subcode of an audio play: the interrupt that collects its packs, with symbol
  errors, lost and late frames and block starts out of place, task 2's decoding and `20` sending the
  packs, compared with a model after each frame. The model leaves out packs with a symbol of more
  than six bits: there one case takes the firmware's result and requires a failure.
- `disc`: the disc check from `E0` to its result: the header scan, the four seeks with the drive's
  answers at the limits the check accepts, and the ring's sectors against the logo in the ROM. The
  positions and the logo comparison are compared with `ring.py`.
- `extension`: a disc extension the test assembles, read from the disc, decoded and entered, or
  turned away, its vector table and its task hook at work, kept through `04` and a failed request
  and cleared by the next accepted disc.
- `drive`: task 6 and the drive link: frames and single strobes with their errors, startup up to
  the first pause, the messages, the drive's reports in each drive state but the error state, the
  TOC, the play range and the status words.

The run first names each dump that is missing or not the known one, then each test runs what the
dumps there allow. The cases with an extension need the binutils `--extension` uses. Results go to
`build/firmware-tests/`. `DUMPS=DIR` takes the dumps from another folder and
`TESTS="decoder encoding"` runs some of the tests. Without Make, `python -m tests.firmware` runs
them on the library `build/` holds, however it was built, with `--dumps DIR`, `--out DIR` and the
tests' names. `make test` needs neither Python nor dumps.

`decoder`, `package`, `image` and the area tests keep the figures they pin in
`tests/firmware/pins/`, a file for each result. A change to the library that moves one brings the
file rewritten by `python -m tests.firmware --write-pins` with the test's name, which prints each
figure that changed. A test that skipped something keeps the file's figures its run did not give.

## Speed

`make speed` builds the shared library and prints the time it takes for an instruction on fixed runs,
with each run's instructions and cycles. The clock is on in all of them. `PYTHON` and `DUMPS` work as
for the firmware tests.

```
make speed                                      # this tree's library
make speed BASE=../main/build/libcdblock.so     # beside another build of it
```

- `ram-plain` and `buffer-plain` are a loop of register instructions with no firmware, in the on-chip
  RAM and in the buffer DRAM. `ram-data` and `buffer-data` have two loads and two stores a pass, and
  `ram-checked` and `buffer-checked` run that loop with 241 code ranges and 17 write areas declared.
- `idle`, `read` and `job` need the CDB105 dump and are skipped without it: the firmware's idle loop,
  a double speed read with the host taking the sectors, and the decompress example's job, which
  needs the binutils `--extension` uses.
- Only the time inside the library's calls that run the board counts, not the Python between them. The
  cost of a call from Python counts with it: `read` makes one about every 13 instructions, so a
  slowdown in the library shows smaller there than in the other runs.
- A figure is the least of a run's 16 repeats, each on a new board in a new process, as what disturbs a
  repeat only adds time. A repeat that executes other instructions or passes other cycles than the
  one before it fails the run.
- With `BASE` each repeat times both libraries, one after the other. A run more than 5% slower than
  the base's is named after the table, and does not fail. A base without one of the functions the
  Python binding declares is not compared.
- Figures from two machines do not compare. On Windows two copies of one DLL can sit 20% apart in
  every process, so compare builds in the Docker image there.
- `python -m tests.speed` runs it on the library `build/` holds, with `--dumps DIR`, `--base LIB`,
  `--repeats N` and the runs' names.

On a pull request the `speed` job in `.github/workflows/verification.yml` compares the change merged
into its base with the base alone, both built and timed on the same runner. It has no dump, so only
the loops run. The table is on the run's page, and each run more than 5% slower is a warning on the
pull request's checks. A base it cannot compare with is a notice there. A slowdown does not fail the
job, and no other job or merge waits for it.

## Licence

BSD-3-Clause ([LICENSE](LICENSE)). `src/cpu/instructions.cpp` derives from MAME and is
BSD-3-Clause under its authors' copyright ([MAME-NOTICE.txt](MAME-NOTICE.txt)). The manuals and the
other emulators whose models the library follows are credited in [CREDITS.md](CREDITS.md).
