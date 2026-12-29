# Internals

How the library's code fits together, for reading or changing it.

`Board` is the library. The C API in `src/api/`, a file for each group of its functions, is a thin
layer over it. Each part below belongs to one board and reaches the others through it.

| Part | Holds | Reaches the board through |
| --- | --- | --- |
| `Board`, `src/board/board.h` | ROM, RAM, buffer DRAM, the address decode, coverage and the parts below | |
| `Sh1`, `src/cpu/` | CPU state, the instruction loop, exception and interrupt entry | `Sh1Port`: memory accesses and hooks at each instruction |
| `Pipeline`, `src/cpu/pipeline.h` | Each instruction's pipeline slots, and what its cycles depend on from the instructions before it | Called by the board |
| `Sh7034`, `src/sh7034/` | The on-chip modules and the clock's cycle count | A board pointer, for the DMAC's bus cycles, the link and checks |
| `Interface`, `Card`, `Link`, `SerialLine`, `src/board/` | The interface chip, the MPEG card, the running link frame, the far end of SCI1's line | A board pointer |
| `Drive`, `src/drive/` | The drive: silent, fed by the caller or the disc drive | Turns the caller gives, or `DrivePort` for a drive that keeps its own time |
| `RunControl`, `Logbook`, `src/board/` | Stops and the strict checks' ranges, the log and the trace | Called by the board |

A turn is a drive's chance to act, for a drive that does not keep its own time. The caller gives it
with `cdblock_drive_turn`. The drive may then start a link frame and hand a sector to the decoder
input.

Each part lists the fields of its [saved state](embedding.md#save-states) once, in its `exchange`. A
`StateIo` (`src/state.h`) writes them or reads them back.

There are no threads. Everything runs on the caller's.

## One instruction

The loop is in `Sh1::run`:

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

With the clock, a request the interrupt controller is still deciding on asks for the check again, at
each boundary until one accepts it. `Board::entry_started` and `Board::entry_completed` pass the
entry's cycles around its two pushes and its read of the vector.

## Time

Time passes in one place, `Board::advance`.

- Without the clock no cycles pass. Instructions are counted, and the card's ticks follow that count.
- With the clock an instruction's cycles pass in pieces: the slot it executes in as it starts, the
  cycles up to each data access before the access acts, and the rest once its handler has run. A
  register the instruction reads therefore shows the clock of that bus cycle.
- `Pipeline` passes the slots, with the bus cycles' states from the `Sh7034`.
  `cdblock_clock_advance` advances what the caller gives.

Most advances only add to the cycle count, in `Sh7034::advance`. The ITU channels count only when
they have to:

- When the clock reaches the first count that does more than add one to a TCNT, a compare match or an
  overflow.
- Before anything that changes a TCNT or what a channel counts by: a write to their registers but
  TIER and TSR, an input capture, and the caller's `cdblock_timer_*` calls.

A TCNT read in between is the stored one plus the counts since.

When the next device event falls inside the step, `Board::advance_events` runs the events in time
order, with the timers brought up to each. The events are SCI0's transfer end, SCI1's transmitter,
the serial line's far end and the drive's `act`. A device that moves its next event calls
`Board::events_moved`, and `advance` looks again.

## How a run ends

- `Board::boundary` returns true, at a stop address, after a write stop, out of budget or in a SLEEP
  with nothing to accept. `Sh1::run` returns, and `Board::run` gives the exit reason.
- A failed check or the drive throws `std::runtime_error`. `Board::run` catches it, keeps the text
  and marks the board failed until its reset.

## Folders

| Folder | Holds |
| --- | --- |
| `include/`, `src/` | The library: the C API in `cdblock.h`, its functions in `api/`, the hardware in `cpu/`, `sh7034/`, `board/` and `drive/`, and the saved state's bytes in `state.h` |
| `tests/emulator/` | The [library tests](testing.md#library-tests) |
| `tests/firmware/` | The [firmware tests](testing.md#firmware-tests), on dumps you supply |
| `tests/speed.py` | The library's [speed](testing.md#speed) on fixed runs, alone or beside another build's |
| `cdblock/` | The [Python harness](python-harness.md): the library's binding and the harness on it, with a profile for each known revision |
| `examples/` | Card and disc extensions in SH-1 assembly and the scenarios that run them ([examples](../examples/README.md)) |
| `scripts/` | The [payload and ring scripts](python-harness.md#payload-and-ring-scripts) |
| `dumps/` | The dumps you supply ([dumps](../dumps/README.md)) |
