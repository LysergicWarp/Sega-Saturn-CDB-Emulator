# The clock

`CDBLOCK_CLOCK` gives the board a system clock, φ, counted in cycles from reset. Each instruction
takes its cycles, and `cdblock_clock_advance` adds cycles without instructions, as time that passes
while the CPU waits.

Citations on this page name their manual, the Hardware Manual or the Programming Manual
([both](hardware-model.md#cpu)). The console figures come from a Model 2 Saturn (VA8) with CDB106
firmware.

## Instructions

An instruction's cycles follow its kind and the memory it uses.

### Pipeline slots

- An instruction's cycles run from its execution to the next instruction's, in pipeline slots
  (Programming Manual 7.2 and 7.3).
- An instruction executes in the slot that fetches the second instruction after it. Its data access
  falls in the next slot, beside the next instruction's execution and the fetch of the third
  (Programming Manual Figure 7.6).
- A slot takes the states of its longest stage, one at least. A data access and a fetch with a bus
  cycle split their slot, which then takes the states of both (Programming Manual 7.2.3 and 7.4.1).
- An access to a register, on-chip or outside, acts at its end. A read of an on-chip module's
  register is the exception. It takes its value in the first state of its last bus cycle. The
  [console's figures](#console-measurements) read from TCNT0 fit that together with the interrupt
  controller's 2 states.
- The states up to the point where an access acts pass with the instruction that makes the access.
  The instruction after it shows that many fewer, down to 0. Their sum is the same.

### Bus cycles

A bus cycle takes the states that the bus state controller's registers give as last written
(Hardware Manual 8.2). Code that rewrites them is followed, and the reset values apply before the
firmware's setup. A longword on a 16-bit bus is two cycles.

| Access | States | With the CDB105 firmware's settings |
| --- | --- | --- |
| On-chip ROM and RAM | 1, 32 bits wide | 1 |
| On-chip registers | 3 | 3 |
| Interface chip and the card's registers | 1, and WCR3's long wait for areas 0 and 2 | 2 |
| Card ROM | 1, and WCR3's long wait for area 6 | 5 |
| Buffer DRAM, in the open row | The column cycle, 1 or 2 by WCR1 | 2 |
| Buffer DRAM, another row | DCR's precharge of 1 or 2, 1 for the row and the column cycle | 5 |

- The DRAM has one open row, the row of the last access to it. DCR sets its size, 512 bytes with the
  firmware's settings.
- With RAS down the row stays open across accesses to other areas. With RAS up any other access
  closes it. Without burst operation every access is a full one.
- Code in the DRAM or the card ROM fetches each instruction. From the on-chip ROM and RAM, a fetch at
  a longword address brings the next instruction with it. That instruction's own fetch then has no
  bus cycle and splits no slot (Programming Manual 7.4.2 and 7.4.3).
- In on-chip memory a load of on-chip data therefore takes one state at a longword address and two
  at a word address.

### Waits

- A branch executes before its destination is fetched. BT, BF and TRAPA have fetched the two
  instructions after them by then (Hardware Manual 6.5.2). A delayed branch and RTE have fetched
  their delay slot's.
- An instruction that uses the register the one before it loaded executes after the load's data
  access. That costs a state where no fetch's bus cycle splits the slot already (Programming Manual
  7.5).
- An instruction that only writes the loaded register does not wait, and no instruction waits after
  an LDC.L.
- MULS, MULU and MAC.W keep the multiplier for three states. An instruction that reaches it sooner
  waits: another multiply, MAC.W, CLRMAC, or an LDS or STS of MACH or MACL (Programming Manual
  7.7.2).

From host command `00` to its CMOK flag the CDB105 firmware takes about 1.73 cycles an instruction,
and IRQ6's handler starts 15 cycles after the command.

## Interrupts and exceptions

An interrupt waits for the interrupt controller:

- The controller takes 2 states to decide on an on-chip module's request, NMI and the user break,
  and 3 on an IRQ (Hardware Manual Table 5.5).
- The CPU takes the decision as an instruction starts to decode, in the slot before it executes. It
  accepts the interrupt in that instruction's place (Programming Manual Figure 7.95), outside a delay
  slot and not after LDC, STC, LDS or STS.
- The boundary that accepts a request therefore comes after it by the controller's states and that
  slot's. With the code and its data in on-chip memory the slot takes one state, which makes 3 cycles
  or more, 4 for an IRQ. In the DRAM the slot takes its fetch's states.
- A request that ends before that boundary enters no handler.
- The end of an entry is a boundary as well. A higher request decided by then is accepted before the
  handler's first instruction.

An entry takes its own cycles:

- An interrupt's entry takes 9 slots: its two pushes, its read of the vector, the fetches of the
  handler's first two instructions, and four with no bus cycle. That is 9 cycles with the stack, the
  vector table and the handler in on-chip memory, one more than TRAPA (Programming Manual Figures
  7.93 and 7.95).
- Each access and fetch of the entry takes the states of its memory and moves the DRAM's open row.
- An address error's entry takes the same.
- An illegal instruction's entry takes TRAPA's slots, with the fetches of the two instructions after
  it (Programming Manual Figure 7.97).
- An entry that ends SLEEP takes 3 states more. In SLEEP a run passes the request's wait by itself.

## Console measurements

Instructions, in cycles:

| Code | Console | Rules |
| --- | --- | --- |
| On-chip RAM, code with four loads at longword addresses | 12 | 12 |
| On-chip RAM, the same code with the loads at word addresses | 16 | 16 |
| Buffer DRAM, register arithmetic | 2.09 | 2 |
| Buffer DRAM, a BT that branches | 6.24 | 6 |
| Buffer DRAM, MULS.W back to back | 3.12 | 3 |
| Buffer DRAM, a word loaded from another row | 10.2 | 10 |
| Buffer DRAM, a longword loaded from another row | 12.2 | 12 |

The first line takes as long as register arithmetic alone. A BT after an LDC.L into SR does not wait.

Interrupts, measured with ITU0's compare match A and its handler in the buffer DRAM. The rules give
each of these figures:

- Under a loop in the on-chip RAM, with the stack and the vector there, the handler's read of TCNT0
  came 18 to 20 cycles after the match, and 21 out of SLEEP.
- Under a loop in the DRAM both took one cycle more. The wait reached the whole of the loop's BF, 6
  cycles when it branches, for 19 to 24.
- A vector in the DRAM's open row added 3 cycles, and one in another row added 9.
- The loop in the on-chip RAM lost 35 cycles to that interrupt, whose handler ends in a load and RTE,
  and 33 to a TRAPA with the same handler. The loop in the DRAM lost 37 and 35.

The 2 to 4% between the rules and the console's figures is not modeled. Refresh is the likely part.

## What takes no cycles

- DRAM refresh.
- The bus cycles of DMA transfers, which also leave the open row as it is.

## Unconfirmed

Instructions and memory:

- The multiplier's states, except for MULS.W back to back.
- The access times of the MPEG card's registers and ROM.
- The precharge in RAS up mode and without burst operation.
- The two bus cycles of a longword in the on-chip registers' 16-bit half, and of a word in their
  8-bit half.
- The state in which a read of an on-chip register takes its value. The manuals say nothing of it.
- Two cases of a loaded register where the Programming Manual (7.5, printed page 175) has a wait.
  There is none here for an instruction that only writes it, and none after an LDC.L for any
  instruction but a BT after one into SR. The manual names ADDC there.
- No second access for TST.B. Programming Manual Figure 7.75 draws one for it, as for AND.B, OR.B
  and XOR.B.

Interrupts and exceptions:

- The fetch of the second instruction after an illegal one, in the illegal instruction's entry. The
  Programming Manual (printed page 249) says that it depends on the illegal instruction, and not how.
- The wait of an IRQ, and of a user break on data.
- A fetch from the code SLEEP leaves as it wakes. It is this model's reading of the cycle that code
  in the DRAM adds there.
- The 3 states out of SLEEP for an address error.
- A request accepted at the end of another's entry.

## Timers

- Each ITU channel started in TSTR counts φ, φ/2, φ/4 or φ/8 as its TCR selects. The prescaler is
  taken to run from reset, so a channel's first count comes at the next multiple of its divisor. The
  manual does not give the prescaler's phase.
- A compare match happens as TCNT leaves the value of GRA or GRB. The counter clears in its place
  when CCLR selects that register.
- TCNT wrapping past `0xffff` sets OVF. A compare clear at `0xffff` sets none. That is unconfirmed,
  as the manual says so only for a clear by input capture.
- A flag is set at the cycle of its count, and its interrupt waits from there.
- A compare match the caller raises with `cdblock_timer_compare` sets TCNT to the register's value
  and its flag, without counter clear or buffer transfer. The next count then matches again.
- SCI1's serial frames take their bit times ([the serial line](hardware-model.md#the-serial-line)).

## Skipping idle time

The clock stands still while the CPU sleeps, until the caller advances it. The one exception is the
wait of a request that ends the SLEEP.

`cdblock_clock_next` gives the cycles until the next event. A caller that knows the CPU is idle can
advance by that much instead of running instructions. The library never decides that by itself.

- Each subcode frame of a read is a drive action and counts as an event, whether or not flag 5 is
  enabled. There are 98 of them a sector period.
- The end of a pending request's wait counts as an event too. The Python harness runs the idle loop
  through an event 4 cycles off or nearer, which may be the end of such a wait. It skips to any
  other.

`cdblock_run_cycles` takes its budget in cycles. `cdblock_run`, `cdblock_run_from_stop` and
`cdblock_step` keep theirs in instructions.
