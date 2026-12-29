# Hardware model

This page lists what the library models of the CD block's SH-1 board, and what it leaves out. Two
parts have their own pages: [the clock](clock.md) and [the disc drive](disc-drive.md).

"Unconfirmed" marks behaviour that the manuals leave open and no hardware measurement has settled.

## Terms

The [firmware documentation](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation)
covers the firmware's own terms in full.

- Host: the Saturn's side of the interface chip, which sends commands.
- Host command: what the host writes to CR1..CR4, such as `01` (Get Hardware Info), `93`
  (Initialize MPEG) or `E0` (Authenticate Device).
- Drive command: byte 0 of what the SH-1 sends the drive over the link, such as `03` (Read TOC),
  `06` (Play) or `09` (Seek). Drive commands are numbered apart from host commands.
- CDB104, CDB105, CDB106 and YGR022: the four known firmware revisions. YGR022 is one chip that
  combines the interface chip, the SH-1 and CDB106's firmware.
- On-chip module: one of the SH7034's peripherals, such as the DMAC or an SCI, in the manual's term.
- Link frame: 13 transfers on the drive link.
- Frame address: a position on the disc, 75 to the second. The distance between two is counted in
  frames.
- Serial frame: one character on SCI1's line.
- Host status: the drive state the firmware gives the host, in Sega's numbering.
- Decoder status: the word that comes with a sector.

## CPU

The instruction handlers, their dispatch and the fetch/delay/execute loop derive from MAME's SH
interpreter (tag `mame0289`), in `src/cpu/instructions.cpp`. Around them the library implements the
SH7034's rules from two manuals:

- The [SH7032/SH7034 Hardware Manual](https://www.renesas.com/en/document/mah/sh7032-sh7034-hardware-manual)
  (Renesas REJ09B0272, Rev. 7.00). Section, table and figure numbers in these pages and in the
  sources are this manual's unless they name the other one.
- The SuperH RISC Engine SH-1/SH-2 Programming Manual (Hitachi, 3 September 1996).

Reset and interrupts:

- Reset loads vectors 0 and 1, with SR.I at 15 and VBR at 0.
- The highest level among the pending requests is accepted when it is above SR.I. Ties go in the
  default order of Table 5.3.
- No interrupt is accepted in a delay slot, nor at the boundary right after LDC, STC, LDS or STS
  (Table 4.9).
- On-chip requests and level-sensed IRQs stay pending while their source holds them. An edge-sensed
  IRQ is held once.

Illegal instructions and undefined code:

- General and slot illegal instructions push the PC of sections 4.5.3 and 4.5.4.
- Undefined code is every code outside the SH-1's forms in the Programming Manual's Table A.50. That
  includes the nine SH-2 instructions the SH-1 lacks: BF/S, BT/S, BRAF, BSRF, DMULS.L, DMULU.L, DT,
  MAC.L and MUL.L.
- Undefined code is refused at the fetch and never executes. `cdblock_instructions`, coverage, the
  trace and the declared code check leave it out.
- The manual lists no exception for these codes. That each of them traps on the chip is unconfirmed.

Address errors (Table 4.5):

- The causes are misaligned accesses, longwords in the 8-bit module space, and fetches from odd
  addresses or the on-chip modules.
- An address error is taken after its instruction, at the first boundary outside a delay slot and
  ahead of an interrupt there. It pushes the next instruction's address.
- An address error raised while another one's exception stacks is ignored (section 4.8.3).
- The access goes ahead as an aligned one, at the address with its low bits cleared, and byte by
  byte in the 8-bit module space. This is unconfirmed. The manual gives the bus cycle only for an
  address error while an exception stacks, which completes with the address unchanged and the data
  undefined (section 4.8.3).

Instructions:

- Inside a delay slot, MOV.W, MOV.L and MOVA with `@(disp,PC)` take the branch destination + 2 as
  PC. Elsewhere PC is their own address + 4 (Programming Manual 6.33 and 6.36).
- MACH holds 10 bits, as on the SH-1, and reads with bit 9 in bits 31 to 10. LDS, LDS.L and
  `cdblock_set_cpu` keep bits 9 to 0 and copy bit 9 above them. A state whose MACH is not so fails
  to load (section 2.1.3, Programming Manual 6.28).
- MAC.W gives the SH-1's 42-bit result when S is clear (Programming Manual 6.30).
- MAC.W with S set saturates in MACL, and an overflow either way sets MACH's bit 0. The bit stays
  until an LDS, a CLRMAC or a MAC.W with S clear changes MACH (Programming Manual 6.14, 6.30 and
  6.31).
- On a console with CDB106 both overflows set MACH from 0 to 1, and a sum in range left `0x155` as
  it was. The overflows measured started with MACH at 0. That an overflow leaves MACH's other bits,
  as the manual's operation has it, is unconfirmed.

Address decode (section 8.3):

- A31..A28 are ignored, and A27 selects an area's 8-bit or 16-bit half.
- The mask ROM repeats through area 0, the on-chip modules through `0x05000000..0x05ffffff` and the
  on-chip RAM through `0x0f000000..0x0fffffff`.

## On-chip modules

### INTC

- IPRA..IPRE and ICR, with IRQ6 and IRQ7 from the interface chip. NMI is tied high on the board.
- A source at priority level 0 is never accepted (section 5.2, printed page 70).

### UBC

BARH, BARL, BAMRH, BAMRL and BBR break on CPU or DMA cycles, on fetches or data, on reads or writes,
and on an operand size. The user break interrupt is level 15.

- A break on a fetch is taken before that instruction, where an interrupt can be. When the fetch is
  an address error, the break follows the error's handling.
- A break on data is taken after its instruction.
- Fetches are checked an instruction at a time. The on-chip memories' paired fetches and the overrun
  fetches past a taken branch are left out. That is unconfirmed.
- With the clock, a break on data waits for the interrupt controller as an on-chip module's request
  does. That wait is unconfirmed. A break on a fetch does not wait.

### DMAC

All four channels, with their address modes, transfer sizes, TCR, TE with its read-before-clear
rule, AE and NMIF, DEI, and fixed priority.

- Requests come from DREQ0 and DREQ1 in dual and single address mode, from ITU IMIA0..IMIA3, whose
  transfer clears IMFA, and from auto-request.
- On an ITU request, cycle steal moves one unit and burst mode moves the whole count.
- A burst that writes its own CHCR to another request source ends there. That is unconfirmed.
- A word unit at an odd address is a DMA address error (Table 4.5). The unit completes, and SAR, DAR
  and TCR count it. Then AE stops every channel with TE not set, and the CPU takes vector 10, which
  ends SLEEP (sections 9.3.6 and 19.3.2).
- Two details of that error are unconfirmed: the unit's cycles at the address with its low bit
  cleared, and TE clear on the last unit.

### ITU

All five channels, with input capture on the edges TIOR selects, flags with their read-before-clear
rule, and interrupts.

- A capture clears the counter when CCLR selects its register. With buffer operation, the register's
  last value moves to its buffer register.
- With the clock, the library models counting, compare matches with counter clear, overflows, buffer
  operation on channels 3 and 4, and PWM mode's compare registers ([timers](clock.md#timers)).
- Without the clock, the caller raises compare matches and overflows.

### SCI

SCI0 and SCI1 are identical on the chip (section 13.1). Here each models what the board does with it.

- SCI0 is the drive link: clocked synchronous transfers on its internal clock. A transfer in another
  mode is a [strict check](embedding.md#checks).
- SCI1 is on the test pads: asynchronous and clocked synchronous serial frames on its internal clock
  ([the serial line](#the-serial-line)).
- Both have TDRE, RDRF, ORER and TEND, with RXI, TXI, TEI and ERI.

### Ports, BSC and WDT

- Ports: PB10 (TEST, or RxD1), PB2 (COMSYNC) and PA3 (the CS7 pin, tied high) as inputs, and the
  Port C pins.
- BSC and WDT: registers only, with the password write formats of sections 8.2.11 and 12.2.4. The
  clock takes its bus states from the BSC's registers.

## Board

The board is wired as the SH-1 board in the Saturn PAL service manual
([sources](../CREDITS.md#documents)).

### Buffer DRAM

512 KB at `0x09000000`.

### Interface chip

From `0x0a000000`:

- CR1..CR4, with separate latches for the command and the response.
- The command flags (`0x0a000004`) and their enables, which raise IRQ6.
- The sector header, subcode sync and subcode block start flags (`0x0a000006`) and their enables,
  which raise IRQ7.
- The host interrupt flags (`0x0a00001e`).
- The FIFO the SH-1 reads at the data port (`0x0a000000`), and host transfers on DMA channel 1.
- Sector bytes on DMA channel 0 with the decoder status (`0x0a00001c`), and the subcode symbol
  (`0x0a000018`).

### MPEG card

- The card's ROM comes through CS6 and repeats every 512 KB.
- The card has the status, picture and indexed registers, and the video and audio data ports.
- The card memory is behind `0x0a100030`. Its status always reads ready. That is unconfirmed, as
  when a real card is busy is not known.
- The card memory takes the five commands the firmware uses:
  - The CD block's
    [memory check](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/extensions.md#card-memory)
    writes words with `0xfe00` and reads groups of four with `0xfa04`.
  - The card's
    [jobs](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/mpeg-card/task-9.md#card-memory)
    read and write groups with `0xfa04` and `0xfe04`, and sectors with `0xfb00` and `0xff00`.
- Data requests are on TIOCA1 and TIOCA0, and interrupts on TIOCB2 (MPEG V IRQ) and TIOCA2 (MPEG A
  IRQ).
- With no card, reads from its windows and ROM return all ones, as a bus floating high would. What a
  board without a card reads there is unconfirmed.

### Drive link

A link frame is the drive's COMREQ strobes on TIOCB3, each with the COMSYNC level the drive sets, and
their bytes through SCI0. A whole link frame is 13 transfers, with COMSYNC low on the first.

The drive is a separate component behind one interface (`src/drive/drive.h`), as the real drive is a
separate unit on the serial link. Three come with the library:

- The silent drive, with no disc and no link frames.
- The fed drive. The caller gives it link frames or other sequences of strobes, and sectors. Which
  sequences other than whole link frames a real drive produces is unknown.
- [The disc drive](disc-drive.md), which answers the link by itself on the clock.

### Test pads

- TP3 is TEST, grounded or released to its pull-up, and also RxD1.
- TP2 is TxD1, and TP1 is SCK1.

### Drive strap

PC0 is tied low, or high with `CDBLOCK_PC0_HIGH`, as on CDB106 boards fitted with the 20-pin drive.
CDB106 reads it at reset. When PC0 is high, CDB106 writes `0x1100` rather than 0 to the interface
chip's `0x0a00001a`
([drive strap](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/firmware-revisions.md#drive-strap)).
What that register's bits 8 and 12 do is unknown, so it is plain storage here.

## Device timing

`CDBLOCK_DEVICE_TIMING` lets the MPEG card and the transfer FIFO act on their own, counted in
instructions. A caller can then write a command and wait for the answer with no event of its own.
Real firmware needs it ([make the board](embedding.md#make-the-board)).

- The card pulses its video and audio data requests, TIOCA1 and TIOCA0, every `CDBLOCK_CARD_PERIOD`
  instructions, as a card that always has room does. The firmware's checks of the card wait for
  these edges.
- After each reset the card's video interrupt on TIOCB2 falls once, one to two periods after ITU2 is
  set to capture that edge. The firmware's startup check waits for it.
- The FIFO holds `CDBLOCK_FIFO_WORDS` words for either direction. The interface chip requests DMA
  channel 1 while the transfer is enabled and the FIFO can serve it, with room toward the host or
  words from it.
- The SH-1 reads the FIFO at the data port, whichever side wrote it.
- The timing stands still while the CPU sleeps. The caller's other device events work as without it.

Both are behavioural, since the card's timing and the FIFO's control bits are not documented. Ymir
gives the FIFO's depth.

### The transfer FIFO

The transfer control register (`0x0a000002`) sets the transfer up. In this model bit 2 enables it,
bit 0 sets its direction from the host, and bit 1 resets the FIFO. The bits are unconfirmed on a real
chip.

With or without device timing, the FIFO keeps its last `CDBLOCK_FIFO_WORDS` words by position, as
Ymir and Yabause model the chip. This is unconfirmed on a real chip.

- The FIFO reset empties the FIFO and moves both positions back to the start. It keeps the words.
- When the SH-1 reads the empty FIFO, it gets the kept word at the read position, and the position
  moves on.
- The firmware resets the FIFO before each transfer. That drops the words left behind by a transfer
  the host ended early.
- The firmware's startup test of the interface chip resets the FIFO between sending four words and
  reading them back, so it reads them from storage.

## The serial line

SCI1 reaches the board's test pads: TxD1 on TP2, SCK1 on TP1 and RxD1 on TP3, the pad of PB10 that is
also the TEST input. `cdblock_test_pad` grounds or releases TP3, and `CDBLOCK_TEST_LOW` grounds it
when the board is made.

With TEST grounded at reset, the firmware does not start its kernel. It reports its self-tests on
SCI1, then runs a small monitor that reads and writes memory over the line
([serial monitor](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/structure.md#serial-monitor)).
The report goes out clocked synchronous at 50,000 bit/s. The monitor runs asynchronous at about
9470 bit/s.

### Sending

- Clearing TDRE after it read 1 moves TDR into an idle shift register at once and sets TDRE again.
  The byte is logged with SMR1, BRR1 and SCR1. With TE clear, TDRE stays set.
- With the clock, a serial frame takes its bits at the rate SMR1 and BRR1 set, from the formulas of
  section 13.2.8. An asynchronous one has a start bit, 8 data bits, the parity bit when set, and one
  or two stop bits. A clocked synchronous one has 8 bits.
- At 20 MHz, BRR1 `0x41` gives 9470 bit/s asynchronous, 21120 cycles a serial frame. BRR1 99 gives
  50,000 bit/s synchronous, 3200 cycles.
- A byte written during a serial frame goes into the shift register as the stop bit goes out, or bit
  7 in clocked synchronous mode. With TDR empty, TEND sets there instead, and a byte written after
  that goes as the serial frame ends.
- Clearing TE ends the serial frame. Without the clock a serial frame ends as it starts.

### Receiving

- The line's far end sends with `cdblock_serial_send`, which needs the clock. Its bytes go back to
  back, each in SCI1's asynchronous format and at its rate as they stand when the byte starts.
- A byte reaches RDR1 at the middle of its stop bit, while TP3 is released, PB10 is RxD1 and the
  receiver is on.
- If RDRF is still set, the byte is an overrun. A set error flag holds reception off until it is
  cleared.
- A byte that RDR1 does not take is logged with the reason.

### Unconfirmed on a real board

- How soon an idle shift register takes TDR. The manual does not give it.
- That a byte written after the stop bit or bit 7 started waits for the serial frame's end. The
  manual loads TDR when the transmitter is idle and does not say when that is after its TDRE check.
- TEND's exact moment. The manual's text sets it as the stop bit or bit 7 starts, and its figures
  13.6 and 13.15 draw it inside that bit.
- RDRF at the stop bit's middle. The manual latches each bit at its centre and does not say when
  RDRF follows.
- The receiver's conditions taken at the sample. A real receiver first has to see the start bit, so
  TP3, PBCR1 or RE changed during a serial frame may lose or spoil it.
- A far end at SCI1's rate and format. A real one runs at its own nominal rate and format.
- That a change of mode or rate while TE is set takes effect from the next serial frame. The manual
  has TE and RE cleared first, so what an SCI does then is not documented.

## What it does not model

Whole parts:

- MPEG decoding, and the optical drive's own electronics.
- Disc images. The caller serves a disc's sectors and subcode through
  [the disc drive's providers](embedding.md#serve-the-disc), as the
  [Python harness](python-harness.md#disc-images) does for a cue sheet.
- The A/D converter, the timer pulse output and the watchdog's counting.

Timing:

- DRAM refresh and the bus cycles of DMA transfers, which take no cycles
  ([the clock](clock.md#what-takes-no-cycles)).
- Counting without the clock. Counters then change only when the CPU or the caller writes them.

CPU:

- Instructions fetched ahead. The clock counts a fetch in its pipeline slot, two instructions early,
  but the code is read as the instruction starts. A store to one of the next two instructions
  therefore changes what executes, where the chip has fetched them already.
- The return into code after SLEEP. SLEEP executes once more as its wake-up's handler returns, where
  the chip goes on from the instruction after it. That pass takes no cycles.
- A delayed branch to address 0. Its slot runs and execution falls through.

DMAC and ITU:

- SCI and A/D requests to the DMAC, and with them the clearing of TDRE and RDRF by the transfers they
  start.
- Round-robin channel priority.
- ITU external clocks, phase counting, synchronous operation, and complementary or
  reset-synchronized PWM. With the clock, a channel started in one of these modes counts nothing and
  is a [strict check](embedding.md#checks).

SCI0:

- Asynchronous mode, an external clock, and receiving without transmitting.
- The last bit of a transfer. A transfer ends whole, so TDR's next byte and TEND come at its end, not
  as bit 7 goes out.
- TE cleared, which on the chip sets TDRE and TEND and holds TDRE at 1 (sections 13.2.6 and 13.2.7).
  SCI1 models it.
- ORER set, which on the chip stops its transfers (sections 13.2.7 and 13.5).

SCI1:

- An external clock, the 7-bit and multiprocessor formats, and receiving in clocked synchronous mode.
- A break on the line. With TP3 grounded, PB10 as RxD1 and the receiver on, the chip sees the line
  held low and sets FER (section 13.5). Here the far end's byte is logged as lost and no error flag
  is set.

The disc drive has [its own list](disc-drive.md#not-modeled).

## Unknown board behaviour

- The interface chip's `0x0a00000c` and `0x0a00001a` are plain storage.
- No register is known at `0x0a00000e`, which the firmware does not use. A read of it is a read of an
  unmodeled register.
- Bit 2 of the transfer control register (`0x0a000002`) reads clear while the FIFO holds words. Every
  other bit reads as written.
- The firmware's startup probe of the buffer, a word every `0x200` bytes, touches the two bytes past
  it at `0x09080000`. How the board decodes them is unknown, so it is a board option: two bytes of
  their own (the default), or a repeat of the buffer's first bytes with `CDBLOCK_PROBE_MIRROR`.
