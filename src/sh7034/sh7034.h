#pragma once
// The SH7034's on-chip supporting modules in the 512-byte register space at 0x05fffe00: the
// interrupt controller, the DMA controller, the timer pulse unit (ITU), serial channels 0 and 1 and
// the ports and the bus state controller's refresh, with its other registers, the watchdog and other modules kept as
// registers only.
// References are to the SH7032/SH7034 Hardware Manual, REJ09B0272-0700.
//
// Without the board's clock, counters change only when the board or the CPU writes them, input
// captures and compare matches happen when the board raises them, and a DMA channel moves data
// when its request arrives. With it, each started ITU channel counts its prescaled internal clock.
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

#include "registers.h"

namespace cdblock
{

class Board;
class StateIo;

class Sh7034
{
  public:
    explicit Sh7034(Board &owner) : board(&owner)
    {
    }
    // A copy belongs to the board it was copied into.
    void rebind(Board &owner)
    {
        board = &owner;
    }

    void reset();
    // The modules' part of a board's state. Each TCNT is held as it reads at the clock, and a load
    // has every channel looked at again, so the state does not depend on when the channels last
    // counted.
    void exchange(StateIo &io);

    // CPU accesses, offset 0..0x1ff from 0x05fffe00, size 1, 2 or 4 bytes.
    uint32_t read(unsigned offset, unsigned size);
    void write(unsigned offset, unsigned size, uint32_t value);
    // The stored byte, without side effects.
    uint8_t peek(unsigned offset) const;

    // Interrupt controller (section 5): the highest-priority request among the modeled sources that
    // the controller has decided on, its level and vector, 0 for none.
    //
    // With the clock the controller takes 2 states to decide on NMI, the user break and an on-chip
    // module's request, and 3 on an IRQ (Table 5.5). The CPU takes the decision as the last state
    // of an instruction starts, so the boundary that accepts a request comes 3 cycles or more
    // after it, 4 for an IRQ. Measured on a console for ITU0's compare match under code in the
    // on-chip RAM. The IRQ's and the user break's times are unconfirmed.
    //
    // deciding gets the cycle at which the first request above mask that the controller is still
    // deciding on is ready, 0 for none.
    static constexpr uint64_t module_decision = 3, irq_decision = 4;
    unsigned interrupt_request(unsigned &vector, unsigned mask, uint64_t &deciding) const;
    void interrupt_accepted(unsigned vector);
    // IRQ6 and IRQ7 input levels from the board, true while asserted (low).
    void set_irq(unsigned irq, bool asserted);

    // ITU (section 10). A pulse on a timer pin: a falling edge then a rising edge, each captured
    // into GRA or GRB when TIOR selects input capture on that edge.
    void pin_pulse(unsigned channel, bool b);
    // Whether TIOR sets GRA, or GRB when b, to capture falling edges.
    bool captures_falling(unsigned channel, bool b) const;
    // A compare match of GRA or GRB the caller raises: TCNT takes the register's value and the flag
    // is set. False when the register is set for input capture outside PWM mode.
    bool compare_match(unsigned channel, bool b);
    // A TCNT overflow the caller raises: TCNT reads 0 and OVF is set.
    void overflow(unsigned channel);
    void set_counter(unsigned channel, uint16_t value);
    // The clock (sections 10.2.9 and 10.4.2): cycles of the system clock φ pass. Each channel
    // started in TSTR counts the falling edges of its prescaled clock, φ/1, φ/2, φ/4 or φ/8.
    // Compare matches, counter clears and overflows follow, as do buffer transfers. The prescaler
    // runs from reset, an assumption: the manual does not give its phase.
    //
    // A count that only adds one to TCNT is not made as its cycle passes. The channels count when
    // the clock reaches the first count that does more, kept in timers_due, and a TCNT in between
    // is the stored one plus the counts since timers_seen. Each count that does more is made with
    // the clock at its own cycle, so a flag is set at the cycle that sets it.
    void advance(uint64_t elapsed)
    {
        const uint64_t end = clock + elapsed;
        if (end < timers_due)
            clock = end;
        else
            timers_advance(end);
    }
    // The cycle at which a counting channel next sets a flag whose interrupt TIER enables, 0 for none.
    uint64_t timer_event() const;
    uint64_t cycles() const
    {
        return clock;
    }

    // BSC (section 8.2): the states of a CPU bus cycle, from the registers as last written. No wait
    // state comes from WAIT: the board ties pin 56 high, and the firmware sets it to PA3.
    // An on-chip module's register (Table 8.4).
    static constexpr unsigned module_states = 3;
    // Areas 0 and 2, or area 6: one state and WCR3's long wait of 1 to 4 (section 8.2.4).
    unsigned long_wait_states(bool area6) const
    {
        const unsigned shift = area6 ? onchip::wcr3::A6LW_SHIFT : onchip::wcr3::A02LW_SHIFT;
        return 2 + (regs[onchip::WCR3] >> shift & 3);
    }
    // Area 1, at address without its top four bits. As DRAM (BCR's DRAME) the column cycle takes
    // one state, or two at long pitch, and a full access adds the precharge of one or two states
    // and the row's one (sections 8.2.5 and 8.5). In burst operation an access in the row of the
    // last one is a column cycle alone. As ordinary memory the cycle takes one or two states.
    // Without burst operation and in RAS up mode the precharge is charged each time, unconfirmed.
    // A single address DMA cycle (single) takes WCR2's states in place of WCR1's, and a write at
    // short pitch in burst operation a silent cycle more (Tables 8.5 and 8.6, p. 154).
    unsigned area1_states(uint32_t address, bool write, bool single = false);
    // A bus cycle outside area 1. In RAS up mode it closes the DRAM's row, in RAS down mode the
    // row stays open (section 8.5.5).
    void left_area1()
    {
        if (!(regs[onchip::DCR] & onchip::dcr::RASD))
            row_open = false;
    }

    // DMAC (section 9). One transfer unit on channel 0 or 1 at its DREQ input. In single address
    // mode from the device, word is the device's data. To the device, the unit's data is returned
    // in word. False when the channel is not enabled for an external request.
    bool dreq(unsigned channel, uint16_t &word);
    // With the clock the DMAC's bus cycles hold the bus, each from the end of the one before, and
    // the CPU's next bus cycle waits until bus_free (sections 9.3.4 and 9.3.5). A burst's units, a
    // request's and a DREQ's hold it as they move. refreshing: a cycle that a refresh holds off.
    void hold_bus(unsigned states, bool refreshing)
    {
        bus_free = std::max({bus_free, clock, refreshing ? refresh_free : uint64_t(0)}) + states;
        dma_refreshing = refreshing;
    }
    // Refresh (section 8.5.6). With the clock RTCNT counts the clock CKS selects, and each match with RTCOR sets CMF
    // and, with RFSHE set and RMODE clear, takes a CAS-before-RAS cycle, which the DRAM's cycles and the writes to
    // other external space wait for until refresh_free_at (Table 8.11). occupy: a CPU cycle of those from now, which
    // a refresh requested during it follows.
    uint64_t refresh_free_at() const
    {
        return refresh_free;
    }
    void occupy(unsigned states)
    {
        cpu_busy = clock + states;
    }
    bool dram_enabled() const
    {
        return regs[onchip::BCR] & onchip::bcr::DRAME;
    }
    uint64_t bus_free_at() const
    {
        return bus_free;
    }
    // With the clock a cycle-steal auto request channel's units go one at a time between the
    // CPU's bus cycles (Figure 9.10): steal moves the next one while steal_pending. A write from
    // outside the CPU takes them all.
    bool steal_pending() const
    {
        return stealing;
    }
    void steal();
    void drain_steals()
    {
        while (stealing)
            steal();
    }
    // A word unit at an odd address is a DMA address error (Table 4.5). The unit completes and is
    // counted, then AE stops every channel (section 9.3.6) and the CPU takes vector 10 after its
    // instruction. The unit's cycles go to the address with the low bit cleared, and TE stays clear
    // on the last unit, both unconfirmed. take_dma_fault gives the error once, with its cause.
    bool take_dma_fault(std::string &text);
    bool dma_fault_pending() const
    {
        return dma_fault;
    }

    // UBC (section 6). A bus cycle that meets the condition in BAR, BAMR and BBR requests the user
    // break interrupt, level 15, vector 12, held until accepted. break_armed is false while any of
    // BBR's CD, ID and RW pairs is 00. A fetch is a word cycle, taken in instruction order: the
    // on-chip memories' two-instruction fetches and the overrun fetches past a taken branch
    // (sections 6.3.2, 6.5 and figure 6.3) are not modeled, unconfirmed. With the clock a break on
    // a fetch is taken before its instruction as without it (section 6.3.3), and a break on a data
    // access waits for the interrupt controller as a module's request does, unconfirmed.
    bool break_armed() const
    {
        const uint8_t settings = regs[onchip::BBR + 1];
        return (settings & onchip::bbr::CD) && (settings & onchip::bbr::ID) && (settings & onchip::bbr::RW);
    }
    bool break_on(uint32_t address, bool by_dma, bool fetch, bool write, unsigned size);

    // On the chip SCI0 and SCI1 are one design: "Both channels are functionally identical" (section
    // 13.1). Here each models what the board does with it. SCI0 only ever runs the clocked drive
    // link, a transfer at a time, without what clearing TE does or ORER stopping a transfer. SCI1
    // reaches the test pads, where the firmware uses both modes.
    //
    // SCI0 (section 13), clocked synchronous: the transfer in progress ends with the byte the other
    // side shifted in. False when no transfer was in progress.
    bool sci0_complete(uint8_t received);
    bool sci0_transmitting() const
    {
        return sci0.transmitting;
    }
    // On a timed link a transfer takes its 8 bits at the bit rate SMR and BRR set (table 13.4)
    // and ends by itself, with the byte the other side had out when it started. sci0_due gives the
    // cycle it ends at, 0 for none, and sci0_finish ends it.
    uint64_t sci0_due() const
    {
        return sci0.transmitting && sci0.end ? sci0.end : 0;
    }
    void sci0_finish();
    // The transfer in progress had the other side's byte change under it: it receives ff.
    void sci0_spoil()
    {
        sci0.incoming = 0xff;
    }
    // A transfer already running when the link becomes timed ends a byte time from now, receiving
    // ff, as nothing drove the line for it.
    void sci0_retime();
    // The end as an event for the skip: only with an interrupt SCR enables to report it (TIE, RIE,
    // TEIE), as for the timers.
    uint64_t sci0_event() const
    {
        return sci0.scr & event_interrupts ? sci0_due() : 0;
    }

    // SCI1 (section 13) on its internal clock, asynchronous or clocked synchronous, its line on the
    // board's test pads. An idle shift register takes TDR at once, unconfirmed: the manual does not
    // say how soon. sci1_due gives the cycle of the transmitter's next event, its TDRE check or the
    // serial frame's end, 0 for none, and sci1_act runs it.
    uint64_t sci1_due() const
    {
        return sci1.tdre_check ? sci1.tdre_check : sci1.end;
    }
    void sci1_act();
    // The transmitter's next event, only with an interrupt SCR1 enables (TIE, RIE, TEIE).
    uint64_t sci1_event() const
    {
        return sci1.scr & event_interrupts ? sci1_due() : 0;
    }
    // SCR1 enables RXI and ERI, which the far end's byte may raise.
    bool sci1_receive_interrupts() const
    {
        return sci1.scr & onchip::scr::RIE;
    }
    // A serial frame from the line's far end: the cycles to its stop bit's middle, where the receiver
    // takes it and sets RDRF, and to its end. The manual latches each bit at its centre (section 13.3.2)
    // and does not say when RDRF follows: unconfirmed. The far end is taken to use SCI1's
    // asynchronous format and rate as they stand, unconfirmed for a real far end.
    void sci1_line_frame(uint64_t &sample, uint64_t &length) const;
    // The far end's byte at its stop bit's sample. nullptr when RDR took it, else why it was lost.
    // The receiver's conditions are taken there only, where a real receiver first has to see the
    // start bit, so a change during the serial frame may lose or spoil it: unconfirmed.
    const char *sci1_receive(uint8_t byte);
    // PB10 set to RxD1 in PBCR1 (section 15.3.4).
    bool rxd1_selected() const
    {
        return (regs[onchip::PBCR1 + 1] >> onchip::pbcr1::PB10MD_SHIFT & 3) == onchip::pbcr1::PB10MD_RXD1;
    }

  private:
    struct Timer
    {
        uint8_t tcr = 0x80, tior = 0x88, tier = 0xf8, tsr = 0xf8;
        // The TSR flags last read as 1, which a 0 written then clears.
        uint8_t read_ones = 0;
        uint16_t tcnt = 0, gra = 0xffff, grb = 0xffff, bra = 0xffff, brb = 0xffff;
    };
    struct Channel
    {
        uint32_t sar = 0, dar = 0;
        uint16_t tcr = 0, chcr = 0;
        // TE last read as 1, so a 0 written clears it.
        bool te_read = false;
    };
    struct Sci0
    {
        uint8_t smr = 0, brr = 0xff, scr = 0, tdr = 0xff, ssr = 0x84, rdr = 0;
        // The SSR flags last read as 1, which a 0 written then clears.
        uint8_t read_ones = 0;
        bool transmitting = false;
        // On a timed link: the cycle the transfer ends at and the byte it receives.
        uint64_t end = 0;
        uint8_t incoming = 0xff;
        // A mode the model lacks has been logged as a violation, until SMR0 or SCR0 change.
        bool mode_logged = false;
    };
    struct Sci1
    {
        uint8_t smr = 0, brr = 0xff, scr = 0, tdr = 0xff, ssr = 0x84, rdr = 0;
        // The SSR flags last read as 1, as SCI0's.
        uint8_t read_ones = 0;
        // The serial frame in the shift register: the cycle the transmitter checks TDRE, for the next
        // byte or for TEND, and the cycle it ends, each 0 once passed or with none. A byte taken at
        // the TDRE check starts as it ends, with the TDRE check and length it was taken with.
        uint64_t tdre_check = 0, end = 0;
        bool queued = false;
        uint64_t queued_tdre_check = 0, queued_length = 0;
        // A mode the model lacks has been logged as a violation, until SMR1 or SCR1 change.
        bool mode_logged = false;
    };

    Board *board;
    std::array<uint8_t, 0x200> regs{};
    std::array<Timer, 5> timer{};
    std::array<Channel, 4> dma{};
    uint16_t dmaor = 0;
    // The DMAOR flags last read as 1, AE and NMIF.
    uint8_t dmaor_read_ones = 0;
    // A DMA address error not yet taken by the CPU, its channel and address.
    bool dma_fault = false;
    uint8_t fault_channel = 0;
    uint32_t fault_address = 0;
    bool user_break = false;
    Sci0 sci0{};
    Sci1 sci1{};
    // The SCI interrupts that make a transfer's end an event for the skip: TIE, RIE and TEIE.
    static constexpr uint8_t event_interrupts = onchip::scr::TIE | onchip::scr::RIE | onchip::scr::TEIE;
    bool irq_line[8]{}, irq_latched[8]{};
    // The interrupt sources in Table 5.3's order: the user break, IRQ6 and IRQ7, the four DMA
    // channels, three for each ITU channel, four for each SCI and the refresh timer's compare match. A source's
    // bit in requesting is set while it requests, and requested_at then holds the cycle its request began.
    static constexpr unsigned request_sources = 31;
    uint32_t requesting = 0;
    std::array<uint64_t, request_sources> requested_at{};
    // Calls visit(index, requested, level, vector, irq) for each source in that order.
    template <class Visit> void each_request(Visit visit) const;
    // Takes each source's request as it stands: one that began gets the clock's cycle.
    void note_requests();
    // The DMAC serving requests, and an unmodeled read logged in the access under way, which
    // reaches its bytes one by one.
    bool servicing = false, access_logged = false;
    uint64_t clock = 0;
    // The cycle the DMAC's last bus cycle ends at, and whether a cycle-steal channel has a unit left.
    uint64_t bus_free = 0;
    bool stealing = false;
    // The cycle of RTCNT's next match while CKS selects a clock, else 0; the cycle through which the last refresh
    // holds the DRAM and the writes to external space; the cycle the CPU's cycle under way ends at, which at an
    // instruction's end is past; CMF as RTCSR was last read; whether the DMAC's last cycle was one a refresh holds off.
    uint64_t rtc_next = 0, refresh_free = 0, cpu_busy = 0;
    uint8_t rtcsr_read = 0;
    bool dma_refreshing = false;
    // The DRAM's open row: the address of the last CPU access to it, while RAS has stayed low.
    bool row_open = false;
    uint32_t row_address = 0;
    // Channels whose counting mode is not modeled, logged once until their settings change.
    uint8_t itu_mode_logged = 0;
    // Each channel's prescaler shift while it counts, else not_counting, kept so the clock's count
    // does not decode the channel's registers and divide on every instruction. A channel's bit in
    // stale_shifts has it found again when the clock next reaches it: set for every channel by a
    // write to TSTR, TSNC, TMDR or TFCR and by a reset, for one by a write to its TCR.
    static constexpr uint8_t not_counting = 0xff, all_channels = 0x1f;
    std::array<uint8_t, 5> shifts{};
    uint8_t stale_shifts = all_channels;
    // The cycle through which every stored TCNT has counted, and the cycle of the first count after
    // it that does more than add one, in any channel. A timers_due of 0 has the next advance look at
    // the channels again: every change to what they count by leaves it, and so it is 0 while a
    // shift is stale.
    uint64_t timers_seen = 0, timers_due = 0;

    uint8_t read8(unsigned offset);
    void write8(unsigned offset, uint8_t value);
    bool check_width(unsigned offset, unsigned size);
    bool keyed_write(unsigned offset, unsigned size, uint32_t value);
    static int timer_at(unsigned offset, unsigned &field);
    // The prescaler's divisor when the channel counts, else 0.
    unsigned divisor(unsigned channel) const;
    bool counting(unsigned channel, unsigned &div);
    // One count of the channel's TCNT. Returns the flags it set: IMFA, IMFB and OVF as in TSR.
    static unsigned count(Timer &tm, bool pwm, bool buffer_a, bool buffer_b);
    // The counts from here that only add one to TCNT: those before a compare match or the overflow.
    static uint64_t plain_counts(const Timer &tm, bool pwm);
    // Returns the TSR flags the counts set that were clear before them.
    unsigned counted(unsigned channel, uint64_t counts);
    // The clock moves to end through each cycle in timers_due on the way.
    void timers_advance(uint64_t end);
    // The clock passed timers_due: the channels count the elapsed cycles that brought it there.
    void timers_run(uint64_t elapsed);
    // The stored TCNTs take the counts up to a cycle, none of which does more than add one.
    void timers_settle(uint64_t cycle);
    // Before a change to what a channel counts by or to its TCNT: the stored TCNTs are brought up
    // to the clock, and the channels are looked at again as it next moves.
    void timers_changing()
    {
        timers_settle(clock);
        timers_due = 0;
    }
    // A channel's TCNT as it reads now.
    uint16_t tcnt_now(unsigned channel) const;
    // The cycle of the first count that does more than add one, with every channel's shift known.
    uint64_t timers_next() const;
    bool buffered(unsigned channel, bool b) const;
    // PWM mode: GRA and GRB are compare registers whatever TIOR selects (section 10.4.4).
    bool pwm(unsigned channel) const
    {
        return regs[onchip::TMDR] >> channel & 1;
    }
    unsigned ipr(unsigned offset, unsigned nibble) const;
    bool dma_enabled(unsigned n) const;
    void dma_unit(unsigned n, unsigned rs, uint16_t *device);
    // The shift of φ that RTCNT counts, 0 while it stands.
    unsigned rtc_shift() const;
    uint8_t rtc_count() const;
    // RTCNT at count from now: its next match with RTCOR.
    void rtc_schedule(uint8_t count);
    void rtc_match();
    void refresh_write(unsigned offset, uint8_t value);
    void dma_service();
    // The channel whose cycle-steal unit is next, in priority order below before, or -1.
    int steal_channel(unsigned before = 4) const;
    bool dma_source(unsigned rs) const;
    void dma_withdraw(unsigned rs);
    void sci0_write_ssr(uint8_t value);
    void sci0_start();
    // 8 bit times at the bit rate SMR and BRR set.
    uint64_t sci0_byte_cycles() const;
    // A mode other than clocked synchronous on the internal clock is a strict check, logged once.
    void sci0_check_mode();
    void sci1_write_ssr(uint8_t value);
    void sci1_write_scr(uint8_t value);
    // TDR into the shift register: TDRE set, the byte logged with the settings it goes out with,
    // and the serial frame's TDRE check and length.
    void sci1_take(uint64_t &tdre_check, uint64_t &length);
    void sci1_begin(uint64_t tdre_check, uint64_t length);
    // The cycles to the transmitter's TDRE check and to the serial frame's end, in the mode SMR1 sets.
    void sci1_frame(uint64_t &tdre_check, uint64_t &length) const;
    uint64_t sci1_bit_cycles(bool synchronous) const;
    // A start bit, the data bits and the parity bit of an asynchronous serial frame (Table 13.10).
    unsigned sci1_head_bits() const;
    // False for a mode the model lacks, a strict check logged once.
    bool sci1_modeled();
    void changed();
};

}
