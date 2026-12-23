#pragma once
// The SH-1's pipeline, as far as the clock needs it (Programming Manual section 7).
//
// The clock follows the pipeline's slots. In straight code an instruction executes in the slot that
// fetches the second instruction after it. Its data access falls in the next slot, beside the next
// instruction's execution and the fetch of the third (Figure 7.6).
// - A slot takes the states of its longest stage, one at least (section 7.2.3).
// - A data access and a fetch with a bus cycle split their slot, which then takes the access's
//   states and the fetch's after them (section 7.4.1).
// - A fetch from the on-chip ROM or RAM reads 32 bits. One at a longword address brings the next
//   instruction with it, whose own fetch has no bus cycle and splits no slot (sections 7.4.2 and
//   7.4.3). So a load there takes one state at a longword address and two at a word address, as
//   measured on a console.
// - An instruction that uses the register the one before it loaded splits the slot as well
//   (section 7.5). One that only writes that register does not, and none does after LDC.L, both
//   unconfirmed but for a BT after LDC.L into SR.
// - A delayed branch and RTE execute in a slot without a fetch: their delay slot's is made, and the
//   destination's follows (Figures 7.82 and 7.92). So do the instructions that hold the next one
//   back, and the entry of an interrupt (Figure 7.95).
//
// An instruction's cycles run from its execution to the next one's (section 7.3). At the boundary
// before an instruction its own fetch and the next one's are made, and the clock is where its
// execution starts. The data access of the instruction before may then have states left, which pass
// beside it. States of that access that passed already, as a register's do before it acts, have the
// clock that far past the execution's start.
#include <array>
#include <cstdint>

namespace cdblock
{

class StateIo;

// The functions that take a port pass their slots on it: advance(states) passes states of the clock,
// cycles() reads it, and fetch_states(address, destination) makes the fetch from address and gives
// the states of its bus cycle, 0 for a fetch without one. destination says a branch or an entry
// leads there, whose first fetch is a bus cycle at any address.
class Pipeline
{
  public:
    void reset()
    {
        *this = Pipeline{};
    }
    // What a run carries from one instruction to the next.
    void exchange(StateIo &io);
    // Whether that fits a clock at cycle now: a multiply keeps the multiplier three states past its
    // access.
    bool fits(uint64_t now) const;

    // The states since the instruction at the boundary began its decode stage, where the CPU takes
    // an interrupt in its place (Figure 7.95).
    uint32_t decoding() const
    {
        return decoded + passed;
    }
    // Whether the last instruction's data access has states left, and whether the instruction with
    // opcode splits the slot they fall in. bus says the fetch of the second instruction after that
    // one is a bus cycle. settle passes them, for a slot that splits: the instruction executes
    // after them.
    bool outstanding() const
    {
        return left != 0;
    }
    bool splits(uint16_t opcode, bool bus) const
    {
        return (bus && (shapes[opcode] & KIND) <= TRAP) || uses_loaded(opcode);
    }
    template <class Port> void settle(Port &port)
    {
        reach(port, left);
    }

    // An instruction starts to execute. second is the address of the second instruction after it,
    // which in a delay slot is the one after the destination.
    template <class Port> void begin(Port &port, uint16_t opcode, uint32_t second)
    {
        const bool waits = uses_loaded(opcode);
        start(shapes[opcode], second);
        slot(port, kind() <= TRAP ? port.fetch_states(second, false) : 0, waits);
        if (kind() == TRAP)
            slot(port);
    }
    // The entry of an interrupt or an address error starts, in place of an instruction.
    template <class Port> void begin_entry(Port &port)
    {
        start(ENTRY, 0);
        slot(port);
        slot(port);
    }
    // The slots between the last data access and one about to be made.
    template <class Port> void before_access(Port &port)
    {
        if (++accesses == 1)
            return;
        switch (kind())
        {
        case MODIFY:
            slot(port);
            slot(port, port.fetch_states(ahead, false));
            break;
        case ACCUMULATE:
            slot(port, port.fetch_states(ahead, false));
            break;
        case TEST_AND_SET:
            slot(port);
            slot(port);
            break;
        case ENTRY:
            slot(port);
            if (accesses == 3)
                slot(port);
            break;
        default: // TRAPA and RTE
            slot(port);
            break;
        }
    }
    // A data access starts at cycle now, with the states its bus takes. Returns those it takes with
    // its wait for the multiplier.
    uint32_t access(uint64_t now, uint32_t states);
    // The next states of that access pass.
    template <class Port> void reach(Port &port, uint32_t states)
    {
        port.advance(states);
        passed += states;
        left -= states;
    }
    // Whether that access is the instruction's last stage, beside the next one's execution.
    bool trails() const
    {
        return kind() == PLAIN || ((kind() == MODIFY || kind() == ACCUMULATE) && accesses == 2);
    }
    // The instruction or the entry ends with its last slots. destination is where a branch or an
    // entry leads, and branched says a BT or BF took its branch.
    template <class Port> void finish(Port &port, bool branched, uint32_t destination)
    {
        switch (kind())
        {
        case PLAIN:
            if (reaches_multiplier())
                access(port.cycles(), 1);
            break;
        case CONDITIONAL:
            if (!branched)
                break;
            slot(port, port.fetch_states(destination, true));
            slot(port, port.fetch_states(destination + 2, false));
            break;
        case TRAP:
        case ENTRY:
            slot(port);
            slot(port);
            slot(port, port.fetch_states(destination, true));
            slot(port, port.fetch_states(destination + 2, false));
            break;
        case BRANCH:
            slot(port, port.fetch_states(destination, true));
            break;
        case RETURN:
            slot(port);
            slot(port, port.fetch_states(destination, true));
            break;
        case LOAD_CONTROL:
            slot(port);
            slot(port, port.fetch_states(ahead, false));
            break;
        case STORE_CONTROL:
        case TEST_AND_SET:
            slot(port, port.fetch_states(ahead, false));
            break;
        case SLEEPS:
            slot(port);
            slot(port);
            // The CPU takes the interrupt that ends SLEEP in a slot with a fetch from the code it
            // leaves, whose states pass as it wakes. On a console code in the buffer DRAM reached
            // its handler a cycle later out of SLEEP than code in the on-chip RAM. The fetch is this
            // model's reading of that cycle, unconfirmed.
            decoded = at_least_one(port.fetch_states(ahead, false));
            break;
        default:
            break;
        }
        loaded = uint8_t((shape & LOADS) >> LOADS_SHIFT);
    }

  private:
    // An instruction's shape, in 16 bits.
    // - KIND: its slots, below.
    // - MULTIPLIER: how it uses the multiplier, as pipeline.cpp has it.
    // - LOADS: the register it loads from memory, 1 to 16 for R0 to R15 and 17 for PR.
    static constexpr uint16_t KIND = 0x000f, MULTIPLIER = 0x0070, LOADS = 0x0f80;
    static constexpr unsigned MULTIPLIER_SHIFT = 4, LOADS_SHIFT = 7;
    // The slots of each kind from its execution on, by the figures of section 7.7. "Fetch" is that
    // of the second instruction after it, which the first three kinds make as they execute.
    // - PLAIN: one, with the fetch. A load's or a store's access follows, beside the next
    //   instruction. So does the multiplier access of MULS, MULU, CLRMAC, and LDS and STS of MACH
    //   and MACL.
    // - CONDITIONAL: BT and BF, as PLAIN. One that branches has two more, with the destination's
    //   fetch and the one after it (Figure 7.78).
    // - TRAP: TRAPA, one with the fetch, one more, its three accesses, one more, then two with the
    //   handler's fetches (Figure 7.93). An illegal instruction's entry is the same (Figure 7.97).
    //   There the manual has the fetch depend on the instruction, so making it always is unconfirmed.
    // - BRANCH: BRA, BSR, JMP, JSR and RTS, one without a fetch and one with the destination's.
    // - RETURN: RTE, one without a fetch, its two accesses and one with the destination's.
    // - LOAD_CONTROL: LDC.L and TST.B, one without a fetch, the access and one with it (Figures 7.84
    //   and 7.75). TST.B writes nothing, and that it has no second access is unconfirmed: Figure 7.75
    //   draws one.
    // - STORE_CONTROL: STC.L, one without a fetch and one with the access and it (Figure 7.85).
    // - MODIFY: AND.B, OR.B and XOR.B, as LOAD_CONTROL, and their write beside the next instruction
    //   (Figure 7.75).
    // - TEST_AND_SET: TAS.B, one without a fetch, the read, one more, and one with the write and the
    //   fetch (Figure 7.76).
    // - ACCUMULATE: MAC.W, one without a fetch, one with the first read and it, and the second read
    //   beside the next instruction (Figure 7.14).
    // - SLEEPS: SLEEP, three without a fetch (Figure 7.94).
    // - ENTRY: an interrupt's or an address error's, two without a fetch, the two pushes, one, the
    //   vector's read, one, then two with the handler's fetches (Figure 7.95).
    static constexpr uint16_t PLAIN = 0, CONDITIONAL = 1, TRAP = 2, BRANCH = 3, RETURN = 4, LOAD_CONTROL = 5,
                              STORE_CONTROL = 6, MODIFY = 7, TEST_AND_SET = 8, ACCUMULATE = 9, SLEEPS = 10, ENTRY = 11;
    // Every code's shape, looked up as each instruction starts.
    struct Shapes;
    static const std::array<uint16_t, 0x10000> shapes;

    // The cycle the multiplier is busy until: three states past the last multiply's access to it.
    uint64_t multiplier_end = 0;
    // The last data access, until its slot ends: its states the clock has passed, and those left.
    uint32_t passed = 0, left = 0;
    // The states of the last slot past its data access, where the next instruction decodes.
    uint32_t decoded = 1;
    // The register the last instruction loads, as in LOADS. An instruction that uses it at once
    // executes after the access that loads it (section 7.5).
    uint8_t loaded = 0;

    // The instruction between begin and finish. Not state: a run ends between instructions.
    uint16_t shape = 0;
    unsigned accesses = 0;
    uint32_t ahead = 0;

    // Whether the instruction uses the register that loads names, as in LOADS.
    static bool uses(uint16_t opcode, unsigned loads);
    bool uses_loaded(uint16_t opcode) const
    {
        return loaded && uses(opcode, loaded);
    }
    // Whether the instruction reaches the multiplier without a memory access.
    bool reaches_multiplier() const;
    unsigned kind() const
    {
        return shape & KIND;
    }
    static uint32_t at_least_one(uint32_t states)
    {
        return states ? states : 1;
    }
    void start(uint16_t its_shape, uint32_t second)
    {
        shape = its_shape;
        ahead = second;
        accesses = 0;
        loaded = 0;
    }
    // A slot passes, with the last data access if that is still in it. fetch is the states of the
    // slot's fetch, 0 for none with a bus cycle. waits says the slot's execution needs what the
    // access loads.
    template <class Port> void slot(Port &port, uint32_t fetch = 0, bool waits = false)
    {
        const uint32_t access_states = passed + left;
        if (!access_states || fetch || waits)
        {
            decoded = at_least_one(fetch);
            port.advance(left + decoded);
        }
        else
        {
            decoded = access_states;
            port.advance(left);
        }
        passed = left = 0;
    }
};

}
