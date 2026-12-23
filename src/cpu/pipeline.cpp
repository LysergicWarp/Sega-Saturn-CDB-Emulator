#include "pipeline.h"
#include "../state.h"

namespace cdblock
{

namespace
{

// The multiplier (Programming Manual Figures 7.14 and 7.45 to 7.52). An instruction reaches it in
// a data access stage, which ends no sooner than the multiply before it: MULS, MULU and MAC.W keep
// the multiplier for three states past their access. Unconfirmed on a console but for MULS.W back
// to back.
// - MULTIPLY: MULS and MULU. The access is a stage of one state without a bus cycle.
// - REGISTER: STS and LDS between MACH or MACL and a register, and CLRMAC. As MULTIPLY's stage.
// - MULTIPLY_MEMORY: MAC.W, whose second read is the access.
// - MEMORY: LDS.L into MACH or MACL, whose read is the access.
// - STORE: STS.L from MACH or MACL, whose write ends a state later still (Figure 7.50).
constexpr unsigned NO_MULTIPLIER = 0, MULTIPLY = 1, REGISTER = 2, MULTIPLY_MEMORY = 3, MEMORY = 4, STORE = 5;
constexpr unsigned PR = 17;
constexpr uint32_t MULTIPLIER_STATES = 3;
// The longest slots: a longword in the on-chip modules' 8-bit half takes four accesses of three
// states, and the longest fetch and wait for the multiplier are shorter.
constexpr uint32_t LONGEST = 12;

constexpr uint32_t bit_of(unsigned reg)
{
    return uint32_t(1) << reg;
}

// The registers an instruction uses as it executes, operands and address bases: bit r for Rr and
// bit 16 for PR. MAC.W waits for no load (section 7.5).
constexpr uint32_t reads(uint16_t op)
{
    const uint32_t n = bit_of(op >> 8 & 15), m = bit_of(op >> 4 & 15), r0 = bit_of(0), sp = bit_of(15), pr = bit_of(16);
    const unsigned high = op >> 8 & 15, low = op & 15, low8 = op & 0xff;
    switch (op >> 12)
    {
    case 0x0:
        if (low >= 4 && low <= 6) // MOV Rm,@(R0,Rn)
            return m | n | r0;
        if (low >= 0xc && low <= 0xe) // MOV @(R0,Rm),Rn
            return m | r0;
        if (low8 == 0x2a || low8 == 0x0b) // STS PR,Rn and RTS
            return pr;
        return low8 == 0x2b ? sp : 0; // RTE
    case 0x1:
    case 0x2:
    case 0x3:
        return m | n;
    case 0x4:
        if (low == 0xf)
            return 0;
        return low8 == 0x22 ? n | pr : n; // STS.L PR,@-Rn stores PR
    case 0x5:
    case 0x6:
        return m;
    case 0x7:
        return n;
    case 0x8:
        if (high <= 1) // MOV R0,@(disp,Rn), with Rn in the lower register field
            return m | r0;
        if (high == 4 || high == 5) // MOV @(disp,Rm),R0
            return m;
        return high == 8 ? r0 : 0; // CMP/EQ #imm,R0
    case 0xc:
        if (high == 3) // TRAPA
            return sp;
        // The loads through GBR and MOVA use no register. The rest store R0, test it or index by it.
        return (high >= 4 && high <= 7) ? 0 : r0;
    default:
        return 0;
    }
}

}

// Each instruction's shape.
struct Pipeline::Shapes
{
    static constexpr uint16_t make(unsigned kind, unsigned multiplier = NO_MULTIPLIER, unsigned loads = 0)
    {
        return uint16_t(kind | multiplier << MULTIPLIER_SHIFT | loads << LOADS_SHIFT);
    }

    static constexpr uint16_t of(uint16_t op)
    {
        const unsigned n = op >> 8 & 15, low = op & 15, low8 = op & 0xff;
        const uint16_t plain = make(PLAIN), load = make(PLAIN, NO_MULTIPLIER, n + 1),
                       load_r0 = make(PLAIN, NO_MULTIPLIER, 1);
        switch (op >> 12)
        {
        case 0x0:
            if (low >= 0xc && low <= 0xe) // MOV @(R0,Rm),Rn
                return load;
            switch (low8)
            {
            case 0x0a:
            case 0x1a: // STS MACH/MACL,Rn
                return make(PLAIN, REGISTER, n + 1);
            case 0x28: // CLRMAC
                return make(PLAIN, REGISTER);
            case 0x0b: // RTS
                return make(BRANCH);
            case 0x1b: // SLEEP
                return make(SLEEPS);
            case 0x2b: // RTE
                return make(RETURN);
            default:
                return plain;
            }
        case 0x2: // MULU and MULS
            return (low == 0xe || low == 0xf) ? make(PLAIN, MULTIPLY) : plain;
        case 0x4:
            if (low == 0xf) // MAC.W
                return make(ACCUMULATE, MULTIPLY_MEMORY);
            switch (low8)
            {
            case 0x02:
            case 0x12: // STS.L MACH/MACL,@-Rn
                return make(PLAIN, STORE);
            case 0x03:
            case 0x13:
            case 0x23: // STC.L
                return make(STORE_CONTROL);
            case 0x06:
            case 0x16: // LDS.L @Rm+,MACH/MACL
                return make(PLAIN, MEMORY);
            case 0x26: // LDS.L @Rm+,PR
                return make(PLAIN, NO_MULTIPLIER, PR);
            case 0x07:
            case 0x17:
            case 0x27: // LDC.L
                return make(LOAD_CONTROL);
            case 0x0a:
            case 0x1a: // LDS Rm,MACH/MACL
                return make(PLAIN, REGISTER);
            case 0x0b:
            case 0x2b: // JSR and JMP
                return make(BRANCH);
            case 0x1b: // TAS.B
                return make(TEST_AND_SET);
            default:
                return plain;
            }
        case 0x5: // MOV.L @(disp,Rm),Rn
        case 0x9:
        case 0xd: // MOV @(disp,PC),Rn
            return load;
        case 0x6: // MOV @Rm,Rn and MOV @Rm+,Rn
            return (low <= 2 || (low >= 4 && low <= 6)) ? load : plain;
        case 0x8:
            if (n == 0x4 || n == 0x5) // MOV @(disp,Rm),R0
                return load_r0;
            return (n == 0x9 || n == 0xb) ? make(CONDITIONAL) : plain; // BT and BF
        case 0xa:
        case 0xb: // BRA and BSR
            return make(BRANCH);
        case 0xc:
            switch (n)
            {
            case 0x3: // TRAPA
                return make(TRAP);
            case 0x4:
            case 0x5:
            case 0x6: // MOV @(disp,GBR),R0
                return load_r0;
            case 0xc: // TST.B
                return make(LOAD_CONTROL);
            case 0xd:
            case 0xe:
            case 0xf: // AND.B, XOR.B and OR.B
                return make(MODIFY);
            default:
                return plain;
            }
        default:
            return plain;
        }
    }
};

const std::array<uint16_t, 0x10000> Pipeline::shapes = [] {
    std::array<uint16_t, 0x10000> table{};
    for (uint32_t op = 0; op < table.size(); ++op)
        table[op] = Shapes::of(uint16_t(op));
    return table;
}();

void Pipeline::exchange(StateIo &io)
{
    io.u64(multiplier_end);
    io.u32(passed);
    io.u32(left);
    io.u32(decoded);
    io.u8(loaded);
    io.require(passed <= LONGEST && left <= LONGEST - passed, "data access");
    io.require(decoded >= 1 && decoded <= LONGEST, "decode stage");
    io.require(loaded <= PR, "loaded register");
}

bool Pipeline::fits(uint64_t now) const
{
    return multiplier_end <= now || multiplier_end - now <= left + MULTIPLIER_STATES;
}

bool Pipeline::uses(uint16_t opcode, unsigned loads)
{
    return reads(opcode) >> (loads - 1) & 1;
}

bool Pipeline::reaches_multiplier() const
{
    const unsigned multiplier = (shape & MULTIPLIER) >> MULTIPLIER_SHIFT;
    return multiplier == MULTIPLY || multiplier == REGISTER;
}

uint32_t Pipeline::access(uint64_t now, uint32_t states)
{
    const unsigned multiplier = (shape & MULTIPLIER) >> MULTIPLIER_SHIFT;
    if (multiplier != NO_MULTIPLIER && (multiplier != MULTIPLY_MEMORY || accesses == 2))
    {
        const uint64_t free = multiplier_end + (multiplier == STORE ? 1 : 0);
        if (now + states < free)
            states = uint32_t(free - now);
        if (multiplier == MULTIPLY || multiplier == MULTIPLY_MEMORY)
            multiplier_end = now + states + MULTIPLIER_STATES;
    }
    passed = 0;
    left = states;
    return states;
}

}
