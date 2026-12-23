// The clock's cycles: what each instruction takes by its kind and the memory it uses, the bus state
// controller's registers behind that, and a run with its budget in cycles.
#include "test.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>

namespace
{

const cdblock_options clocked{CDBLOCK_CLOCK, nullptr, 0};

constexpr uint32_t buffer = 0x09000000, other_row = 0x09001000, ram = 0x0f000100;
constexpr uint16_t nop = 0x0009, add_r1_r2 = 0x321c, add_1_r2 = 0x7201, muls_r1_r2 = 0x212f;
constexpr uint16_t load_w = 0x6211, load_l = 0x6212, store_w = 0x2121, store_l = 0x2122; // through r1, with r2

// The bus state controller as the CDB105 firmware's startup sets it: area 1 as DRAM at long pitch,
// in burst operation with RAS down, a 2-state precharge and 512-byte rows, one long wait state for
// areas 0 and 2 and four for area 6.
void firmware_bsc(const Board &b, uint16_t wcr1 = 0xffff, uint16_t wcr3 = 0x9800, uint16_t dcr = 0x7500)
{
    b.write(0x05ffffa0, 2, 0x8000);
    b.write(0x05ffffa2, 2, wcr1);
    b.write(0x05ffffa6, 2, wcr3);
    b.write(0x05ffffa8, 2, dcr);
}

// Code at address, with the CPU about to run it: r1 as given, T set.
void place(const Board &b, uint32_t address, const std::vector<uint16_t> &code, uint32_t r1)
{
    std::vector<uint8_t> bytes;
    for (const uint16_t word : code)
    {
        bytes.push_back(uint8_t(word >> 8));
        bytes.push_back(uint8_t(word));
    }
    cdblock_poke(b, address, bytes.data(), bytes.size());
    cdblock_cpu cpu = b.cpu();
    cpu.pc = address;
    cpu.r[1] = r1;
    cpu.sr = 0xf1;
    cpu.delay = 0;
    cdblock_set_cpu(b, &cpu);
}

// The cycles count instructions take from the board's PC.
uint64_t cycles_of(const Board &b, uint64_t count)
{
    const uint64_t before = cdblock_clock_cycles(b);
    CHECK(b.run(count) == CDBLOCK_EXIT_BUDGET);
    return cdblock_clock_cycles(b) - before;
}

// A unit of code repeated in the buffer, the cycles each repeat takes once the first has run, and
// the cycles a console took for it.
struct Kernel
{
    std::vector<uint16_t> unit;
    unsigned executed; // of the unit's instructions
    uint32_t r1;
    unsigned cycles;
    double console;
};

uint64_t repeat_cycles(const Board &b, const Kernel &k, uint64_t repeats)
{
    std::vector<uint16_t> code;
    for (uint64_t i = 0; i <= repeats; ++i)
        code.insert(code.end(), k.unit.begin(), k.unit.end());
    place(b, buffer, code, k.r1);
    cycles_of(b, k.executed);
    return cycles_of(b, k.executed * repeats);
}

void buffer_kernels()
{
    // The kinds a console was measured on, from the buffer DRAM: the model's cycles for each, and
    // each within 5% of the console's.
    const uint16_t bra = 0xa000, bt = 0x8900; // each to the instruction two on
    const Kernel kernels[] = {
        {{add_r1_r2}, 1, 0, 2, 2.09},                // register arithmetic
        {{bra, nop}, 2, 0, 5, 5.20},                 // BRA and its NOP
        {{bt, nop}, 1, 0, 6, 6.24},                  // a BT that branches
        {{muls_r1_r2}, 1, 0, 3, 3.12},               // MULS.W back to back
        {{load_w}, 1, other_row, 10, 10.2},          // a word and a longword in another row of the DRAM
        {{load_l}, 1, other_row, 12, 12.2},          //
        {{store_w}, 1, other_row, 10, 10.2},         //
        {{store_l}, 1, other_row, 12, 12.2},         //
        {{load_l, 0x332c}, 2, other_row, 14, 14.38}, // a longword load and ADD R2,R3 using it
        {{load_l}, 1, ram, 3, 3.12},                 // on-chip RAM
        {{load_w}, 1, 0x05ffff36, 5, 5.15},          // an on-chip register, TCNT4
        {{load_w}, 1, 0x0a000008, 4, 4.16},          // the interface chip
    };
    for (const Kernel &k : kernels)
    {
        Program p;
        p.loop();
        Board b(p, &clocked);
        firmware_bsc(b);
        const uint64_t repeats = 16;
        const uint64_t cycles = repeat_cycles(b, k, repeats);
        CHECK(cycles == k.cycles * repeats);
        CHECK(std::fabs(double(cycles) / double(repeats) - k.console) <= 0.05 * k.console);
    }
}

void registers_set_the_states()
{
    // A change to the wait and DRAM control registers changes the cycles of the accesses after it.
    Program p;
    p.loop();
    const Kernel alu{{add_r1_r2}, 1, 0, 0, 0}, word{{load_w}, 1, other_row, 0, 0};
    const Kernel near{{load_w}, 1, buffer + 0x100, 0, 0}, chip{{load_l}, 1, ram, 0, 0};
    const Kernel port{{load_w}, 1, 0x0a000008, 0, 0};
    const uint64_t n = 8;
    {
        // From reset area 1 is ordinary memory, two states a cycle.
        Board b(p, &clocked);
        CHECK(repeat_cycles(b, alu, n) == 2 * n && repeat_cycles(b, word, n) == 4 * n);
        // As DRAM a row is open, and a word in another row closes the code's.
        firmware_bsc(b);
        CHECK(repeat_cycles(b, alu, n) == 2 * n && repeat_cycles(b, word, n) == 10 * n);
        // Short pitch: a column cycle of one state, for reads and for writes.
        firmware_bsc(b, 0xfdfd);
        CHECK(repeat_cycles(b, alu, n) == 1 * n && repeat_cycles(b, word, n) == 8 * n);
        const Kernel write{{store_w}, 1, other_row, 0, 0};
        CHECK(repeat_cycles(b, write, n) == 8 * n);
        firmware_bsc(b, 0xfdff);
        CHECK(repeat_cycles(b, write, n) == 9 * n);
    }
    {
        Board b(p, &clocked);
        // A 1-state precharge.
        firmware_bsc(b, 0xffff, 0x9800, 0x5500);
        CHECK(repeat_cycles(b, word, n) == 8 * n);
        // Without burst operation every access is a full one.
        firmware_bsc(b, 0xffff, 0x9800, 0x6500);
        CHECK(repeat_cycles(b, alu, n) == 5 * n);
        // RAS up: an access outside the DRAM closes the row, where RAS down keeps it.
        firmware_bsc(b, 0xffff, 0x9800, 0x3500);
        CHECK(repeat_cycles(b, chip, n) == 6 * n);
        firmware_bsc(b);
        CHECK(repeat_cycles(b, chip, n) == 3 * n);
        // Rows of 512 bytes, and of 256 with the 8-bit shift.
        CHECK(repeat_cycles(b, near, n) == 4 * n);
        firmware_bsc(b, 0xffff, 0x9800, 0x7400);
        CHECK(repeat_cycles(b, near, n) == 10 * n);
        // Four long wait states for areas 0 and 2.
        firmware_bsc(b, 0xffff, 0xf800);
        CHECK(repeat_cycles(b, port, n) == 7 * n);
    }
}

void onchip_code()
{
    // Code in the on-chip ROM, each instruction's cycles in turn. A fetch at a longword address
    // brings the next instruction with it, so that one has no bus cycle. A data access falls in the
    // slot that fetches the third instruction after its own (Programming Manual 7.4.3): with a bus
    // cycle where that is at a longword address, so for an instruction at a word address.
    Program p;
    p.org(0x400);
    const uint32_t start = p.here();
    const struct
    {
        uint16_t code;
        unsigned cycles;
    } steps[] = {
        {add_1_r2, 1},   // 0x400
        {add_1_r2, 1},   // 0x402
        {load_l, 2},     // 0x404: the load, and the next instruction uses the R2 it loads
        {add_1_r2, 1},   //
        {add_1_r2, 1},   // 0x408
        {load_l, 2},     // 0x40a: the load and the fetch from 0x410
        {0x332c, 1},     // 0x40c: ADD R2,R3 executes after the load as it is
        {load_l, 2},     // 0x40e
        {0xe201, 1},     // 0x410: MOV #1,R2 writes R2 and does not use it
        {muls_r1_r2, 2}, // 0x412: its access to the multiplier and the fetch from 0x418
        {0x041a, 1},     // 0x414: STS MACL,R4 reaches the multiplier beside the next instruction
        {muls_r1_r2, 3}, // 0x416: that access waits a state, then this one's own
        {muls_r1_r2, 1}, // 0x418: back to back
        {muls_r1_r2, 2}, // 0x41a: two states for the access before it, which waits
        {0x4313, 5},     // 0x41c: STC.L GBR,@-R3, three for the last multiply, its write and a fetch
        {0x4317, 3},     // 0x41e: LDC.L @R3+,GBR
        {0x0018, 1},     // 0x420: SETT
        {0x8900, 3},     // 0x422: BT to 0x426, which branches
        {nop, 1},        // 0x424, skipped
        {0x8b00, 1},     // 0x426: BF, which does not
        {0xa000, 2},     // 0x428: BRA to 0x42c
        {nop, 1},        // 0x42a, its slot
        {0xc320, 8},     // 0x42c: TRAPA #0x20
    };
    for (const auto &step : steps)
        p.op(step.code);
    const uint32_t handler = p.here();
    p.vector(0x20, handler);
    p.rte(); // four states
    p.nop();
    Board b(p, &clocked);
    cdblock_cpu cpu = b.cpu();
    cpu.r[1] = ram;
    cpu.r[3] = ram + 0x80;
    cdblock_set_cpu(b, &cpu);
    CHECK(cpu.pc == start);
    for (const auto &step : steps)
    {
        if (step.code == nop && b.cpu().pc != 0x42a)
            continue;
        const uint32_t pc = b.cpu().pc;
        const uint64_t cycles = cycles_of(b, 1);
        if (cycles != step.cycles)
            std::printf("  at 0x%x: %u cycles, not %u\n", unsigned(pc), unsigned(cycles), step.cycles);
        CHECK(cycles == step.cycles);
    }
    CHECK(b.cpu().pc == handler && cycles_of(b, 1) == 4 && cycles_of(b, 1) == 1 && b.cpu().pc == 0x42e);
}

void onchip_kinds()
{
    // The other kinds from the on-chip ROM, each at its address with its cycles. The states of an
    // access that waits for the multiplier fall beside the next instruction unless a fetch or a use
    // of the loaded register splits their slot.
    constexpr uint32_t sub = 0x482, second = 0x448, third = 0x450, last = 0x460;
    constexpr uint16_t mac_w = 0x441f, tas = 0x411b, clrmac = 0x0028, muls = muls_r1_r2;
    const struct
    {
        uint32_t address;
        uint16_t code;
        unsigned cycles;
    } steps[] = {
        {0x400, mac_w, 3},   // MAC.W @R1+,@R4+: two states, and its first read meets the fetch from 0x404
        {0x402, nop, 1},     //
        {0x404, nop, 1},     //
        {0x406, mac_w, 3},   // here its second read meets the one from 0x40c
        {0x408, nop, 1},     //
        {0x40a, nop, 1},     //
        {0x40c, nop, 1},     // the multiplier is free again
        {0x40e, tas, 4},     // TAS.B @R1: four states
        {0x410, tas, 5},     // its write meets the fetch from 0x414
        {0x412, 0xcdff, 3},  // AND.B #0xff,@(R0,GBR): three states, its write beside the next instruction
        {0x414, 0xcf00, 3},  // OR.B #0,@(R0,GBR), which executes in a slot without a fetch
        {0x416, 0xce00, 3},  // XOR.B #0,@(R0,GBR)
        {0x418, 0xcc00, 3},  // TST.B #0,@(R0,GBR)
        {0x41a, 0xcc00, 3},  //
        {0x41c, clrmac, 1},  // CLRMAC reaches the multiplier in an access stage
        {0x41e, clrmac, 2},  //
        {0x420, 0x421a, 1},  // LDS R2,MACL
        {0x422, 0x420a, 2},  // LDS R2,MACH
        {0x424, 0x4116, 1},  // LDS.L @R1+,MACL
        {0x426, 0x4106, 2},  // LDS.L @R1+,MACH
        {0x428, 0x4312, 1},  // STS.L MACL,@-R3
        {0x42a, 0x4302, 2},  // STS.L MACH,@-R3
        {0x42c, muls, 1},    //
        {0x42e, 0x4312, 5},  // STS.L MACL,@-R3 ends a state past the multiply's three
        {0x430, muls, 1},    //
        {0x432, 0x4116, 4},  // LDS.L @R1+,MACL waits for the multiplier
        {0x434, muls, 1},    //
        {0x436, clrmac, 4},  // as does CLRMAC
        {0x438, muls, 1},    //
        {0x43a, 0x421a, 1},  // and LDS R2,MACL, beside the JSR
        {0x43c, 0x450b, 4},  // JSR @R5: two states, the first with that access's three
        {0x43e, nop, 1},     // its slot
        {sub, nop, 1},       // a destination at a word address is fetched with a bus cycle
        {0x484, 0x000b, 2},  // RTS
        {0x486, nop, 1},     //
        {0x440, 0x462b, 2},  // JMP @R6
        {0x442, nop, 1},     //
        {second, 0x4726, 2}, // LDS.L @R7+,PR: the RTS after it uses the PR it loads, at either address
        {0x44a, 0x000b, 2},  //
        {0x44c, nop, 1},     //
        {third, nop, 1},     //
        {0x452, 0x4726, 2},  //
        {0x454, 0x000b, 2},  //
        {0x456, nop, 1},     //
        {last, nop, 1},      //
    };
    Program p;
    for (const auto &step : steps)
    {
        p.org(step.address);
        p.op(step.code);
    }
    Board b(p, &clocked);
    // The return addresses the two LDS.L take.
    const uint8_t returns[8] = {0, 0, uint8_t(third >> 8), uint8_t(third), 0, 0, uint8_t(last >> 8), uint8_t(last)};
    cdblock_poke(b, ram + 0x90, returns, sizeof returns);
    cdblock_cpu cpu = b.cpu();
    cpu.r[0] = 0;
    cpu.r[1] = ram;
    cpu.r[3] = ram + 0x80;
    cpu.r[4] = ram + 0x40;
    cpu.r[5] = sub;
    cpu.r[6] = second;
    cpu.r[7] = ram + 0x90;
    cpu.gbr = ram + 0x20;
    cdblock_set_cpu(b, &cpu);
    unsigned remaining = unsigned(std::size(steps));
    for (const auto &step : steps)
    {
        // A board saved at this boundary runs to the end in the cycles its clone takes.
        std::vector<uint8_t> state(cdblock_state_size(b));
        CHECK(cdblock_state_save(b, state.data(), state.size()) == 0);
        Board copy(cdblock_clone(b)), loaded(p, &clocked);
        CHECK(cdblock_state_load(loaded, state.data(), state.size()) == 0);
        CHECK(cycles_of(loaded, remaining) == cycles_of(copy, remaining));
        --remaining;
        const uint32_t pc = b.cpu().pc;
        const uint64_t cycles = cycles_of(b, 1);
        if (pc != step.address || cycles != step.cycles)
            std::printf("  at 0x%x: %u cycles, not %u at 0x%x\n", unsigned(pc), unsigned(cycles), step.cycles,
                        unsigned(step.address));
        CHECK(pc == step.address && cycles == step.cycles);
    }
}

void onchip_loads()
{
    // Longword loads from the on-chip RAM, each between NOPs and back to back, with the code in the
    // on-chip ROM and in the on-chip RAM. A load at a longword address takes one cycle and one at a
    // word address two. On a console four loads with an ADD after each took 12 cycles at longword
    // addresses, as eight ADDs did, and 16 at word addresses. The last two follow a load of R2 at a
    // longword address with ADD #1,R2, which waits for it, and with MOV #1,R2, which does not.
    const struct
    {
        std::vector<uint16_t> unit;
        uint32_t start;
        unsigned repeats, cycles;
    } runs[] = {
        {{load_l, nop}, 0x400, 1, 1 + 1},  {{load_l, nop}, 0x402, 1, 2 + 1}, {{load_l, nop}, 0x400, 4, 8},
        {{load_l, nop}, 0x402, 4, 12},     {{load_l}, 0x400, 8, 12},         {{load_l}, 0x402, 8, 12},
        {{load_l, add_1_r2}, 0x400, 1, 3}, {{load_l, 0xe201}, 0x400, 1, 2},
    };
    for (const auto &run : runs)
    {
        std::vector<uint16_t> codes;
        for (unsigned i = 0; i < run.repeats; ++i)
            codes.insert(codes.end(), run.unit.begin(), run.unit.end());
        codes.insert(codes.end(), 4, nop);
        Program p;
        p.org(run.start);
        for (const uint16_t code : codes)
            p.op(code);
        Board from_rom(p, &clocked), from_ram(p, &clocked);
        cdblock_cpu cpu = from_rom.cpu();
        cpu.pc = run.start;
        cpu.r[1] = ram;
        cdblock_set_cpu(from_rom, &cpu);
        place(from_ram, 0x0f000000 + run.start, codes, ram);
        CHECK(cycles_of(from_rom, run.repeats * run.unit.size()) == run.cycles);
        CHECK(cycles_of(from_ram, run.repeats * run.unit.size()) == run.cycles);
    }
}

// A loop of five cycles a turn from the on-chip RAM, or from the buffer DRAM, between two reads of
// TCNT0, and what falls in it: nothing, ITU0's compare match A some cycles in, a TRAPA ahead of it
// or that match out of SLEEP. The handler is in the buffer DRAM: it reads TCNT0, clears the flag and
// ends in a load and RTE. The vector is in the on-chip RAM, in the handler's DRAM row or in another.
struct Loop
{
    enum Kind
    {
        Bare,
        Match,
        Trap,
        Asleep
    };
    unsigned loop, handler, from_match; // cycles in the loop, to the handler's read from the loop's and from the match
};

constexpr uint32_t onchip_vector = 0x0f000800, row_vector = 0x09001660, far_vector = 0x09010000;

Loop measured_loop(bool dram, uint32_t vector, Loop::Kind kind, unsigned delay)
{
    constexpr uint32_t image = 0x09001600, handler = image + 0x40;
    constexpr uint32_t tcnt0 = 0x05ffff08, tier0 = 0x05ffff06;
    Program p;
    p.loop();
    Board b(p, &clocked);
    firmware_bsc(b);
    const uint32_t body = dram ? image + 0x80 : 0x0f000400;
    const uint16_t second = kind == Loop::Trap ? 0xc350 : kind == Loop::Asleep ? 0x001b : nop;
    // MOV.W @R11,R5, that instruction, then ADD #-1,R1, TST R1,R1 and BF back to the ADD, MOV.W
    // @R11,R6 and RTS with a NOP.
    place(b, body, {0x65b1, second, 0x71ff, 0x2118, 0x8bfc, 0x66b1, 0x000b, nop}, 0);
    // MOV.W @R11,R3, MOV.B @R10,R0, MOV.B R4,@R10, MOV.B @R10,R0 and RTE with a NOP.
    place(b, handler, {0x63b1, 0x60a0, 0x2a40, 0x60a0, 0x002b, nop}, 0);
    place(b, vector, {uint16_t(handler >> 16), uint16_t(handler)}, 0);
    // GRA0 becomes TCNT0 and R9, which then holds the match's time, and the loop is called: MOV.W
    // @R11,R0, ADD R9,R0, MOV.W R0,@(2,R11), EXTU.W R0,R9, JSR @R7 and its NOP.
    place(b, image, {0x60b1, 0x309c, 0x81b1, 0x690d, 0x470b, nop, 0xaffe, nop}, 12);
    b.write(0x05ffff88, 2, 0x00f0); // IPRC: ITU0 at 15
    b.write(tcnt0 + 2, 2, 0xffff);
    b.write(tier0, 1, kind == Loop::Match || kind == Loop::Asleep ? 0xf9 : 0xf8);
    b.write(0x05ffff00, 1, 0x01); // TSTR: channel 0
    cdblock_cpu cpu = b.cpu();
    cpu.r[4] = 0xfffffff8;
    cpu.r[7] = body;
    cpu.r[9] = delay;
    cpu.r[10] = tier0 + 1;
    cpu.r[11] = tcnt0;
    cpu.sr = 0xe0;
    cpu.vbr = vector - 4 * 80;
    cdblock_set_cpu(b, &cpu);
    cdblock_add_stop(b, image + 12);
    int reason = b.run();
    if (reason == CDBLOCK_EXIT_SLEEP)
    {
        CHECK(cdblock_clock_advance(b, cdblock_clock_next(b)) == 0);
        reason = b.run();
    }
    CHECK(reason == CDBLOCK_EXIT_STOP);
    cpu = b.cpu();
    const auto between = [](uint32_t from, uint32_t to) { return unsigned(uint16_t(to - from)); };
    return {between(cpu.r[5], cpu.r[6]), between(cpu.r[5], cpu.r[3]), between(cpu.r[9], cpu.r[3])};
}

void console_loop()
{
    // Each figure is what a console gave: the loop alone, what it loses to an interrupt and to a
    // TRAPA with the same handler, the cycles from TRAPA's loop to the handler's read, and those
    // from the match to that read, asleep and at ten delays in a row, which show the wait for the
    // instruction under way. With the loop in the DRAM and the vector in another row the console gave
    // two figures at most delays, so that placement is left out.
    const struct
    {
        bool dram;
        uint32_t vector;
        unsigned bare, interrupt, trap, trap_read, asleep;
        unsigned matches[10];
    } figures[] = {
        {false, onchip_vector, 62, 35, 33, 14, 21, {18, 18, 20, 19, 18, 18, 18, 20, 19, 18}},
        {false, row_vector, 62, 38, 36, 17, 24, {21, 21, 23, 22, 21, 21, 21, 23, 22, 21}},
        {false, far_vector, 62, 44, 42, 23, 30, {27, 27, 29, 28, 27, 27, 27, 29, 28, 27}},
        {true, onchip_vector, 123, 37, 35, 16, 22, {19, 20, 19, 24, 23, 22, 21, 20, 19, 20}},
        {true, row_vector, 123, 40, 38, 19, 25, {22, 23, 22, 27, 26, 25, 24, 23, 22, 23}},
    };
    for (const auto &f : figures)
    {
        constexpr unsigned far = 5000; // past the loop's end
        CHECK(measured_loop(f.dram, f.vector, Loop::Bare, far).loop == f.bare);
        const Loop trap = measured_loop(f.dram, f.vector, Loop::Trap, far);
        CHECK(trap.loop == f.bare + f.trap && trap.handler == f.trap_read);
        CHECK(measured_loop(f.dram, f.vector, Loop::Asleep, 64).from_match == f.asleep);
        for (unsigned i = 0; i < 10; ++i)
        {
            const Loop match = measured_loop(f.dram, f.vector, Loop::Match, 40 + i);
            CHECK(match.from_match == f.matches[i] && match.loop == f.bare + f.interrupt);
        }
    }
}

void card_rom_code()
{
    // Code in the card ROM fetches each instruction with a bus cycle of one state and area 6's
    // long wait: four states with the firmware's settings, and one with none set.
    Program p;
    p.loop();
    std::vector<uint8_t> rom;
    for (const uint16_t code : {add_1_r2, add_1_r2, load_l, store_w, add_1_r2, add_1_r2, load_l, store_w})
    {
        rom.push_back(uint8_t(code >> 8));
        rom.push_back(uint8_t(code));
    }
    const cdblock_options options{CDBLOCK_CLOCK, rom.data(), rom.size()};
    Board b(p, &options);
    firmware_bsc(b);
    cdblock_cpu cpu = b.cpu();
    cpu.pc = 0x0e000000;
    cpu.r[1] = ram;
    cdblock_set_cpu(b, &cpu);
    // Register arithmetic at both halves of a longword, and a load and a store in the on-chip RAM.
    CHECK(cycles_of(b, 1) == 5 && cycles_of(b, 1) == 5 && cycles_of(b, 1) == 6 && cycles_of(b, 1) == 6);
    firmware_bsc(b, 0xffff, 0x8000);
    CHECK(cycles_of(b, 1) == 2 && cycles_of(b, 1) == 2 && cycles_of(b, 1) == 3 && cycles_of(b, 1) == 3);
}

void sleep_on_the_clock()
{
    // SLEEP takes three cycles, and a run by cycles ends in it with the rest of its budget. Once an
    // interrupt's handler returns, SLEEP executes again and takes none.
    Program p;
    p.poke_w(0x05ffff86, 0x0060); // IPRB: IRQ6 at 6
    p.poke_w(0x0a000008, 0x0001); // the command flag enabled
    p.mov(0, 0);
    p.ldc_sr(0);
    p.nop();
    const uint32_t sleeping = p.here();
    p.sleep();
    const uint32_t woken = p.loop();
    p.pool();
    const uint32_t handler = p.here();
    p.poke_w(0x0a000004, 0x0000); // clears the command flag
    p.rte();
    p.nop();
    p.pool();
    p.vector(70, handler);
    Board b(p, &clocked);
    uint32_t pc = 0;
    CHECK(b.run(9) == CDBLOCK_EXIT_BUDGET && b.cpu().pc == sleeping);
    const uint64_t before = cdblock_clock_cycles(b);
    CHECK(cdblock_run_cycles(b, 1000, &pc) == CDBLOCK_EXIT_SLEEP && pc == sleeping);
    CHECK(cdblock_clock_cycles(b) == before + 3);
    // Asleep, a run passes no cycles.
    CHECK(cdblock_run_cycles(b, 1000, &pc) == CDBLOCK_EXIT_SLEEP && cdblock_clock_cycles(b) == before + 3);
    CHECK(cdblock_host_command(b, host_command) == 0);
    cdblock_add_stop(b, sleeping);
    cdblock_add_stop(b, woken);
    CHECK(cdblock_run_cycles(b, 1000, &pc) == CDBLOCK_EXIT_STOP && pc == sleeping);
    const uint64_t returned = cdblock_clock_cycles(b), count = cdblock_instructions(b);
    CHECK(returned > before + 3);
    CHECK(b.resume() == CDBLOCK_EXIT_STOP && b.cpu().pc == woken);
    CHECK(cdblock_clock_cycles(b) == returned && cdblock_instructions(b) == count + 1);
}

// For the entries: NOPs through the on-chip ROM, a cycle each, with the given vectors at a handler
// of the same NOPs.
constexpr uint32_t entry_handler = 0x8000;

Program entry_program(std::initializer_list<unsigned> vectors)
{
    Program p;
    p.sled();
    for (const unsigned vector : vectors)
        p.vector(vector, entry_handler);
    return p;
}

// IRQ6 at level 6 from the interface's command flag, ITU0 at level 5 and SR's mask at 0.
void unmask(const Board &b)
{
    b.write(0x05ffff86, 2, 0x0060); // IPRB: IRQ6 at 6
    b.write(0x05ffff88, 2, 0x0050); // IPRC: ITU0 at 5
    b.write(0x0a000008, 2, 0x0001); // the command flag enabled
    cdblock_cpu cpu = b.cpu();
    cpu.sr = 0;
    cdblock_set_cpu(b, &cpu);
}

// ITU0 counts the clock from here and matches GRA0 ten cycles on, which requests IMIA0.
void match_in_ten(const Board &b)
{
    b.write(0x05ffff0a, 2, 9);    // GRA0
    b.write(0x05ffff06, 1, 0x01); // TIER0: IMIEA
    b.write(0x05ffff00, 1, 0x01); // TSTR: channel 0
}

void interrupt_wait_and_entry()
{
    const Program p = entry_program({70, 80});
    {
        // Under one-cycle instructions the boundary four cycles after an IRQ's request accepts it,
        // and the entry takes nine with the code, the stack and the vectors in on-chip memory.
        Board b(p, &clocked);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 10);
        CHECK(cdblock_host_command(b, host_command) == 0);
        // The controller's decision is the board's next event.
        CHECK(cdblock_clock_next(b) == 4);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        CHECK(cdblock_clock_cycles(b) == 10 + 4 + 9 && cdblock_instructions(b) == 14);
        CHECK(b.pushed_pc() == 0x400 + 2 * 14 && b.log(CDBLOCK_LOG_INTERRUPT).size() == 1);
    }
    {
        // An on-chip module's request is accepted three cycles after it: the count at cycle 10
        // sets ITU0's flag.
        Board b(p, &clocked);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        match_in_ten(b);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        CHECK(cdblock_clock_cycles(b) == 10 + 3 + 9 && cdblock_instructions(b) == 13);
    }
    {
        // Without the clock a request is accepted at the next boundary.
        Board b(p);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_instructions(b) == 0);
    }
    {
        // A request SR's mask holds off is no event while the controller decides on it. With the
        // mask lowered under its level, the decision is one again.
        Board b(p, &clocked);
        unmask(b);
        cdblock_cpu cpu = b.cpu();
        cpu.sr = 0x60;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(cdblock_clock_next(b) == 0);
        cpu = b.cpu();
        cpu.sr = 0x50;
        cdblock_set_cpu(b, &cpu);
        CHECK(cdblock_clock_next(b) == 4);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 10 + 4 + 9);
    }
}

void request_decided_under_a_higher_one()
{
    // ITU0's request at level 5 is decided while the controller is still deciding on IRQ6's at
    // level 6: the boundary accepts ITU0's. IRQ6's is decided by the end of that entry, which
    // accepts it before the handler's first instruction. So a run of one instruction makes both
    // entries.
    constexpr uint32_t irq_handler = 0x9000;
    Program p = entry_program({80});
    p.vector(70, irq_handler);
    Board b(p, &clocked);
    unmask(b);
    match_in_ten(b); // requested at cycle 10, decided at 13
    CHECK(b.run(12) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 12);
    CHECK(cdblock_host_command(b, host_command) == 0); // requested at 12, decided at 16
    CHECK(b.run(1) == CDBLOCK_EXIT_BUDGET && b.cpu().pc == irq_handler);
    CHECK(cdblock_clock_cycles(b) == 13 + 9 + 9 && cdblock_instructions(b) == 13);
    CHECK(b.pushed_pc() == entry_handler && b.peek(b.cpu().r[15] + 8, 4) == 0x400 + 2 * 13);
    const auto e = b.log(CDBLOCK_LOG_INTERRUPT);
    CHECK(e.size() == 2 && e[0].value == 80 && e[1].value == 70);
}

void user_break_on_data_waits()
{
    // A user break on a data access waits as an on-chip module's request does: the write of the
    // store at 0x400 ends at cycle 2, beside the next instruction, and the boundary three cycles on
    // accepts the break.
    Program p = entry_program({12});
    p.org(0x400);
    p.op(store_w);
    Board b(p, &clocked);
    b.write(0x05ffff90, 2, ram >> 16);    // BARH
    b.write(0x05ffff92, 2, ram & 0xffff); // BARL
    b.write(0x05ffff98, 2, 0x006a);       // BBR: CPU, data, write, word
    cdblock_cpu cpu = b.cpu();
    cpu.r[1] = ram;
    cpu.sr = 0;
    cdblock_set_cpu(b, &cpu);
    cdblock_add_stop(b, entry_handler);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
    CHECK(cdblock_clock_cycles(b) == 2 + 3 + 9 && cdblock_instructions(b) == 5);
    CHECK(b.pushed_pc() == 0x400 + 2 * 5 && (b.cpu().sr & 0xf0) == 0xf0);
}

void interrupt_request_withdrawn()
{
    // A request that ends while the controller decides on it enters no handler, and one made again
    // waits from its own start.
    const Program p = entry_program({70});
    Board b(p, &clocked);
    unmask(b);
    cdblock_add_stop(b, entry_handler);
    CHECK(cdblock_host_command(b, host_command) == 0);
    CHECK(b.run(3) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 3);
    b.write(0x0a000004, 2, 0x0000); // the command flag cleared
    CHECK(b.run(20) == CDBLOCK_EXIT_BUDGET && b.log(CDBLOCK_LOG_INTERRUPT).empty());
    CHECK(cdblock_host_command(b, host_command) == 0);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
    CHECK(cdblock_clock_cycles(b) == 23 + 4 + 9 && b.log(CDBLOCK_LOG_INTERRUPT).size() == 1);
}

void entry_accesses()
{
    // The entry's two pushes, its read of the vector and the handler's fetches each take the states
    // of the memory they use, and move the DRAM's open row.
    constexpr uint16_t load_r3 = 0x6231; // MOV.W @R3,R2
    constexpr uint32_t table = 0x09000400, stack = 0x09000800;
    const uint8_t vector[4] = {0, 0, uint8_t(entry_handler >> 8), uint8_t(entry_handler)};
    for (const bool same_row : {true, false})
    {
        // The vector table in the buffer DRAM: the vector's two cycles take four states in the
        // open row and seven in another. The load at 0x402 opens r1's row in six cycles, and the
        // handler's load from the table's row finds it open: three cycles with the NOP after it.
        Program p = entry_program({});
        p.org(0x402);
        p.op(load_w);
        p.org(entry_handler);
        p.op(load_r3);
        Board b(p, &clocked);
        firmware_bsc(b);
        unmask(b);
        cdblock_poke(b, table + 4 * 70, vector, sizeof vector);
        cdblock_cpu cpu = b.cpu();
        cpu.r[1] = same_row ? table : other_row;
        cpu.r[3] = table;
        cpu.vbr = table;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_stop(b, entry_handler);
        CHECK(cycles_of(b, 1) == 1 && cycles_of(b, 1) == 6);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        const uint64_t entered = 7 + 4 + 6 + 2 + (same_row ? 4u : 7u);
        CHECK(cdblock_clock_cycles(b) == entered);
        CHECK(b.resume(2) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == entered + 3);
    }
    {
        // The stack in the buffer DRAM: the first push opens the row in seven states, the second
        // takes four.
        const Program p = entry_program({70});
        Board b(p, &clocked);
        firmware_bsc(b);
        unmask(b);
        cdblock_cpu cpu = b.cpu();
        cpu.r[15] = stack;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_stop(b, entry_handler);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 4 + 6 + 7 + 4 + 1);
        CHECK(b.peek(stack - 8, 4) == 0x400 + 2 * 4 && b.peek(stack - 4, 4) == 0);
    }
    {
        // Code in the buffer DRAM: the first NOP's slot fetches in five cycles, as it opens the row,
        // and the second NOP's in two. The instruction after the first began to decode at cycle 0,
        // with the request. The one after the second did at cycle 5, past the controller's three
        // states, and the interrupt takes its place.
        const Program p = entry_program({70});
        Board b(p, &clocked);
        firmware_bsc(b);
        place(b, buffer, std::vector<uint16_t>(16, nop), 0);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(cdblock_clock_next(b) == 3 + 1);
        CHECK(b.run(1) == CDBLOCK_EXIT_BUDGET && cdblock_clock_next(b) == 3 + 5 - 5);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 5 + 2 + 9);
        CHECK(b.pushed_pc() == buffer + 4);
    }
}

void exception_entries()
{
    {
        // An address error's entry takes an interrupt's nine cycles: after the NOP at 0x400 and
        // the load at 0x402, a cycle each.
        Program p = entry_program({9});
        p.org(0x402);
        p.op(load_l);
        Board b(p, &clocked);
        cdblock_cpu cpu = b.cpu();
        cpu.r[1] = ram + 1;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler && cdblock_clock_cycles(b) == 2 + 9);
    }
    {
        // An illegal instruction's takes the eight a TRAPA takes there.
        Program p = entry_program({4});
        p.org(0x404);
        p.op(0xffff);
        Board b(p, &clocked);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler && cdblock_clock_cycles(b) == 2 + 8);
        CHECK(b.pushed_pc() == 0x404);
    }
    // In the buffer DRAM too, after the NOP whose slot opens the row in five cycles. A TRAPA there
    // takes nine: its fetch from the code after it takes two states in the open row, and the
    // handler's, the accesses and its two other slots one each.
    for (const uint16_t code : {uint16_t(0xffff), uint16_t(0xc304)})
    {
        const Program p = entry_program({4});
        Board b(p, &clocked);
        firmware_bsc(b);
        place(b, buffer, {nop, code, nop, nop}, 0);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler && cdblock_clock_cycles(b) == 5 + 9);
        CHECK(b.pushed_pc() == buffer + (code == 0xffff ? 2u : 4u));
    }
}

void entry_out_of_sleep()
{
    // In SLEEP the clock passes the controller's decision, and the entry takes three cycles more.
    Program p = entry_program({10, 70, 80});
    p.org(0x400);
    p.sleep();
    {
        // A DMA address error ends SLEEP with no decision to wait for: a host word to an odd
        // address.
        Board b(p, &clocked);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_SLEEP && cdblock_clock_cycles(b) == 3);
        b.write(0x05ffff54, 4, 0x0f000001); // DAR1
        b.write(0x05ffff5a, 2, 1);          // TCR1
        b.write(0x05ffff48, 2, 1);          // DMAOR: DME
        b.write(0x05ffff5e, 2, 0x4309);     // CHCR1: from the device with DACK, words, DE
        const uint16_t words[1] = {0x1234};
        CHECK(cdblock_host_transfer(b, 1, words, nullptr) == 1);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        CHECK(cdblock_clock_cycles(b) == 3 + 3 + 9 && b.pushed_pc() == 0x400);
        const auto e = b.log(CDBLOCK_LOG_EXCEPTION);
        CHECK(e.size() == 1 && e[0].value == 10);
    }
    {
        Board b(p, &clocked);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_SLEEP && cdblock_clock_cycles(b) == 3);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        CHECK(cdblock_clock_cycles(b) == 3 + 4 + 3 + 9 && b.pushed_pc() == 0x400);
    }
    {
        // A timer's match as the caller brings the clock to it.
        Board b(p, &clocked);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_SLEEP);
        match_in_ten(b);
        CHECK(cdblock_clock_next(b) == 10 && cdblock_clock_advance(b, 10) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 13 + 3 + 3 + 9);
    }
}

void budget_ends_in_an_entry()
{
    // A run by cycles whose budget ends inside an entry ends at the handler's first instruction.
    const Program p = entry_program({70});
    Board b(p, &clocked);
    unmask(b);
    CHECK(cdblock_host_command(b, host_command) == 0);
    uint32_t pc = 0;
    CHECK(cdblock_run_cycles(b, 5, &pc) == CDBLOCK_EXIT_BUDGET && pc == entry_handler);
    CHECK(cdblock_clock_cycles(b) == 13 && cdblock_instructions(b) == 4);
}

void state_keeps_the_wait()
{
    // A board saved between a request and its acceptance runs on after a load as its clone does.
    // After four instructions it is saved with the entry made.
    const Program p = entry_program({70});
    for (unsigned saved_at = 0; saved_at <= 4; ++saved_at)
    {
        Board b(p, &clocked);
        unmask(b);
        CHECK(cdblock_host_command(b, host_command) == 0);
        if (saved_at)
            CHECK(b.run(saved_at) == CDBLOCK_EXIT_BUDGET);
        std::vector<uint8_t> state(cdblock_state_size(b));
        CHECK(cdblock_state_save(b, state.data(), state.size()) == 0);
        Board copy(cdblock_clone(b)), loaded(p, &clocked);
        CHECK(cdblock_state_load(loaded, state.data(), state.size()) == 0);
        for (const Board *board : {&b, &copy, &loaded})
        {
            cdblock_add_stop(*board, entry_handler);
            CHECK(board->run() == CDBLOCK_EXIT_STOP && board->cpu().pc == entry_handler);
            CHECK(cdblock_clock_cycles(*board) == 13 && cdblock_instructions(*board) == 4);
        }
    }
}

void budget_in_cycles()
{
    Program p;
    p.loop();
    {
        // The run ends at the first boundary where the budget has passed: the loop's BRA takes two
        // cycles and its NOP one.
        Board b(p, &clocked);
        uint32_t pc = 0;
        CHECK(cdblock_run_cycles(b, 1, &pc) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 2 && pc == 0x402);
        CHECK(cdblock_run_cycles(b, 1, &pc) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 3 && pc == 0x400);
        CHECK(cdblock_run_cycles(b, 300, nullptr) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 303);
        CHECK(cdblock_instructions(b) == 202);
        // A stop ends it sooner, as it does a run by instructions.
        cdblock_add_stop(b, 0x402);
        CHECK(cdblock_run_cycles(b, 300, &pc) == CDBLOCK_EXIT_STOP && pc == 0x402 && cdblock_clock_cycles(b) == 305);
        CHECK(cdblock_run_cycles(b, 0, nullptr) == CDBLOCK_EXIT_ERROR && contains(b.error(), "at least 1"));
    }
    Board unclocked(p);
    CHECK(cdblock_run_cycles(unclocked, 10, nullptr) == CDBLOCK_EXIT_ERROR && contains(unclocked.error(), "clock"));
}

void state_keeps_the_cycles()
{
    // A board saved in the middle of code in the DRAM, with a row open, the multiplier busy and a
    // register just loaded, counts the same cycles after a load as its clone does.
    Program p;
    p.loop();
    // Seven instructions, so each falls on both halves of a longword in turn.
    const std::vector<uint16_t> unit = {load_l, 0x332c, muls_r1_r2, muls_r1_r2, store_w, add_r1_r2, nop};
    std::vector<uint16_t> code;
    for (unsigned i = 0; i < 8; ++i)
        code.insert(code.end(), unit.begin(), unit.end());
    for (unsigned saved_at = 1; saved_at <= 2 * unit.size(); ++saved_at)
        for (const uint32_t base : {buffer, 0x0f000200u})
        {
            Board b(p, &clocked);
            firmware_bsc(b);
            place(b, base, code, other_row);
            cycles_of(b, saved_at);
            std::vector<uint8_t> state(cdblock_state_size(b));
            CHECK(cdblock_state_save(b, state.data(), state.size()) == 0);
            Board copy(cdblock_clone(b)), loaded(p, &clocked);
            CHECK(cdblock_state_load(loaded, state.data(), state.size()) == 0);
            const uint64_t expected = cycles_of(copy, 20);
            CHECK(cycles_of(b, 20) == expected && cycles_of(loaded, 20) == expected);
            CHECK(cdblock_clock_cycles(loaded) == cdblock_clock_cycles(copy));
        }
}

void trace_shows_the_cycle()
{
    // Each instruction's row ends with the clock's cycle as it starts, ahead of a delay slot's mark.
    Program p;
    p.loop();
    Board b(p, &clocked);
    const std::string path = (std::filesystem::temp_directory_path() / "cdblock-cycles-trace.txt").string();
    CHECK(cdblock_trace_open(b, path.c_str()) == 0);
    CHECK(b.run(3) == CDBLOCK_EXIT_BUDGET);
    cdblock_trace_close(b);
    std::ifstream trace(path);
    std::vector<std::string> rows;
    for (std::string row; std::getline(trace, row);)
        rows.push_back(row);
    trace.close();
    std::filesystem::remove(path);
    CHECK(rows.size() == 4 && rows[0] == "instruction\tpc\topcode\tsr\tr15\tpr\tcycle");
    if (rows.size() != 4)
        return;
    CHECK(rows[1] == "1\t00000400\taffe\t000000f0\t0f001000\t00000000\t0");
    CHECK(rows[2] == "2\t00000402\t0009\t000000f0\t0f001000\t00000000\t2\tslot");
    CHECK(rows[3] == "3\t00000400\taffe\t000000f0\t0f001000\t00000000\t3");
}

// The whole log, in order.
std::vector<cdblock_log_entry> entries(const Board &b)
{
    std::vector<cdblock_log_entry> out(cdblock_log_count(b));
    for (size_t i = 0; i < out.size(); ++i)
        cdblock_log_get(b, i, &out[i]);
    return out;
}

void log_carries_the_cycle()
{
    const Program p = entry_program({70, 80});
    {
        // An entry a caller's event makes carries the clock's cycle then: IRQ6's request as the
        // host's command raises it, at its level.
        Board b(p, &clocked);
        unmask(b);
        CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET);
        CHECK(cdblock_host_command(b, host_command) == 0);
        const auto requests = b.log(CDBLOCK_LOG_INTERRUPT_REQUEST);
        CHECK(requests.size() == 1 && requests[0].cycle == 10 && cdblock_clock_cycles(b) == 10);
        CHECK(requests.size() == 1 && requests[0].value == 70 && requests[0].address == 6);
        // A clone's log keeps each entry's cycle.
        Board copy(cdblock_clone(b));
        const auto copied = copy.log(CDBLOCK_LOG_INTERRUPT_REQUEST);
        CHECK(copied.size() == 1 && copied[0].cycle == 10);
    }
    {
        // In a clock advance an entry carries its own cycle, not the advance's end: ITU0's match
        // ten cycles into it.
        Board b(p, &clocked);
        unmask(b);
        match_in_ten(b);
        CHECK(cdblock_clock_advance(b, 25) == 0 && cdblock_clock_cycles(b) == 25);
        const auto requests = b.log(CDBLOCK_LOG_INTERRUPT_REQUEST);
        CHECK(requests.size() == 1 && requests[0].cycle == 10 && requests[0].value == 80 && requests[0].address == 5);
    }
    {
        // Inside an instruction an entry carries the cycle the instruction has reached. STC.L
        // GBR,@-R3 from the on-chip ROM takes three states: its fetch, its write and one more. The
        // watched write's entry has the cycle its bus cycle ends at.
        Program stc;
        stc.op(0x4313);
        stc.sled();
        Board b(stc, &clocked);
        cdblock_cpu cpu = b.cpu();
        cpu.r[3] = ram + 8;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_watch(b, ram + 4, ram + 8);
        CHECK(b.run(1) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 3);
        const auto writes = b.log(CDBLOCK_LOG_WRITE);
        CHECK(writes.size() == 1 && writes[0].address == ram + 4 && writes[0].cycle == 2);
    }
    {
        // An exception's entry carries the cycle its entry starts at: the address error of the
        // load at 0x402 is taken at cycle 2, and its entry's nine states follow.
        Program error = entry_program({9});
        error.org(0x402);
        error.op(load_l);
        Board b(error, &clocked);
        cdblock_cpu cpu = b.cpu();
        cpu.r[1] = ram + 1;
        cdblock_set_cpu(b, &cpu);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 2 + 9);
        const auto e = b.log(CDBLOCK_LOG_EXCEPTION);
        CHECK(e.size() == 1 && e[0].value == 9 && e[0].cycle == 2);
    }
    {
        // Without the clock every entry's cycle is 0.
        Board b(p);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP);
        const auto all = entries(b);
        CHECK(all.size() == 3);
        for (const auto &e : all)
            CHECK(e.cycle == 0);
    }
}

void interrupt_logged_at_its_boundary()
{
    constexpr uint32_t stack = 0x09000800;
    for (const bool dram_stack : {false, true})
    {
        // IRQ6's request at cycle 10 is accepted at the boundary four cycles on. The interrupt's
        // entry and its mask's carry that cycle, whatever the entry's own accesses take after it:
        // nine states with the stack in on-chip RAM, eighteen with it in the buffer DRAM.
        const Program p = entry_program({70});
        Board b(p, &clocked);
        firmware_bsc(b);
        unmask(b);
        if (dram_stack)
        {
            cdblock_cpu cpu = b.cpu();
            cpu.r[15] = stack;
            cdblock_set_cpu(b, &cpu);
        }
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 14 + (dram_stack ? 18u : 9u));
        const auto all = entries(b);
        CHECK(all.size() == 3);
        if (all.size() != 3)
            continue;
        CHECK(all[0].kind == CDBLOCK_LOG_INTERRUPT_REQUEST && all[0].cycle == 10);
        CHECK(all[1].kind == CDBLOCK_LOG_INTERRUPT && all[1].value == 70 && all[1].cycle == 14);
        // The accepted level is the mask from the same cycle.
        CHECK(all[2].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[2].address == 0 && all[2].value == 6 &&
              all[2].cycle == 14);
    }
    {
        // Out of SLEEP the boundary is the controller's decision, before the wake-up's three
        // states.
        Program p = entry_program({70});
        p.org(0x400);
        p.sleep();
        Board b(p, &clocked);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_SLEEP && cdblock_clock_cycles(b) == 3);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 3 + 4 + 3 + 9);
        const auto e = b.log(CDBLOCK_LOG_INTERRUPT);
        CHECK(e.size() == 1 && e[0].cycle == 7);
    }
}

void entry_keeps_the_log_in_order()
{
    // IRQ6's request at cycle 10 is accepted at cycle 14, and its entry takes nine states. The two
    // watched pushes, which end at cycles 17 and 18, and ITU0's match at 18 fall inside them. The
    // match comes as the second push's state passes, and the push acts at its end. The interrupt's
    // entry and its mask's come first, at the boundary's cycle, and what the entry's states log
    // follows them, so the log's cycles never step back.
    const Program p = entry_program({70, 80});
    Board b(p, &clocked);
    unmask(b);
    const uint32_t stack = b.cpu().r[15];
    cdblock_add_watch(b, stack - 8, stack);
    cdblock_add_stop(b, entry_handler);
    CHECK(b.run(8) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 8);
    match_in_ten(b);
    CHECK(b.run(2) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 10);
    CHECK(cdblock_host_command(b, host_command) == 0);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 14 + 9);
    const auto all = entries(b);
    CHECK(all.size() == 6);
    if (all.size() != 6)
        return;
    CHECK(all[0].kind == CDBLOCK_LOG_INTERRUPT_REQUEST && all[0].value == 70 && all[0].cycle == 10);
    // The handler's address, which the entry reads after its pushes, is in the interrupt's entry.
    CHECK(all[1].kind == CDBLOCK_LOG_INTERRUPT && all[1].value == 70 && all[1].address == entry_handler &&
          all[1].cycle == 14);
    CHECK(all[2].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[2].address == 0 && all[2].value == 6 && all[2].cycle == 14);
    CHECK(all[3].kind == CDBLOCK_LOG_WRITE && all[3].address == stack - 4 && all[3].cycle == 17);
    CHECK(all[4].kind == CDBLOCK_LOG_INTERRUPT_REQUEST && all[4].value == 80 && all[4].cycle == 18);
    CHECK(all[5].kind == CDBLOCK_LOG_WRITE && all[5].address == stack - 8 && all[5].cycle == 18);
    for (size_t i = 1; i < all.size(); ++i)
        CHECK(all[i].cycle >= all[i - 1].cycle);
}

void request_held_off_by_the_mask()
{
    // IRQ6 at level 6 requests at cycle 10 under a mask of 6. The LDC at 0x42a lowers the mask as
    // its execution ends, at cycle 22, the boundary after it accepts nothing (Table 4.9), and the
    // one after the next NOP accepts the request, at cycle 23.
    Program p;
    for (unsigned i = 0; i < 20; ++i)
        p.nop();
    p.mov(0, 0);
    p.ldc_sr(0);
    p.sled();
    p.vector(70, entry_handler);
    Board b(p, &clocked);
    unmask(b);
    cdblock_cpu cpu = b.cpu();
    cpu.sr = 0x60;
    cdblock_set_cpu(b, &cpu);
    cdblock_add_stop(b, entry_handler);
    CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 10);
    CHECK(cdblock_host_command(b, host_command) == 0);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 23 + 9);
    const auto all = entries(b);
    CHECK(all.size() == 4);
    if (all.size() != 4)
        return;
    CHECK(all[0].kind == CDBLOCK_LOG_INTERRUPT_REQUEST && all[0].cycle == 10);
    CHECK(all[1].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[1].address == 6 && all[1].value == 0 && all[1].cycle == 22);
    CHECK(all[2].kind == CDBLOCK_LOG_INTERRUPT && all[2].cycle == 23);
    CHECK(all[3].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[3].address == 0 && all[3].value == 6 && all[3].cycle == 23);
}

void requests_as_the_controller_sees_them()
{
    const Program p = entry_program({70, 80});
    const auto requests = [](const Board &b) { return b.log(CDBLOCK_LOG_INTERRUPT_REQUEST); };
    {
        // A flag set while its enable is clear requests as the enable is set.
        Board b(p, &clocked);
        unmask(b);
        CHECK(b.run(5) == CDBLOCK_EXIT_BUDGET);
        CHECK(cdblock_timer_compare(b, 0, 0) == 0 && requests(b).empty());
        CHECK(b.run(5) == CDBLOCK_EXIT_BUDGET);
        b.write(0x05ffff06, 1, 0x01); // TIER0: IMIEA
        CHECK(requests(b).size() == 1 && requests(b)[0].value == 80 && requests(b)[0].cycle == 10);
        // Set again before it was cleared, the flag requests nothing new.
        CHECK(cdblock_timer_compare(b, 0, 0) == 0 && requests(b).size() == 1);
        // Cleared and set, it requests again.
        b.read(0x05ffff07, 1);
        b.write(0x05ffff07, 1, 0xfe);
        CHECK(cdblock_timer_compare(b, 0, 0) == 0 && requests(b).size() == 2);
    }
    {
        // A source at level 0 requests with level 0, and the controller masks it.
        Board b(p, &clocked);
        unmask(b);
        b.write(0x05ffff88, 2, 0x0000); // IPRC: ITU0 at 0
        b.write(0x05ffff06, 1, 0x01);
        CHECK(cdblock_timer_compare(b, 0, 0) == 0);
        CHECK(requests(b).size() == 1 && requests(b)[0].value == 80 && requests(b)[0].address == 0);
        CHECK(b.run(20) == CDBLOCK_EXIT_BUDGET && b.log(CDBLOCK_LOG_INTERRUPT).empty());
    }
    {
        // A request withdrawn before it is accepted has its entry and no interrupt's.
        Board b(p, &clocked);
        unmask(b);
        CHECK(cdblock_host_command(b, host_command) == 0);
        CHECK(b.run(3) == CDBLOCK_EXIT_BUDGET);
        b.write(0x0a000004, 2, 0x0000); // the command flag cleared
        CHECK(b.run(20) == CDBLOCK_EXIT_BUDGET);
        CHECK(requests(b).size() == 1 && requests(b)[0].value == 70 && b.log(CDBLOCK_LOG_INTERRUPT).empty());
    }
}

void mask_changes()
{
    // Each load of SR that changes the mask has its entry, with the level before and after. The
    // LDC that raises the mask and the one that lowers it, both at longword addresses and ten
    // one-cycle instructions apart, log ten cycles apart.
    Program p;
    p.mov(0x50, 1);
    p.mov(0, 0);
    p.ldc_sr(0); // 0x404: 15 to 0
    p.nop();
    p.ldc_sr(1); // 0x408: 0 to 5
    for (unsigned i = 0; i < 9; ++i)
        p.nop();
    p.ldc_sr(0); // 0x41c: 5 to 0
    p.mov(1, 2);
    p.ldc_sr(2);  // the level kept, T set
    p.op(0x4307); // LDC.L @R3+,SR: 0 to 3
    p.sled();
    Board b(p, &clocked);
    const uint8_t stored[4] = {0, 0, 0, 0x30};
    cdblock_poke(b, ram, stored, sizeof stored);
    cdblock_cpu cpu = b.cpu();
    cpu.r[3] = ram;
    cdblock_set_cpu(b, &cpu);
    CHECK(b.run(20) == CDBLOCK_EXIT_BUDGET && b.cpu().sr == 0x30);
    // The reset's mask of 15 and cdblock_set_cpu logged nothing.
    const auto all = entries(b);
    CHECK(all.size() == 4);
    if (all.size() != 4)
        return;
    for (const auto &e : all)
        CHECK(e.kind == CDBLOCK_LOG_INTERRUPT_MASK);
    CHECK(all[0].address == 15 && all[0].value == 0 && all[0].pc == 0x404);
    CHECK(all[1].address == 0 && all[1].value == 5 && all[1].pc == 0x408);
    CHECK(all[2].address == 5 && all[2].value == 0 && all[2].pc == 0x41c && all[2].cycle == all[1].cycle + 10);
    CHECK(all[3].address == 0 && all[3].value == 3);
}

void interrupt_and_rte_log_the_mask()
{
    // An accepted interrupt logs its entry and then the mask's change to its level, at one cycle.
    // The handler's RTE logs the mask's return.
    Program p;
    p.poke_w(0x05ffff86, 0x0060); // IPRB: IRQ6 at 6
    p.poke_w(0x0a000008, 0x0001); // the command flag enabled
    p.mov(0, 0);
    p.ldc_sr(0);
    p.nop();
    const uint32_t loop = p.loop();
    p.pool();
    const uint32_t handler = p.here();
    p.poke_w(0x0a000004, 0x0000); // clears the command flag
    const uint32_t back = p.here();
    p.rte();
    p.nop();
    p.pool();
    p.vector(70, handler);
    Board b(p, &clocked);
    cdblock_add_stop(b, loop);
    CHECK(b.run() == CDBLOCK_EXIT_STOP);
    cdblock_clear_stops(b);
    cdblock_add_stop(b, back);
    CHECK(cdblock_host_command(b, host_command) == 0);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == back);
    // RTE and its slot.
    CHECK(b.resume(2) == CDBLOCK_EXIT_BUDGET && b.cpu().pc == loop);
    const auto all = entries(b);
    CHECK(all.size() == 5);
    if (all.size() != 5)
        return;
    CHECK(all[0].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[0].address == 15 && all[0].value == 0);
    CHECK(all[1].kind == CDBLOCK_LOG_INTERRUPT_REQUEST && all[1].value == 70);
    CHECK(all[2].kind == CDBLOCK_LOG_INTERRUPT && all[2].value == 70 && all[2].address == handler);
    CHECK(all[3].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[3].address == 0 && all[3].value == 6);
    CHECK(all[3].cycle == all[2].cycle);
    CHECK(all[4].kind == CDBLOCK_LOG_INTERRUPT_MASK && all[4].address == 6 && all[4].value == 0 && all[4].pc == back);
    CHECK(all[4].cycle > all[3].cycle);
}

// ITU3 captures the strobe and requests IMIB3 at level 5. The handler at entry_handler answers it:
// SSR0 read and then written 0, which clears TDRE and starts the transfer.
constexpr uint32_t ssr0 = 0x05fffec4;

Program strobe_program(uint32_t &answered)
{
    Program p = entry_program({93});
    p.org(entry_handler);
    p.li(1, ssr0);
    p.nop();
    p.op(0x6010); // MOV.B @R1,R0
    p.mov(0, 0);
    p.op(0x2100); // MOV.B R0,@R1
    answered = p.here();
    p.loop();
    p.pool();
    return p;
}

void strobe_board(const Board &b)
{
    sci0(b);
    b.write(0x05ffff8a, 2, 0x0500); // IPRD: ITU3 at 5
    b.write(0x05ffff24, 1, 0x02);   // TIER3: IMIEB
    cdblock_cpu cpu = b.cpu();
    cpu.sr = 0;
    cdblock_set_cpu(b, &cpu);
    const uint8_t link_frame[13] = {};
    CHECK(cdblock_drive_select(b, CDBLOCK_DRIVE_FED) == 0 && cdblock_drive_feed_link_frame(b, link_frame) == 0);
    CHECK(cdblock_drive_turn(b) == 1);
}

void strobe_and_its_answer()
{
    // The fed drive's strobe at cycle 10 requests IMIB3 there. Under one-cycle instructions the
    // boundary three cycles on accepts it and the entry takes nine. The handler's literal load, its
    // NOP and its read of SSR0 take a cycle each, and its MOV three, beside the register's three
    // states. Its store to SSR0 takes one, and the write's three follow, the byte going out as they
    // end. So that is 10 + 3 + 9 + 10 cycles in, 22 after its strobe.
    uint32_t answered = 0;
    const Program p = strobe_program(answered);
    Board b(p, &clocked);
    strobe_board(b);
    cdblock_add_stop(b, answered);
    CHECK(b.run(10) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 10);
    CHECK(cdblock_link_step(b) == 1);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == answered);
    const auto strobes = b.log(CDBLOCK_LOG_LINK_STROBE), sent = b.log(CDBLOCK_LOG_LINK_SENT);
    const auto requests = b.log(CDBLOCK_LOG_INTERRUPT_REQUEST);
    CHECK(strobes.size() == 1 && strobes[0].value == 1 && strobes[0].cycle == 10);
    CHECK(requests.size() == 1 && requests[0].value == 93 && requests[0].address == 5 && requests[0].cycle == 10);
    CHECK(sent.size() == 1 && sent[0].cycle == strobes[0].cycle + 22);
    CHECK(cdblock_clock_cycles(b) == 10 + 22);
    // The next strobe finds IMFB3 still set: it has its entry and no request.
    CHECK(cdblock_link_step(b) == 2);
    CHECK(b.log(CDBLOCK_LOG_LINK_STROBE).size() == 2 && b.log(CDBLOCK_LOG_LINK_STROBE)[1].value == 2);
    size_t captures = 0;
    for (const auto &e : b.log(CDBLOCK_LOG_INTERRUPT_REQUEST))
        captures += e.value == 93;
    CHECK(captures == 1);
}

void log_kinds_for_time()
{
    // With the three kinds left out the log keeps none of them, and the trace still has them.
    uint32_t answered = 0;
    const Program p = strobe_program(answered);
    Board b(p, &clocked);
    const std::string path = (std::filesystem::temp_directory_path() / "cdblock-log-time-trace.txt").string();
    CHECK(cdblock_trace_open(b, path.c_str()) == 0);
    cdblock_log_kinds(
        b, ~(1u << CDBLOCK_LOG_LINK_STROBE | 1u << CDBLOCK_LOG_INTERRUPT_REQUEST | 1u << CDBLOCK_LOG_INTERRUPT_MASK));
    strobe_board(b);
    cdblock_add_stop(b, answered);
    CHECK(cdblock_link_step(b) == 1);
    CHECK(b.run() == CDBLOCK_EXIT_STOP);
    cdblock_trace_close(b);
    CHECK(b.log(CDBLOCK_LOG_LINK_STROBE).empty() && b.log(CDBLOCK_LOG_INTERRUPT_REQUEST).empty() &&
          b.log(CDBLOCK_LOG_INTERRUPT_MASK).empty());
    CHECK(b.log(CDBLOCK_LOG_INTERRUPT).size() == 1 && b.log(CDBLOCK_LOG_LINK_SENT).size() == 1);
    std::ifstream file(path);
    const std::string trace((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    file.close();
    std::filesystem::remove(path);
    CHECK(contains(trace, "# log 19 05fffec3 00000001"));
    CHECK(contains(trace, "# log 20 00000005 0000005d"));
    CHECK(contains(trace, "# log 21 00000000 00000005"));
}

}

const std::vector<Test> cycle_tests = {
    {"cycles: the measured kinds from the buffer", buffer_kernels},
    {"cycles: the wait and DRAM control registers", registers_set_the_states},
    {"cycles: code in the on-chip ROM", onchip_code},
    {"cycles: the other kinds in the on-chip ROM", onchip_kinds},
    {"cycles: loads by their address in on-chip memory", onchip_loads},
    {"cycles: a loop, an interrupt and a trap as on a console", console_loop},
    {"cycles: code in the card ROM", card_rom_code},
    {"cycles: SLEEP on the clock", sleep_on_the_clock},
    {"cycles: an interrupt's wait and entry", interrupt_wait_and_entry},
    {"cycles: a request withdrawn in its wait", interrupt_request_withdrawn},
    {"cycles: a request decided while a higher one waits", request_decided_under_a_higher_one},
    {"cycles: a user break on data waits", user_break_on_data_waits},
    {"cycles: an entry's fetch, pushes and vector", entry_accesses},
    {"cycles: an address error's and an illegal instruction's entry", exception_entries},
    {"cycles: an entry out of SLEEP", entry_out_of_sleep},
    {"cycles: a budget that ends in an entry", budget_ends_in_an_entry},
    {"cycles: a state saved in a request's wait", state_keeps_the_wait},
    {"cycles: a run with its budget in cycles", budget_in_cycles},
    {"cycles: a saved state counts as its board", state_keeps_the_cycles},
    {"cycles: the trace's cycle column", trace_shows_the_cycle},
    {"log: an entry's cycle", log_carries_the_cycle},
    {"log: an interrupt at the boundary that accepts it", interrupt_logged_at_its_boundary},
    {"log: an entry's states after its interrupt", entry_keeps_the_log_in_order},
    {"log: a request held off by SR's mask", request_held_off_by_the_mask},
    {"log: requests as the interrupt controller sees them", requests_as_the_controller_sees_them},
    {"log: the interrupt mask's changes", mask_changes},
    {"log: an interrupt's and its RTE's mask", interrupt_and_rte_log_the_mask},
    {"log: a strobe and the byte sent in answer", strobe_and_its_answer},
    {"log: the three kinds left out", log_kinds_for_time},
};
