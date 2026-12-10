// The clock's cycles: what each instruction takes by its kind and the memory it uses, the bus state
// controller's registers behind that, and a run with its budget in cycles.
#include "test.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <initializer_list>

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
    // brings the next instruction with it, so that one has no bus cycle. An instruction is charged
    // its own fetch with its data access, so a load takes two cycles at a longword address and one
    // at a word address. The chip takes one and two: there the access meets the fetch of the third
    // instruction after it.
    Program p;
    p.org(0x400);
    const uint32_t start = p.here();
    const struct
    {
        uint16_t code;
        unsigned cycles;
    } steps[] = {
        {add_1_r2, 1},   // 0x400, with a bus cycle
        {add_1_r2, 1},   // 0x402, without
        {load_l, 2},     // 0x404: the load and its own fetch's bus cycle
        {add_1_r2, 1},   //
        {add_1_r2, 1},   // 0x408
        {load_l, 1},     // 0x40a: no bus cycle of its own
        {0x332c, 2},     // 0x40c: ADD R2,R3 waits a state for the R2 just loaded
        {load_l, 1},     // 0x40e
        {0xe201, 1},     // 0x410: MOV #1,R2 writes R2 and does not use it
        {muls_r1_r2, 1}, // 0x412
        {0x041a, 3},     // 0x414: STS MACL,R4 waits for the multiplier
        {muls_r1_r2, 1}, // 0x416
        {muls_r1_r2, 3}, // 0x418: back to back
        {muls_r1_r2, 3}, // 0x41a
        {0x4313, 3},     // 0x41c: STC.L GBR,@-R3, two states and one for its write with its own fetch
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
    // The other kinds from the on-chip ROM, each at its address with its cycles. At a longword
    // address an instruction with a data access takes one cycle more than at a word address, for
    // its own fetch.
    constexpr uint32_t sub = 0x482, second = 0x448, third = 0x450, last = 0x460;
    constexpr uint16_t mac_w = 0x441f, tas = 0x411b, clrmac = 0x0028, muls = muls_r1_r2;
    const struct
    {
        uint32_t address;
        uint16_t code;
        unsigned cycles;
    } steps[] = {
        {0x400, mac_w, 4},   // MAC.W @R1+,@R4+: three states and two reads
        {0x402, nop, 1},     //
        {0x404, nop, 1},     //
        {0x406, mac_w, 3},   //
        {0x408, nop, 1},     //
        {0x40a, nop, 1},     //
        {0x40c, nop, 1},     // the multiplier is free again
        {0x40e, tas, 4},     // TAS.B @R1: four states, a read and a write
        {0x410, tas, 5},     //
        {0x412, 0xcdff, 3},  // AND.B #0xff,@(R0,GBR): three states, a read and a write
        {0x414, 0xcf00, 4},  // OR.B #0,@(R0,GBR)
        {0x416, 0xce00, 3},  // XOR.B #0,@(R0,GBR)
        {0x418, 0xcc00, 3},  // TST.B #0,@(R0,GBR): three states and a read, which shares no slot
        {0x41a, 0xcc00, 3},  //
        {0x41c, clrmac, 2},  // CLRMAC reaches the multiplier in an access stage
        {0x41e, clrmac, 1},  //
        {0x420, 0x421a, 2},  // LDS R2,MACL
        {0x422, 0x420a, 1},  // LDS R2,MACH
        {0x424, 0x4116, 2},  // LDS.L @R1+,MACL
        {0x426, 0x4106, 1},  // LDS.L @R1+,MACH
        {0x428, 0x4312, 2},  // STS.L MACL,@-R3
        {0x42a, 0x4302, 1},  // STS.L MACH,@-R3
        {0x42c, muls, 2},    //
        {0x42e, 0x4312, 4},  // STS.L MACL,@-R3 ends a state past the multiply's three
        {0x430, muls, 2},    //
        {0x432, 0x4116, 3},  // LDS.L @R1+,MACL waits for the multiplier
        {0x434, muls, 2},    //
        {0x436, clrmac, 3},  // as does CLRMAC
        {0x438, muls, 2},    //
        {0x43a, 0x421a, 3},  // and LDS R2,MACL
        {0x43c, 0x450b, 2},  // JSR @R5
        {0x43e, nop, 1},     // its slot
        {sub, nop, 1},       // a destination at a word address is fetched with a bus cycle
        {0x484, 0x000b, 2},  // RTS
        {0x486, nop, 1},     //
        {0x440, 0x462b, 2},  // JMP @R6
        {0x442, nop, 1},     //
        {second, 0x4726, 2}, // LDS.L @R7+,PR with its own fetch's bus cycle
        {0x44a, 0x000b, 2},  // RTS, which waits for no load
        {0x44c, nop, 1},     //
        {third, nop, 1},     //
        {0x452, 0x4726, 1},  // LDS.L @R7+,PR without one
        {0x454, 0x000b, 3},  // RTS waits a state for the PR just loaded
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
    for (const auto &step : steps)
    {
        const uint32_t pc = b.cpu().pc;
        const uint64_t cycles = cycles_of(b, 1);
        if (pc != step.address || cycles != step.cycles)
            std::printf("  at 0x%x: %u cycles, not %u at 0x%x\n", unsigned(pc), unsigned(cycles), step.cycles,
                        unsigned(step.address));
        CHECK(pc == step.address && cycles == step.cycles);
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
    CHECK(cdblock_host_command(b, command) == 0);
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
        CHECK(cdblock_host_command(b, command) == 0);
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
        CHECK(cdblock_host_command(b, command) == 0);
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
        CHECK(cdblock_host_command(b, command) == 0);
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
    CHECK(cdblock_host_command(b, command) == 0); // requested at 12, decided at 16
    CHECK(b.run(1) == CDBLOCK_EXIT_BUDGET && b.cpu().pc == irq_handler);
    CHECK(cdblock_clock_cycles(b) == 13 + 9 + 9 && cdblock_instructions(b) == 13);
    CHECK(b.pushed_pc() == entry_handler && b.peek(b.cpu().r[15] + 8, 4) == 0x400 + 2 * 13);
    const auto e = b.log(CDBLOCK_LOG_INTERRUPT);
    CHECK(e.size() == 2 && e[0].value == 80 && e[1].value == 70);
}

void user_break_on_data_waits()
{
    // A user break on a data access waits as an on-chip module's request does: the store at 0x400
    // takes two cycles, its write the second, and the boundary three cycles on accepts the break.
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
    CHECK(cdblock_clock_cycles(b) == 2 + 3 + 9 && cdblock_instructions(b) == 4);
    CHECK(b.pushed_pc() == 0x400 + 2 * 4 && (b.cpu().sr & 0xf0) == 0xf0);
}

void interrupt_request_withdrawn()
{
    // A request that ends while the controller decides on it enters no handler, and one made again
    // waits from its own start.
    const Program p = entry_program({70});
    Board b(p, &clocked);
    unmask(b);
    cdblock_add_stop(b, entry_handler);
    CHECK(cdblock_host_command(b, command) == 0);
    CHECK(b.run(3) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == 3);
    b.write(0x0a000004, 2, 0x0000); // the command flag cleared
    CHECK(b.run(20) == CDBLOCK_EXIT_BUDGET && b.log(CDBLOCK_LOG_INTERRUPT).empty());
    CHECK(cdblock_host_command(b, command) == 0);
    CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
    CHECK(cdblock_clock_cycles(b) == 23 + 4 + 9 && b.log(CDBLOCK_LOG_INTERRUPT).size() == 1);
}

void entry_accesses()
{
    // The entry's fetch, its two pushes and its read of the vector each take the states of the
    // memory they use, and move the DRAM's open row.
    constexpr uint16_t load_r3 = 0x6231; // MOV.W @R3,R2
    constexpr uint32_t table = 0x09000400, stack = 0x09000800;
    const uint8_t vector[4] = {0, 0, uint8_t(entry_handler >> 8), uint8_t(entry_handler)};
    for (const bool same_row : {true, false})
    {
        // The vector table in the buffer DRAM: the vector's two cycles take four states in the
        // open row and seven in another. The load at 0x400 opens r1's row in six cycles, and the
        // handler's load from the table's row finds it open.
        Program p = entry_program({});
        p.org(0x400);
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
        CHECK(cycles_of(b, 1) == 6);
        CHECK(cdblock_host_command(b, command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
        const uint64_t entered = 6 + 4 + 5 + 1 + 2 + (same_row ? 4u : 7u);
        CHECK(cdblock_clock_cycles(b) == entered);
        CHECK(b.resume(1) == CDBLOCK_EXIT_BUDGET && cdblock_clock_cycles(b) == entered + 3);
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
        CHECK(cdblock_host_command(b, command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 4 + 5 + 1 + 7 + 4 + 1);
        CHECK(b.peek(stack - 8, 4) == 0x400 + 2 * 4 && b.peek(stack - 4, 4) == 0);
    }
    {
        // Code in the buffer DRAM: the first NOP opens the row in five cycles, the boundary after
        // it accepts the request, and the entry's fetch takes two states in the open row.
        const Program p = entry_program({70});
        Board b(p, &clocked);
        firmware_bsc(b);
        place(b, buffer, std::vector<uint16_t>(16, nop), 0);
        unmask(b);
        cdblock_add_stop(b, entry_handler);
        CHECK(cdblock_host_command(b, command) == 0);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && cdblock_clock_cycles(b) == 5 + 5 + 2 + 3);
        CHECK(b.pushed_pc() == buffer + 2);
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
    // In the buffer DRAM too, after the NOP that opens the row in five cycles. A TRAPA there takes
    // eleven: three fetches of two states in the open row, the two pushes and the vector's read of
    // one each, and two states more.
    for (const uint16_t code : {uint16_t(0xffff), uint16_t(0xc304)})
    {
        const Program p = entry_program({4});
        Board b(p, &clocked);
        firmware_bsc(b);
        place(b, buffer, {nop, code, nop, nop}, 0);
        cdblock_add_stop(b, entry_handler);
        CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler && cdblock_clock_cycles(b) == 5 + 11);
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
        CHECK(cdblock_host_command(b, command) == 0);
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
    CHECK(cdblock_host_command(b, command) == 0);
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
        CHECK(cdblock_host_command(b, command) == 0);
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


// The DMAC's registers of channel 0 and its operation register.
constexpr uint32_t sar0 = 0x05ffff40, dar0 = 0x05ffff44, tcr0 = 0x05ffff4a, chcr0 = 0x05ffff4e, dmaor = 0x05ffff48;
// CHCR0 for an auto-request transfer of words, both addresses stepping, in cycle-steal mode, and in burst mode.
constexpr uint16_t auto_steal = 0x5c09, auto_burst = 0x5c19;
constexpr unsigned dma_code = 1200; // instructions after the write that starts the transfer

// The clock after DMAOR is written value and dma_code instructions run from the buffer DRAM, with channel 0 set to
// move words from source to destination. Written 0 it moves nothing.
uint64_t dma_clock(uint16_t chcr, uint32_t source, uint32_t destination, uint16_t words, uint16_t value)
{
    Program p;
    Board b(p, &clocked);
    firmware_bsc(b);
    for (unsigned i = 0; i < words; ++i)
    {
        const uint8_t bytes[2] = {uint8_t(i >> 8), uint8_t(i)};
        cdblock_poke(b, source + 2 * i, bytes, 2);
    }
    b.write(sar0, 4, source);
    b.write(dar0, 4, destination);
    b.write(tcr0, 2, words);
    b.write(chcr0, 2, chcr);
    std::vector<uint16_t> code(dma_code + 1, nop);
    code[0] = store_w;
    place(b, buffer, code, dmaor);
    cdblock_cpu cpu = b.cpu();
    cpu.r[2] = value;
    cdblock_set_cpu(b, &cpu);
    const uint64_t clock = cycles_of(b, dma_code + 1);
    if (value)
    {
        CHECK(b.peek(tcr0, 2) == 0 && (b.peek(chcr0 + 1, 1) & 2));
        CHECK(b.peek(destination, 2) == 0 && b.peek(destination + 2 * (words - 1u), 2) == words - 1u);
    }
    return clock;
}

void dma_units_hold_the_bus()
{
    // On-chip RAM to on-chip RAM: a read cycle and a write cycle of one state each (Table 8.12), and the CPU waits
    // for them, in burst mode all at once and in cycle-steal mode one unit after each of its bus cycles. The same
    // code with DMAOR written 0 moves nothing, and a transfer of one word is the control of the count.
    constexpr uint32_t from = 0x0f000000, to = 0x0f000800;
    for (const uint16_t chcr : {auto_steal, auto_burst})
        for (const uint16_t words : {uint16_t(1), uint16_t(16), uint16_t(1024)})
            CHECK(dma_clock(chcr, from, to, words, 1) - dma_clock(chcr, from, to, words, 0) == 2u * words);
    // Buffer DRAM to buffer DRAM in other rows, with the code in a third: each of the unit's two cycles opens its row,
    // five states each. In burst mode the code's row opens once more after the last (three states). In cycle-steal
    // mode it opens again after each unit, but where the code goes into another row anyway, every 256 instructions.
    constexpr uint32_t source = 0x09002000, destination = 0x09004000;
    for (const uint16_t words : {uint16_t(1), uint16_t(16), uint16_t(1024)})
    {
        CHECK(dma_clock(auto_burst, source, destination, words, 1) -
                  dma_clock(auto_burst, source, destination, words, 0) ==
              10u * words + 3);
        CHECK(dma_clock(auto_steal, source, destination, words, 1) -
                  dma_clock(auto_steal, source, destination, words, 0) ==
              13u * words - 3u * (words / 256u));
    }
}

// The cycles that 8 words of an auto-request transfer add over 4, with code_at running NOPs: what each word costs
// the code, as a console's figures for a loop beside the units were taken.
uint64_t dma_cost_of_four(uint16_t chcr, uint32_t source, uint32_t destination, uint32_t code_at)
{
    uint64_t clocks[2];
    const uint16_t words[2] = {4, 8};
    for (unsigned i = 0; i < 2; ++i)
    {
        Program p;
        Board b(p, &clocked);
        firmware_bsc(b);
        b.write(sar0, 4, source);
        b.write(dar0, 4, destination);
        b.write(tcr0, 2, words[i]);
        b.write(chcr0, 2, chcr);
        std::vector<uint16_t> code(201, nop);
        code[0] = store_w;
        place(b, code_at, code, dmaor);
        cdblock_cpu cpu = b.cpu();
        cpu.r[2] = 1;
        cdblock_set_cpu(b, &cpu);
        clocks[i] = cycles_of(b, code.size());
        CHECK(b.peek(tcr0, 2) == 0);
    }
    return clocks[1] - clocks[0];
}

void dma_units_as_on_a_console()
{
    // A console's cycles a word, words in dual address mode by auto-request, beside a loop in the on-chip RAM or in
    // the buffer DRAM, in burst and in cycle steal mode. The moves: within a DRAM row, from one row to another, from
    // the on-chip RAM to the DRAM, from the DRAM to the on-chip RAM, and within the on-chip RAM. The code's row is
    // another one, and beside code in the DRAM a cycle-steal unit makes the code's next fetch open its row again.
    constexpr uint32_t moves[5][2] = {{0x09002000, 0x09002100},
                                      {0x09002000, 0x09004000},
                                      {0x0f000000, 0x09004000},
                                      {0x09002000, 0x0f000800},
                                      {0x0f000000, 0x0f000800}};
    struct Row
    {
        uint32_t code_at;
        uint16_t chcr;
        uint64_t cycles[5];
    };
    const Row rows[] = {{ram, auto_burst, {4, 10, 3, 3, 2}},
                        {ram, auto_steal, {4, 10, 3, 3, 2}},
                        {buffer, auto_burst, {4, 10, 3, 3, 2}},
                        {buffer, auto_steal, {10, 13, 9, 9, 2}}};
    for (const Row &row : rows)
        for (unsigned m = 0; m < 5; ++m)
            CHECK(dma_cost_of_four(row.chcr, moves[m][0], moves[m][1], row.code_at) == 4 * row.cycles[m]);
}

void dma_cycle_steal_goes_by_unit()
{
    // A cycle-steal transfer moves one unit after each of the CPU's bus cycles, and a burst moves them all before the
    // next: after the write that starts it and four NOPs, from the DRAM where each is a bus cycle, the counts left.
    for (const uint16_t chcr : {auto_steal, auto_burst})
    {
        Program p;
        Board b(p, &clocked);
        firmware_bsc(b);
        b.write(sar0, 4, 0x0f000000);
        b.write(dar0, 4, 0x0f000800);
        b.write(tcr0, 2, 1024);
        b.write(chcr0, 2, chcr);
        std::vector<uint16_t> code(8, nop);
        code[0] = store_w;
        place(b, buffer, code, dmaor);
        cdblock_cpu cpu = b.cpu();
        cpu.r[2] = 1;
        cdblock_set_cpu(b, &cpu);
        cycles_of(b, 5);
        const uint32_t left = b.peek(tcr0, 2);
        CHECK(chcr == auto_burst ? left == 0 : left > 1016 && left < 1024);
    }
}

void dma_single_address_uses_wcr2()
{
    // A single address read of the DRAM for the host (channel 1, from memory to the device) takes WCR2's states, not
    // WCR1's: at DRW1's long pitch a full access of five states and columns of two, at short pitch four and columns of
    // one. The control keeps WCR1 at long pitch both times.
    constexpr unsigned words = 64;
    constexpr uint32_t source = 0x09002000;
    const uint64_t lengths[2] = {5 + 2 * (words - 1), 4 + (words - 1)};
    const uint16_t wcr2[2] = {0xffff, 0xfdff};
    for (unsigned i = 0; i < 2; ++i)
    {
        uint64_t clocks[2];
        for (unsigned moves = 0; moves < 2; ++moves)
        {
            Program p;
            Board b(p, &clocked);
            firmware_bsc(b);
            b.write(0x05ffffa4, 2, wcr2[i]);
            b.write(0x05ffff50, 4, source); // SAR1
            b.write(0x05ffff5a, 2, words);  // TCR1
            b.write(0x05ffff5e, 2, 0x1209); // CHCR1: from memory to the device, source stepping, words, DE
            b.write(dmaor, 2, 1);
            std::vector<uint16_t> out(words);
            const long moved = moves ? cdblock_host_transfer(b, words, nullptr, out.data()) : 0;
            CHECK(moved == long(moves ? words : 0));
            place(b, buffer, std::vector<uint16_t>(8, nop), 0);
            clocks[moves] = cycles_of(b, 4);
        }
        // The code's first fetch opens its row either way.
        CHECK(clocks[1] - clocks[0] == lengths[i]);
    }
}

void dma_while_the_cpu_sleeps()
{
    // A cycle-steal transfer goes on while the CPU sleeps, a unit an event, and ends as long after its start as in
    // burst mode: 64 words of two states each.
    Program p;
    Board b(p, &clocked);
    firmware_bsc(b);
    b.write(sar0, 4, 0x0f000000);
    b.write(dar0, 4, 0x0f000800);
    b.write(tcr0, 2, 64);
    b.write(chcr0, 2, auto_steal);
    place(b, buffer, {store_w, 0x001b, nop}, dmaor); // SLEEP
    cdblock_cpu cpu = b.cpu();
    cpu.r[2] = 1;
    cdblock_set_cpu(b, &cpu);
    CHECK(b.run() == CDBLOCK_EXIT_SLEEP);
    const uint64_t asleep = cdblock_clock_cycles(b);
    unsigned events = 0;
    while (b.peek(tcr0, 2) && events < 200)
    {
        const uint64_t next = cdblock_clock_next(b);
        CHECK(next > 0 && next <= 2);
        cdblock_clock_advance(b, next ? next : 1);
        ++events;
    }
    CHECK(b.peek(tcr0, 2) == 0 && (b.peek(chcr0 + 1, 1) & 2) && events >= 60);
    CHECK(cdblock_clock_cycles(b) - asleep <= 128 && cdblock_clock_cycles(b) - asleep >= 120);
    // No unit left: what comes next, if anything, is a link frame of the drive's.
    CHECK(cdblock_clock_next(b) == 0 || cdblock_clock_next(b) > 2);
}

// RCR, RTCSR, RTCNT and RTCOR, each written as a word with its password in the upper byte.
constexpr uint32_t rcr = 0x05ffffac, rtcsr = 0x05ffffae, rtcnt = 0x05ffffb0, rtcor = 0x05ffffb2;

// The cycles 200 NOPs take at address, with the refresh timer at φ/2 matching RTCOR every 100 cycles.
uint64_t refreshed_cycles(uint32_t address, uint8_t refresh, uint16_t wcr1)
{
    Program p;
    p.sled();
    Board b(p, &clocked);
    firmware_bsc(b, wcr1);
    b.write(rtcor, 2, 0x9600 | 49);
    b.write(rcr, 2, 0x5a00 | refresh);
    b.write(rtcsr, 2, 0xa508); // φ/2
    if (address == buffer)
        place(b, buffer, std::vector<uint16_t>(200, nop), 0);
    return cycles_of(b, 200);
}

void refresh_holds_the_bus()
{
    // Code in the DRAM: each refresh holds the next fetch, which then opens the row again (three states more at long
    // pitch). RCR 0x80 refreshes with one wait (RLW 0, RW1 set: four states), 0xb0 with four (seven); at short pitch,
    // RW1 clear, with no waits: three states and the reopening's three. Off, the code takes what it took.
    const uint64_t off = refreshed_cycles(buffer, 0x00, 0xffff);
    CHECK(off == 5 + 199 * 2);
    CHECK(refreshed_cycles(buffer, 0x80, 0xffff) == off + 4 * (4 + 3));
    CHECK(refreshed_cycles(buffer, 0xb0, 0xffff) == off + 4 * (7 + 3));
    CHECK(refreshed_cycles(buffer, 0x80, 0xfdff) == 4 + 199 + 2 * (3 + 3));
    // Self-refresh takes no cycle, and code in the on-chip ROM goes in parallel with the refresh (Table 8.11).
    CHECK(refreshed_cycles(buffer, 0xc0, 0xffff) == off);
    CHECK(refreshed_cycles(0x400, 0xb0, 0xffff) == refreshed_cycles(0x400, 0x00, 0xffff));
}

void refresh_halts_a_burst()
{
    // A burst of 64 words from the DRAM to the DRAM holds 640 cycles; the six refreshes of four states that fall in
    // it hold 24 more (p. 171). Then the code's first fetch opens its row.
    uint64_t clocks[2];
    const uint8_t refresh[2] = {0x00, 0x80};
    for (unsigned i = 0; i < 2; ++i)
    {
        Program p;
        Board b(p, &clocked);
        firmware_bsc(b);
        b.write(sar0, 4, 0x09002000);
        b.write(dar0, 4, 0x09004000);
        b.write(tcr0, 2, 64);
        b.write(chcr0, 2, auto_burst);
        b.write(rtcor, 2, 0x9600 | 49);
        b.write(rcr, 2, 0x5a00 | refresh[i]);
        b.write(rtcsr, 2, 0xa508);
        b.write(dmaor, 2, 1);
        place(b, buffer, std::vector<uint16_t>(8, nop), 0);
        clocks[i] = cycles_of(b, 1);
    }
    CHECK(clocks[0] == 640 + 5 && clocks[1] == clocks[0] + 6 * 4);
}

void refresh_faster_than_itself()
{
    // RTCOR 0 at φ/2 matches every two cycles, and a refresh takes seven: a match while one is under way is taken as
    // that one, so a burst ends and the CPU gets a bus cycle between refreshes.
    Program p;
    Board b(p, &clocked);
    firmware_bsc(b);
    b.write(sar0, 4, 0x09002000);
    b.write(dar0, 4, 0x09004000);
    b.write(tcr0, 2, 64);
    b.write(chcr0, 2, auto_burst);
    b.write(rtcor, 2, 0x9600);
    b.write(rcr, 2, 0x5ab0);
    b.write(rtcsr, 2, 0xa508);
    b.write(dmaor, 2, 1);
    place(b, buffer, std::vector<uint16_t>(100, nop), 0);
    const uint64_t cycles = cycles_of(b, 100);
    CHECK(cycles > 640 + 100 * 7 && cycles < 8000);
}

void refresh_timer_counts()
{
    // RTCNT counts φ/8 to RTCOR and clears, setting CMF, which a 0 written clears only after a read of 1. A count past
    // RTCOR goes through FF first.
    Program p;
    Board b(p, &clocked);
    b.write(rtcor, 2, 0x9609);
    b.write(rtcsr, 2, 0xa510); // φ/8
    b.write(rtcnt, 2, 0x0050); // a wrong password: ignored
    cdblock_clock_advance(b, 79);
    CHECK(b.peek(rtcnt + 1, 1) == 9 && b.peek(rtcsr + 1, 1) == 0x10);
    cdblock_clock_advance(b, 1);
    CHECK(b.peek(rtcnt + 1, 1) == 0 && b.peek(rtcsr + 1, 1) == 0x90);
    b.write(rtcsr, 2, 0xa510); // CMF written 0 before it was read
    CHECK(b.peek(rtcsr + 1, 1) == 0x90);
    b.read(rtcsr, 2);
    b.write(rtcsr, 2, 0xa510);
    CHECK(b.peek(rtcsr + 1, 1) == 0x10);
    b.write(rtcnt, 2, 0x69c8); // 200, past RTCOR: 56 counts to FF's wrap, 10 more to the match
    cdblock_clock_advance(b, 8 * 66 - 1);
    CHECK(b.peek(rtcsr + 1, 1) == 0x10);
    cdblock_clock_advance(b, 1);
    CHECK(b.peek(rtcsr + 1, 1) == 0x90);
}

void refresh_compare_interrupt()
{
    // CMIE requests the refresh timer's interrupt at IPRE's bits 7-4, vector 113, a module's: accepted three cycles
    // after the match at cycle 80. Without CMIE nothing is requested.
    const Program p = entry_program({113});
    for (const uint16_t cmie : {uint16_t(0x40), uint16_t(0)})
    {
        Board b(p, &clocked);
        unmask(b);
        b.write(0x05ffff8c, 2, 0x0070); // IPRE: the refresh timer at 7
        cdblock_add_stop(b, entry_handler);
        b.write(rtcor, 2, 0x9609);
        b.write(rtcsr, 2, 0xa510 | cmie);
        if (cmie)
        {
            CHECK(b.run() == CDBLOCK_EXIT_STOP && b.cpu().pc == entry_handler);
            CHECK(cdblock_clock_cycles(b) == 80 + 3 + 9);
        }
        else
        {
            CHECK(b.run(300) == CDBLOCK_EXIT_BUDGET);
        }
    }
}
}

const std::vector<Test> cycle_tests = {
    {"cycles: the measured kinds from the buffer", buffer_kernels},
    {"cycles: the wait and DRAM control registers", registers_set_the_states},
    {"cycles: code in the on-chip ROM", onchip_code},
    {"cycles: the other kinds in the on-chip ROM", onchip_kinds},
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
    {"cycles: a DMA unit's bus cycles hold the bus", dma_units_hold_the_bus},
    {"cycles: DMA units against a console's figures", dma_units_as_on_a_console},
    {"cycles: a cycle-steal transfer goes by unit", dma_cycle_steal_goes_by_unit},
    {"cycles: a single address DMA takes WCR2's states", dma_single_address_uses_wcr2},
    {"cycles: a transfer while the CPU sleeps", dma_while_the_cpu_sleeps},
    {"cycles: a refresh holds the bus", refresh_holds_the_bus},
    {"cycles: a refresh halts a burst", refresh_halts_a_burst},
    {"cycles: a period shorter than a refresh", refresh_faster_than_itself},
    {"cycles: the refresh timer counts", refresh_timer_counts},
    {"cycles: the refresh timer's interrupt", refresh_compare_interrupt},
};
