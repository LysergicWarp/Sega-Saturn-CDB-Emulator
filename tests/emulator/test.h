#pragma once
// Shared by the test files: the check macro, a board wrapper and each file's table of tests.
#include "cdblock.h"
#include "program.h"

#include <cstdio>
#include <string>
#include <vector>

extern int failures, assertions;

#define CHECK(condition)                                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        ++assertions;                                                                                                  \
        if (!(condition))                                                                                              \
        {                                                                                                              \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);                                         \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)

struct Board
{
    cdblock_board *b = nullptr;
    explicit Board(const Program &p, const cdblock_options *options = nullptr)
    {
        b = cdblock_create(p.rom.data(), p.rom.size(), options);
        if (!b)
            std::printf("  create failed: %s\n", cdblock_last_error(nullptr));
    }
    // Takes over a board the library made, a clone.
    explicit Board(cdblock_board *board) : b(board)
    {
    }
    ~Board()
    {
        cdblock_destroy(b);
    }
    Board(const Board &) = delete;
    Board &operator=(const Board &) = delete;
    operator cdblock_board *() const
    {
        return b;
    }

    cdblock_cpu cpu() const
    {
        cdblock_cpu c;
        cdblock_get_cpu(b, &c);
        return c;
    }
    int run(uint64_t budget = 100000) const
    {
        return cdblock_run(b, budget, nullptr);
    }
    int resume(uint64_t budget = 100000) const
    {
        return cdblock_run_from_stop(b, budget, nullptr);
    }
    uint32_t read(uint32_t address, unsigned size) const
    {
        uint32_t value = 0;
        cdblock_bus_read(b, address, size, &value);
        return value;
    }
    void write(uint32_t address, unsigned size, uint32_t value) const
    {
        cdblock_bus_write(b, address, size, value);
    }
    uint32_t peek(uint32_t address, unsigned size) const
    {
        uint8_t bytes[4] = {};
        cdblock_peek(b, address, bytes, size);
        uint32_t value = 0;
        for (unsigned i = 0; i < size; ++i)
            value = value << 8 | bytes[i];
        return value;
    }
    std::vector<cdblock_log_entry> log(uint32_t kind) const
    {
        std::vector<cdblock_log_entry> out;
        for (size_t i = 0; i < cdblock_log_count(b); ++i)
        {
            cdblock_log_entry e;
            cdblock_log_get(b, i, &e);
            if (e.kind == kind)
                out.push_back(e);
        }
        return out;
    }
    std::string error() const
    {
        return cdblock_last_error(b);
    }
    // The word pushed at the top of the stack, the return PC of the last exception.
    uint32_t pushed_pc() const
    {
        return peek(cpu().r[15], 4);
    }
};

inline bool contains(const std::string &text, const char *part)
{
    return text.find(part) != std::string::npos;
}

// The number of the instruction the clock's cycle falls in, on a board that has run Program::loop
// alone from reset: the loop's BRA takes two cycles and its NOP one.
inline uint64_t loop_instruction(uint64_t cycle)
{
    const uint64_t pass = (cycle - 1) / 3;
    return 2 * pass + ((cycle - 1) % 3 == 2 ? 2 : 1);
}

// A host command for the tests that only need the interface's command flag raised.
inline constexpr uint16_t host_command[4] = {0x0100, 0, 0, 0};

// SCI0 and ITU3 as the firmware sets them for the link: clocked synchronous at 50,000 bit/s,
// transmitting and receiving, and COMREQ captured.
inline void sci0(const Board &b)
{
    b.write(0x05fffec0, 1, 0x80); // SMR0: clocked synchronous, φ
    b.write(0x05fffec1, 1, 99);   // BRR0: 3200 cycles a byte
    b.write(0x05fffec2, 1, 0x70); // SCR0: TE, RE and RIE, so each transfer's end is an event
    b.write(0x05ffff23, 1, 0x50); // TIOR3: capture B on falling edges
}

// DMA channel 0 from the decoder into the buffer at 0x09002000, for one sector's 1170 words.
inline void arm_channel0(const Board &b)
{
    b.read(0x05ffff4e, 2);              // TE clears only after it reads 1
    b.write(0x05ffff44, 4, 0x09002000); // DAR0
    b.write(0x05ffff4a, 2, 1170);       // TCR0
    b.write(0x05ffff4e, 2, 0x4369);     // CHCR0: from the device to memory, words, DE
    b.write(0x05ffff48, 2, 0x0001);     // DMAOR: DME
}

struct Test
{
    const char *name;
    void (*run)();
};

extern const std::vector<Test> cpu_tests, interrupt_tests, exception_tests, sh7034_tests, serial_tests, board_tests,
    timing_tests, cycle_tests, drive_tests, api_tests, state_tests;
