#include "handle.h"

#include <cstring>
#include <vector>

using cdblock::Board;
using cdblock::Card;
using cdblock::caught;
using cdblock::Exit;
using cdblock::fail;
using cdblock::guarded;
using cdblock::LogKind;

// The library's values that the header's numbers stand for.
static_assert(Card::period == CDBLOCK_CARD_PERIOD);
static_assert(cdblock::Interface::fifo_words == CDBLOCK_FIFO_WORDS);
static_assert(int(Exit::Error) == CDBLOCK_EXIT_ERROR);
static_assert(int(Exit::Stop) == CDBLOCK_EXIT_STOP);
static_assert(int(Exit::Budget) == CDBLOCK_EXIT_BUDGET);
static_assert(int(Exit::Sleep) == CDBLOCK_EXIT_SLEEP);
static_assert(int(Exit::Write) == CDBLOCK_EXIT_WRITE);
static_assert(uint32_t(LogKind::HostFlags) == CDBLOCK_LOG_HOST_FLAGS);
static_assert(uint32_t(LogKind::PortWrite) == CDBLOCK_LOG_PORT_WRITE);
static_assert(uint32_t(LogKind::LinkSent) == CDBLOCK_LOG_LINK_SENT);
static_assert(uint32_t(LogKind::LinkMissed) == CDBLOCK_LOG_LINK_MISSED);
static_assert(uint32_t(LogKind::CardVideo) == CDBLOCK_LOG_CARD_VIDEO);
static_assert(uint32_t(LogKind::CardAudio) == CDBLOCK_LOG_CARD_AUDIO);
static_assert(uint32_t(LogKind::CardWrite) == CDBLOCK_LOG_CARD_WRITE);
static_assert(uint32_t(LogKind::Interrupt) == CDBLOCK_LOG_INTERRUPT);
static_assert(uint32_t(LogKind::Exception) == CDBLOCK_LOG_EXCEPTION);
static_assert(uint32_t(LogKind::Violation) == CDBLOCK_LOG_VIOLATION);
static_assert(uint32_t(LogKind::Read) == CDBLOCK_LOG_READ);
static_assert(uint32_t(LogKind::Write) == CDBLOCK_LOG_WRITE);
static_assert(uint32_t(LogKind::DriveCommand) == CDBLOCK_LOG_DRIVE_COMMAND);
static_assert(uint32_t(LogKind::DriveReport) == CDBLOCK_LOG_DRIVE_REPORT);
static_assert(uint32_t(LogKind::DriveSector) == CDBLOCK_LOG_DRIVE_SECTOR);
static_assert(uint32_t(LogKind::SerialSent) == CDBLOCK_LOG_SERIAL_SENT);
static_assert(uint32_t(LogKind::SerialLost) == CDBLOCK_LOG_SERIAL_LOST);
static_assert(uint32_t(LogKind::DriveAudio) == CDBLOCK_LOG_DRIVE_AUDIO);
static_assert(uint32_t(LogKind::LinkStrobe) == CDBLOCK_LOG_LINK_STROBE);
static_assert(uint32_t(LogKind::InterruptRequest) == CDBLOCK_LOG_INTERRUPT_REQUEST);
static_assert(uint32_t(LogKind::InterruptMask) == CDBLOCK_LOG_INTERRUPT_MASK);
static_assert(uint32_t(LogKind::DmaRead) == CDBLOCK_LOG_DMA_READ);
static_assert(uint32_t(LogKind::DmaWrite) == CDBLOCK_LOG_DMA_WRITE);
static_assert(int(cdblock::Drive::Kind::Silent) == CDBLOCK_DRIVE_SILENT);
static_assert(int(cdblock::Drive::Kind::Fed) == CDBLOCK_DRIVE_FED);
static_assert(int(cdblock::Drive::Kind::Disc) == CDBLOCK_DRIVE_DISC);

namespace
{

thread_local std::string create_error;

int run(cdblock_board *b, uint64_t budget, bool skip, uint32_t *pc, bool in_cycles = false)
{
    const auto exit = b->board->run(budget, skip, in_cycles);
    if (pc)
        *pc = b->board->cpu_state().pc;
    return int(exit);
}

}

extern "C"
{

cdblock_board *cdblock_create(const uint8_t *rom, size_t rom_size, const cdblock_options *options)
{
    try
    {
        if (!rom || rom_size != Board::rom_size)
        {
            create_error = "the ROM must be " + std::to_string(Board::rom_size) + " bytes";
            return nullptr;
        }
        cdblock::BoardOptions o;
        if (options)
        {
            o.test_low = options->flags & CDBLOCK_TEST_LOW;
            o.pc0_high = options->flags & CDBLOCK_PC0_HIGH;
            o.probe_mirror = options->flags & CDBLOCK_PROBE_MIRROR;
            o.device_timing = options->flags & CDBLOCK_DEVICE_TIMING;
            o.clock = options->flags & CDBLOCK_CLOCK;
            if (options->card_rom)
            {
                if (options->card_rom_size == 0 || options->card_rom_size > Card::rom_size)
                {
                    create_error = "the card ROM must be 1 byte to " + std::to_string(Card::rom_size / 1024) + " KB";
                    return nullptr;
                }
                o.card_rom.assign(options->card_rom, options->card_rom + options->card_rom_size);
            }
        }
        auto b = std::make_unique<cdblock_board>();
        b->board = std::make_unique<Board>(std::vector<uint8_t>(rom, rom + rom_size), std::move(o));
        return b.release();
    }
    catch (const std::exception &e)
    {
        create_error = e.what();
        return nullptr;
    }
}

void cdblock_destroy(cdblock_board *b)
{
    delete b;
}

cdblock_board *cdblock_clone(const cdblock_board *b)
{
    try
    {
        auto copy = std::make_unique<cdblock_board>();
        copy->board = b->board->clone();
        return copy.release();
    }
    catch (const std::exception &e)
    {
        create_error = e.what();
        return nullptr;
    }
}

const char *cdblock_last_error(const cdblock_board *b)
{
    return b ? b->board->error.c_str() : create_error.c_str();
}

size_t cdblock_state_size(cdblock_board *b)
{
    return b->board->save_state(nullptr);
}

int cdblock_state_save(cdblock_board *b, uint8_t *out, size_t size)
{
    const size_t needed = b->board->save_state(nullptr);
    if (!out)
        return fail(b, "no buffer given");
    if (size < needed)
        return fail(b,
                    "the state takes " + std::to_string(needed) + " bytes, and the buffer has " + std::to_string(size));
    b->board->save_state(out);
    return 0;
}

int cdblock_state_load(cdblock_board *b, const uint8_t *in, size_t size)
{
    if (!in)
        return fail(b, "no state given");
    // A state the board refuses leaves it as it was, so the board does not fail.
    try
    {
        b->board->load_state(in, size);
        return 0;
    }
    catch (const std::exception &e)
    {
        return fail(b, e.what());
    }
}

int cdblock_reset(cdblock_board *b)
{
    return caught(b, [&] {
        b->board->reset();
        return 0;
    });
}

int cdblock_run(cdblock_board *b, uint64_t budget, uint32_t *pc)
{
    return run(b, budget, false, pc);
}
int cdblock_run_from_stop(cdblock_board *b, uint64_t budget, uint32_t *pc)
{
    return run(b, budget, true, pc);
}
int cdblock_step(cdblock_board *b, uint32_t *pc)
{
    return run(b, 1, true, pc);
}
int cdblock_run_cycles(cdblock_board *b, uint64_t cycles, uint32_t *pc)
{
    return run(b, cycles, false, pc, true);
}

int cdblock_add_stop(cdblock_board *b, uint32_t pc)
{
    if (pc & 1)
        return fail(b, "stop address must be even");
    b->board->run_control().add_stop(pc);
    return 0;
}

int cdblock_remove_stop(cdblock_board *b, uint32_t pc)
{
    b->board->run_control().remove_stop(pc);
    return 0;
}

void cdblock_clear_stops(cdblock_board *b)
{
    b->board->run_control().clear_stops();
}

int cdblock_add_write_stop(cdblock_board *b, uint32_t start, uint32_t end)
{
    if (end <= start)
        return fail(b, "a range ends after it starts");
    b->board->run_control().add_write_stop(start, end);
    return 0;
}

void cdblock_clear_write_stops(cdblock_board *b)
{
    b->board->run_control().clear_write_stops();
}
uint64_t cdblock_instructions(const cdblock_board *b)
{
    return b->board->instructions();
}

void cdblock_get_cpu(cdblock_board *b, cdblock_cpu *cpu)
{
    const auto &s = b->board->cpu_state();
    std::memcpy(cpu->r, s.r, sizeof cpu->r);
    cpu->pc = s.pc;
    cpu->pr = s.pr;
    cpu->sr = s.sr;
    cpu->gbr = s.gbr;
    cpu->vbr = s.vbr;
    cpu->mach = s.mach;
    cpu->macl = s.macl;
    cpu->delay = s.delay;
}

int cdblock_set_cpu(cdblock_board *b, const cdblock_cpu *cpu)
{
    if ((cpu->pc & 1) || (cpu->delay & 1))
        return fail(b, "PC must be even");
    auto &s = b->board->cpu_state();
    std::memcpy(s.r, cpu->r, sizeof s.r);
    s.pc = cpu->pc;
    s.pr = cpu->pr;
    s.sr = cpu->sr & cdblock::Sh1::SH_FLAGS;
    s.gbr = cpu->gbr;
    s.vbr = cpu->vbr;
    s.mach = cdblock::Sh1::mach_bits(cpu->mach);
    s.macl = cpu->macl;
    s.delay = cpu->delay;
    b->board->request_interrupt_check();
    return 0;
}

int cdblock_peek(cdblock_board *b, uint32_t address, uint8_t *bytes, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (!b->board->peek(address + uint32_t(i), bytes[i]))
            return fail(b, "nothing to peek at " + cdblock::hex(address + uint32_t(i)));
    return 0;
}

int cdblock_poke(cdblock_board *b, uint32_t address, const uint8_t *bytes, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (!b->board->poke(address + uint32_t(i), bytes[i]))
            return fail(b, "poke reaches RAM and the buffer only, not " + cdblock::hex(address + uint32_t(i)));
    return 0;
}

int cdblock_bus_read(cdblock_board *b, uint32_t address, unsigned size, uint32_t *value)
{
    if (size != 1 && size != 2 && size != 4)
        return fail(b, "size must be 1, 2 or 4");
    return guarded(b, [&] {
        *value = b->board->bus_read(address, size);
        return 0;
    });
}

int cdblock_bus_write(cdblock_board *b, uint32_t address, unsigned size, uint32_t value)
{
    if (size != 1 && size != 2 && size != 4)
        return fail(b, "size must be 1, 2 or 4");
    return guarded(b, [&] {
        b->board->bus_write(address, size, value);
        return 0;
    });
}

void cdblock_set_lenient(cdblock_board *b, int lenient)
{
    b->board->lenient = lenient != 0;
}

int cdblock_add_code_range(cdblock_board *b, uint32_t start, uint32_t end)
{
    if (end <= start)
        return fail(b, "a range ends after it starts");
    b->board->run_control().add_code_range(start, end);
    return 0;
}

int cdblock_add_write_area(cdblock_board *b, uint32_t start, uint32_t end)
{
    if (end <= start)
        return fail(b, "an area ends after it starts");
    b->board->run_control().add_write_area(start, end);
    return 0;
}

void cdblock_clear_checks(cdblock_board *b)
{
    b->board->run_control().clear_checks();
}

int cdblock_add_watch(cdblock_board *b, uint32_t start, uint32_t end)
{
    if (end <= start)
        return fail(b, "a range ends after it starts");
    b->board->logbook().add_watch(start, end);
    return 0;
}

void cdblock_clear_watches(cdblock_board *b)
{
    b->board->logbook().clear_watches();
}
}
