#include "board.h"
#include "../state.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>

namespace cdblock
{

std::string hex(uint32_t value)
{
    char text[16];
    std::snprintf(text, sizeof text, "0x%08" PRIx32, value);
    return text;
}

namespace
{

uint32_t big(const uint8_t *p, unsigned size)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < size; ++i)
        value = value << 8 | p[i];
    return value;
}

void put(uint8_t *p, unsigned size, uint32_t value)
{
    for (unsigned i = 0; i < size; ++i)
        p[i] = uint8_t(value >> (8 * (size - 1 - i)));
}

// The board's memories but the two ROMs: the 512 KB buffer with two bytes past it that the
// firmware's startup probe of the buffer touches, the on-chip RAM and the interface chip's registers.
constexpr uint32_t buffer_size = 0x80000, probe_size = 2, ram_size = 0x1000, interface_size = 0x20;

// The card's two register windows, each 0x100 bytes, as offsets in area 2's 16-bit half.
constexpr uint32_t card_windows[] = {0x100000, 0x180000}, card_window_size = 0x100;

bool card_window(uint32_t offset)
{
    for (const uint32_t start : card_windows)
        if (offset >= start && offset < start + card_window_size)
            return true;
    return false;
}

// Where an access goes, by the address decode of section 8.3: A31..A28 are ignored, A27 selects
// the 8- or 16-bit half of an area and A26..A24 the area. The offset is the device's.
struct Target
{
    enum Device
    {
        Rom,
        Buffer,
        Probe,
        Interface,
        Card,
        Modules,
        CardRom,
        Ram,
        Unmapped
    } device;
    uint32_t offset;
};

// Inline, as every access and fetch goes through it.
inline Target decode(uint32_t address, unsigned size)
{
    const uint32_t a = address & 0x0fffffff, o = a & 0x00ffffff;
    const bool wide = (a & 0x08000000) != 0;
    switch (a >> 24 & 7)
    {
    case 0: // the mask ROM, repeating through area 0
        return {Target::Rom, a & (Board::rom_size - 1)};
    case 1:
        if (!wide)
            break;
        if (o < buffer_size)
            return {Target::Buffer, o};
        // Past the buffer the decode is unknown: a board option.
        if (o + size <= buffer_size + probe_size)
            return {Target::Probe, o - buffer_size};
        break;
    case 2:
        if (!wide)
            break;
        if (o < interface_size)
            return {Target::Interface, o};
        if (card_window(o))
            return {Target::Card, o};
        break;
    case 5: // the on-chip modules, repeating through the 8-bit half
        if (!wide)
            return {Target::Modules, a & (onchip::MODULE_SPACE - 1)};
        break;
    case 6: // CS6: the card ROM
        if (wide)
            return {Target::CardRom, o & (Card::rom_size - 1)};
        break;
    case 7: // the on-chip RAM, repeating through the 16-bit half
        if (wide)
            return {Target::Ram, o & (ram_size - 1)};
        break;
    }
    return {Target::Unmapped, 0};
}

// Whether code there is fetched 32 bits at a time: the on-chip ROM and RAM.
bool wide_fetch(const Target &t)
{
    return t.device == Target::Rom || t.device == Target::Ram;
}

// The states of a CPU access as the bus state controller's registers set them (Hardware Manual
// Table 8.4 and section 8.5). The on-chip ROM and RAM take one state and are 32 bits wide. Every
// other device is on a 16-bit bus, where a longword is two cycles, but the modules below
// MODULE_16_BIT, a cycle a byte. Unconfirmed: the card's access times, and the two cycles of a
// longword in the modules' 16-bit half and of a word in their 8-bit half.
unsigned bus_states(Sh7034 &bsc, const Target &t, uint32_t address, unsigned size, bool write)
{
    const unsigned cycles = size == 4 ? 2 : 1;
    if (t.device == Target::Buffer || t.device == Target::Probe)
    {
        unsigned states = 0;
        for (unsigned i = 0; i < cycles; ++i)
            states += bsc.area1_states((address & 0x0fffffff) + 2 * i, write);
        return states;
    }
    bsc.left_area1();
    switch (t.device)
    {
    case Target::Rom:
    case Target::Ram:
        return 1;
    case Target::Modules:
        return Sh7034::module_states * (t.offset < onchip::MODULE_16_BIT ? size : cycles);
    case Target::Interface:
    case Target::Card:
        return cycles * bsc.long_wait_states(false);
    case Target::CardRom:
        return cycles * bsc.long_wait_states(true);
    default:
        // An unmapped access fails the board.
        return 0;
    }
}

// The entry of an interrupt or an address error takes five states, a fetch from the code it leaves
// and its three accesses: nine with the code, the stack and the vector table in on-chip memory,
// one more than TRAPA there (Hardware Manual Table 5.5, Programming Manual Figures 7.93 and 7.95).
// On a console a loop in the on-chip RAM lost two cycles more to an interrupt than to a TRAPA with
// the same handler, and a compare match reached its handler one cycle later under code in the
// buffer DRAM. The fetch is this model's reading of that cycle, unconfirmed.
constexpr uint64_t entry_states = 5;
// An entry that ends SLEEP takes three states more. On a console a compare match reached its
// handler three cycles later out of SLEEP than at the soonest from running code. Unconfirmed for
// an address error.
constexpr uint64_t wake_states = 3;
// An illegal instruction's entry takes TRAPA's time at its address (Figures 7.93 and 7.96).
constexpr uint16_t trapa = 0xc300;

// What a read from the card's absent bus gives: all ones, as a bus floating high would,
// unconfirmed.
uint32_t floating(unsigned size)
{
    return size == 4 ? 0xffffffff : size == 2 ? 0xffff : 0xff;
}

// Accesses to a 16-bit device: a longword is two word cycles, a byte one lane of a word.
template <class Read> uint32_t read16_device(uint32_t offset, unsigned size, Read read)
{
    if (size == 4)
        return uint32_t(read(offset)) << 16 | read(offset + 2);
    const uint16_t word = read(offset & ~1u);
    return size == 2 ? word : (offset & 1) ? word & 0xff : word >> 8;
}

template <class Write> void write16_device(uint32_t offset, unsigned size, uint32_t value, Write write)
{
    if (size == 4)
    {
        write(offset, uint16_t(value >> 16), 0xffff);
        write(offset + 2, uint16_t(value), 0xffff);
    }
    else if (size == 2)
    {
        write(offset, uint16_t(value), 0xffff);
    }
    else
    {
        write(offset & ~1u, uint16_t((offset & 1) ? value & 0xff : (value & 0xff) << 8),
              (offset & 1) ? 0x00ff : 0xff00);
    }
}

uint8_t byte_of(uint16_t word, uint32_t offset)
{
    return uint8_t((offset & 1) ? word : word >> 8);
}

// Coverage keeps one byte per halfword of each region code can run from, by canonical address:
// the ROM from 0, the buffer from 0x09000000, the card ROM from 0x0e000000, the RAM from 0x0f000000.
constexpr size_t rom_halves = Board::rom_size / 2, buffer_halves = buffer_size / 2, card_halves = Card::rom_size / 2,
                 ram_halves = ram_size / 2;
constexpr size_t buffer_first = rom_halves, card_first = buffer_first + buffer_halves,
                 ram_first = card_first + card_halves;
constexpr size_t all_halves = ram_first + ram_halves;
struct Region
{
    uint32_t base;
    size_t first, halves;
};
constexpr Region regions[] = {{0, 0, rom_halves},
                              {0x09000000, buffer_first, buffer_halves},
                              {0x0e000000, card_first, card_halves},
                              {0x0f000000, ram_first, ram_halves}};

}

Board::Board(std::vector<uint8_t> rom_image, BoardOptions board_options)
    : options(std::move(board_options)), rom(std::move(rom_image)), ram(ram_size, 0), buffer(buffer_size, 0),
      cpu(*this), sh7034_(*this), iface(*this), card_(*this, options.card_rom), link_(*this), serial_(*this),
      drive_(std::make_unique<SilentDrive>()), covered(all_halves, 0)
{
    options.card_rom.clear();
    rom_sum = crc32(rom.data(), rom.size());
    test_grounded = options.test_low;
    reset();
}

namespace
{

// The size of what a state starts with: the state's size and the CRC-32 of the rest.
constexpr size_t state_start = 8 + 4;

}

size_t Board::save_state(uint8_t *out)
{
    StateIo io = StateIo::writer(out);
    uint32_t sum = 0;
    uint64_t size = 0;
    io.u64(size);
    io.u32(sum);
    identify(io);
    exchange(io);
    if (out)
    {
        // The size and the CRC-32, now that the bytes are there.
        size = io.position();
        sum = crc32(out + state_start, io.position() - state_start);
        StateIo start = StateIo::writer(out);
        start.u64(size);
        start.u32(sum);
    }
    return io.position();
}

void Board::load_state(const uint8_t *in, size_t size)
{
    StateIo io = StateIo::reader(in, size);
    uint32_t sum = 0;
    uint64_t length = 0;
    io.u64(length);
    io.u32(sum);
    if (length != size)
        throw StateError("the state is " + std::to_string(length) + " bytes long, and " + std::to_string(size) +
                         " were given");
    if (crc32(in + state_start, size - state_start) != sum)
        throw StateError("the state's bytes do not match its CRC-32");
    identify(io);
    // The parts take their fields in place, so a state refused part way is undone from the bytes
    // of the state the board had.
    StateIo sizing = StateIo::writer(nullptr);
    exchange(sizing);
    std::vector<uint8_t> before(sizing.position());
    StateIo keep = StateIo::writer(before.data());
    exchange(keep);
    try
    {
        exchange(io);
        if (io.left())
            throw StateError("the state has bytes after its last field");
    }
    catch (...)
    {
        try
        {
            StateIo undo = StateIo::reader(before.data(), before.size());
            exchange(undo);
        }
        catch (...)
        {
            // Only memory running out stops the undo. What the board then holds is no board's state.
            failed = true;
            throw std::runtime_error("a refused state could not be undone, and the board needs a reset");
        }
        throw;
    }
}

void Board::identify(StateIo &io)
{
    io.same(rom_sum, "another ROM");
    card_.identify(io);
    io.same(uint32_t(options.test_low) | uint32_t(options.pc0_high) << 1 | uint32_t(options.probe_mirror) << 2 |
                uint32_t(options.device_timing) << 3 | uint32_t(options.clock) << 4,
            "other options");
    drive_.drive->identify(io);
}

void Board::exchange(StateIo &io)
{
    io.bytes(ram.data(), ram.size());
    io.bytes(buffer.data(), buffer.size());
    io.bytes(probe, sizeof probe);
    cpu.exchange(io);
    pipeline_.exchange(io);
    sh7034_.exchange(io);
    iface.exchange(io);
    // A board without a card has no card state: the memory and the words the caller gave it are
    // out of the SH-1's reach there.
    if (card_.present())
        card_.exchange(io);
    link_.exchange(io);
    serial_.exchange(io);
    drive_.drive->exchange(io);
    io.u64(executed);
    io.u64(next_card_tick);
    io.u64(sector_start);
    io.u64(sector_period);
    io.u32(sector_word);
    io.u32(sector_moved);
    io.u32(sector_address);
    io.u16(sector_status);
    io.require(sector_period ? sector_word < iface.decoder_words() && sector_moved <= sector_word
                             : !sector_start && !sector_word && !sector_moved && !sector_address && !sector_status,
               "sector words");
    io.u32(current_pc);
    // A CPU address error not yet taken, the text of the last one, and the entry of one taken.
    io.flag(cpu_fault);
    io.text(fault_text);
    io.flag(in_fault_entry);
    io.flag(test_grounded);
    // A failed board, with the error that failed it.
    io.flag(failed);
    std::string reason = failed ? error : std::string();
    io.text(reason);
    if (!io.loading())
        return;
    error = reason;
    // A write stop's hit and an instruction's timing that a failed run left are dropped, and the
    // next device event is found again.
    run_.reset();
    timing = entering = false;
    drive_due = drive_.drive->due();
    // The drive's next action lies ahead of the clock, on every board that has not failed.
    io.require(failed || !drive_due || drive_due > sh7034_.cycles(), "time of the drive's next action");
    io.require(failed || !sector_period || word_due() > sh7034_.cycles(), "time of the sector's next word");
    // The multiplier is free within a multiply's states of the clock.
    io.require(pipeline_.fits(sh7034_.cycles()), "multiplier time");
    events_moved();
}

std::unique_ptr<Board> Board::clone() const
{
    std::unique_ptr<Board> copy(new Board(*this));
    copy->cpu.rebind(*copy);
    copy->sh7034_.rebind(*copy);
    copy->iface.rebind(*copy);
    copy->card_.rebind(*copy);
    copy->link_.rebind(*copy);
    copy->serial_.rebind(*copy);
    return copy;
}

void Board::reset()
{
    failed = false;
    error.clear();
    sh7034_.reset();
    iface.reset();
    card_.reset();
    link_.reset();
    serial_.reset();
    drive_.drive->reset(sh7034_.cycles());
    drive_due = drive_.drive->due();
    sector_start = sector_period = 0;
    sector_word = sector_moved = sector_address = 0;
    sector_status = 0;
    events_moved();
    cpu_fault = taking_fault = in_fault_entry = false;
    executed = 0;
    next_card_tick = Card::period;
    pipeline_.reset();
    timing = entering = false;
    run_.reset();
    // Memory keeps its contents. Only the CPU's registers and the modules reset.
    cpu.reset();
}

// An error the board cannot go on from, as the drive's own are: the run ends and the board needs a
// reset.
void Board::fail(const std::string &text) const
{
    throw std::runtime_error(text);
}

void Board::violation(const std::string &text)
{
    if (!lenient)
        fail(text);
    log(LogKind::Violation, 0, 0, text);
}

void Board::unmodeled_read(uint32_t address, const char *what)
{
    violation(std::string(what ? what : "read of an unmodeled register") + " at " + hex(address));
}

uint32_t Board::load(uint32_t address, unsigned size, Master master)
{
    address = aligned(address, size, master, "read");
    if (timing && master == Master::Cpu)
        pass_access(address, size, false);
    if (master != Master::Caller && sh7034_.break_armed())
        sh7034_.break_on(address, master == Master::Dma, false, false, size);
    const uint32_t value = load_decoded(address, size, master);
    if (timing && master == Master::Cpu)
        after_cpu_cycle();
    if (master == Master::Cpu && logbook_.watched(address, size))
        log(LogKind::Read, address, value, {}, size);
    return value;
}

void Board::store(uint32_t address, unsigned size, uint32_t value, Master master)
{
    address = aligned(address, size, master, "write");
    if (timing && master == Master::Cpu)
        pass_access(address, size, true);
    if (master != Master::Caller && sh7034_.break_armed())
        sh7034_.break_on(address, master == Master::Dma, false, true, size);
    if (master == Master::Cpu && logbook_.watched(address, size))
        log(LogKind::Write, address, value, {}, size);
    store_decoded(address, size, value, master);
    if (master == Master::Cpu)
        run_.wrote(address, size);
    if (timing && master == Master::Cpu)
        after_cpu_cycle();
    else if (master == Master::Caller)
        sh7034_.drain_steals();
}

void Board::pass_access(uint32_t address, unsigned size, bool write)
{
    if (!entering)
        pipeline_.access();
    const Target t = decode(address, size);
    cpu_cycle(bus_states(sh7034_, t, address, size, write));
}

void Board::wait_bus()
{
    // The wait may bring a DREQ's units, which hold the bus on.
    while (sh7034_.cycles() < sh7034_.bus_free_at())
        advance(sh7034_.bus_free_at() - sh7034_.cycles());
}

void Board::dma_cycle(uint32_t address, unsigned size, bool write, bool single)
{
    if (!options.clock)
        return;
    const Target t = decode(address, size);
    // A single address cycle differs only in area 1: areas 0, 2 and 6 take one state and the long
    // wait either way (Tables 8.5 and 8.6).
    if (single && (t.device == Target::Buffer || t.device == Target::Probe))
        sh7034_.hold_bus(sh7034_.area1_states(address & 0x0fffffff, write, true));
    else
        sh7034_.hold_bus(bus_states(sh7034_, t, address, size, write));
}

// A misaligned CPU access goes ahead at the address with its low bits cleared, and the address
// error follows the instruction (section 4.3). The manual gives the bus cycle only for an address
// error while an exception stacks: it completes with the address output unchanged and the data
// undefined (section 4.8.3). The aligned cycle is this model's, unconfirmed. The DMAC checks its
// own units, and the caller's accesses are refused.
uint32_t Board::aligned(uint32_t address, unsigned size, Master master, const char *what)
{
    if (!(address & (size - 1)))
        return address;
    address_fault(master, std::to_string(size) + "-byte " + what + " at " + hex(address));
    return address & ~(size - 1);
}

void Board::address_fault(Master master, const std::string &text)
{
    if (master != Master::Cpu)
        fail("address error: " + text);
    // The first in an instruction is taken, and none from an address error's own stacking.
    if (cpu_fault || in_fault_entry)
        return;
    cpu_fault = true;
    fault_text = text;
    request_interrupt_check();
}

unsigned Board::address_error(uint32_t pc)
{
    // Asked at every instruction boundary, so the DMA fault is checked inline before the call.
    unsigned vector = 0;
    if (cpu_fault)
    {
        cpu_fault = false;
        vector = 9;
    }
    else if (sh7034_.dma_fault_pending() && sh7034_.take_dma_fault(fault_text))
    {
        vector = 10;
    }
    else if ((pc & 1) || decode(pc, 2).device == Target::Modules)
    {
        // A fetch from an odd address or from the on-chip modules (Table 4.5). A break set on the
        // fetch is taken after the error's exception handling (section 6.4).
        fault_text = "instruction fetch at " + hex(pc);
        fetch_break(pc);
        vector = 9;
    }
    taking_fault = vector != 0;
    return vector;
}

uint32_t Board::load_decoded(uint32_t address, unsigned size, Master master)
{
    const Target t = decode(address, size);
    switch (t.device)
    {
    case Target::Rom:
        return big(&rom[t.offset], size);
    case Target::Buffer:
        return big(&buffer[t.offset], size);
    case Target::Probe:
        return big(probe_at(t.offset), size);
    case Target::Interface:
        return read16_device(t.offset, size, [&](uint32_t r) { return iface.read(r); });
    case Target::Card:
        if (!card_.present())
            return floating(size);
        return read16_device(t.offset, size, [&](uint32_t r) { return card_.read(r); });
    case Target::Modules:
        // A longword in the 8-bit module space is an address error. It reads byte by byte.
        if (size == 4 && t.offset < onchip::MODULE_16_BIT)
            address_fault(master, "4-byte read in the 8-bit module space at " + hex(address));
        return sh7034_.read(t.offset, size);
    case Target::CardRom: {
        if (!card_.present())
            return floating(size);
        uint32_t value = 0;
        for (unsigned i = 0; i < size; ++i)
            value = value << 8 | card_.rom_byte(t.offset + i);
        return value;
    }
    case Target::Ram:
        return big(&ram[t.offset], size);
    case Target::Unmapped:
        break;
    }
    // A real board goes on past an unmapped read, but what it reads is not known yet, so the board
    // fails rather than guess.
    fail("unmapped " + std::to_string(size) + "-byte read at " + hex(address));
}

void Board::check_write(uint32_t address, unsigned size, Master master)
{
    if (master == Master::Cpu && !run_.write_allowed(address, size))
        violation(std::to_string(size) + "-byte write outside the declared areas at " + hex(address));
}

// A real board goes on past a write to ROM or to an unmapped address, but what the write does is
// not known yet, so the board fails rather than guess.
void Board::store_decoded(uint32_t address, unsigned size, uint32_t value, Master master)
{
    const Target t = decode(address, size);
    switch (t.device)
    {
    case Target::Rom:
        fail("write to the mask ROM at " + hex(address));
    case Target::Buffer:
        check_write(address, size, master);
        put(&buffer[t.offset], size, value);
        return;
    case Target::Probe:
        check_write(address, size, master);
        put(probe_at(t.offset), size, value);
        return;
    case Target::Interface:
        write16_device(t.offset, size, value,
                       [&](uint32_t r, uint16_t v, uint16_t lanes) { iface.write(r, v, lanes); });
        request_interrupt_check();
        return;
    case Target::Card:
        if (card_.present())
            write16_device(t.offset, size, value,
                           [&](uint32_t r, uint16_t v, uint16_t lanes) { card_.write(r, v, lanes); });
        return;
    case Target::Modules:
        if (size == 4 && t.offset < onchip::MODULE_16_BIT)
            address_fault(master, "4-byte write in the 8-bit module space at " + hex(address));
        sh7034_.write(t.offset, size, value);
        return;
    case Target::CardRom:
        fail("write to the card ROM at " + hex(address));
    case Target::Ram:
        check_write(address, size, master);
        put(&ram[t.offset], size, value);
        return;
    case Target::Unmapped:
        break;
    }
    fail("unmapped " + std::to_string(size) + "-byte write at " + hex(address));
}

uint16_t Board::fetch(uint32_t address)
{
    // address_error has taken a fetch from an odd address or the on-chip modules at this boundary.
    const Target t = decode(address, 2);
    switch (t.device)
    {
    case Target::Rom:
        return uint16_t(big(&rom[t.offset], 2));
    case Target::Buffer:
        return uint16_t(big(&buffer[t.offset], 2));
    case Target::CardRom:
        if (card_.present())
            return uint16_t(card_.rom_byte(t.offset) << 8 | card_.rom_byte(t.offset + 1));
        break;
    case Target::Ram:
        return uint16_t(big(&ram[t.offset], 2));
    default:
        break;
    }
    fail("instruction fetch from " + hex(address));
}

bool Board::peek(uint32_t address, uint8_t &value)
{
    const Target t = decode(address, 1);
    switch (t.device)
    {
    case Target::Rom:
        value = rom[t.offset];
        return true;
    case Target::Buffer:
        value = buffer[t.offset];
        return true;
    case Target::Probe:
        value = *probe_at(t.offset);
        return true;
    case Target::Interface:
        value = byte_of(iface.peek(t.offset & ~1u), t.offset);
        return true;
    case Target::Card:
        if (!card_.present())
            return false;
        value = byte_of(card_.peek(t.offset & ~1u), t.offset);
        return true;
    case Target::Modules:
        value = sh7034_.peek(t.offset);
        return true;
    case Target::CardRom:
        if (!card_.present())
            return false;
        value = card_.rom_byte(t.offset);
        return true;
    case Target::Ram:
        value = ram[t.offset];
        return true;
    case Target::Unmapped:
        break;
    }
    return false;
}

bool Board::poke(uint32_t address, uint8_t value)
{
    const Target t = decode(address, 1);
    switch (t.device)
    {
    case Target::Buffer:
        buffer[t.offset] = value;
        return true;
    case Target::Probe:
        *probe_at(t.offset) = value;
        return true;
    case Target::Ram:
        ram[t.offset] = value;
        return true;
    default:
        return false;
    }
}

Exit Board::run(uint64_t budget, bool skip_first_stop, bool in_cycles)
{
    if (failed)
    {
        error = "the board failed and needs a reset";
        return Exit::Error;
    }
    if (in_cycles && !options.clock)
    {
        error = "a budget in cycles needs the clock";
        return Exit::Error;
    }
    if (budget == 0)
    {
        error = in_cycles ? "the cycle budget must be at least 1" : "the instruction budget must be at least 1";
        return Exit::Error;
    }
    constexpr uint64_t unlimited = ~uint64_t(0);
    if (in_cycles)
    {
        const uint64_t now = sh7034_.cycles();
        run_.start(unlimited, budget > unlimited - now ? unlimited : now + budget, skip_first_stop);
    }
    else
    {
        run_.start(budget, unlimited, skip_first_stop);
    }
    try
    {
        cpu.run();
        return exit_reason;
    }
    catch (const std::exception &e)
    {
        failed = true;
        error = e.what();
        logbook_.trace_error(e.what());
    }
    return Exit::Error;
}

bool Board::boundary(uint32_t pc)
{
    // A sleeping CPU leaves the bus to a cycle-steal channel, whose units are events from here.
    if (cpu.sleeping() && sh7034_.steal_pending())
    {
        if (sh7034_.bus_free_at() <= sh7034_.cycles())
            sh7034_.steal();
        events_moved();
    }
    if (const auto exit = run_.boundary(pc, cpu.sleeping(), sh7034_.cycles()))
    {
        exit_reason = *exit;
        return true;
    }
    // After the checks that end a run, so a run that ends here leaves the devices' turn to the next.
    if (options.device_timing && executed >= next_card_tick)
    {
        next_card_tick = executed + Card::period;
        card_.tick();
    }
    return false;
}

void Board::executing(uint32_t pc, uint16_t opcode, bool slot)
{
    current_pc = pc;
    in_fault_entry = false;
    if (!run_.code_allowed(pc))
        violation("instruction outside the declared code at " + hex(pc));
    ++executed;
    covered[pc_index(pc)] = 1;
    if (logbook_.tracing())
    {
        const auto &s = cpu.state;
        logbook_.trace_instruction(executed, pc, opcode, s.sr, s.r[15], s.pr, sh7034_.cycles(), slot);
    }
    // The instruction's cycles pass as it executes, so a timer flag they set requests its interrupt
    // at its own cycle, and the controller's decision runs from there. SLEEP executes once more as
    // its wake-up's handler returns, where the chip goes on from the instruction after it: that
    // pass takes no time.
    constexpr uint16_t sleep = 0x001b;
    if (!options.clock || (opcode == sleep && cpu.state.sleep == Sh1::Sleep::Woken))
        return;
    start_timing(pc, opcode, slot);
}

void Board::start_timing(uint32_t pc, uint16_t opcode, bool slot)
{
    const Target t = decode(pc, 2);
    const bool bus = pipeline_.bus_fetch(pc, wide_fetch(t));
    pipeline_.begin(opcode, bus);
    timing = true;
    in_slot = slot;
    timed_pc = pc;
    if (bus)
    {
        cpu_cycle(bus_states(sh7034_, t, pc, 2, false));
        after_cpu_cycle();
    }
}

void Board::completed(bool branched)
{
    if (!timing)
        return;
    timing = false;
    // A BT or BF that branches and TRAPA have fetched the two instructions after them.
    if (pipeline_.overruns(branched))
        for (uint32_t pc = timed_pc + 2; pc != timed_pc + 6; pc += 2)
        {
            const Target t = decode(pc, 2);
            const bool bus = pipeline_.bus_fetch(pc, wide_fetch(t));
            pipeline_.overrun(bus);
            if (bus)
            {
                cpu_cycle(bus_states(sh7034_, t, pc, 2, false));
                after_cpu_cycle();
            }
        }
    // The CPU stands still while the DMAC holds the bus, in its states without a bus cycle as well: on a console a
    // loop in on-chip RAM loses every state of a cycle-steal unit.
    wait_bus();
    if (const uint64_t rest = pipeline_.finish(sh7034_.cycles(), branched, in_slot))
        advance(rest);
}

// The PC's coverage flag, by the region it was fetched from.
size_t Board::pc_index(uint32_t pc)
{
    const Target t = decode(pc, 2);
    switch (t.device)
    {
    case Target::Buffer:
        return buffer_first + t.offset / 2;
    case Target::CardRom:
        return card_first + t.offset / 2;
    case Target::Ram:
        return ram_first + t.offset / 2;
    default:
        return t.offset / 2; // the ROM, as no other region is fetched from
    }
}

std::vector<uint32_t> Board::coverage(uint32_t start, uint32_t end) const
{
    std::vector<uint32_t> pcs;
    for (const auto &region : regions)
        for (size_t i = 0; i < region.halves; ++i)
        {
            const uint32_t pc = region.base + uint32_t(2 * i);
            if (pc >= start && pc < end && covered[region.first + i])
                pcs.push_back(pc);
        }
    return pcs;
}

void Board::clear_coverage()
{
    std::fill(covered.begin(), covered.end(), uint8_t(0));
}

unsigned Board::interrupt_request(unsigned &vector)
{
    const unsigned mask = (cpu.state.sr & Sh1::SH_I) >> 4;
    for (;;)
    {
        uint64_t deciding = 0;
        const unsigned level = sh7034_.interrupt_request(vector, mask, deciding);
        if (!deciding)
            return level;
        // In SLEEP with nothing else to accept, the clock passes the controller's decision.
        if (level <= mask && cpu.sleeping())
        {
            advance(deciding - sh7034_.cycles());
            continue;
        }
        // The request is looked at again at the next boundary.
        cpu.request_check();
        return level;
    }
}

void Board::entry_started(bool illegal, uint32_t pc, bool woke)
{
    if (!options.clock)
        return;
    if (woke)
        advance(wake_states);
    if (illegal)
    {
        start_timing(pc, trapa, false);
        return;
    }
    // The fetch from the code the entry leaves, a bus cycle whatever was fetched before it.
    cpu_cycle(std::max(1u, bus_states(sh7034_, decode(pc, 2), pc, 2, false)));
    after_cpu_cycle();
    timing = entering = true;
}

void Board::entry_completed()
{
    if (!timing)
        return;
    if (!entering)
    {
        completed(true);
        return;
    }
    timing = entering = false;
    advance(entry_states);
}

void Board::interrupt_accepted(unsigned vector, unsigned level)
{
    sh7034_.interrupt_accepted(vector);
    pipeline_.flush();
    log(LogKind::Interrupt, cpu.state.pc, vector);
    logbook_.trace_interrupt(vector, level);
}

void Board::exception_entered(unsigned vector)
{
    // An address error's entry ignores the address errors its own stacking raises.
    in_fault_entry = taking_fault;
    taking_fault = false;
    pipeline_.flush();
    log(LogKind::Exception, 0, vector, in_fault_entry ? fault_text : std::string());
    logbook_.trace_exception(vector);
}

void Board::advance_events(uint64_t elapsed)
{
    const uint64_t end = sh7034_.cycles() + elapsed;
    for (;;)
    {
        // The devices' events in time order: on a timed link SCI0's transfer ends, SCI1's
        // transmitter, the serial line's far end, the drive's actions and the sector's words, in
        // that order at one cycle.
        enum class Next
        {
            None,
            Sci0,
            Sci1,
            Line,
            Drive,
            Word,
            Steal
        } which = Next::None;
        uint64_t next = 0;
        auto consider = [&](uint64_t due, Next kind) {
            if (due && (!next || due < next))
            {
                next = due;
                which = kind;
            }
        };
        consider(link_timed() ? sh7034_.sci0_due() : 0, Next::Sci0);
        consider(sh7034_.sci1_due(), Next::Sci1);
        consider(serial_.due(), Next::Line);
        consider(drive_due, Next::Drive);
        consider(word_due(), Next::Word);
        consider(steal_due(), Next::Steal);
        if (!next || next > end)
        {
            // Kept before the cycles pass, as a DMA unit the timers request may move an event.
            device_due = next ? next : ~uint64_t(0);
            break;
        }
        if (next > sh7034_.cycles())
            sh7034_.advance(next - sh7034_.cycles());
        if (which == Next::Sci0)
        {
            sh7034_.sci0_finish();
        }
        else if (which == Next::Sci1)
        {
            sh7034_.sci1_act();
        }
        else if (which == Next::Line)
        {
            serial_.act();
        }
        else if (which == Next::Steal)
        {
            sh7034_.steal();
        }
        else if (which == Next::Word)
        {
            sector_next_word();
        }
        else
        {
            drive_.drive->act(*this);
            drive_due = drive_.drive->due();
            if (drive_due && drive_due <= sh7034_.cycles())
                fail("the drive did not move its next action on");
            if (!drive_.drive->reading())
                sector_end();
        }
    }
    if (end > sh7034_.cycles())
        sh7034_.advance(end - sh7034_.cycles());
}

uint64_t Board::next_event() const
{
    uint64_t best = 0;
    // The interrupt controller's decision on a request the CPU would accept is an event as well:
    // a caller that passes time to the next event then stops where the request can be taken.
    unsigned vector = 0;
    uint64_t deciding = 0;
    sh7034_.interrupt_request(vector, (cpu.state.sr & Sh1::SH_I) >> 4, deciding);
    // Of the sector's words only the one that ends channel 0's count with its interrupt enabled.
    for (const uint64_t due : {sh7034_.timer_event(), drive_due, link_timed() ? sh7034_.sci0_event() : 0,
                               sh7034_.sci1_event(), serial_.event(), deciding, steal_due(), count_end_due()})
        if (due && (!best || due - sh7034_.cycles() < best))
            best = due - sh7034_.cycles();
    return best;
}

unsigned Board::drive_turn()
{
    unsigned started = 0;
    Drive::LinkFrame link_frame;
    if (!link_.running() && drive_.drive->link_frame(link_frame))
    {
        link_.start(std::move(link_frame));
        started |= 1;
    }
    std::vector<uint8_t> bytes;
    uint16_t status = 0;
    if (drive_.drive->sector(bytes, status))
    {
        decoder_input(bytes, status);
        started |= 2;
    }
    return started;
}

void Board::decoder_input(const std::vector<uint8_t> &bytes, uint16_t status)
{
    // The interface finds the sector's header and raises its flag.
    iface.decoder_load(bytes.data(), bytes.size(), status);
    iface.decoder_flags(Interface::HEADER_SYNC);
}

bool Board::start_link_frame(Drive::LinkFrame strobes)
{
    if (link_.running())
        return false;
    link_.start(std::move(strobes));
    return true;
}

void Board::sector(uint32_t frame_address, const std::vector<uint8_t> &bytes, uint16_t status, uint64_t period)
{
    // A sector whose words are still going out ends at the next header.
    sector_end();
    decoder_input(bytes, status);
    sector_start = sh7034_.cycles();
    sector_period = period;
    sector_word = sector_moved = 0;
    sector_address = frame_address;
    sector_status = status;
    if (!iface.decoder_words())
        sector_end();
}

void Board::sector_next_word()
{
    if (iface.decoder_word())
        ++sector_moved;
    // The unit may have ended the count, or failed on an address error.
    requests_changed();
    if (++sector_word >= iface.decoder_words())
        sector_end();
}

void Board::sector_end()
{
    if (!sector_period)
        return;
    char text[16] = "";
    if (sector_status)
        std::snprintf(text, sizeof text, "status %04x", unsigned(sector_status));
    const uint32_t address = sector_address, moved = sector_moved;
    sector_start = sector_period = 0;
    sector_word = sector_moved = sector_address = 0;
    sector_status = 0;
    log(LogKind::DriveSector, address, moved, text);
}

uint64_t Board::count_end_due() const
{
    if (!sector_period || !iface.decoder_gate())
        return 0;
    const uint32_t left = sh7034_.dreq_to_end(0);
    if (!left)
        return 0;
    const uint64_t k = uint64_t(sector_word) + left - 1;
    return k < iface.decoder_words() ? word_at(k) : 0;
}

void Board::subcode(uint8_t symbol, bool block_start)
{
    // The interface holds the frame's symbol and raises its flag, with the block start's on a
    // block's first frame. The byte goes into the symbol word whole, unconfirmed: what the chip
    // holds above the six R to W bits is not known.
    iface.subcode(symbol);
    iface.decoder_flags(block_start ? uint16_t(Interface::SUBCODE_SYNC | Interface::SUBCODE_BLOCK)
                                    : Interface::SUBCODE_SYNC);
}

void Board::audio(uint32_t frame_address, const uint8_t *raw, unsigned speed)
{
    // The interface sends the sector on to the main board as it comes, whatever its registers hold,
    // unconfirmed: whether one of them gates or mutes the audio output is not known.
    log(LogKind::DriveAudio, frame_address, speed);
    if (audio_sink)
        if (const int stop = audio_sink(frame_address, raw, speed))
            throw std::runtime_error("the audio sink stopped the run with status " + std::to_string(stop) +
                                     " at frame address " + std::to_string(frame_address));
}

void Board::note(Note kind, uint32_t address, uint32_t value, std::string text)
{
    const LogKind entry = kind == Note::Command  ? LogKind::DriveCommand
                          : kind == Note::Report ? LogKind::DriveReport
                                                 : LogKind::DriveSector;
    log(entry, address, value, std::move(text));
}

size_t Board::host_transfer(size_t count, const uint16_t *in, uint16_t *out)
{
    // With device timing the host goes through the FIFO, which requests channel 1 itself.
    if (options.device_timing)
        return in ? iface.host_write(in, count) : iface.host_read(out, count);
    size_t moved = 0;
    for (; moved < count; ++moved)
    {
        uint16_t word = in ? in[moved] : 0;
        if (!sh7034_.dreq(1, word))
            break;
        if (out)
            out[moved] = word;
    }
    return moved;
}

}
