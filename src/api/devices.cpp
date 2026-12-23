#include "handle.h"

using cdblock::fail;
using cdblock::failed;
using cdblock::guarded;

extern "C"
{

int cdblock_timer_counter(cdblock_board *b, unsigned channel, uint16_t value)
{
    if (failed(b))
        return -1;
    if (channel > 4)
        return fail(b, "ITU channels are 0..4");
    b->board->sh7034().set_counter(channel, value);
    return 0;
}

int cdblock_timer_compare(cdblock_board *b, unsigned channel, int which)
{
    if (channel > 4)
        return fail(b, "ITU channels are 0..4");
    return guarded(b, [&] {
        return b->board->sh7034().compare_match(channel, which != 0)
                   ? 0
                   : fail(b, "that register is set for input capture");
    });
}

int cdblock_timer_overflow(cdblock_board *b, unsigned channel)
{
    if (failed(b))
        return -1;
    if (channel > 4)
        return fail(b, "ITU channels are 0..4");
    b->board->sh7034().overflow(channel);
    return 0;
}

int cdblock_test_pad(cdblock_board *b, int grounded)
{
    if (failed(b))
        return -1;
    b->board->test_grounded = grounded != 0;
    return 0;
}

int cdblock_serial_send(cdblock_board *b, const uint8_t *bytes, size_t count)
{
    if (failed(b))
        return -1;
    if (!b->board->clocked())
        return fail(b, "serial frames take their time on the clock, and the board has none");
    if (!bytes && count)
        return fail(b, "no bytes given");
    if (count)
        b->board->serial_line().send(bytes, count);
    return 0;
}

size_t cdblock_serial_pending(const cdblock_board *b)
{
    return b->board->serial_line().pending();
}

uint64_t cdblock_clock_cycles(const cdblock_board *b)
{
    return b->board->cycles();
}

int cdblock_clock_advance(cdblock_board *b, uint64_t cycles)
{
    if (!b->board->clocked())
        return fail(b, "the board has no clock");
    return guarded(b, [&] {
        b->board->advance(cycles);
        return 0;
    });
}

uint64_t cdblock_clock_next(cdblock_board *b)
{
    return b->board->clocked() ? b->board->next_event() : 0;
}
}
