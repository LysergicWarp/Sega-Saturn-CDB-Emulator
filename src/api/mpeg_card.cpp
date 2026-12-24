#include "handle.h"

using cdblock::fail;
using cdblock::failed;
using cdblock::guarded;

extern "C"
{

int cdblock_card_request(cdblock_board *b, int line, unsigned count)
{
    if (!b->board->card().present())
        return fail(b, "no MPEG card");
    if (line != CDBLOCK_CARD_VIDEO && line != CDBLOCK_CARD_AUDIO)
        return fail(b, "unknown card line");
    return guarded(b, [&] {
        // TIOCA1 is the video data request, TIOCA0 the audio one.
        for (unsigned i = 0; i < count; ++i)
            b->board->sh7034().pin_pulse(line == CDBLOCK_CARD_VIDEO ? 1 : 0, false);
        return int(count);
    });
}

int cdblock_card_interrupt(cdblock_board *b, int line)
{
    if (!b->board->card().present())
        return fail(b, "no MPEG card");
    if (line != CDBLOCK_CARD_VIDEO && line != CDBLOCK_CARD_AUDIO)
        return fail(b, "unknown card line");
    return guarded(b, [&] {
        // MPEG V IRQ on TIOCB2, MPEG A IRQ on TIOCA2.
        b->board->sh7034().pin_pulse(2, line == CDBLOCK_CARD_VIDEO);
        return 0;
    });
}

int cdblock_card_push_status(cdblock_board *b, uint16_t word)
{
    if (failed(b))
        return -1;
    b->board->card().push_status(word);
    return 0;
}

int cdblock_card_set_picture(cdblock_board *b, uint16_t word)
{
    if (failed(b))
        return -1;
    b->board->card().set_picture(word);
    return 0;
}

int cdblock_card_set_indexed(cdblock_board *b, uint16_t index, uint16_t word)
{
    if (failed(b))
        return -1;
    b->board->card().set_indexed(index, word);
    return 0;
}

int cdblock_card_memory(cdblock_board *b, uint32_t word, uint16_t *words, size_t count, int write)
{
    auto &memory = b->board->card().memory;
    if (word > memory.size() || count > memory.size() - word)
        return fail(b, "past the card memory's 256K words");
    for (size_t i = 0; i < count; ++i)
    {
        if (write)
            memory[word + i] = words[i];
        else
            words[i] = memory[word + i];
    }
    return 0;
}
}
