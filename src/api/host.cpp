#include "handle.h"

using cdblock::fail;
using cdblock::failed;
using cdblock::guarded;

extern "C"
{

int cdblock_host_command(cdblock_board *b, const uint16_t cr[4])
{
    return guarded(b, [&] {
        b->board->interface_chip().host_command(cr);
        return 0;
    });
}

int cdblock_host_response(cdblock_board *b, uint16_t cr[4])
{
    return guarded(b, [&] {
        b->board->interface_chip().host_response(cr);
        return 0;
    });
}

int cdblock_host_response_word(cdblock_board *b, unsigned word, uint16_t *value)
{
    if (word > 3)
        return fail(b, "response words are 0..3");
    return guarded(b, [&] {
        *value = b->board->interface_chip().host_response_word(word);
        return 0;
    });
}

uint16_t cdblock_host_flags(cdblock_board *b)
{
    return b->board->interface_chip().host_flags();
}
int cdblock_host_clear_flags(cdblock_board *b, uint16_t keep)
{
    return guarded(b, [&] {
        b->board->interface_chip().host_clear_flags(keep);
        return 0;
    });
}

int cdblock_host_port_push(cdblock_board *b, const uint16_t *words, size_t count)
{
    return guarded(b, [&] {
        b->board->interface_chip().port_push(words, count);
        return 0;
    });
}

long cdblock_host_transfer(cdblock_board *b, size_t count, const uint16_t *in, uint16_t *out)
{
    return guarded(b, [&] { return long(b->board->host_transfer(count, in, out)); });
}

size_t cdblock_host_fifo(const cdblock_board *b, uint16_t *control)
{
    const auto &chip = b->board->interface_chip();
    if (control)
        *control = chip.transfer_control();
    return chip.port_queued();
}

int cdblock_decoder_flags(cdblock_board *b, uint16_t bits)
{
    return guarded(b, [&] {
        b->board->interface_chip().decoder_flags(bits);
        return 0;
    });
}

int cdblock_decoder_load(cdblock_board *b, const uint8_t *bytes, size_t count, uint16_t status)
{
    if (failed(b))
        return -1;
    if (count & 1)
        return fail(b, "the interface moves whole words");
    b->board->interface_chip().decoder_load(bytes, count, status);
    return 0;
}

long cdblock_decoder_transfer(cdblock_board *b)
{
    return guarded(b, [&] { return long(b->board->interface_chip().decoder_transfer()); });
}

int cdblock_decoder_subcode(cdblock_board *b, uint16_t symbol)
{
    if (failed(b))
        return -1;
    b->board->interface_chip().subcode(symbol);
    return 0;
}
}
