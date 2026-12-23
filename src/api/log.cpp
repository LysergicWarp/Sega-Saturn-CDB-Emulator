#include "handle.h"

using cdblock::fail;

extern "C"
{

size_t cdblock_coverage(cdblock_board *b, uint32_t start, uint32_t end, uint32_t *pcs, size_t capacity)
{
    const auto covered = b->board->coverage(start, end);
    for (size_t i = 0; i < covered.size() && i < capacity; ++i)
        pcs[i] = covered[i];
    return covered.size();
}

void cdblock_clear_coverage(cdblock_board *b)
{
    b->board->clear_coverage();
}

size_t cdblock_log_count(cdblock_board *b)
{
    return b->board->logbook().entries.size();
}

int cdblock_log_get(cdblock_board *b, size_t index, cdblock_log_entry *entry)
{
    if (index >= b->board->logbook().entries.size())
        return fail(b, "no such log entry");
    const auto &e = b->board->logbook().entries[index];
    entry->kind = uint32_t(e.kind);
    entry->pc = e.pc;
    entry->address = e.address;
    entry->value = e.value;
    entry->size = e.size;
    entry->instruction = e.instruction;
    entry->cycle = e.cycle;
    entry->text = e.text.c_str();
    return 0;
}

void cdblock_clear_log(cdblock_board *b)
{
    b->board->logbook().entries.clear();
}
void cdblock_log_kinds(cdblock_board *b, uint32_t kinds)
{
    b->board->logbook().kinds = kinds;
}

int cdblock_trace_open(cdblock_board *b, const char *path)
{
    return b->board->logbook().trace_open(path) ? 0 : fail(b, std::string("cannot open ") + path);
}

void cdblock_trace_close(cdblock_board *b)
{
    b->board->logbook().trace_close();
}
}
