#pragma once
// The C API's handle and the errors its functions share. Each function of cdblock.h is a few lines
// over Board, in the file here for its part of the header.
#include <exception>
#include <memory>
#include <string>

#include "../board/board.h"
#include "cdblock.h"

struct cdblock_board
{
    std::unique_ptr<cdblock::Board> board;
};

namespace cdblock
{

inline int fail(cdblock_board *b, const std::string &text)
{
    b->board->error = text;
    return -1;
}

// Fails on a failed board: the state the error left is no board's, so nothing acts on it until the
// reset.
inline bool failed(cdblock_board *b)
{
    if (!b->board->failed)
        return false;
    b->board->error = "the board failed and needs a reset";
    return true;
}

// Runs f. A check that fails in it leaves the board needing a reset, and the trace has the error as
// for a run.
template <class F> auto caught(cdblock_board *b, F f) -> decltype(f())
{
    try
    {
        return f();
    }
    catch (const std::exception &e)
    {
        b->board->failed = true;
        b->board->error = e.what();
        b->board->logbook().trace_error(e.what());
        return -1;
    }
}

// Runs a device event, refused on a failed board.
template <class F> auto guarded(cdblock_board *b, F f) -> decltype(f())
{
    if (failed(b))
        return -1;
    return caught(b, f);
}

}
