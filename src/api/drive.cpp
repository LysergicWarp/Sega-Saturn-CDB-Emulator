#include "handle.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

#include "../drive/disc.h"

using cdblock::DiscDrive;
using cdblock::fail;
using cdblock::failed;
using cdblock::FedDrive;
using cdblock::guarded;

namespace
{

// The board's disc drive. With another drive it is null, and the board has the error.
DiscDrive *disc_drive(cdblock_board *b)
{
    auto *disc = dynamic_cast<DiscDrive *>(&b->board->drive());
    if (!disc)
        fail(b, "the drive is not the disc drive");
    return disc;
}

// The board's fed drive, as disc_drive gives the disc drive.
FedDrive *fed_drive(cdblock_board *b)
{
    auto *fed = dynamic_cast<FedDrive *>(&b->board->drive());
    if (!fed)
        fail(b, "the drive is not fed by the caller");
    return fed;
}

}

extern "C"
{

int cdblock_drive_select(cdblock_board *b, int kind)
{
    if (kind == CDBLOCK_DRIVE_DISC)
        return cdblock_drive_select_disc(b, nullptr);
    if (b->board->link().running())
        return fail(b, "a link frame is running");
    if (kind == CDBLOCK_DRIVE_SILENT)
        b->board->set_drive(std::make_unique<cdblock::SilentDrive>());
    else if (kind == CDBLOCK_DRIVE_FED)
        b->board->set_drive(std::make_unique<FedDrive>());
    else
        return fail(b, "unknown drive kind");
    return 0;
}

void cdblock_drive_config_defaults(cdblock_drive_config *config)
{
    const cdblock::DiscDriveConfig d;
    *config = {d.sector_cycles,  d.strobe_cycles,     d.seek_cycles,  d.scan_frames,
               d.landing_frames, d.idle_frame_cycles, d.search_cycles};
}

int cdblock_drive_select_disc(cdblock_board *b, const cdblock_drive_config *config)
{
    if (b->board->link().running())
        return fail(b, "a link frame is running");
    if (!b->board->clocked())
        return fail(b, "the disc drive keeps its time on the clock, and the board has none");
    cdblock::DiscDriveConfig c;
    if (config)
        c = {config->sector_cycles,  config->strobe_cycles,     config->seek_cycles,  config->scan_frames,
             config->landing_frames, config->idle_frame_cycles, config->search_cycles};
    if (const char *why = DiscDrive::invalid(c))
        return fail(b, why);
    b->board->set_drive(std::make_unique<DiscDrive>(c, b->board->cycles()));
    return 0;
}

int cdblock_drive_disc_sector(cdblock_board *b, uint32_t frame_address, const uint8_t *raw, size_t count)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (const char *why = DiscDrive::invalid_sector(count))
        return fail(b, why);
    disc->write_sector(frame_address, std::vector<uint8_t>(raw, raw + count));
    return 0;
}

int cdblock_drive_disc_tracks(cdblock_board *b, const cdblock_track *tracks, size_t count, uint32_t lead_out)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!tracks && count)
        return fail(b, "no tracks given");
    std::vector<cdblock::Track> list;
    list.reserve(count);
    for (size_t i = 0; i < count; ++i)
        list.push_back({tracks[i].start, tracks[i].control});
    if (const char *why = DiscDrive::invalid(list, lead_out))
        return fail(b, why);
    disc->set_tracks(std::move(list), lead_out);
    return 0;
}

int cdblock_drive_disc_sector_state(cdblock_board *b, uint32_t frame_address, uint32_t count, int state,
                                    uint16_t status)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (const char *why = DiscDrive::invalid_range(frame_address, count))
        return fail(b, why);
    using Sector = DiscDrive::Sector;
    if (state == CDBLOCK_SECTOR_PRESENT)
        disc->set_sectors(frame_address, count, Sector::Present, 0);
    else if (state == CDBLOCK_SECTOR_MISSING)
        disc->set_sectors(frame_address, count, Sector::Missing, 0);
    else if (state == CDBLOCK_SECTOR_UNREADABLE)
        disc->set_sectors(frame_address, count, Sector::Unreadable, status);
    else if (state == CDBLOCK_SECTOR_UNREACHABLE)
        disc->set_sectors(frame_address, count, Sector::Unreachable, 0);
    else
        return fail(b, "unknown sector state");
    return 0;
}

int cdblock_drive_disc_ring_provider(cdblock_board *b, cdblock_ring_provider provider, void *user)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!provider)
    {
        disc->set_ring_provider(nullptr);
        return 0;
    }
    disc->set_ring_provider([provider, user](uint32_t frame_address, cdblock::RingAnswer &answer) {
        cdblock_ring_answer given{answer.word, {}};
        std::copy(answer.bytes.begin(), answer.bytes.end(), given.bytes);
        const int status = provider(user, frame_address, &given);
        answer.word = given.word;
        std::copy(std::begin(given.bytes), std::end(given.bytes), answer.bytes.begin());
        return status;
    });
    return 0;
}

int cdblock_drive_disc_sector_provider(cdblock_board *b, cdblock_sector_provider provider, void *user)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!provider)
    {
        disc->set_sector_provider(nullptr);
        return 0;
    }
    disc->set_sector_provider(
        [provider, user](uint32_t frame_address, uint8_t *raw) { return provider(user, frame_address, raw); });
    return 0;
}

int cdblock_drive_disc_subcode(cdblock_board *b, uint32_t frame_address, const uint8_t symbols[96])
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!symbols)
        return fail(b, "no subcode given");
    cdblock::Subcode subcode;
    std::copy(symbols, symbols + subcode.size(), subcode.begin());
    disc->write_subcode(frame_address, subcode);
    return 0;
}

int cdblock_drive_disc_subcode_provider(cdblock_board *b, cdblock_subcode_provider provider, void *user)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!provider)
    {
        disc->set_subcode_provider(nullptr);
        return 0;
    }
    disc->set_subcode_provider(
        [provider, user](uint32_t frame_address, uint8_t *symbols) { return provider(user, frame_address, symbols); });
    return 0;
}

int cdblock_drive_disc_tray(cdblock_board *b, int open)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    disc->set_tray(open != 0);
    b->board->drive_moved();
    return 0;
}

int cdblock_drive_disc_present(cdblock_board *b, int present)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    if (!disc->tray_opened())
        return fail(b, "the tray is closed, and the disc goes in or out only while it is open");
    disc->set_disc(present != 0);
    return 0;
}

int cdblock_drive_disc_state(cdblock_board *b)
{
    auto *disc = disc_drive(b);
    if (!disc)
        return -1;
    return (disc->tray_opened() ? CDBLOCK_DISC_TRAY_OPEN : 0) | (disc->disc_present() ? CDBLOCK_DISC_PRESENT : 0);
}

int cdblock_set_audio_sink(cdblock_board *b, cdblock_audio_sink sink, void *user)
{
    if (!sink)
        b->board->set_audio_sink(nullptr);
    else
        b->board->set_audio_sink([sink, user](uint32_t frame_address, const uint8_t *raw, unsigned speed) {
            return sink(user, frame_address, raw, int(speed));
        });
    return 0;
}

int cdblock_drive_feed_link_frame(cdblock_board *b, const uint8_t link_frame[13])
{
    if (failed(b))
        return -1;
    auto *fed = fed_drive(b);
    if (!fed)
        return -1;
    std::array<uint8_t, cdblock::Drive::link_frame_size> bytes;
    std::memcpy(bytes.data(), link_frame, bytes.size());
    fed->queue_link_frame(cdblock::Drive::standard(bytes));
    return 0;
}

int cdblock_drive_feed_strobes(cdblock_board *b, const cdblock_strobe *strobes, size_t count)
{
    if (failed(b))
        return -1;
    auto *fed = fed_drive(b);
    if (!fed)
        return -1;
    if (count == 0)
        return fail(b, "a link frame has at least one strobe");
    cdblock::Drive::LinkFrame link_frame;
    for (size_t i = 0; i < count; ++i)
        link_frame.push_back({strobes[i].comsync != 0, strobes[i].byte});
    fed->queue_link_frame(std::move(link_frame));
    return 0;
}

int cdblock_drive_feed_sector(cdblock_board *b, const uint8_t *bytes, size_t count, uint16_t status)
{
    if (failed(b))
        return -1;
    auto *fed = fed_drive(b);
    if (!fed)
        return -1;
    if (count & 1)
        return fail(b, "the interface moves whole words");
    fed->queue_sector(std::vector<uint8_t>(bytes, bytes + count), status);
    return 0;
}

int cdblock_drive_turn(cdblock_board *b)
{
    if (b->board->drive().keeps_time())
        return fail(b, "the drive keeps its own time");
    return guarded(b, [&] { return int(b->board->drive_turn()); });
}

int cdblock_link_step(cdblock_board *b)
{
    if (b->board->drive().keeps_time())
        return fail(b, "the drive keeps its own time");
    return guarded(b, [&] { return int(b->board->link().step()); });
}

int cdblock_link_sent(cdblock_board *b, uint8_t *bytes, size_t capacity)
{
    const auto &sent = b->board->link().sent();
    if (bytes && !sent.empty())
        std::memcpy(bytes, sent.data(), std::min(capacity, sent.size()));
    return int(sent.size());
}
}
