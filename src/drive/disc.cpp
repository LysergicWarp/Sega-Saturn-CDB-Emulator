#include "disc.h"

#include <algorithm>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>
#include <string>

namespace cdblock
{

namespace
{

// The report status bytes, the command bytes and where their fields start, by the tables in disc.h.
constexpr uint8_t search_status = 0x02, toc_status = 0x04, stopped = 0x12, seek_status = 0x22, playing = 0x36,
                  paused = 0x46, scanning = 0x56, tray_open = 0x80, no_disc = 0x83, ring = 0xb6;
constexpr uint8_t cmd_none = 0x00, cmd_ring_seek = 0x02, cmd_toc = 0x03, cmd_stop = 0x04, cmd_standby = 0x05,
                  cmd_play = 0x06, cmd_pause = 0x08, cmd_seek = 0x09, cmd_scan_forward = 0x0a, cmd_scan_backward = 0x0b,
                  cmd_open_tray = 0x0c;
constexpr size_t report_status = 0, report_control = 1, report_track = 2, report_index = 3, report_relative = 4,
                 report_absolute = 8, ring_word = 1, ring_address = 3, ring_bytes = 6;
constexpr size_t command_byte = 0, command_address = 1, command_index = 4, command_bound = 5, command_track = 8,
                 command_speed = 10;
// Yabause's answer to a ring seek.
constexpr RingAnswer yabause{0x44f1, {0x09, 0x09, 0x09, 0x09}};
// The TOC's points after the tracks: the first track, the last track and the lead-out, and in a
// multisession disc's lead-in, with ADR 5, the next session's program area (MMC-3, READ TOC/PMA/ATIP
// format 0010b).
constexpr uint8_t first_track = 0xa0, last_track = 0xa1, lead_out_point = 0xa2, next_session_point = 0xb0;
constexpr uint8_t adr_mode_5 = 0x05;
// The report that ends the TOC: code 9 in the status byte's high nibble, as the firmware acts on
// codes. //? Its low nibble and the bytes after it are not known: 0 here. Also when a drive sends it,
// here for a read of a session the disc does not hold, and never for a disc of one session.
constexpr uint8_t toc_end = 0x90;
// A session's program area starts 150 frames, its first track's pregap, before that track.
constexpr uint32_t session_pregap = 150;
// A raw sector and the bytes from its header on, past the 12 sync bytes.
constexpr size_t raw_sector = 2352, from_header = raw_sector - 12;
// The control/ADR byte's bit of a data track.
constexpr uint8_t data_bit = 0x40;

uint8_t bcd(uint32_t value)
{
    return uint8_t((value / 10) << 4 | value % 10);
}

// A BCD byte's value, each nibble a digit, as the firmware reads one: aa is 110.
unsigned from_bcd(uint8_t value)
{
    return unsigned(value >> 4) * 10 + (value & 0x0f);
}

// The inverted sum of a link frame's payload, which each side sends.
uint8_t payload_sum(const uint8_t *bytes)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < Drive::payload_size; ++i)
        sum = uint8_t(sum + bytes[i]);
    return uint8_t(~sum);
}

void msf(uint8_t *p, uint32_t frame_address)
{
    p[0] = bcd(frame_address / 4500);
    p[1] = bcd(frame_address / 75 % 60);
    p[2] = bcd(frame_address % 75);
}

// The Q channel of a sector's subcode, bit 6 of each symbol: 96 bits, the most significant first,
// which make ten bytes and their CRC. The disc holds the CRC inverted. Copies the ten bytes to q
// when the CRC holds.
bool q_of(const Subcode &symbols, uint8_t *q)
{
    uint8_t bytes[12] = {};
    for (size_t i = 0; i < symbols.size(); ++i)
        bytes[i / 8] = uint8_t(bytes[i / 8] << 1 | (symbols[i] >> 6 & 1));
    unsigned crc = 0;
    for (size_t i = 0; i < 10; ++i)
    {
        crc ^= unsigned(bytes[i]) << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1) & 0xffff;
    }
    if ((~crc & 0xffff) != (unsigned(bytes[10]) << 8 | bytes[11]))
        return false;
    std::copy(bytes, bytes + 10, q);
    return true;
}

std::string text(const uint8_t *bytes, size_t count)
{
    std::string out;
    char part[4];
    for (size_t i = 0; i < count; ++i)
    {
        std::snprintf(part, sizeof part, "%02x", bytes[i]);
        if (i)
            out += ' ';
        out += part;
    }
    return out;
}

}

const char *DiscDrive::invalid(const DiscDriveConfig &c)
{
    if (c.strobe_cycles == 0)
        return "the strobes need at least a cycle between them";
    // The link frame's strobes and the end of its last transfer, within a sector at double speed.
    if (uint64_t(c.strobe_cycles) * link_frame_size >= c.sector_cycles / 2)
        return "a link frame must end within a sector at double speed";
    if (uint64_t(c.strobe_cycles) * link_frame_size >= c.idle_frame_cycles)
        return "a link frame must end within idle_frame_cycles";
    if (c.scan_frames == 0 || c.scan_frames > last_frame_address)
        return "a scan moves at least a frame and at most 449999";
    if (c.landing_frames > last_frame_address)
        return "a read lands at most 449999 frames before its frame address";
    return nullptr;
}

const char *DiscDrive::invalid(const std::vector<Track> &list, uint32_t end)
{
    if (list.empty() || list.size() > 99)
        return "a disc has 1 to 99 tracks";
    for (size_t i = 1; i < list.size(); ++i)
        if (list[i].start <= list[i - 1].start)
            return "each track starts after the one before it";
    if (end <= list.back().start || end > last_frame_address)
        return "the lead-out lies after the last track's start and at most at 99:59:74";
    return nullptr;
}

const char *DiscDrive::invalid(const std::vector<Track> &list, uint32_t end, const std::vector<Session> &sessions)
{
    if (sessions.empty())
        return nullptr;
    if (sessions.size() > list.size())
        return "a disc has 1 to as many sessions as tracks";
    uint32_t expected = 1;
    for (size_t i = 0; i < sessions.size(); ++i)
    {
        const Session &s = sessions[i];
        if (s.first_track != expected || s.last_track < s.first_track || s.last_track > list.size())
            return "each session starts at the track after the one before it, the first at track 1";
        if (s.lead_out <= list[s.last_track - 1].start)
            return "a session's lead-out lies after its last track's start";
        const bool last = i + 1 == sessions.size();
        if (!last)
        {
            // The next session's first track is past this one's last: a session before the last
            // cannot end at the disc's last track.
            if (s.last_track == list.size())
                return "each session but the last ends before the disc's last track";
            const uint32_t next = list[s.last_track].start;
            if (next < session_pregap || s.lead_out >= next - session_pregap)
                return "a session's lead-out lies before the next session's program area, 150 frames before "
                       "its first track";
            if (s.next_area)
                return "only the last session gives a next program area";
        }
        else
        {
            if (s.last_track != list.size() || s.lead_out != end)
                return "the last session ends at the last track and the disc's lead-out";
            if (s.next_area && (s.next_area <= s.lead_out || s.next_area > last_frame_address))
                return "a next program area lies after the last lead-out and at most at 99:59:74";
        }
        expected = s.last_track + 1;
    }
    return nullptr;
}

void DiscDrive::identify(StateIo &io) const
{
    io.same(uint32_t(Kind::Disc), "another drive");
    for (const uint32_t setting : {config.sector_cycles, config.strobe_cycles, config.seek_cycles, config.scan_frames,
                                   config.landing_frames, config.idle_frame_cycles, config.search_cycles})
        io.same(setting, "other drive settings");
}

void DiscDrive::exchange(StateIo &io)
{
    // The disc.
    io.map(sectors, 8, [&](uint32_t &frame_address, std::vector<uint8_t> &raw) {
        io.u32(frame_address);
        io.bytes(raw);
        io.require(raw.size() == raw_sector, "sector size");
    });
    io.map(subcodes, 4 + sizeof(Subcode), [&](uint32_t &frame_address, Subcode &symbols) {
        io.u32(frame_address);
        io.bytes(symbols);
    });
    io.each(tracks, 5, [&](Track &track) {
        io.u32(track.start);
        io.u8(track.control);
    });
    io.u32(lead_out);
    io.require(!invalid(tracks, lead_out), "track list");
    io.each(sessions, 16, [&](Session &session) {
        io.u32(session.first_track);
        io.u32(session.last_track);
        io.u32(session.lead_out);
        io.u32(session.next_area);
    });
    io.require(!invalid(tracks, lead_out, sessions), "session list");
    io.each(spans, 11, [&](Span &span) {
        io.u32(span.start);
        io.u32(span.end);
        io.choice(span.state, unsigned(Sector::Unreachable) + 1, "sector state");
        io.u16(span.status);
    });
    // The tray.
    io.flag(present);
    io.u32(unreported);
    io.require(unreported <= open_reports, "count of open tray reports");
    io.flag(closing);
    io.u32(unsearched);
    io.require(unsearched <= closed_reports, "count of reports of a close on an empty tray");
    io.u64(search_until);
    // The ring seek's answer, the subcode block being sent and the subcode last taken.
    io.u16(ring_answer.word);
    io.bytes(ring_answer.bytes);
    io.bytes(block);
    io.u64(block_at);
    io.u64(block_period);
    io.u64(subcode_at);
    io.u32(block_frame);
    io.require(block_frame <= block_frames, "subcode frame");
    io.bytes(taken_symbols);
    io.u32(taken_address);
    io.flag(taken);
    // Where the drive is and what it does next.
    const unsigned modes = unsigned(Mode::Search) + 1;
    io.choice(mode, modes, "drive mode");
    io.choice(arrival, modes, "drive mode");
    io.u32(position);
    io.u32(target);
    io.require(position <= last_frame_address && target <= last_frame_address, "frame address");
    io.u64(next_tick);
    // The drive always has a next sector period: without one it would never act again.
    io.require(next_tick != 0, "time of the drive's next sector period");
    io.u64(step_at);
    io.u64(seek_until);
    io.u32(speed);
    io.require(speed == 1 || speed == 2, "drive speed");
    io.u32(toc_entry);
    io.u32(toc_session);
    io.require(toc_session < 256, "TOC session");
    io.flag(seeking);
    io.flag(backward);
}

const DiscDrive::Span *DiscDrive::span_at(uint32_t frame_address) const
{
    for (auto s = spans.rbegin(); s != spans.rend(); ++s)
        if (frame_address >= s->start && frame_address < s->end)
            return &*s;
    return nullptr;
}

void DiscDrive::start()
{
    mode = arrival = present ? Mode::Paused : Mode::Empty;
    position = target = first_track_start;
    speed = 2;
    toc_entry = toc_session = 0;
    seeking = backward = false;
    seek_until = subcode_at = 0;
    unreported = 0;
    closing = false;
    unsearched = 0;
    search_until = 0;
    // The disc may be another one, or its provider serve another, since the sector was taken.
    taken = false;
}

void DiscDrive::close_tray()
{
    start();
    // Without a disc the drive first looks for one, as a JVC ENR-013A does: 12 in two link frames,
    // then 02 for search_cycles, then no disc.
    if (!present)
    {
        mode = arrival = Mode::Search;
        unsearched = closed_reports;
    }
}

void DiscDrive::open_tray()
{
    halt(Mode::Open);
    unreported = open_reports;
    closing = false;
    // A search cut short by the opening starts again with the next close.
    unsearched = 0;
    search_until = 0;
}

void DiscDrive::reset(uint64_t now)
{
    // The tray is not the board's to move, so an open one stays open and reports so from the first
    // link frame, as a JVC ENR-013A does after power-on, unconfirmed after a reset. A drive closed
    // on an empty tray reports no disc at once, during its search too, unconfirmed.
    const bool open = tray_opened();
    start();
    if (open)
        mode = Mode::Open;
    step_at = 0;
    next_tick = now + frame_period();
}

void DiscDrive::set_tray(bool open)
{
    if (open == tray_opened())
        return;
    // The link frame due keeps its time either way, and the ones after it follow the new state's
    // period. A real drive spins up and looks for a disc after its tray closes. Here the next link
    // frame, or the one after the opening's three, already reports paused at the first frame
    // address, unconfirmed. Without a disc the drive looks for one first (close_tray).
    if (!open)
    {
        // The SH-1 learns of an opening from the reports alone, so a tray closed before the drive
        // has reported it open closes after those reports.
        if (unreported)
            closing = true;
        else
            close_tray();
    }
    else if (closing)
    {
        // Opened again before those reports: the tray stays open.
        closing = false;
    }
    else
    {
        open_tray();
    }
}

void DiscDrive::set_disc(bool in)
{
    present = in;
    if (in)
        return;
    tracks = {data_track};
    lead_out = latest_lead_out;
    sessions.clear();
    sectors.clear();
    subcodes.clear();
    spans.clear();
}

void DiscDrive::act(DrivePort &port)
{
    const uint64_t now = port.now();
    if (step_at && now >= step_at)
    {
        const unsigned k = port.link_step();
        if (k == 0 || k > link_frame_size)
        {
            step_at = 0;
            if (k)
                obey(port, port.link_sent(), now);
        }
        else
        {
            step_at = now + config.strobe_cycles;
        }
    }
    if (subcode_at && now >= subcode_at)
        frames(port, now);
    if (now >= next_tick)
    {
        tick(port, now);
        next_tick += frame_period();
    }
}

void DiscDrive::tick(DrivePort &port, uint64_t now)
{
    // A tray closed before the drive had reported it open: the link frames have, so it closes.
    if (closing && !unreported)
        close_tray();
    // The search starts with its first link frame of 02 and ends with the first one at or past
    // search_cycles from it, which reports no disc.
    if (mode == Mode::Search && !unsearched)
    {
        if (!search_until)
            search_until = now + config.search_cycles;
        if (now >= search_until)
        {
            mode = arrival = Mode::Empty;
            search_until = 0;
        }
    }
    // A seek arrives with no other motion in that period, unless the drive never finds its frame
    // address.
    if (seeking)
    {
        if (now >= seek_until && !unreachable(target))
        {
            seeking = false;
            position = arrival == Mode::Playing ? landing() : target;
            mode = arrival;
        }
    }
    else if (mode == Mode::Playing && unreachable(position))
    {
        // The read lost its place and seeks it again, for good.
        seek(position, Mode::Playing, now);
    }
    else if (mode == Mode::Playing)
    {
        // Past the lead-out too: a disc can hold sectors there, as disc authentication's ring.
        deliver(port, position);
        stream(port, position, now);
        if (position < last_frame_address)
            ++position;
    }
    else if (mode == Mode::Scanning)
    {
        position = backward ? position - std::min(position, config.scan_frames)
                            : std::min(position + config.scan_frames, last_frame_address);
    }
    const auto bytes = report();
    port.note(DrivePort::Note::Report, position, bytes[report_status], text(bytes.data(), payload_size));
    if (port.start_link_frame(standard(bytes)))
    {
        port.link_step();
        step_at = now + config.strobe_cycles;
    }
}

std::array<uint8_t, Drive::link_frame_size> DiscDrive::report()
{
    std::array<uint8_t, link_frame_size> b{};
    // A Q report of the position. The Q the disc holds there fills the ten bytes after the status,
    // whatever its ADR. A real drive's report for a sector whose Q it cannot read is unconfirmed:
    // here, as for a sector without subcode, the drive builds one from the tracks. That Q has the
    // control/ADR byte, track and index of the track holding the position (BCD), the time in the
    // track and the absolute time. Before the first track index 0 counts down to zero in the frame
    // before it, past the lead-out the track is aa, and there are no pregaps between tracks.
    auto q = [&](uint8_t status) {
        b[report_status] = status;
        if (q_of(symbols_at(position), &b[report_control]))
            return;
        if (position >= lead_out)
        {
            b[report_control] = tracks.back().control;
            b[report_track] = 0xaa;
            b[report_index] = 1;
            msf(&b[report_relative], position - lead_out);
        }
        else if (position < tracks.front().start)
        {
            b[report_control] = tracks.front().control;
            b[report_track] = 1;
            b[report_index] = 0;
            msf(&b[report_relative], tracks.front().start - 1 - position);
        }
        else
        {
            size_t t = tracks.size() - 1;
            while (tracks[t].start > position)
                --t;
            b[report_control] = tracks[t].control;
            b[report_track] = bcd(uint32_t(t + 1));
            b[report_index] = 1;
            msf(&b[report_relative], position - tracks[t].start);
        }
        msf(&b[report_absolute], position);
    };
    if (seeking)
    {
        b[report_status] = seek_status;
    }
    else
    {
        switch (mode)
        {
        case Mode::Toc: {
            // The lead-in of the session the TOC read asked for, over and over: each of its tracks'
            // start, then point A0 with its first track, A1 with its last, both BCD as the firmware
            // converts them, and A2 with its lead-out. Disc type 0. A0 takes the first track's
            // control byte, A1 and A2 the last track's, as Mednafen gives them, Ymir 41 always:
            // unconfirmed. A disc of one session is all of it.
            size_t first = 0, last = tracks.size() - 1;
            uint32_t end = lead_out, next_area = 0;
            if (!sessions.empty())
            {
                if (toc_session >= sessions.size())
                {
                    b[report_status] = toc_end;
                    break;
                }
                const Session &s = sessions[toc_session];
                first = s.first_track - 1;
                last = s.last_track - 1;
                end = s.lead_out;
                // Every session but the last announces the next one's program area, and the last
                // one a next area if the caller gave it.
                next_area =
                    toc_session + 1 < sessions.size() ? tracks[s.last_track].start - session_pregap : s.next_area;
            }
            b[report_status] = toc_status;
            const size_t n = last - first + 1, entry = toc_entry++ % (n + 3 + (next_area ? size_t(1) : size_t(0)));
            if (entry < n)
            {
                b[report_control] = tracks[first + entry].control;
                b[report_index] = bcd(uint32_t(first + entry + 1));
                msf(&b[report_absolute], tracks[first + entry].start);
            }
            else if (entry == n)
            {
                b[report_control] = tracks[first].control;
                b[report_index] = first_track;
                b[report_absolute] = bcd(uint32_t(first + 1));
            }
            else if (entry == n + 1)
            {
                b[report_control] = tracks[last].control;
                b[report_index] = last_track;
                b[report_absolute] = bcd(uint32_t(last + 1));
            }
            else if (entry == n + 2)
            {
                b[report_control] = tracks[last].control;
                b[report_index] = lead_out_point;
                msf(&b[report_absolute], end);
            }
            else
            {
                // B0 with ADR 5: the next program area in the time, the disc's last lead-out as the
                // outermost in the absolute time (MMC-3, format 0010b). //? The control nibble, here
                // the last track's, and the count of ADR 5 pointers in the zero byte, here 0.
                b[report_control] = uint8_t((tracks[last].control & 0xf0) | adr_mode_5);
                b[report_index] = next_session_point;
                msf(&b[report_relative], next_area);
                msf(&b[report_absolute], sessions.back().lead_out);
            }
            break;
        }
        case Mode::Paused:
            q(paused);
            break;
        case Mode::Playing:
            q(playing);
            break;
        case Mode::Scanning:
            q(scanning);
            break;
        case Mode::Stopped:
            b[report_status] = stopped;
            break;
        // These four with zeros after the status, as a JVC ENR-013A sends them.
        case Mode::Open:
            b[report_status] = tray_open;
            if (unreported)
                --unreported;
            break;
        case Mode::Empty:
            b[report_status] = no_disc;
            break;
        case Mode::Search:
            if (unsearched)
            {
                b[report_status] = stopped;
                --unsearched;
            }
            else
            {
                b[report_status] = search_status;
            }
            break;
        case Mode::Ring:
            b[report_status] = ring;
            b[ring_word] = uint8_t(ring_answer.word >> 8);
            b[ring_word + 1] = uint8_t(ring_answer.word);
            b[ring_address] = uint8_t(position >> 16);
            b[ring_address + 1] = uint8_t(position >> 8);
            b[ring_address + 2] = uint8_t(position);
            std::copy(ring_answer.bytes.begin(), ring_answer.bytes.end(), b.begin() + ring_bytes);
            break;
        }
    }
    b[sum_byte] = payload_sum(b.data());
    return b;
}

void DiscDrive::obey(DrivePort &port, const std::vector<uint8_t> &bytes, uint64_t now)
{
    // A link frame the SH-1 did not answer in full carries no command. The link logs what it missed.
    if (bytes.size() < link_frame_size)
        return;
    const uint8_t command = bytes[command_byte], speed_byte = bytes[command_speed];
    const auto address_at = [&](size_t at) {
        return uint32_t(bytes[at]) << 16 | uint32_t(bytes[at + 1]) << 8 | bytes[at + 2];
    };
    const uint32_t frame_address = address_at(command_address);
    const auto note = [&](const std::string &outcome) {
        port.note(DrivePort::Note::Command, frame_address, command, text(bytes.data(), link_frame_size) + outcome);
    };
    if (bytes[sum_byte] != payload_sum(bytes.data()))
    {
        note(", a bad sum, not obeyed");
        return;
    }
    if (command == cmd_none)
        return;
    // An open tray obeys nothing until the caller closes it, and a drive without a disc only the
    // tray's opening, while it looks for one too, unconfirmed: what a real drive obeys in these
    // states is not known.
    if (mode == Mode::Open)
    {
        note(", the tray open, not obeyed");
        return;
    }
    if ((mode == Mode::Empty || mode == Mode::Search) && command != cmd_open_tray)
    {
        note(", no disc, not obeyed");
        return;
    }
    // A seek or play to a track's index above 1 goes to the first sector at or past the index, which
    // the drive finds as it obeys the command. The log names where it goes, and the search a
    // subcode provider failed.
    uint32_t to = frame_address;
    std::string outcome;
    const unsigned track = bytes[command_track], index = bytes[command_index];
    if ((command == cmd_play || command == cmd_seek) && track && index > 1)
    {
        const std::string asked = "index " + std::to_string(index) + " of track " + std::to_string(track);
        IndexSearch search;
        try
        {
            search = index_frame(frame_address, address_at(command_bound), track, index);
        }
        catch (...)
        {
            note(", the search for " + asked + " failed");
            throw;
        }
        to = search.frame_address;
        if (!search.found)
            outcome = ", no " + asked + ", to " + std::to_string(to);
        else if (from_bcd(search.track) == track && from_bcd(search.index) == index)
            outcome = ", " + asked + " at " + std::to_string(to);
        else
            outcome = ", past " + asked + " at " + std::to_string(to) + ", Q track " + text(&search.track, 1) +
                      " index " + text(&search.index, 1);
    }
    note(outcome);
    // Byte 10 is taken as the speed, 1 single and 2 double, as the firmware's use of it suggests.
    if (speed_byte == 1 || speed_byte == 2)
        speed = speed_byte;
    switch (command)
    {
    case cmd_ring_seek:
        seek(frame_address, Mode::Ring, now);
        ring_answer = yabause;
        if (ring_provider)
            if (const int status = ring_provider(target, ring_answer))
                throw std::runtime_error("the ring seek provider stopped the run with status " +
                                         std::to_string(status) + " at the seek to frame address " +
                                         std::to_string(target));
        break;
    case cmd_toc:
        // Byte 1 names the session, counting from 1. //? A real drive's count, and what it takes 0
        // for: here the first session.
        halt(Mode::Toc);
        toc_entry = 0;
        toc_session = bytes[command_address] ? bytes[command_address] - 1u : 0u;
        break;
    case cmd_stop:
    case cmd_standby:
        halt(Mode::Stopped);
        break;
    case cmd_play:
        seek(to, Mode::Playing, now);
        break;
    case cmd_pause:
        halt(Mode::Paused);
        break;
    case cmd_seek:
        seek(to, Mode::Paused, now);
        break;
    case cmd_scan_forward:
    case cmd_scan_backward:
        halt(Mode::Scanning);
        backward = command == cmd_scan_backward;
        break;
    case cmd_open_tray:
        open_tray();
        break;
    default:
        throw std::runtime_error("the drive does not know command " + text(bytes.data(), 1) + ": " +
                                 text(bytes.data(), link_frame_size));
    }
}

void DiscDrive::seek(uint32_t frame_address, Mode arrive, uint64_t now)
{
    target = std::min(frame_address, last_frame_address);
    arrival = arrive;
    seeking = true;
    subcode_at = 0;
    seek_until = now + config.seek_cycles;
}

DiscDrive::IndexSearch DiscDrive::index_frame(uint32_t frame_address, uint32_t bound, unsigned track, unsigned index)
{
    // From the frame address on, as a drive reading on from the track's start, up to the bound and
    // never before the frame address.
    const uint32_t from = std::min(frame_address, last_frame_address);
    const uint32_t end = std::min(std::max(bound, from), last_frame_address);
    for (uint32_t at = from; at < end; ++at)
    {
        // The drive loses its place at an unreachable sector, so its seek ends there and never
        // arrives.
        if (unreachable(at))
            return {at};
        // A track and index at or past the ones asked for, as the firmware takes its target
        // reached: the index, a later one of the track, or a later track.
        uint8_t q[10];
        if (q_of(symbols_at(at), q) && (q[0] & 0x0f) == 1 &&
            (from_bcd(q[1]) > track || (from_bcd(q[1]) == track && from_bcd(q[2]) >= index)))
            return {at, true, q[1], q[2]};
    }
    return {end};
}

uint32_t DiscDrive::landing() const
{
    uint32_t frame_address = target;
    for (uint32_t n = 0; n < config.landing_frames && frame_address > 0 && !unreachable(frame_address - 1); ++n)
        --frame_address;
    return frame_address;
}

void DiscDrive::halt(Mode next)
{
    // A seek moves the position only as it arrives, so one cut short leaves it where the seek
    // started, unconfirmed: where a real drive stops is not known.
    seeking = false;
    mode = next;
    // The subcode block being sent ends here, unconfirmed: whether a real drive streams on outside
    // a read is not known.
    subcode_at = 0;
}

bool DiscDrive::audio_at(uint32_t frame_address)
{
    // Before the first track and past the lead-out nothing counts as audio, whatever the control
    // byte the reports carry there: disc authentication reads its ring past the lead-out as data.
    if (frame_address < tracks.front().start || frame_address >= lead_out)
        return false;
    // The sector's Q says which it is, as in a report, so a pregap follows the Q it holds. Without
    // a Q the drive can read, the track holding the sector does.
    uint8_t q[10];
    if (q_of(symbols_at(frame_address), q))
        return !(q[0] & data_bit);
    size_t t = tracks.size() - 1;
    while (tracks[t].start > frame_address)
        --t;
    return !(tracks[t].control & data_bit);
}

void DiscDrive::deliver(DrivePort &port, uint32_t frame_address)
{
    // A missing sector reaches nothing: no header for the interface to find, and no samples.
    const Span *span = span_at(frame_address);
    if (span && span->state == Sector::Missing)
        return;
    const uint16_t status = span && span->state == Sector::Unreadable ? span->status : 0;
    const bool audio = audio_at(frame_address);
    std::vector<uint8_t> raw;
    const auto found = sectors.find(frame_address);
    if (found != sectors.end())
    {
        raw = found->second;
    }
    else
    {
        // Silence in an audio track, elsewhere the sync pattern and a mode 1 header.
        raw.assign(raw_sector, 0);
        if (!audio)
        {
            std::fill(raw.begin() + 1, raw.begin() + 11, uint8_t(0xff));
            msf(&raw[12], frame_address);
            raw[15] = 1;
        }
    }
    if (sector_provider)
        if (const int stop = sector_provider(frame_address, raw.data()))
            throw std::runtime_error("the sector provider stopped the run with status " + std::to_string(stop) +
                                     " at frame address " + std::to_string(frame_address));
    // The samples go out from the play's frame address on. The sectors the drive lands on before it
    // are muted, unconfirmed: where a real drive starts its audio is not known.
    if (audio && frame_address >= target)
        port.audio(frame_address, raw.data(), speed);
    // An audio sector reaches the decoder input as well, as any sector does, unconfirmed: what the
    // decoder input does with a sector that has no sync pattern is not known.
    const std::vector<uint8_t> bytes(raw.end() - std::ptrdiff_t(from_header), raw.end());
    const size_t moved = port.sector(bytes, status);
    char text[16] = "";
    if (status)
        std::snprintf(text, sizeof text, "status %04x", unsigned(status));
    port.note(DrivePort::Note::Sector, frame_address, uint32_t(moved), text);
}

const Subcode &DiscDrive::symbols_at(uint32_t frame_address)
{
    // A sector the drive reports and then reads asks the provider once.
    if (taken && taken_address == frame_address)
        return taken_symbols;
    const auto found = subcodes.find(frame_address);
    taken_symbols = found != subcodes.end() ? found->second : Subcode{};
    taken = false;
    if (subcode_provider)
        if (const int stop = subcode_provider(frame_address, taken_symbols.data()))
            throw std::runtime_error("the subcode provider stopped the run with status " + std::to_string(stop) +
                                     " at frame address " + std::to_string(frame_address));
    taken_address = frame_address;
    taken = true;
    return taken_symbols;
}

void DiscDrive::stream(DrivePort &port, uint32_t frame_address, uint64_t now)
{
    // The subcode has lines of its own, so a missing or unreadable sector still sends its block.
    block = symbols_at(frame_address);
    block_at = now;
    block_period = period();
    block_frame = 0;
    frames(port, now);
}

void DiscDrive::frames(DrivePort &port, uint64_t now)
{
    // Frame k comes k/98 of the sector period into the block. The two sync frames leave the last
    // symbol on the lines, unconfirmed: the firmware stores the symbol again on them.
    for (subcode_at = 0; block_frame < block_frames; ++block_frame)
    {
        const uint64_t at = block_at + block_period * block_frame / block_frames;
        if (at > now)
        {
            subcode_at = at;
            break;
        }
        port.subcode(block[std::min<size_t>(block_frame, block.size() - 1)], block_frame == 0);
    }
}

}
