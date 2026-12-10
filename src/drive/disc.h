#pragma once
// A drive that answers the SH-1's link commands by itself, on the board's clock, with a disc of
// tracks up to its lead-out: one data track from 00:02:00 unless the caller gives others.
//
// Every sector period at the current speed the drive starts a link frame with its report, its
// strobes a fixed number of cycles apart. A stopped drive with a disc keeps that period,
// unconfirmed. With the tray open, the drive looking for a disc or without one, a link frame
// comes every idle_frame_cycles instead, as a JVC ENR-013A starts one every 16.626 ms. Its first
// link frame after power-on or a reset comes one such period away. The position moves on a frame
// a period while reading and by the scan step while scanning, and holds otherwise. A command the
// SH-1 sends takes effect when its link frame ends: seeks, reads and ring seeks arrive after a
// fixed latency, reporting seeking until then, a read a few frames before its frame address. They
// reach past the lead-out, where disc authentication's ring lies. While reading the drive hands
// each sector to the decoder input before the report of the next link frame, an unreadable one
// with its decoder status and a missing one not at all. Link frames go on in every state, so the
// SH-1 can always send a command.
//
// Each sector period it reads, the drive also sends a subcode block: 98 frames evenly spaced over
// the period, the first marked as the block's start. Frames 0 to 95 carry the sector's 96 symbols
// and frames 96 and 97, the sync frames, the last symbol again. The stream runs for a missing or
// unreadable sector too and stops as the drive leaves the read. Unconfirmed: whether a real drive
// streams while paused, seeking or scanning, where a block's first frame falls against the
// sector's header, and what the sync frames carry.
//
// A sector the drive reads between the first track's start and the lead-out is audio when its Q
// has the data bit clear in the control byte, and without a Q the drive can read when its track's
// control byte has. From the read's frame address on it goes toward the audio output, and to the
// decoder input as any sector. Unconfirmed: whether a real drive's audio sectors reach the decoder
// input, whether it is silent while it scans, and where its audio starts and ends around a play.
//
// The tray and the disc are the caller's: a tray that opens and closes, and a disc that goes in or
// out while it is open. Opening stops the drive where it is. It then reports the open tray and
// obeys nothing until the tray closes. Closing with a disc starts the drive as at power-on, paused
// at the first frame address at double speed, which makes the firmware read the TOC. Closing
// without one reports 12 in two link frames, then 02 while the drive looks for a disc for
// search_cycles, then no disc, as a JVC ENR-013A does. The drive obeys only command 0c through
// all of it. The link frame due when the tray opens or closes keeps its time, the ones after it
// follow the new state's period, and the board's reset moves neither the tray nor the disc. Every
// opening is reported in three link frames at the least: a tray closed before that reports open
// in them all the same and starts with the link frame after, so the firmware sees a disc changed
// in one go while one drive command of its own is on its way out.
// A JVC ENR-013A sends zeros after the status in the open tray, no disc, 12 and 02 reports, and
// reports its open tray from its first link frame after power-on, as here. The two link frames of
// 12, the search's length and the idle period are that drive's, unconfirmed for others.
// Unconfirmed: whether a drive reports its open tray from its first link frame after a reset, as
// here, and what one closed on an empty tray reports after a reset, here no disc at once, during
// its search too. Also the reports of a real drive after its tray closes on a disc, their order
// and how long each lasts: here the first link frame after the close, or after the opening's
// three, already reports paused. And what a drive obeys without a disc or while it looks for one.
//
// The other reports follow what the firmware accepts, the ring seek answers are Yabause's unless
// the caller's provider gives others, providers can serve the disc's sectors and subcode, and the
// other timing is configurable: none of it is confirmed on a real drive.
//
// The tables below give the payload of a link frame (drive.h) as the firmware reads and writes it.
//
//   Byte   Q report                                Ring report
//   0      Status                                  Status
//   1      Control and ADR                         Report word, high byte
//   2      Track, 0 in the lead-in                 Report word, low byte
//   3      Index, or the TOC point in the lead-in  Frame address, bits 23..16
//   4..5   Relative time, minutes and seconds      Frame address, bits 15..0
//   6      Relative time, frames                   Report byte a
//   7      Zero                                    Report byte b
//   8..9   Absolute time, minutes and seconds      Report bytes c and d
//   10     Absolute time, frames                   Unused
//
// A ring seek's answer is the report word and the four report bytes, which the firmware keeps as
// two words.
//
// The times are BCD. A TOC entry is a Q report in the lead-in, with the entry's start in the absolute
// time, or for points A0 and A1 the track number in byte 8.
//
// A position report carries the Q the disc holds at the position: bit 6 of each of the sector's 96
// subcode symbols, ten bytes and their CRC. A sector without subcode, or whose Q fails its CRC,
// reports a Q built from the tracks, with no pregap but the first track's and no index above 1.
// The TOC entries are always built from the tracks. Unconfirmed: what a real drive reports for a Q
// it cannot read, whether it reports a Q whose ADR is not 1 as it reads it, which Q a paused drive
// reports (here the Q of the sector it holds, in every link frame), what the Q holds past the
// lead-out, and which sector's Q a report carries against the sector at the decoder input (here
// the report after a sector carries the next sector's).
//
// A seek or play whose byte 8 names a track and whose byte 4 an index above 1 goes to that index:
// the first sector from its frame address on whose Q, of ADR 1, holds that track and index or
// later ones, as the firmware compares them in taking its target reached. A later index of the
// track counts, and a later track, such as the next one's pregap. The drive looks no further than
// the frame address in bytes 5..7, the next track's start as the firmware sends it, and without a
// match goes there, or to the one in bytes 1..3 if bytes 5..7 do not lie past it. An unreachable
// sector on the way ends the search there, so the seek never arrives. The drive looks as it obeys
// the command, then seeks as to any frame address: a play lands before the index and plays from
// it, so the sectors passed on the way are not played. A disc without subcode holds no index above
// 1, and a data track rarely does, so there such a command goes to the next track. Unconfirmed:
// how a real drive finds an index, whether it takes a later index or track for the one asked for,
// what it reports and plays on the way, how long it takes, and what it does without a match.
//
// The firmware acts on the status byte's code, bits 7..4, and for code 8 on the low nibble too: 80,
// 81 and 83 pick drive states of their own, 80 the open tray's and 83 the missing disc's, and
// 88..8f an error. This drive never sends 81 or 82, nor does a JVC ENR-013A closed on an empty
// tray: what they mean to a drive is unknown. Bit 2 marks a report with a position. Bit 1 follows
// Yabause's status values and a JVC ENR-013A's 12 and 02, and bit 3 is never set: what either
// means is unknown.
//
//   Status  Report
//   02      Looking for a disc after a close on an empty tray, no position: the firmware's code 0
//   04      TOC entry
//   12      Stopped, or just closed on an empty tray, no position
//   22      Seeking, no position
//   36      Playing
//   46      Paused
//   56      Scanning: the firmware's code 5, with the low bits of 36 and 46
//   80      Tray open, no position
//   83      No disc, no position
//   b6      Ring seek
//
//   Byte   Command
//   0      Command
//   1..3   Frame address, binary
//   4..9   A track seek or read: the index in byte 4, the next track's start frame in 5..7 and the
//          track in 8, binary. A seek or play goes to an index above 1 (above)
//   10     Speed, 1 single and 2 double, any other value keeping it
//
// What 05 and 0c do in a real drive is unknown, 0c above all in one whose lid opens by hand.
//
//   Command  Name                    Here
//   00       Null                    Nothing
//   02       Ring seek               Seeks, then answers with a ring report
//   03       Read TOC                Reports the TOC entries over and over
//   04       Stop                    Stops
//   05       Standby                 Stops as 04 does, unconfirmed
//   06       Play                    Seeks, then reads on from landing_frames before the address
//   08       Pause                   Pauses where the drive is
//   09       Seek                    Seeks and pauses
//   0a, 0b   Scan forward, backward  Moves scan_frames a sector period
//   0c       Open tray               Opens the tray, which the caller closes, unconfirmed
#include <functional>
#include <map>

#include "drive.h"

namespace cdblock
{

struct DiscDriveConfig
{
    // A sector at single speed, 1/75 s of a 20 MHz φ. Double speed takes half.
    uint32_t sector_cycles = 266'667;
    // From one strobe of a link frame to the next, and from the last to the link frame's end. A
    // byte takes 3200 cycles at the SH-1's 50,000 bit/s, and the CDB105 firmware starts its answer
    // 189 instructions after a strobe, which take 336 cycles. Strobes need 3536 cycles apart:
    // 4000, 200 µs, a guess.
    uint32_t strobe_cycles = 4'000;
    // From a seek, read or ring seek command to arriving at its frame address.
    uint32_t seek_cycles = 1'333'333;
    // Frames the position moves in each sector period while scanning.
    uint32_t scan_frames = 15;
    // Frames before a read's frame address where the read arrives, the drive reading on into it, as
    // a drive finds its place on the way. Firmware that arms DMA channel 0 a few sectors into a read
    // then takes the read's frame address at the first try. 4, as Ymir's drive emulation lands, is a
    // guess for stability and speed: where a real drive lands is unconfirmed.
    uint32_t landing_frames = 4;
    // From one link frame to the next while no disc turns: the tray open, the drive looking for a
    // disc or without one. 16.626 ms, as a JVC ENR-013A starts them, unconfirmed for other drives.
    uint32_t idle_frame_cycles = 332'520;
    // How long the drive looks for a disc after a close on an empty tray, reporting 02, before it
    // reports no disc. 3.2 s, as a JVC ENR-013A looks, unconfirmed for other drives.
    uint32_t search_cycles = 64'000'000;
};

// A track: its first frame address and its control/ADR byte, bit 6 set for data.
struct Track
{
    uint32_t start;
    uint8_t control;
};

// A session of a multisession disc: its first and last track, numbered from 1, and its lead-out.
// For the disc's last session next_area is the frame address of a next program area its lead-in
// announces with point B0, 0 for none. The other sessions announce the next one's and hold 0.
struct Session
{
    uint32_t first_track, last_track, lead_out, next_area;
};

// The answer to a ring seek: the report word and the four report bytes after the frame address.
struct RingAnswer
{
    uint16_t word;
    std::array<uint8_t, 4> bytes;
};
// Called as the drive obeys a ring seek, with its target frame address and Yabause's answer to
// change. Nonzero fails the board.
using RingProvider = std::function<int(uint32_t frame_address, RingAnswer &answer)>;
// Called as the drive reads a sector, with its frame address and the 2352 raw bytes it would read
// there to change. Nonzero fails the board.
using SectorProvider = std::function<int(uint32_t frame_address, uint8_t *raw)>;
// A sector's subcode: its 96 symbols in disc order, R to W in the low six bits of each and the Q
// channel in bit 6.
using Subcode = std::array<uint8_t, 96>;
// Called as the drive takes a sector's subcode, for a report's Q, a subcode block, to tell an audio
// sector by its Q or to look for an index, with its frame address and the symbols the disc holds
// there to change. Nonzero fails the board.
using SubcodeProvider = std::function<int(uint32_t frame_address, uint8_t *symbols)>;

class DiscDrive final : public Drive
{
  public:
    // 00:02:00, the first track's usual first frame address.
    static constexpr uint32_t first_track_start = 150;
    // 99:59:74, the last frame address a BCD time holds.
    static constexpr uint32_t last_frame_address = 99 * 4500 + 59 * 75 + 74;
    // The disc a drive starts with, and a new one put in: one data track from 00:02:00 to the
    // lead-out at 63:04:00, the latest Sega's disc format standard allows.
    static constexpr Track data_track{first_track_start, 0x41};
    static constexpr uint32_t latest_lead_out = 283'800;
    // What a frame address holds: a sector, none (the period passes without one), a sector the
    // decoder delivers with an error status, or a place the drive never finds: a seek there does
    // not arrive, and a read that reaches it loses its place, both seeking until another command.
    enum class Sector
    {
        Present,
        Missing,
        Unreadable,
        Unreachable
    };
    // Why the drive cannot run with these settings, or null.
    static const char *invalid(const DiscDriveConfig &config);
    // Why the disc cannot have these tracks and lead-out, or null.
    static const char *invalid(const std::vector<Track> &tracks, uint32_t lead_out);
    // Why a disc of these tracks and lead-out cannot have these sessions, or null. None is a disc of
    // one session.
    static const char *invalid(const std::vector<Track> &tracks, uint32_t lead_out,
                               const std::vector<Session> &sessions);
    const char *invalid_sessions(const std::vector<Session> &list) const
    {
        return invalid(tracks, lead_out, list);
    }

    DiscDrive(const DiscDriveConfig &settings, uint64_t now) : config(settings)
    {
        reset(now);
    }
    std::unique_ptr<Drive> clone() const override
    {
        return std::make_unique<DiscDrive>(*this);
    }
    // The drive's kind and settings.
    void identify(StateIo &io) const override;
    // The disc, the tray and where the drive is. The providers stay as the caller set them.
    void exchange(StateIo &io) override;
    bool link_frame(LinkFrame &) override
    {
        return false;
    }
    bool keeps_time() const override
    {
        return true;
    }
    // The drive's power-on state: paused at the first frame address at double speed, its first
    // link frame a sector period away. The disc and the tray stay: an open tray reports open and
    // a drive without a disc none, at once, their first link frame idle_frame_cycles away.
    void reset(uint64_t now) override;
    uint64_t due() const override
    {
        uint64_t at = next_tick;
        for (const uint64_t other : {step_at, subcode_at})
            if (other && other < at)
                at = other;
        return at;
    }
    void act(DrivePort &port) override;
    // Whether the tray is open, as the caller left it or command 0c did.
    bool tray_opened() const
    {
        return mode == Mode::Open && !closing;
    }
    bool disc_present() const
    {
        return present;
    }
    // Opens or closes the tray. Opening stops the drive where it is. Closing starts it as at
    // power-on, or without a disc looks for one first. The link frame due keeps its time. An
    // opening is reported in three link frames at the least: a tray closed before that still
    // reports open and obeys nothing in them, and starts with the link frame after.
    void set_tray(bool open);
    // Puts the disc in or takes it out, through an open tray. Taking it out clears its tracks,
    // sectors, subcode and sector states. The providers stay with the drive.
    void set_disc(bool in);
    // A raw sector of 2352 bytes read at frame_address, in place of one with only a mode 1 header,
    // or of an audio sector's silence.
    void write_sector(uint32_t frame_address, std::vector<uint8_t> raw)
    {
        sectors[frame_address] = std::move(raw);
    }
    // The subcode of the sector at frame_address, in place of zeros.
    void write_subcode(uint32_t frame_address, const Subcode &symbols)
    {
        subcodes[frame_address] = symbols;
        taken = false;
    }
    // The disc's tracks and lead-out, which invalid() accepts. The disc then has one session.
    void set_tracks(std::vector<Track> list, uint32_t end)
    {
        tracks = std::move(list);
        lead_out = end;
        sessions.clear();
    }
    // The disc's sessions over its tracks, which invalid_sessions() accepts.
    void set_sessions(std::vector<Session> list)
    {
        sessions = std::move(list);
    }
    // count frames from frame_address on hold state, an unreadable sector with decoder status
    // status. A later call wins where they overlap.
    void set_sectors(uint32_t frame_address, uint32_t count, Sector state, uint16_t status)
    {
        spans.push_back({frame_address, frame_address + count, state, status});
    }
    // The ring seek answers from provider, Yabause's for an empty one.
    void set_ring_provider(RingProvider provider)
    {
        ring_provider = std::move(provider);
    }
    // The sectors read from provider, the disc's own for an empty one.
    void set_sector_provider(SectorProvider provider)
    {
        sector_provider = std::move(provider);
    }
    // The subcode read from provider, the disc's own for an empty one.
    void set_subcode_provider(SubcodeProvider provider)
    {
        subcode_provider = std::move(provider);
        taken = false;
    }

  private:
    // A subcode block's frames: 96 symbols, then two sync frames.
    static constexpr unsigned block_frames = 98;
    // The link frames that report an opening at the least. The CDB105 firmware takes no report
    // from staging a command of its own to the link frame after the one that carries it, which
    // can pass two reports by.
    static constexpr unsigned open_reports = 3;
    // The link frames that report 12 after a close on an empty tray, before the search's 02, as a
    // JVC ENR-013A sends them, unconfirmed for other drives.
    static constexpr unsigned closed_reports = 2;
    enum class Mode
    {
        Toc,
        Paused,
        Playing,
        Scanning,
        Stopped,
        Open,
        Empty,
        Ring,
        Search
    };
    struct Span
    {
        uint32_t start, end;
        Sector state;
        uint16_t status;
    };

    DiscDriveConfig config;
    std::map<uint32_t, std::vector<uint8_t>> sectors;
    std::map<uint32_t, Subcode> subcodes;
    std::vector<Track> tracks{data_track};
    uint32_t lead_out = latest_lead_out;
    // The sessions, none for a disc of one.
    std::vector<Session> sessions;
    std::vector<Span> spans;
    // Whether a disc is in. The tray is open in Mode::Open, and closed without a disc in
    // Mode::Search and Mode::Empty.
    bool present = true;
    // The link frames that still have to report an opening, and a tray the caller closed before
    // they did: the drive stays in Mode::Open until they have gone out.
    unsigned unreported = 0;
    bool closing = false;
    // In Mode::Search, the link frames that still report 12, and when the search ends, 0 until
    // its first link frame of 02.
    unsigned unsearched = 0;
    uint64_t search_until = 0;
    RingProvider ring_provider;
    SectorProvider sector_provider;
    SubcodeProvider subcode_provider;
    RingAnswer ring_answer{};
    // The subcode block being sent: its symbols, when it started, the sector period it spreads
    // over, its next frame and when that is due, 0 with no block.
    Subcode block{};
    uint64_t block_at = 0, block_period = 0, subcode_at = 0;
    unsigned block_frame = 0;
    // The subcode the drive took last, for a report's Q, a block, an audio sector's Q or a search for
    // an index, and its frame address. The drive takes it anew after subcode is written, a provider
    // is set or the drive starts.
    Subcode taken_symbols{};
    uint32_t taken_address = 0;
    bool taken = false;
    // The mode, and the one a seek, read or ring seek takes on arriving.
    Mode mode = Mode::Paused, arrival = Mode::Paused;
    uint32_t position = first_track_start, target = first_track_start;
    uint64_t next_tick = 0, step_at = 0, seek_until = 0;
    unsigned speed = 2, toc_entry = 0;
    // The session whose lead-in a TOC read reports, from 0. Past the disc's last, the TOC's end.
    unsigned toc_session = 0;
    bool seeking = false, backward = false;

    uint64_t period() const
    {
        return config.sector_cycles / speed;
    }
    // Whether no disc turns: the tray open, the drive looking for a disc or without one.
    bool idle() const
    {
        return mode == Mode::Open || mode == Mode::Search || mode == Mode::Empty;
    }
    // From one link frame to the next: a sector period while a disc turns, idle_frame_cycles while
    // none does.
    uint64_t frame_period() const
    {
        return idle() ? config.idle_frame_cycles : period();
    }
    // The state a closed tray starts in at power-on: paused at the first frame address at double
    // speed, or without a disc reporting none.
    void start();
    // The state a tray that closes starts in: as at power-on, or without a disc looking for one.
    void close_tray();
    // Stops the drive where it is with its tray open, the opening still to report.
    void open_tray();
    void tick(DrivePort &port, uint64_t now);
    std::array<uint8_t, link_frame_size> report();
    void obey(DrivePort &port, const std::vector<uint8_t> &bytes, uint64_t now);
    void seek(uint32_t frame_address, Mode arrive, uint64_t now);
    // Where a seek or play to a track's index goes, whether a Q there held the track and index or
    // later ones, and the Q's track and index bytes, BCD.
    struct IndexSearch
    {
        uint32_t frame_address = 0;
        bool found = false;
        uint8_t track = 0, index = 0;
    };
    // From frame_address up to bound, the first sector whose Q, of ADR 1, holds track and index or
    // later ones, or an unreachable sector on the way. Without either it is bound, or frame_address
    // when bound does not lie past it.
    IndexSearch index_frame(uint32_t frame_address, uint32_t bound, unsigned track, unsigned index);
    // Where a read of the target arrives: landing_frames before it, short of frame address 0 and of
    // an unreachable one.
    uint32_t landing() const;
    void halt(Mode next);
    // Whether the sector at frame_address is audio: from the first track's start to the lead-out,
    // one whose Q has the data bit clear in its control byte, or without a Q the drive can read
    // one in a track whose control byte has it clear.
    bool audio_at(uint32_t frame_address);
    void deliver(DrivePort &port, uint32_t frame_address);
    // The subcode of the sector at frame_address: the disc's, or zeros, as the provider leaves it.
    const Subcode &symbols_at(uint32_t frame_address);
    // Starts the subcode block of the sector at frame_address, its first frame now.
    void stream(DrivePort &port, uint32_t frame_address, uint64_t now);
    // The block's frames that are due.
    void frames(DrivePort &port, uint64_t now);
    // The span frame_address lies in, the latest given, or null for a present sector.
    const Span *span_at(uint32_t frame_address) const;
    bool unreachable(uint32_t frame_address) const
    {
        const Span *span = span_at(frame_address);
        return span && span->state == Sector::Unreachable;
    }
};

}
