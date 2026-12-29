# The disc drive

The disc drive answers the SH-1's link commands by itself on [the clock](clock.md), so a Saturn
emulator only has to run the board. `CDBLOCK_DRIVE_DISC` selects it, or `cdblock_drive_select_disc`
with a configuration. It needs `CDBLOCK_CLOCK`, and takes no turns or link steps from the caller.

This page describes the drive's behaviour on the link.
[Embedding](embedding.md#serve-the-disc) shows how a host gives it a disc, and `cdblock.h` gives
each call's arguments and rules.

The drive is a model of what the firmware sees. Its sources differ:

- Two of its timing defaults, and the reports it sends after its tray closes empty, are a JVC
  ENR-013A's. They are unconfirmed for other drives.
- The rest of its timing is a guess ([timing](#timing)).
- Its ring seek answers are those of Yabause's drive emulation.
- The other reports follow what the firmware accepts.

## Terms

- Report: what the drive sends the SH-1 in a link frame. Its status is byte 0.
- Sector period: 1/75 s at single speed and half that at double speed.
- Subcode frame: one of the 98 parts of a sector's subcode block.
- Disc authentication: the firmware's check that a disc is a genuine Saturn disc, by special seeks
  and sector checks.
- Ring seek: drive command `02`, the seek that disc authentication makes. The drive's report answers
  it with values the firmware compares.
- Ring: the frame addresses that disc authentication's sector checks read, 299300 to 321349.
  Published observations place a ring visible on the data side of Saturn discs around them. Whether
  the two are the same is unknown.

## The disc

Without other tracks from the caller, the disc has one data track from 00:02:00 (frame address 150)
to the lead-out at 63:04:00 (283800). That lead-out is the latest that Sega's Disc Format Standard
Specifications allow. `cdblock_drive_disc_tracks` gives other tracks and lead-out: up to 99 tracks,
each with its start and control/ADR byte.

`cdblock_drive_disc_sector_state` makes sectors missing, unreadable or unreachable:

- A missing sector reads as nothing.
- An unreadable sector comes with a decoder status the caller gives.
- At an unreachable sector a seek never arrives and a read loses its place. Both report seeking.

## Link frames

- While a disc turns, the drive starts a link frame with its report every sector period. Its strobes
  come a fixed number of cycles apart.
- A stopped drive with a disc keeps the sector period. That is unconfirmed.
- With the tray open, or while the drive looks for a disc or has none, a link frame comes every
  `idle_frame_cycles`.
- Link frames go on in every state, so the SH-1 can always send a command.
- The drive starts paused at frame address 150 at double speed. After it is selected or the board
  resets, its first link frame comes a sector period later, or `idle_frame_cycles` later with the
  tray open or empty.
- SCI0's transfers take their bits at the rate SMR and BRR set, 3200 cycles a byte at the firmware's
  50,000 bit/s.
- A transfer still running when the drive strobes again, or ends the link frame, is logged as
  missed. The drive's byte changed under it, so the SH-1 receives `ff` and its own byte leaves the
  link frame.
- A link frame that the SH-1 did not answer in full carries no command.

## Drive commands

Each command takes effect when its link frame ends.

| Command | What the drive does |
| --- | --- |
| `02` | Makes a ring seek |
| `03` | Reads the TOC |
| `04` | Stops |
| `05` (standby) | Stops as `04` does. What a real drive does is unknown |
| `06` | Plays: reads sectors on from its frame address |
| `08` | Pauses |
| `09` | Seeks and pauses |
| `0a`, `0b` | Scans forward, scans backward |
| `0c` (open tray) | Opens the tray until the caller closes it. What a real drive does is unknown |

- Byte 10 at 1 or 2 sets single or double speed. Whether a real drive takes the byte as its speed is
  unknown.
- A command with a bad sum is logged and not obeyed. So is any command while the tray is open, and
  any but `0c` while the drive has no disc or looks for one.
- An unknown command fails the board.

## Seeks and reads

- Seeks, reads and ring seeks report seeking for a fixed latency first.
- They reach past the lead-out up to frame address 449999 (99:59:74). The ring lies past the default
  lead-out.
- A TOC read, pause, stop, scan or tray opening during a seek leaves the position where the seek
  started. That is unconfirmed.

### The landing

A read lands a few frames before its frame address, 4 by default, and reads on into it. It never
lands below 0 or in an unreachable sector.

- A sector reaches DMA channel 0 as it arrives. The CDB105 firmware arms the channel only after the
  first two sectors of a read, and counts up to the frame address it asked for. The landing gives it
  those sectors.
- With `landing_frames` at 0 the first two sectors pass before the channel is armed. The firmware
  misses the address it asked for, sends the read again and gives the host status 8, RETRY.
- It sends the retries from the same frame address, then from earlier ones. The fourth try starts
  early enough to reach it
  ([ranges in theory](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#ranges-in-theory)).
- The default of 4 frames is the landing of Ymir's drive emulation, a guess for stability and speed.
  Where a real drive lands is unconfirmed.

### A track's index

For a seek or play to a track's index the firmware sends `09` or `06` with these bytes, all binary
([seek, read and pause](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#seek-read-and-pause)):

| Bytes | Content |
| --- | --- |
| 1 to 3 | The track's start |
| 4 | The index |
| 5 to 7 | The next track's start, or the lead-out after the last track |
| 8 | The track |

The firmware does so for an audio track at any index and for a data track at an index above 1. For a
data track at index 0 or 1 it sends the frame address alone.

With an index above 1 the drive searches the Q of the disc's sectors:

- It starts at the frame address in bytes 1 to 3. It goes to the first sector whose Q, of ADR 1,
  holds the track and the index, or later ones: a later index of the track, or a later track.
- CDB105 compares them the same way. It takes its target reached once a report's track and index are
  at or past the ones it asked for
  ([following the position](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#following-the-position)).
- With indexes 2 and 4, a play of index 3 therefore starts at index 4. The next track's pregap
  counts as past any index.
- The drive looks no further than the frame address in bytes 5 to 7. Without a match it goes to that
  address, or to the one in bytes 1 to 3 when bytes 5 to 7 do not lie past it.
- After a search without a match, a play whose range ends in the asked track ends at once. A longer
  one plays on from the next track.
- An unreachable sector on the way ends the search there, and the seek never arrives.
- A sector without subcode holds no index above 1. On a disc without subcode such a command goes to
  the next track's start. A data track rarely holds one either, so the command goes there too.
- An index of 0 or 1, and other bytes 4 to 9, change nothing.

The drive finds the index as it obeys the command, then seeks as to any frame address. A play lands
before the index and plays from it, so the sectors on the way are not played.

The log's entry for such a command ends with where the drive goes, or with the search that failed:

- `index 2 of track 2 at 20200`
- `past index 3 of track 2 at 20400, Q track 02 index 04`
- `no index 5 of track 2, to 20600`
- `the search for index 2 of track 2 failed`, when a subcode provider fails it

Unconfirmed:

- How a real drive finds an index, and how long it takes. Here it takes as long as any seek.
- Whether it takes a later index or track for the one asked for.
- What it reports and plays on the way.
- What it does without a match.

## Reports

### Position reports

- A position report carries the Q that the disc holds at the position, in the ten bytes after its
  status: control/ADR, track, index, the time in the track, a zero and the absolute time.
- The Q is bit 6 of the sector's 96 subcode symbols, with a CRC.
- The drive reports the Q while it plays, scans or holds a position, whatever its ADR.
- The disc's pregaps and indexes therefore come from its subcode. In a pregap the Q names the coming
  track at index 0, with a time that counts down to zero in the pregap's last frame.
- When a CDB105 play reaches index 0 of a track of the other kind, the firmware takes the play up
  again from that track
  ([playing, scanning and pausing](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#playing-scanning-and-pausing)).

For a sector without subcode, or whose Q fails its CRC, the drive builds a Q from the tracks:

- It names the track holding the position, with that track's control byte, index 1 and the time in
  the track. Past the lead-out the track is `aa`.
- Index 0 counts down only before the first track, to zero in the frame before its start. A disc
  without subcode therefore has no pregaps between its tracks.

Unconfirmed:

- What a real drive reports for a Q it cannot read.
- Whether it reports a Q whose ADR is not 1 as it reads it.
- Which Q a paused drive reports. Here it is the Q of the sector it holds, in every link frame.
- What the Q holds past the lead-out.
- Which sector's Q a report carries against the sector at the decoder input. Here the report after a
  sector carries the next sector's.

### TOC reports

The TOC lists each track's start, then point A0 with the first track and disc type 0, A1 with the
last track and A2 with the lead-out, over and over. A0 carries the first track's control byte, and
A1 and A2 the last track's. Those three control bytes are unconfirmed.

### Ring reports

The drive answers a ring seek with status `b6`, report word `44f1` and bytes `09 09 09 09`. A
provider set with `cdblock_drive_disc_ring_provider` can answer each seek instead.

### Status bit 3

Bit 3 of a report's status, whose meaning is unknown, is always clear here. One part of disc
authentication depends on it:

- Disc authentication sets its 30-track flag only for a TOC of exactly 30 tracks, whose lead-in
  reports are at least a quarter with the bit set and a quarter with it clear
  ([request](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/disc-authentication.md#request)).
- Here the flag never sets. A `SEGASYSTEM` disc therefore never opens the any-ID gate that the flag
  adds to its result
  ([classification](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/disc-authentication.md#classification)).

## Sectors

- While the drive reads, it hands the sector at its position to the decoder input every sector
  period, with decoder status 0. It raises the header flag and moves the sector on DMA channel 0,
  then reports in the next link frame.
- A sector that the caller gave nothing for has only the sync pattern and a mode 1 header. In an
  audio track it is silence.
- Audio sectors reach the decoder input as data sectors do.

## Subcode

- Each sector period the drive reads, it sends the sector's
  [subcode block](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/subcode.md#frames)
  to the interface chip: 98 subcode frames, evenly spaced over the period, 7350 a second at single
  speed.
- Each subcode frame sets the symbol word (`0x0a000018`) and raises decoder flag 5. The first one of
  a block raises flag 6 with it. IRQ7 follows the enables the firmware wrote.
- Subcode frames 0 to 95 carry the 96 symbols, each byte whole. Subcode frames 96 and 97, the sync
  frames, leave the last symbol in the word.
- R to W are the low six bits of each symbol, and the Q channel is bit 6. The P channel is not used.
  A sector without subcode sends zeros.
- The stream runs on data reads as on audio, and for missing and unreadable sectors too. It stops
  when the drive leaves the read. A pause, seek, stop or scan ends the block being sent.

Unconfirmed:

- Whether a real drive streams while paused, seeking or scanning.
- Whether the interface chip sets flag 5 while its enable is clear.
- Where a block's first subcode frame falls against the sector's header flag. Here they come at the
  same time.
- What the sync frames carry, and what the symbol word holds above the symbol.

## CD audio

The drive plays an audio sector into the board's audio sink
([CD audio in a host](embedding.md#take-the-cd-audio)).

What counts as audio:

- A sector is audio when its Q has the data bit clear in the control byte. A sector without a Q the
  drive can read follows its track's control byte.
- Only sectors from the first track's start to the lead-out are audio, whatever their Q, so the ring
  stays data.
- A pregap follows its Q. In a long pregap before a data track, the part whose Q holds the audio
  track's control byte is audio.

What the drive plays:

- It plays from the play's frame address on. The sectors that a play lands on before it are muted.
- A drive that is paused, stopped, seeking, scanning or reading the TOC plays nothing.
- The play goes on until the drive obeys the next command. On the default settings the drive plays
  one sector past the end of a play that the CDB105 firmware ends with its pause.
- A read at double speed that runs into audio plays it at twice the rate.

An audio sector reaches the decoder input as well. The CDB105 firmware starts no sector delivery for
an audio play, so DMA channel 0 takes none of it and the samples do not pass through the SH-1.

Unconfirmed:

- Whether an interface chip register gates or mutes the output. None does here.
- Whether an audio sector reaches the decoder input.
- Whether a real drive is silent while it scans.
- Where a real drive starts and ends its audio around a play.

## The tray

The drive starts with its tray closed and a disc in. The caller opens and closes the tray and
changes the disc ([change the disc](embedding.md#change-the-disc)). Drive command `0c` opens the
tray too.

### What the drive reports

| State | Report |
| --- | --- |
| Tray open | Status `80` |
| Closed on a disc | Paused at frame address 150 at double speed, as when the drive is selected |
| Closed on an empty tray | Status `12` in two link frames, then `02` while the drive looks for a disc for `search_cycles`, then `83` |

- An open tray stops the drive where it is. The drive hands over no more sectors or subcode, and
  obeys no command until the caller closes the tray.
- A drive closed on an empty tray obeys only `0c`.
- The link frame due when the tray opens or closes keeps its time. The ones after it follow the new
  state's period.
- Every opening is reported in three link frames at the least, where a real tray stays open far
  longer. A tray closed sooner still reports status `80` in them and obeys no command. The drive
  starts with the link frame after.
- The tray and the disc stay through the board's reset. A drive closed on an empty tray reports `83`
  from its first link frame after the reset, during its search too.

A JVC ENR-013A sends zeros after the status in reports `80`, `83`, `12` and `02`, and reports an open
tray from its first link frame after power-on, as this drive does.

### What the CDB105 firmware does

- It answers status `80` by dropping what it knew of the disc, raising DCHG and giving the host
  status 6, OPEN. After a close on a disc it reads the TOC again
  ([tray and disc states](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#tray-and-disc-states)).
- After a close on an empty tray it sends `03` for the `12`, which the drive does not obey. It holds
  host status 0 while the drive looks, and gives the host status 7, NODISC, for status `83`.
- A play the host asks for while the tray is open makes the firmware send `03`, which the open drive
  does not obey. The firmware keeps the request and carries it out on the disc the tray closes on.
  By then it has connected the drive to no filter, so that play's sectors reach no partition.
- While the drive reports no disc, a request the host makes of the drive makes the firmware send
  `0c`, which opens the tray here. Host commands `10` (a play), `11`, and `04` without its reset bit
  are among them. The host status goes from 7 to 0 and, with the report of the open tray, to 6. Host
  command `02` sends the drive nothing.
- It takes no report from the staging of a drive command of its own until the link frame after the
  one that carries it
  ([report handling](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/cdblock/drive.md#report-handling)).
  An opening reported once or twice can fall to that, which is why the drive reports it three times.
  The firmware then sees a disc changed in one go with one such command on its way. Two of them in
  quick succession are not tested.

### Unconfirmed

- Whether a drive reports its open tray from its first link frame after a reset, and what one closed
  on an empty tray reports after a reset.
- The reports a real drive sends after its tray closes on a disc, their order and how long each
  lasts. Here the first link frame after the close, or after the opening's three, already reports
  paused.
- What a drive obeys with its tray open, without a disc or while it looks for one.
- What `0c` does in a drive whose lid opens by hand.

## Timing

`cdblock_drive_config` holds the drive's timing. Its defaults count the SH-1's 20 MHz clock.

| Field | What it times | Default | Source |
| --- | --- | --- | --- |
| `idle_frame_cycles` | A link frame while no disc turns | 16.626 ms | JVC ENR-013A |
| `search_cycles` | The search for a disc | 3.2 s | JVC ENR-013A |
| `strobe_cycles` | One strobe to the next | 4000 cycles | Guess |
| `seek_cycles` | A seek | 1/15 s | Guess |
| `scan_frames` | A scan's step in a sector period | 15 frames | Guess |
| `landing_frames` | How early a read lands | 4 frames | Guess, as in Ymir |

Strobes need at least 3548 cycles between them. The SH-1 starts its answer 348 cycles after a
strobe, and a byte takes 3200.

A real drive's other timing and answers are not confirmed.

## The log

The log holds each drive command but `00` (Null), and each report, sector and audio sector. The link
logs the strobes that the SH-1 missed. An audio play adds 75 entries a second at single speed, with
a sink or without. `cdblock_log_kinds` leaves out the kinds a host does not read.

## Not modeled

- The drive's final byte asking for a repeat. It is always `00`.
- Statuses `81` and `82`, which this drive never sends.
- The TOC end report, a second session, and the lead-in's own Q.
- The decoder's handling of audio, and its status bits beyond the one the caller gives.
- De-emphasis of CD audio.
- Subcode and CD audio from the fed drive. Its caller raises the subcode flags and sets the symbol
  word.
