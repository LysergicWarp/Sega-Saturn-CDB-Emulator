"""Takes a disc extension through a disc bootstrap with no card in the slot, as the firmware
documentation describes one:
https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/mechanisms.md#disc-bootstrap

  python -m cdblock --firmware DUMP --disc-extension examples/bootstrap-disc-extension.s examples/bootstrap.py

Disc authentication accepts the disc, and the firmware decodes the disc's extension and calls its
entry, which installs the lifecycle extension in the expansion area and sets the card bit of the
hardware flag. The SH-1 misses link transfers meanwhile, which the check counts. 01 then reports a
card and the extension's CD block revision. 93 turns the extension on, AD answers with its identity
and AB submits a ping that task 9 runs. A CD-block reset clears the disc extension and the card bit,
and a second check of the disc installs the extension again.
"""
from cdblock.host import MPED, RunError

CHECK = 5                   # the partition the check reads into
ACCEPTED = 4
CARD_PRESENT = 0x02         # bit 1 of the hardware flag
REVISION = 0xB0             # the disc extension's byte +0x44
REJECT = 0xFF
DONE = 3


def check(condition, what, answer):
    if not condition:
        raise RunError(f"{what}: answered {' '.join(f'{w:04x}' for w in answer)}")


def installed():
    """A check of the disc, which installs the extension, then 93, its identity and a ping."""
    result = drive.authenticate(CHECK)
    check(result.result & 0xFF == ACCEPTED, "E1, the disc accepted", [result.result])
    check(result.missed > 0, "link transfers missed over the extension", [result.missed])
    info = host.hardware_info()
    check(info["flag"] & CARD_PRESENT and info["revision"] == REVISION and info["mpeg"] == 0,
          "01, a card and the extension's revision", [info["flag"], info["revision"], info["mpeg"]])
    host.activate_card()
    answer = host.command([0xAD00, 0, 0, 0], name="AD identity")
    check(answer[1] == 1 and answer[2:] == [0x444F, 0x5345], "AD, one activation", answer)
    host.command([0xAB00, 0x1234, 0x89AB, 0xCDEF], MPED, "AB ping")
    answer = host.command([0xAC00, 0, 0, 0], name="AC job report")
    check(answer[0] & 0xFF == DONE and answer[1:] == [0x1234, 0x7654, 0x3210], "AC, the ping done", answer)


installed()

# A CD-block reset: startup finds no card, and the disc extension is gone.
disc = drive.disc
host.boot()
info = host.hardware_info()
check(not info["flag"] & CARD_PRESENT and info["revision"] == 0, "01 after the reset, no card and no revision",
      [info["flag"], info["revision"]])
answer = host.command([0xAD00, 0, 0, 0], name="AD identity")
check(answer[0] >> 8 == REJECT, "AD rejected with no card", answer)

drive.insert(disc)
installed()
