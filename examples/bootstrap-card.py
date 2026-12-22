"""A disc extension and a card on one board, loaded in the order the firmware needs: the disc
checked with the card off, then the card loaded and turned on.
https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation/blob/main/docs/sh1-execution/lifecycle.md

  python -m cdblock --firmware DUMP --extension examples/lifecycle-extension.s
      --disc-extension examples/bootstrap-disc-extension.s examples/bootstrap-card.py

Disc authentication accepts the disc, and the firmware decodes the disc's extension and calls its
entry. With a card in the slot the entry installs nothing, so the expansion area stays as the
accepted disc cleared it. E0 subcode 1 then loads the card's code, and the expansion loader calls
the disc extension's callback before the card's entry, since the disc extension's byte +0x45 is
above the card code's +1. The callback counts its calls. 93 turns the card on, AD answers with the
card extension's identity and AB submits a ping that task 9 runs.
"""
from cdblock.host import MPED, RunError

CHECK = 5                   # the partition the check reads into
ACCEPTED = 4
REVISION = 0xB0             # the disc extension's byte +0x44
CALLS = 0x09075846          # the disc extension's count of its callback's calls
EXPANSION = 0x0907B000
DONE = 3


def check(condition, what, answer):
    if not condition:
        raise RunError(f"{what}: answered {' '.join(f'{w:04x}' for w in answer)}")


result = drive.authenticate(CHECK)
check(result.result & 0xFF == ACCEPTED, "E1, the disc accepted", [result.result])
check(result.missed > 0, "link transfers missed over the extension", [result.missed])
info = host.hardware_info()
check(info["revision"] == REVISION and info["mpeg"] == 0, "01, the extension's revision and no card code",
      [info["revision"], info["mpeg"]])
check(board.peek8(CALLS) == 0, "the callback before a card load", [board.peek8(CALLS)])
check(board.peek32(EXPANSION) == 0, "the expansion area after the check", [board.peek32(EXPANSION)])

host.load_card()
check(board.peek8(CALLS) == 1, "the callback, called once by the card's load", [board.peek8(CALLS)])
mpeg = host.hardware_info()["mpeg"]
check(mpeg == extension.code[0], "01, the MPEG version", [mpeg])

host.activate_card()
answer = host.command([0xAD00, 0, 0, 0], name="AD identity")
check(answer[1] == 1 and answer[2:] == [0x444F, 0x5345], "AD, one activation", answer)
host.command([0xAB00, 0x1234, 0x89AB, 0xCDEF], MPED, "AB ping")
answer = host.command([0xAC00, 0, 0, 0], name="AC job report")
check(answer[0] & 0xFF == DONE and answer[1:] == [0x1234, 0x7654, 0x3210], "AC, the ping done", answer)
