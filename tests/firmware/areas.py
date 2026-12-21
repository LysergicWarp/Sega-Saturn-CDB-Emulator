"""The firmware's code by area, for the tests that allow a run its area's code and pin what of it
the cases reach.

areas/cdb105.txt names the area of each range of CDB105's code. An area is what one test covers:
startup, a task's setup, a group of host commands. The scheduler, the lock services, the loaders,
the header parser and the payload decoder are areas too, which the tests of other areas allow
beside their own.

CDB104 has CDB105's layout: it differs in one branch target, the version number and the checksum
word. The ranges, and every address the area tests name, are both revisions'.
"""
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
# The revisions the area tests run on.
REVISIONS = ("cdb104", "cdb105")

_areas = {}


def _load(revision):
    areas = {}
    for line in (HERE / "areas" / f"{revision}.txt").read_text().splitlines():
        fields = line.split("#")[0].split()
        if fields:
            areas.setdefault(fields[0], []).append((int(fields[1], 16), int(fields[2], 16)))
    return areas


def ranges(*areas, revision="cdb105"):
    """The code ranges of the areas named, each a start and an end (exclusive)."""
    if revision not in _areas:
        _areas[revision] = _load(revision)
    return [r for area in areas for r in _areas[revision][area]]


def pcs(code):
    """The address of each instruction in the ranges."""
    return {pc for start, end in code for pc in range(start, end, 2)}


def inside(address, code):
    return any(start <= address < end for start, end in code)
