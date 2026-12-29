# Contributing

The emulator is close to feature complete, and what is left is optional. Fixes for something that
blocks use of the library come first. Optional work is held to the same bar and gets one or two
rounds of review.

A pull request is checked against this page before any review. One that misses a point of
[the bar](#the-bar) is closed with that point named, and its code is not reviewed. Code that is not
fully tested, adds little to the library and takes a disproportionate time to review is not
reviewed either.

## The bar

1. The pull request's checks pass, and the firmware tests ran on the change with their summary in
   the pull request ([tests](#tests)).
2. A pull request for an issue labelled `needs console`, `needs card` or `needs analyser` brings the
   measurements and how they were taken ([hardware](#hardware)).
3. It meets the issue's acceptance list, item by item ([issues](#issues)).
4. It follows the [rules for the code](#rules-for-the-code).

A pull request written with an AI tool is held to the same bar. Its author ran the tests, read the
change and answers the review. [AGENTS.md](AGENTS.md) tells such a tool when to stop.

## Issues

- A pull request closes one issue. A change no issue covers gets its issue first, laid out as the
  open ones are: what the library does, what the hardware and the firmware do with their sources,
  what is unknown, the proposed change and its acceptance list.
- The issue's proposed change is the scope. What it lists as out of scope stays out.
- The pull request lists each acceptance item with the test that covers it. An item it does not
  meet is named as not met.

## Tests

A pull request's checks run on GitHub on each push and pass before review. All but the MSVC build
run in the `Dockerfile`'s image. A first pull request's checks run once a maintainer approves them.

- `make test`, under the sanitizers.
- `make format` changes nothing (clang-format 23).
- clang-tidy reports nothing, with the command in
  [Building and testing](docs/testing.md#clang-tidy).
- The image's build of `libcdblock.so` and `cdblock.dll`, and of the tests against libc++.
- The build of the library and the tests with MSVC, from a Developer PowerShell with the commands
  in [Building and testing](docs/testing.md#msvc).
- `speed` times the library against the base's ([speed](docs/testing.md#speed)) and warns of a run
  more than 5% slower. The pull request says why it is.

`make firmware-test` needs the dumps, so it runs on your machine, with the CDB105 dump in `dumps/`
([dumps/README.md](dumps/README.md)). The dumps are not in the repository and never go into it.
CDB105 is required: disc authentication runs on it alone, and so do most of the package's cases.
Each other revision adds its own decoder and package cases, and CDB104 its area tests. The pull
request carries the run's summary and names the revisions that ran, and a test that skipped is not
a test that passed. A change to the MPEG card's side needs a card ROM as well.

Once the builds and those checks pass, the pull request's `firmware-tests` check waits for a
maintainer, who runs the firmware tests on it merged with `main`, with every dump. A merge needs
that check, and a push after it needs another run. It does not replace your own run and its
summary.

The `Dockerfile`'s image has the compiler, the sanitizers, clang-format, clang-tidy, Python and the
`sh-elf` binutils, so the dumps are all a run needs beyond it:

```
docker build -t cdblock-build .
docker run --rm -v "${PWD}:/src" cdblock-build make test
docker run --rm -v "${PWD}:/src" cdblock-build make firmware-test
```

- New behaviour gets a test in `tests/emulator/`, a hand-encoded SH-1 program that needs no ROM.
  It covers each case the acceptance list names, not one of them.
- A test that fails after the change is fixed in the change. An existing test changes only where
  the test itself is wrong, and the pull request says why. A pinned figure the change moves is
  rewritten with `--write-pins`, and the pull request names each one and why it moved.

## Hardware

An issue with a `needs` label waits on measurements from hardware. Its Unknown section lists the
missing points, and each label says what at least one of them takes:

- `needs console`: a program on a console with no MPEG card.
- `needs card`: an MPEG card in the slot.
- `needs analyser`: a logic analyser at the pins, where no program can read the answer.

A pull request for such an issue is not accepted until those points are answered, on the issue or
in the pull request. A capture also answers a point that a program could.

- A measurement names the console and its board, the CD block's firmware revision, the drive, the
  MPEG card if one was in, and the method: the test disc that ran on the console, or the capture
  and the instrument that took it. The figures come with it.
- Figures read from a test disc come with the disc's source code, enough to build the disc and
  run it again.
- Figures read with an instrument come with the traces they were read from, such as a logic
  analyser's capture files.
- The manuals, a CD standard, another emulator's code and a guess do not answer a point under
  Unknown.

Elsewhere a hardware fact cites its source as the [hardware model](docs/hardware-model.md) does: the
manual, its section and the printed page. Firmware behaviour cites the
[firmware documentation](https://github.com/LysergicWarp/Sega-Saturn-CDblock-Reverse-Engineering-Documentation).
Behaviour the manuals leave open, or taken from another emulator, can land where the issue carries
none of the three labels. The code and the docs then mark it unconfirmed.

## Rules for the code

- The library knows no firmware. `src/` and `include/` hold no firmware address and nothing that
  depends on a revision. Their constants are the hardware's: SH7034 registers and vectors, the
  memory map, the interface chip's and the card's registers. What a revision needs goes in its
  profile in `cdblock/`.
- The library models a thing as the hardware has it, not as a host emulator would like to use it.
- No ROM contents go in: no dump, no firmware code and no disassembly, in the sources, the tests or
  the pull request. A firmware test may name what the firmware documentation names: addresses of
  code and data, code ranges, and the figures a run gives, such as its instruction count.
- The pages in [`docs/`](README.md#documentation) change with the code: what the library models,
  what it does not, and every line that marks something unconfirmed.
- A change to the C API changes `cdblock.h`, the Python binding and the docs together.
- No versioning: no size fields in structs, no state format version, no reserved fields, no
  compatibility code and no changelog.
- Warnings are errors, and the code has no undefined behaviour.
- The library has no outside dependencies. The Python side needs its standard library only.
- A comment states what the hardware or the code does. It names no issue or pull request.
- Code or a design taken from another project needs a licence that fits BSD-3-Clause and its entry
  in [CREDITS.md](CREDITS.md). A contribution is under the repository's [licence](LICENSE).
