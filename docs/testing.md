# Building and testing

Every build of the library, its tests and its speed bench. [CONTRIBUTING.md](../CONTRIBUTING.md)
says which of them a pull request needs. The commands run from the repository's top folder.

## Make targets

```
make                 # build/libcdblock.a and the shared library
make test            # the tests under AddressSanitizer, UBSan and libstdc++ assertions
make sanitized       # the shared library under the same sanitizers, in build/sanitized/
make firmware-test   # the shared library, then the firmware tests on the dumps in dumps/
make speed           # the shared library, then its time for an instruction on fixed runs
make format          # the C and C++ sources through clang-format 23, in place
```

Warnings are errors, with `-Wall -Wextra -Wpedantic`, the conversion and shadowing warnings and
more.

`make firmware-test` and `make speed` run `python3`. Give `PYTHON=python` where the interpreter has
that name, as on Windows.

## Library tests

`make test` runs the hand-encoded SH-1 programs in `tests/emulator/`. They need no ROM and no
Python. MinGW has no sanitizers, so run `make test SANITIZE=0` there.

## The Docker image

The `Dockerfile` builds what the harness needs without a local toolchain, on x86-64. On macOS build
with `make`.

```
docker build -t cdblock-build .
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build                            # Windows, PowerShell
```

It writes:

- `libcdblock.so`, built with GCC 14, and `cdblock.dll`, built with llvm-mingw, into `build/`. Both
  link the C++ runtime statically.
- GNU binutils 2.47's `as`, `ld` and `objcopy` for `sh-elf`, which assemble card code, into
  `build/binutils/linux/` and `build/binutils/windows/`.

The Linux files need glibc 2.38 or later, and the Windows ones the Universal C Runtime of Windows 10
and later. `build-cdblock linux` or `build-cdblock windows` after the image's name builds one
platform.

The Windows build also compiles and links the tests in `tests/emulator/` against llvm-mingw's
libc++, so code that builds with GCC's libstdc++ alone fails there. The build does not run them.

### Tests in the image

The tests run in the image under the sanitizers:

```
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build make test   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build make test                            # Windows, PowerShell
```

Their objects go to `build/sanitized/` in the mounted folder. A sanitized build outside the image
would take them for its own, so run `make clean` before that build.

### clang-format

```
docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build make format   # Linux
docker run --rm -v "${PWD}:/src" cdblock-build make format                            # Windows, PowerShell
```

### clang-tidy

The checks are in `.clang-tidy`. The command is the same on Linux and in PowerShell:

```
docker run --rm -v "${PWD}:/src" cdblock-build sh -c 'clang-tidy --quiet src/*.cpp src/*/*.cpp tests/emulator/*.cpp -- -std=c++20 -Iinclude -DCDBLOCK_BUILD -stdlib=libstdc++ --gcc-install-dir=/usr/local/lib/gcc/x86_64-linux-gnu/14.4.0'
```

## MSVC

MSVC builds the library and the tests without Make, into `build/msvc/`. Run this from Visual
Studio's Developer PowerShell opened for x64 (`-Arch amd64`):

```
$flags = '/nologo', '/std:c++20', '/permissive-', '/utf-8', '/EHsc', '/W4', '/wd4310', '/WX', '/O2', '/MP', '/D_CRT_SECURE_NO_WARNINGS', '/Iinclude'
New-Item -ItemType Directory -Force build\msvc\lib, build\msvc\tests | Out-Null
cl $flags /DCDBLOCK_BUILD /LD /Fobuild\msvc\lib\ /Febuild\msvc\cdblock.dll (Get-ChildItem src -Recurse -Filter *.cpp).FullName
cl $flags /Fobuild\msvc\tests\ /Febuild\msvc\tests.exe (Get-ChildItem tests\emulator -Filter *.cpp).FullName (Get-ChildItem build\msvc\lib -Filter *.obj).FullName
```

Warnings are errors at `/W4`, without C4310, which a cast that takes a constant's low byte raises.
The DLL links Microsoft's C and C++ runtime statically.

## Firmware tests

`make firmware-test` builds the shared library and runs `tests/firmware/` on the dumps in `dumps/`
([dumps](../dumps/README.md)).

- The run first names each dump that is missing or not the known one. Each test then runs what the
  dumps there allow.
- The cases with an extension need the [binutils](python-harness.md#extension-code) that
  `--extension` uses.
- Results go to `build/firmware-tests/`.
- `DUMPS=DIR` takes the dumps from another folder, and `TESTS="decoder encoding"` runs some of the
  tests.
- Without Make, `python -m tests.firmware` runs them on the library that `build/` holds, however it
  was built. It takes `--dumps DIR`, `--out DIR` and the tests' names.

### Pinned figures

`decoder`, `package`, `image` and the area tests keep the figures they pin in
`tests/firmware/pins/`, a file for each result. A change to the library that moves a figure brings
the file rewritten, here for `package`:

```
python -m tests.firmware --write-pins package
```

The command prints each figure that changed. A test that skipped something keeps the file's figures
that its run did not give.

### Harness and disc tests

| Test | What it runs |
| --- | --- |
| `decoder` | The firmware's payload decoder on 147 cases from its equations, on each revision |
| `encoding` | `payload.py` on the same cases, round trips, and each known card's code encoded back to the payload in its ROM, its length word and payload byte for byte |
| `scripts` | The [payload and ring scripts](python-harness.md#payload-and-ring-scripts) through their command lines |
| `package` | `python -m cdblock` on each revision with no card and with each card |
| `authentication` | Disc authentication on the disc drive at the edges of the drive timings the firmware accepts, and on discs that fail it |
| `image` | [Disc images](python-harness.md#disc-images) that the test builds |

`scripts` covers:

- `ring.py` on its example files but `sectors.txt`, which needs a disc image, and `make.py`'s
  sectors.
- `payload.py`'s card ROM and back, its `show` on a card ROM it builds and on each known card, and
  its `scan` on disc images the test builds.

`package` covers:

- Sectors put and got, and a state saved during a read and loaded into a new board.
- The lifecycle and module extensions as source, ELF, plain code and card ROM, and the command line.
- The R-W subcode of an audio play through `20` (Get Subcode), and an audio play's sectors at the
  audio sink.
- The tray opened, closed on another disc and closed on none, a disc changed in one go, a board
  booted without a disc or with its tray open, and the host's requests in those states.
- Reads that run into the pregap of a track of the other kind, and plays and a seek to an index of an
  audio track.
- A [disc extension](python-harness.md#disc-extensions): the bootstrap example as source, ELF and
  plain code through `--disc-extension` on each revision, and its two scenarios.
- An instruction outside the code that a disc extension's disc declares, a link transfer missed
  before the extension, and a disc with an extension put in through the tray.

`image` covers:

- The images' tracks, sectors and Q against the sheet, and each sheet refused.
- On CDB105, the TOC and disc authentication, sectors read through `10`, and an ISO 9660 volume's
  root and files through `70` to `74`.
- On CDB105, audio plays, a read into a pregap, sectors written over an image, a tray closed on
  another image, a saved state's size, and an image whose header names a disc extension.
- `--disc` on the command line, there also with an image that carries the bootstrap example as its
  extension.

### Area tests

Twenty-five more run one area of the firmware's code each, with the events given by the test one at
a time.

- A run is allowed its area's code, and the memory and the device registers that code writes.
- Each case's end and instruction count are pinned, with the area's instructions the cases reach.
- Two are special cases. `startup` is held to its code alone. `idle` has no area and pins the state
  at the idle loop.
- A case's record says whether it runs from reset or enters a routine at its address.
- They run on CDB104 and CDB105, which share a layout. CDB106 and YGR022 are left out, as part of
  their code is at other addresses.

Startup and the kernel:

| Test | What it runs |
| --- | --- |
| `startup` | Reset to the first task, to the serial monitor with TEST grounded, read faults at each of the self-tests' loads, each mask of the startup card test, the ROM sum and the task record setup |
| `idle` | Reset to the idle loop, the state that `messages` and the tests on host commands, data, discs and the drive start from: the CPU's registers and the SHA-1 of the on-chip RAM and of the buffer RAM there |
| `locks` | The lock services, `TRAPA 0x2a` and `TRAPA 0x27`: a lock taken, released, asked for while held and released to a waiting task, and a TRAPA through a vector table VBR points at |
| `scheduler` | The selection from each ready chain, the requeue of the running task, the dispatch of a task in each state, and two tasks passing a lock between them |
| `messages` | The message services no ROM code calls: send and reply, post and raise, the lock attempt and `TRAPA 0x2c`, called by task code the test puts in the buffer RAM and compared with a model of the services at each call |
| `loaders` | The disc extension's preparation, collection and installation, and the expansion extension's load from the card's ROM. The payload decoder's outcome is declared, except where it runs on a payload of zero bytes and turns it away |
| `header` | The disc header's parser: a header recognized or turned away, the saved ID, the retries, and the disc extension's preparation from the fields the parse keeps |
| `tasks` | The first seven tasks' setups after reset, a task's wait for a message and its resume with one, and the initializers the setups call |
| `task5` | Task 5's setup with its accesses to the device registers, and the two routines of its queue |
| `task6` | Task 6's setup with the first buffers of the buffer RAM, task 14's registers and the idle loop |
| `task8` | Task 8's setup, its wait and the dispatch of a message through each entry of its table |

Host commands, data, discs and the drive:

| Test | What it runs |
| --- | --- |
| `commands` | A host command through IRQ6's handler: `ff`, `05`, `00` with each form of the status, IRQ6 against the mask, and the handler's message post |
| `transfer` | The TOC through `02` and the Q record through `20` over DMA channel 1 with `06` ending the transfer, and sectors put with `64` and got with `61` at each sector length, with `62` deleting sectors under a transfer, and the log of a put into a watched buffer |
| `group_e` | `E0`, `E1` and `E2` from the idle state and with the drive's status, the TOC and the card's flags set, task 7's part of the disc check up to its sectors, its timeout, tasks 7 and 9's dispatches, and the timer services on ITU4 |
| `sector` | A sector's delivery through the filters, the decoder queue, the slots of a partition, their release, the free pool and the connections, and task 6's ring seek reports and message dispatch, each routine entered on its own |
| `sectordata` | The sector lengths `60` sets, `61` to `64` through task 12, the checks each makes on a request, and the handlers groups 6 and 7 lead to |
| `buffer` | Groups 4 and 5 with `65` to `67`: the filters, the connections and the partitions set, read and searched, sectors copied and moved, also with another command on the way, compared after each step with a model of the buffer |
| `playback` | `01` to `04`, `10` to `12` and `20` with the drive started from its reports: each drive command, the drive states it goes through, and the gate that holds data commands back while a transfer is open |
| `read` | A data track read through sector pulses, DMA channel 0 and the decoder's status, with `30` to `32`: the delivery gate, the approach, retries, the forms of mode 2, a full buffer and sectors that arrive while task 1 corrects one |
| `filesystem` | `70` to `75` on ISO 9660 discs the test builds: the root through the volume descriptor, directories past the table's 254 files, XA fields, a second session, files read whole, from an offset and interleaved, and reads ended part way. The table is compared with a model |
| `correction` | Task 1's correction of mode 1 and mode 2 form 1 sectors with their EDC and parity and errors the test puts in, each corrected slot, pass and result word compared with a model |
| `subcode` | The R-W subcode of an audio play: the interrupt that collects its packs, with symbol errors, lost and late frames and block starts out of place, task 2's decoding and `20` sending the packs, compared with a model after each frame |
| `disc` | The disc check from `E0` to its result: the header scan, the four seeks with the drive's answers at the limits the check accepts, and the ring's sectors against the logo in the ROM. The positions and the logo comparison are compared with `ring.py` |
| `extension` | A disc extension the test assembles, read from the disc, decoded and entered, or turned away, its vector table and its task hook at work, kept through `04` and a failed request and cleared by the next accepted disc |
| `drive` | Task 6 and the drive link: frames and single strobes with their errors, startup up to the first pause, the messages, the drive's reports in each drive state but the error state, the TOC, the play range and the status words |

Two of them have an exception:

- `buffer`: `52` during a move stops before the firmware reads past the buffer, where no device
  answers and the library ends the run ([checks](embedding.md#checks)).
- `subcode`: the model leaves out packs with a symbol of more than six bits. One case there takes the
  firmware's result and requires a failure.

## Speed

`make speed` builds the shared library and prints the time it takes for an instruction on fixed
runs, with each run's instructions and cycles. The clock is on in all of them. `PYTHON` and `DUMPS`
work as for the firmware tests.

```
make speed                                      # this tree's library
make speed BASE=../main/build/libcdblock.so     # beside another build of it
```

`python -m tests.speed` runs it on the library `build/` holds, with `--dumps DIR`, `--base LIB`,
`--repeats N` and the runs' names.

| Run | What it times |
| --- | --- |
| `ram-plain`, `buffer-plain` | A loop of register instructions with no firmware, in the on-chip RAM and in the buffer DRAM |
| `ram-data`, `buffer-data` | The loop with two loads and two stores a pass |
| `ram-checked`, `buffer-checked` | The loop with loads and stores, with 241 code ranges and 17 write areas declared |
| `idle` | The firmware's idle loop. Needs the CDB105 dump |
| `read` | A double speed read with the host taking the sectors. Needs the CDB105 dump |
| `job` | The decompress example's job. Needs the CDB105 dump and the binutils `--extension` uses |

A run whose dump is missing is skipped.

How the figures are taken:

- Only the time inside the library's calls that run the board counts, not the Python between them.
  The cost of a call from Python counts with it. `read` makes one about every 13 instructions, so a
  slowdown in the library shows smaller there than in the other runs.
- A figure is the least of a run's 16 repeats, each on a new board in a new process, as what disturbs
  a repeat only adds time.
- A repeat that executes other instructions or passes other cycles than the one before it fails the
  run.

Comparing two builds:

- With `BASE` each repeat times both libraries, one after the other. A run more than 5% slower than
  the base's is named after the table, and does not fail.
- A base without one of the functions the Python binding declares is not compared.
- Figures from two machines do not compare. On Windows two copies of one DLL can sit 20% apart in
  every process, so compare builds in the Docker image there.

On a pull request the `speed` job in `.github/workflows/verification.yml` compares the change merged
into its base with the base alone, both built and timed on the same runner. It has no dump, so only
the loops run.

- The table is on the run's page, and each run more than 5% slower is a warning on the pull
  request's checks. A base it cannot compare with is a notice there.
- A slowdown does not fail the job, and no other job or merge waits for it.
