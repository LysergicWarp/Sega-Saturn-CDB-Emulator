# Agents

For AI coding agents working on this repository. [CONTRIBUTING.md](CONTRIBUTING.md) applies in
full. Read it before changing anything, and the [docs](README.md#documentation) pages on what the
change touches.

## Commands

```
make test                 # tests/emulator under the sanitizers, no ROM
make firmware-test        # tests/firmware on the dumps in dumps/, CDB105 required (PYTHON=python on Windows)
make format               # clang-format 23, in place
```

Without a local toolchain, in the `Dockerfile`'s image:

```
docker build -t cdblock-build .
docker run --rm -v "${PWD}:/src" cdblock-build make test
docker run --rm -v "${PWD}:/src" cdblock-build make firmware-test
```

clang-tidy: the command in [Building and testing](docs/testing.md#clang-tidy).

## Stop and tell your user

Do not open a pull request, and do not write the text of one, while any of these holds. Tell your
user which, and what is missing.

- `make test` or `make firmware-test` did not run to its end in this session, or a test failed.
- `dumps/` holds no CDB105 dump (`cdb105.bin`), so firmware tests skipped. CDB105 is required,
  whatever other revisions are there. The dumps are your user's to supply. Never add one to the
  repository.
- `make format` changes a file, or clang-tidy reports something.
- The issue is labelled `needs console`, `needs card` or `needs analyser` and your user has no
  hardware measurements for the points under its Unknown section. The manuals, a CD standard and
  another emulator's code do not answer them. Figures read from a test disc need the disc's source
  code with them, and figures read with an instrument need the matching traces, such as a logic
  analyser's capture files. Do not implement the change on a guess.
- An acceptance item of the issue is not met, or no test covers it.
- The change has no issue.

## Changing code

- One issue a pull request. The issue's proposed change is the scope.
- The rules for the code are in [CONTRIBUTING.md](CONTRIBUTING.md#rules-for-the-code). The first
  three decide most rejections: no firmware addresses in `src/` and `include/`, the hardware as it
  is, no ROM contents.
- A hardware fact comes from the manuals the [hardware model](docs/hardware-model.md#cpu) names, with
  the section and the printed page. Look it up. Do not write one from memory.
- Behaviour the manuals leave open is marked unconfirmed in the code and in the docs.
- Do not change an existing test to make a run pass. A test that fails after your change shows
  what the change broke. A pinned figure your change moves is rewritten with `--write-pins`, and
  the pull request names each one and why it moved.

## Reporting

- State a result only for a command you ran, with its output. What did not run is reported as not
  run, with the reason.
- Name the dump revisions the firmware tests ran on. Do not claim a revision whose dump was not
  there.
- The pull request lists each acceptance item with the test that covers it, the firmware tests'
  summary, and what the change leaves unconfirmed. The other checks run on the pull request, and
  their output stays out of it.
