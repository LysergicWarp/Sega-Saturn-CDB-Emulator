"""A test's pinned figures, kept in pins/TEST.json: what each case's run gave, and the test's totals.

A case's figures are where its run ended, the instructions it took and what else the test counts of
it. A test's totals are counts over its cases, such as the instructions of its area that the cases
reach. A run compares each figure with the file: a figure that differs fails its case, a total that
differs is a pin mismatch, and so is a pinned case or total the run did not give, unless the test
skipped something.

python -m tests.firmware --write-pins TEST writes the file from the run instead and prints each
figure that changed. A test that skipped something keeps the file's figures the run did not give. A
change to the library that moves a figure brings the rewritten file with it.
"""
import json
import pathlib

HERE = pathlib.Path(__file__).resolve().parent


class Pins:
    def __init__(self, suite, write=False):
        self.suite, self.write = suite, write
        self.path = HERE / "pins" / f"{suite.name}.json"
        pinned = json.loads(self.path.read_text()) if self.path.exists() else {}
        self.pinned_cases, self.pinned_totals = pinned.get("cases", {}), pinned.get("totals", {})
        self.cases, self.totals = {}, {}

    def case(self, case, **figures):
        """A case's figures, kept in its record and compared with the pinned ones."""
        case.info.update(figures)
        self.cases[case.name] = figures
        if self.write:
            return
        pinned = self.pinned_cases.get(case.name)
        if pinned is None:
            case.check(False, "no pinned figures")
            return
        for what in sorted(set(figures) | set(pinned)):
            if figures.get(what) != pinned.get(what):
                case.check(False, f"{what}: {figures.get(what)}, pinned {pinned.get(what)}")

    def total(self, what, actual):
        self.totals[what] = actual
        self.suite.pin(what, actual, actual if self.write else self.pinned_totals.get(what))

    def close(self):
        """Ends the test's run: the pinned cases and totals the run did not give are pin mismatches,
        or the file is written."""
        partial = bool(self.suite.skipped)
        if not self.write:
            if not partial:
                self.suite.pin("pinned cases that did not run", sorted(set(self.pinned_cases) - set(self.cases)), [])
                self.suite.pin("pinned totals the run did not give",
                               sorted(set(self.pinned_totals) - set(self.totals)), [])
            return
        cases = {**self.pinned_cases, **self.cases} if partial else self.cases
        totals = {**self.pinned_totals, **self.totals} if partial else self.totals
        for name in sorted(set(self.pinned_cases) | set(cases)):
            before, now = self.pinned_cases.get(name, {}), cases.get(name, {})
            for what in sorted(set(before) | set(now)):
                if before.get(what) != now.get(what):
                    self.suite.notes.append(f"pin {name} {what}: {before.get(what)} -> {now.get(what)}")
        for what in sorted(set(self.pinned_totals) | set(totals)):
            if self.pinned_totals.get(what) != totals.get(what):
                self.suite.notes.append(f"pin {what}: {self.pinned_totals.get(what)} -> {totals.get(what)}")
        # A case and a total a line, so a change shows as its own lines.
        lines = ["{", ' "cases": {']
        lines += [f"  {json.dumps(name)}: {json.dumps(figures)}{',' if n + 1 < len(cases) else ''}"
                  for n, (name, figures) in enumerate(cases.items())]
        lines += [" },", ' "totals": {']
        lines += [f"  {json.dumps(what)}: {json.dumps(value)}{',' if n + 1 < len(totals) else ''}"
                  for n, (what, value) in enumerate(totals.items())]
        lines += [" }", "}"]
        self.path.parent.mkdir(exist_ok=True)
        self.path.write_text("\n".join(lines) + "\n", newline="\n")
