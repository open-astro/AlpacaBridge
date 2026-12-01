#!/usr/bin/env python3
"""Compare a Mull mutation report with a driver's accepted survivors (#2959).

The weekly mutation job (.github/workflows/mutation-weekly.yml) runs Mull on
one driver and passes its Mutation Testing Elements JSON report here, with
the driver's baseline in scripts/mutation_baselines/<vendor>.json. The
baseline lists every surviving mutant a person has triaged and accepted:
an equivalent mutant (no test can tell it apart), a Mull misreport (the same
edit applied by hand fails an existing case) or a known gap that was skipped
on purpose. Each entry has a classification and a one-line reason.

A survivor is keyed by its file (relative to the repository), its Mull
mutator and the text of its source line with the indentation stripped, not
by line number, so a line that only moved keeps its key. Several mutants
with one key are counted, so a second survivor on an accepted line is new.

The script prints the score, then:
  * NEW survivors (not in the baseline): exit 1. Write a test that kills
    the mutant, or triage it and add it to the baseline.
  * Baseline entries that no longer survive (killed, or the line changed or
    went away): listed with a hint to prune them; they do not fail the run.
A report with no mutants exits 2: the build did not run the Mull plugin, and
a run that mutated nothing must not read as green.

Usage:
    mutation_survivors.py --report REPORT.json --baseline BASELINE.json
    mutation_survivors.py --report REPORT.json --new-baseline > BASELINE.json
    mutation_survivors.py --self-test

--new-baseline prints every survivor of the report as a baseline entry
with an empty classification and reason, for a new driver's first triage.

Changed lines on all drivers (the workflow's second job):
    git diff --name-only BASE HEAD | mutation_survivors.py --changed-vendors
    mutation_survivors.py --changed-lines --report R.json --build-log BUILD.log [--baseline B.json]

--changed-vendors reads changed paths on stdin and prints the matrix rows
(JSON) for each driver with a changed .cpp or .h under AlpacaCore/src/vendors/,
from VENDORS below: the one table of each driver's CMake options and the
Catch2 test spec its mutants run against. A changed driver missing from
VENDORS exits 2, so a new driver cannot drop out of the run unnoticed.

--changed-lines checks a Mull run that was built with gitDiffRef, so Mull
mutated only the lines changed since BASE. There is no baseline for this
mode: every survivor is on a line changed this week and exits 1, unless the
driver's baseline (optional, the same file and keys as above) accepts it.
The build log must show that the plugin ran in incremental mode and could
read the diff, or the run exits 2: without that line a full run, or an
empty run, would read as a result. A report with no mutants and a good build
log means no changed line held a mutable expression: exit 0.
"""
import argparse
import collections
import io
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# NoCoverage: no test reaches the mutant, so it survives too.
SURVIVED = ("Survived", "NoCoverage")
CLASSIFICATIONS = ("equivalent", "misreport", "skipped-gap")
# Printed by the Mull 0.39.1 IR frontend for each translation unit it compiles with gitDiffRef set.
INCREMENTAL = "Incremental testing using Git Diff is enabled"
# Its messages when it cannot use the diff: the ref did not resolve, the root is not a repository.
DIFF_ERRORS = ("GitDiffFilter: cannot", "GitDiffReader: cannot", "the incremental testing will be disabled")
VENDORS_DIR = "AlpacaCore/src/vendors/"
# Each driver: `options`, the ALPACACORE_ENABLE_ suffixes its build needs; `tests`, the Catch2
# test spec each mutant runs against. "~[stress]" keeps the catalog and other drivers' cases,
# which kill mutants too (the WeeWX trial lost 31 kills with "[weewx]" alone), and drops the
# long timing cases. A driver whose whole binary is slow gets its own tag instead.
# shortcut: tags were picked from the per-driver case counts, not timed on the runner;
# move a driver to its tag when its job nears the timeout.
VENDORS = {
    "altair": {"options": "TOUPTEK ALTAIR", "tests": "~[stress]"},
    "astroasis": {"options": "ASTROASIS", "tests": "~[stress]"},
    "bisque": {"options": "BISQUE", "tests": "~[stress]"},
    "celestron": {"options": "CELESTRON", "tests": "[celestron]~[stress]"},
    "gemini": {"options": "GEMINI", "tests": "[gemini]~[stress]"},
    "gphoto": {"options": "GPHOTO", "tests": "~[stress]"},
    "ioptron": {"options": "IOPTRON", "tests": "[ioptron]~[stress]"},
    "onstep": {"options": "ONSTEP", "tests": "[onstep]~[stress]"},
    "playerone": {"options": "PLAYERONE", "tests": "~[stress]"},
    "qhy": {"options": "QHY", "tests": "[qhy]~[stress]"},
    "remotealpaca": {"options": "REMOTEALPACA", "tests": "[remotealpaca]~[stress]"},
    "skywatcher": {"options": "SKYWATCHER", "tests": "[skywatcher]~[stress]"},
    "svbony": {"options": "SVBONY", "tests": "~[stress]"},
    "synscan": {"options": "SYNSCAN", "tests": "[synscan]~[stress]"},
    "touptek": {"options": "TOUPTEK", "tests": "[touptek]~[stress]"},
    "wandererastro": {"options": "WANDERERASTRO", "tests": "~[stress]"},
    "weewx": {"options": "WEEWX", "tests": "~[stress]"},
    "zwo": {"options": "ZWO", "tests": "[zwo]~[stress]"},
}


def relative(path, root):
    path = os.path.normpath(path)
    if os.path.isabs(path) and os.path.commonpath([path, root]) == root:
        return os.path.relpath(path, root).replace(os.sep, "/")
    return path.replace(os.sep, "/")


def mutants(doc, root):
    """[(file, line_number, mutator, line_text, status)] for every mutant in an Elements report."""
    if "files" not in doc:
        raise ValueError("not a Mutation Testing Elements report (no 'files')")
    out = []
    for path, entry in doc["files"].items():
        lines = entry.get("source", "").split("\n")
        for m in entry.get("mutants", []):
            number = m["location"]["start"]["line"]
            text = lines[number - 1].strip() if 0 < number <= len(lines) else ""
            # Mull's "id" is "<mutator>:<path>:<range>"; "mutatorName" is the mutator alone.
            out.append((relative(path, root), number, m["mutatorName"], text, m["status"]))
    return out


def key(file, mutator, text):
    return (file, mutator, text)


def compare(found, baseline):
    """(new, gone): survivors not in the baseline, and baseline entries that no longer survive."""
    accepted = collections.Counter(key(e["file"], e["mutator"], e["line"]) for e in baseline)
    seen = collections.Counter()
    new = []
    for file, number, mutator, text, status in sorted(found):
        if status not in SURVIVED:
            continue
        k = key(file, mutator, text)
        seen[k] += 1
        if seen[k] > accepted[k]:
            new.append((file, number, mutator, text))
    left = accepted - seen
    gone = []
    for e in baseline:
        k = key(e["file"], e["mutator"], e["line"])
        if left[k]:
            left[k] -= 1
            gone.append(e)
    return new, gone


def new_baseline(found):
    return [{"file": f, "at": n, "mutator": m, "line": t, "classification": "", "reason": ""}
            for f, n, m, t, s in sorted(found) if s in SURVIVED]


def run(doc, baseline, baseline_label, root=ROOT, out=sys.stdout):
    found = mutants(doc, root)
    if not found:
        out.write("ERROR: the report has no mutants; the build did not run the Mull plugin\n")
        return 2
    for e in baseline:
        if e.get("classification") not in CLASSIFICATIONS or not e.get("reason"):
            out.write("ERROR: baseline entry %s:%s %s needs a classification (%s) and a reason\n"
                      % (e.get("file"), e.get("at"), e.get("mutator"), ", ".join(CLASSIFICATIONS)))
            return 2
    survived = sum(1 for m in found if m[4] in SURVIVED)
    killed = len(found) - survived
    out.write("Mutation score: %d killed of %d (%.1f%%), %d survived, %d accepted in %s\n"
              % (killed, len(found), 100.0 * killed / len(found), survived, len(baseline), baseline_label))
    new, gone = compare(found, baseline)
    if gone:
        out.write("\n%d baseline entries no longer survive (killed, or the line changed); prune them from %s:\n"
                  % (len(gone), baseline_label))
        for e in gone:
            out.write("  - %s:%s %s `%s` (%s)\n" % (e["file"], e.get("at", "?"), e["mutator"], e["line"],
                                                  e["classification"]))
    if new:
        out.write("\n%d NEW survivors: write a test that kills each, or triage it into %s:\n"
                  % (len(new), baseline_label))
        for file, number, mutator, text in new:
            out.write("  - %s:%d %s `%s`\n" % (file, number, mutator, text))
        return 1
    out.write("\nNo new survivors.\n")
    return 0


def changed_vendors(paths):
    """Matrix rows for the drivers with a changed source file; raises KeyError for one not in VENDORS."""
    names = set()
    for path in paths:
        path = path.strip()
        if path.startswith(VENDORS_DIR) and path.endswith((".cpp", ".h")) and path.count("/") > 3:
            names.add(path[len(VENDORS_DIR):].split("/")[0])
    missing = sorted(names - set(VENDORS))
    if missing:
        raise KeyError("drivers missing from VENDORS in scripts/mutation_survivors.py: " + ", ".join(missing))
    return [dict(VENDORS[n], vendor=n) for n in sorted(names)]


def run_changed(doc, log, baseline, baseline_label, root=ROOT, out=sys.stdout):
    if INCREMENTAL not in log:
        out.write("ERROR: the build log does not say \"%s\": the Mull plugin did not run, or ran without "
                  "gitDiffRef/gitProjectRoot, so this would be a full or an empty run\n" % INCREMENTAL)
        return 2
    errors = sorted({line.strip() for line in log.splitlines() if any(e in line for e in DIFF_ERRORS)})
    if errors:
        out.write("ERROR: the Mull plugin could not use the git diff:\n")
        for line in errors[:10]:
            out.write("  " + line + "\n")
        return 2
    for e in baseline:
        if e.get("classification") not in CLASSIFICATIONS or not e.get("reason"):
            out.write("ERROR: baseline entry %s:%s %s needs a classification (%s) and a reason\n"
                      % (e.get("file"), e.get("at"), e.get("mutator"), ", ".join(CLASSIFICATIONS)))
            return 2
    found = mutants(doc, root) if doc is not None else []
    if not found:
        out.write("No mutants: no changed line holds an expression Mull mutates.\n")
        return 0
    survived = sum(1 for m in found if m[4] in SURVIVED)
    killed = len(found) - survived
    out.write("Changed lines: %d killed of %d (%.1f%%), %d survived\n"
              % (killed, len(found), 100.0 * killed / len(found), survived))
    new, _ = compare(found, baseline)
    accepted = survived - len(new)
    if accepted:
        out.write("%d accepted in %s\n" % (accepted, baseline_label))
    if new:
        out.write("\n%d survivors on changed lines: write a test that kills each, or triage it into %s:\n"
                  % (len(new), baseline_label))
        for file, number, mutator, text in new:
            out.write("  - %s:%d %s `%s`\n" % (file, number, mutator, text))
        return 1
    out.write("\nNo survivors on changed lines.\n")
    return 0


def self_test():
    failures = []

    def check(name, cond):
        if not cond:
            failures.append(name)

    root = "/repo"
    src = "int a;\n  x = 1;\n  f();\n  x = 1;\n"

    def report(*ms):
        return {"files": {"/repo/A/d.cpp": {"source": src, "mutants": [
            {"id": "%s:/repo/A/d.cpp:%d:1:%d:2" % (mid, line, line), "mutatorName": mid,
             "location": {"start": {"line": line, "column": 1}}, "status": status}
            for mid, line, status in ms]}}}

    def entry(mutator, line, at=0):
        return {"file": "A/d.cpp", "at": at, "mutator": mutator, "line": line,
                "classification": "equivalent", "reason": "fixture"}

    def go(doc, baseline):
        out = io.StringIO()
        return run(doc, baseline, "b.json", root, out), out.getvalue()

    base = [entry("cxx_remove_void_call", "f();", 3)]
    rc, text = go(report(("cxx_remove_void_call", 3, "Survived"), ("cxx_assign_const", 2, "Killed")), base)
    check("an accepted survivor passes", rc == 0 and "No new survivors" in text)
    check("the score counts killed of total", "1 killed of 2 (50.0%)" in text)

    moved = dict(report(), files={"/repo/A/d.cpp": {"source": "\n\n" + src, "mutants": [
        {"id": "cxx_remove_void_call:/repo/A/d.cpp:5:3:5:6", "mutatorName": "cxx_remove_void_call",
         "location": {"start": {"line": 5}}, "status": "Survived"}]}})
    check("a survivor whose line only moved keeps its key", go(moved, base)[0] == 0)

    rc, text = go(report(("cxx_remove_void_call", 3, "Survived"), ("cxx_assign_const", 2, "Survived")), base)
    check("a survivor not in the baseline fails", rc == 1 and "1 NEW survivors" in text)
    check("the new survivor is named with file, line, mutator and text",
          "A/d.cpp:2 cxx_assign_const `x = 1;`" in text)

    rc, text = go(report(("cxx_remove_void_call", 3, "NoCoverage")), base)
    check("NoCoverage counts as a survivor", rc == 0 and "0 killed of 1" in text)
    check("an uncovered mutant not in the baseline fails", go(report(("cxx_assign_const", 2, "NoCoverage")), [])[0] == 1)

    two = report(("cxx_assign_const", 2, "Survived"), ("cxx_assign_const", 4, "Survived"))
    check("a second survivor with an accepted key is new", go(two, [entry("cxx_assign_const", "x = 1;")])[0] == 1)
    check("two entries accept two survivors with one key",
          go(two, [entry("cxx_assign_const", "x = 1;"), entry("cxx_assign_const", "x = 1;")])[0] == 0)

    rc, text = go(report(("cxx_remove_void_call", 3, "Killed")), base)
    check("a killed baseline entry is reported and does not fail",
          rc == 0 and "1 baseline entries no longer survive" in text and "f();" in text)
    rc, text = go(report(("cxx_remove_void_call", 3, "Timeout")), base)
    check("a timeout counts as killed", rc == 0 and "1 killed of 1" in text)

    check("a report with no mutants exits 2", go({"files": {}}, [])[0] == 2)
    bad = [dict(base[0], classification="maybe")]
    check("an entry without a known classification exits 2", go(report(("cxx_remove_void_call", 3, "Survived")), bad)[0] == 2)
    bad = [dict(base[0], reason="")]
    check("an entry without a reason exits 2", go(report(("cxx_remove_void_call", 3, "Survived")), bad)[0] == 2)

    nb = new_baseline(mutants(report(("cxx_remove_void_call", 3, "Survived"), ("cxx_assign_const", 2, "Killed")), root))
    check("--new-baseline lists survivors only, relative to the root",
          nb == [{"file": "A/d.cpp", "at": 3, "mutator": "cxx_remove_void_call", "line": "f();",
                  "classification": "", "reason": ""}])
    check("a path outside the root is kept", relative("/elsewhere/x.cpp", root) == "/elsewhere/x.cpp")
    try:
        mutants({"nope": 1}, root)
        check("a document without files is refused", False)
    except ValueError:
        pass

    ok_log = "[1/2] cc\n%s.\n" % INCREMENTAL

    def changed(doc, log, baseline):
        out = io.StringIO()
        return run_changed(doc, log, baseline, "b.json", root, out), out.getvalue()

    rc, text = changed(report(("cxx_remove_void_call", 3, "Survived"), ("cxx_assign_const", 2, "Killed")), ok_log, [])
    check("changed lines: a survivor fails and is named",
          rc == 1 and "1 survivors on changed lines" in text and "A/d.cpp:3 cxx_remove_void_call `f();`" in text)
    check("changed lines: the score counts the changed-line mutants", "1 killed of 2" in text)
    rc, text = changed(report(("cxx_remove_void_call", 3, "Survived")), ok_log, base)
    check("changed lines: a baseline entry accepts a survivor", rc == 0 and "1 accepted in b.json" in text)
    check("changed lines: all killed passes", changed(report(("cxx_assign_const", 2, "Killed")), ok_log, [])[0] == 0)
    rc, text = changed({"files": {}}, ok_log, [])
    check("changed lines: no mutants with incremental mode on is no mutable change",
          rc == 0 and "No mutants" in text)
    check("changed lines: no report with incremental mode on is no mutable change", changed(None, ok_log, [])[0] == 0)
    rc, text = changed(report(("cxx_assign_const", 2, "Killed")), "[1/2] cc\n", [])
    check("changed lines: a log without the incremental line exits 2", rc == 2 and INCREMENTAL in text)
    check("changed lines: an empty report without the incremental line exits 2",
          changed({"files": {}}, "", [])[0] == 2)
    bad_log = ok_log + "GitDiffFilter: cannot find ref 'abc'\n"
    rc, text = changed({"files": {}}, bad_log, [])
    check("changed lines: an unresolved gitDiffRef exits 2", rc == 2 and "cannot find ref" in text)
    check("changed lines: a missing gitProjectRoot exits 2", changed(
        {"files": {}}, ok_log + "directory provided by gitProjectRoot does not exist, the incremental testing "
        "will be disabled: /x\n", [])[0] == 2)
    check("changed lines: an untriaged baseline entry exits 2",
          changed(report(("cxx_remove_void_call", 3, "Survived")), ok_log, [dict(base[0], reason="")])[0] == 2)

    rows = changed_vendors(["AlpacaCore/src/vendors/zwo/zwo_camera.cpp\n", "AlpacaCore/src/vendors/zwo/x.h",
                            "AlpacaCore/src/vendors/weewx/CMakeLists.txt", "AlpacaCore/tests/test_weewx.cpp",
                            "AlpacaCore/src/vendors/altair/altair_camera.cpp", "docs/x.cpp"])
    check("changed vendors: one row per driver with a changed .cpp or .h, sorted",
          [r["vendor"] for r in rows] == ["altair", "zwo"])
    check("changed vendors: a row carries the options and the test spec",
          rows[0] == {"vendor": "altair", "options": "TOUPTEK ALTAIR", "tests": "~[stress]"})
    check("changed vendors: nothing changed is no rows", changed_vendors([]) == [])
    try:
        changed_vendors(["AlpacaCore/src/vendors/newcam/newcam.cpp"])
        check("changed vendors: a driver missing from VENDORS is refused", False)
    except KeyError:
        pass
    vendors_on_disk = sorted(d for d in os.listdir(os.path.join(ROOT, VENDORS_DIR))
                             if os.path.isdir(os.path.join(ROOT, VENDORS_DIR, d)))
    check("VENDORS lists every driver directory", vendors_on_disk == sorted(VENDORS))

    print("mutation_survivors self-test %s (%d failures)" % ("FAILED" if failures else "OK", len(failures)))
    for name in failures:
        print("  FAIL: " + name)
    return 1 if failures else 0


def main(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--report", help="Mull's Mutation Testing Elements JSON report")
    p.add_argument("--baseline", help="the driver's accepted survivors (scripts/mutation_baselines/<vendor>.json)")
    p.add_argument("--new-baseline", action="store_true", help="print the report's survivors as untriaged entries")
    p.add_argument("--root", default=ROOT, help="the repository root the report's paths are made relative to")
    p.add_argument("--changed-vendors", action="store_true",
                   help="read changed paths on stdin, print the changed drivers' matrix rows as JSON")
    p.add_argument("--changed-lines", action="store_true",
                   help="check a gitDiffRef run: every survivor fails unless --baseline accepts it")
    p.add_argument("--build-log", help="with --changed-lines: the log of the build with the Mull plugin")
    args = p.parse_args(argv)
    if args.self_test:
        return self_test()
    if args.changed_vendors:
        try:
            rows = changed_vendors(sys.stdin)
        except KeyError as e:
            sys.stderr.write("ERROR: %s\n" % e.args[0])
            return 2
        json.dump(rows, sys.stdout)
        sys.stdout.write("\n")
        return 0
    root = os.path.abspath(args.root)
    if args.changed_lines:
        if not args.report or not args.build_log or args.new_baseline:
            p.error("--changed-lines needs --report and --build-log, and takes --baseline only")
        with open(args.build_log, errors="replace") as fh:
            log = fh.read()
        doc = None
        if os.path.exists(args.report):
            with open(args.report) as fh:
                doc = json.load(fh)
        baseline = []
        if args.baseline:
            with open(args.baseline) as fh:
                baseline = json.load(fh)
        return run_changed(doc, log, baseline, args.baseline or "scripts/mutation_baselines/<vendor>.json", root)
    if not args.report or bool(args.baseline) == args.new_baseline:
        p.error("give --report and exactly one of --baseline or --new-baseline")
    with open(args.report) as fh:
        doc = json.load(fh)
    if args.new_baseline:
        json.dump(new_baseline(mutants(doc, root)), sys.stdout, indent=2)
        sys.stdout.write("\n")
        return 0
    with open(args.baseline) as fh:
        baseline = json.load(fh)
    return run(doc, baseline, args.baseline, root)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
