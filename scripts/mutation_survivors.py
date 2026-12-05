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
    mutation_survivors.py --report REPORT.json [--report SHARD.json ...] --baseline BASELINE.json
    mutation_survivors.py --report REPORT.json --new-baseline > BASELINE.json
    mutation_survivors.py --self-test

--report may repeat: a driver run in shards (issue #3166) gives one report per shard, and the
script merges them before the compare. A shard report with no mutants exits 2, because a shard whose
range matched nothing would otherwise leave its mutants out without a failure.

--new-baseline prints every survivor of the report as a baseline entry
with an empty classification and reason, for a new driver's first triage.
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


def merge_reports(docs):
    """One report from several shards of a driver (#3166): a file's mutants are concatenated."""
    files = {}
    for doc in docs:
        if "files" not in doc:
            raise ValueError("not a Mutation Testing Elements report (no 'files')")
        for path, entry in doc["files"].items():
            into = files.setdefault(path, dict(entry, mutants=[]))
            into["mutants"] = into["mutants"] + entry.get("mutants", [])
    return {"files": files}


def check_reports(labeled, root, out):
    """2 if any shard report has no mutants: its range matched nothing, and the merge would hide the gap."""
    for label, doc in labeled:
        if not mutants(doc, root):
            out.write("ERROR: %s has no mutants; the shard's ranges matched nothing or the build did not run the Mull plugin\n"
                      % label)
            return 2
    return 0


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

    # Shards (#3166): one vendor's report arrives as several files.
    shard_a = report(("cxx_remove_void_call", 3, "Survived"))
    shard_b = {"files": {"/repo/A/e.cpp": {"source": src, "mutants": [
        {"id": "x", "mutatorName": "cxx_assign_const", "location": {"start": {"line": 2}}, "status": "Survived"}]}}}
    shard_c = report(("cxx_assign_const", 2, "Killed"))
    merged = merge_reports([shard_a, shard_b, shard_c])
    check("merged shards keep every file", sorted(merged["files"]) == ["/repo/A/d.cpp", "/repo/A/e.cpp"])
    check("shards that share a file concatenate its mutants", len(merged["files"]["/repo/A/d.cpp"]["mutants"]) == 2)
    check("merging leaves its inputs alone", len(shard_a["files"]["/repo/A/d.cpp"]["mutants"]) == 1)
    both = [entry("cxx_remove_void_call", "f();", 3), dict(entry("cxx_assign_const", "x = 1;"), file="A/e.cpp")]
    rc, text = go(merged, both)
    check("survivors of every shard are compared with one baseline", rc == 0 and "1 killed of 3" in text)
    rc, text = go(merged, both[:1])
    check("a survivor in the second shard's file is new without its entry", rc == 1 and "A/e.cpp:2" in text)
    out = io.StringIO()
    check("a shard with no mutants exits 2, naming it", check_reports([("s1", shard_a), ("s2", {"files": {}})], root, out) == 2
          and "s2" in out.getvalue())
    check("shards that all have mutants pass the check", check_reports([("s1", shard_a), ("s2", shard_b)], root, io.StringIO()) == 0)
    try:
        merge_reports([{"nope": 1}])
        check("a shard that is not a report is refused", False)
    except ValueError:
        pass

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

    print("mutation_survivors self-test %s (%d failures)" % ("FAILED" if failures else "OK", len(failures)))
    for name in failures:
        print("  FAIL: " + name)
    return 1 if failures else 0


def main(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--report", action="append", help="Mull's Mutation Testing Elements JSON report; repeat for shards")
    p.add_argument("--baseline", help="the driver's accepted survivors (scripts/mutation_baselines/<vendor>.json)")
    p.add_argument("--new-baseline", action="store_true", help="print the report's survivors as untriaged entries")
    p.add_argument("--root", default=ROOT, help="the repository root the report's paths are made relative to")
    args = p.parse_args(argv)
    if args.self_test:
        return self_test()
    if not args.report or bool(args.baseline) == args.new_baseline:
        p.error("give --report and exactly one of --baseline or --new-baseline")
    docs = []
    for path in args.report:
        with open(path) as fh:
            docs.append((path, json.load(fh)))
    root = os.path.abspath(args.root)
    if check_reports(docs, root, sys.stdout):
        return 2
    doc = merge_reports([d for _, d in docs])
    if args.new_baseline:
        json.dump(new_baseline(mutants(doc, root)), sys.stdout, indent=2)
        sys.stdout.write("\n")
        return 0
    with open(args.baseline) as fh:
        baseline = json.load(fh)
    return run(doc, baseline, args.baseline, root)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
