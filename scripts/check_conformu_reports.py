#!/usr/bin/env python3
"""Fail a PR that adds or touches a failing ConformU report.

`/submit-pr` already refuses to open a PR whose ConformU report is unclean
(see `.claude/commands/submit-pr.md`, "ConformU report validation"), but that
is a prompt-only gate: a PR opened by hand, or from a fork not using the
skill, bypasses it entirely. This script ports the same jq/grep logic into a
plain CI gate so a merged PR can never misadvertise a driver as validated.

Run from the repo root, against a specific base ref to diff from:
    python3 scripts/check_conformu_reports.py <base-ref>
Regression guard for this script's own rules (no repo state needed):
    python3 scripts/check_conformu_reports.py --self-test

Files under BOTH AlpacaCore/conformu/ and AlpacaHTTP/conformu/ that changed
relative to <base-ref> are checked -- an unrelated PR that never touches a
report is a no-op. `/submit-pr`'s own scope is only `AlpacaCore/conformu/**`,
but AlpacaHTTP/conformu/README.md states "All HTTP endpoints must pass
ConformU protocol verification before being considered compliant" and that
directory holds a real report -- a review of this script correctly pointed
out that calling it dead and excluding it would leave exactly the kind of
unguarded gap this script exists to close, so both paths are in scope.

The two directories' reports come from different ConformU check types (a
per-device driver check vs. a protocol-level check across all endpoints) and
use different success wording -- SUCCESS_PATTERNS below covers both observed
phrasings; if ConformU ever changes its wording again, add the new phrase
here rather than looping this check. A protocol check (`conformu
alpacaprotocol`) that logged information messages prints no success phrase but
a count line, "Found 0 errors, 0 issues and N information messages.":
PROTOCOL_SUMMARY_RE reads it, and only its errors and issues fail a report.

Pass criteria (the first two bullets match `/submit-pr`; the Fake* rule is checked here only):
  - JSON reports (*.json): ErrorCount, IssueCount and TimingIssuesCount must
    all be zero.
  - Text logs (*.txt): must NOT contain a line matching
    "OUTSIDE (FAST|STANDARD|EXTENDED) RESPONSE TIME TARGET" or
    "took longer than its target response time", AND MUST contain one of the
    SUCCESS_PATTERNS strings or a protocol count line with 0 errors and 0
    issues. A protocol count line with an error or an issue always fails.
  - A report in a folder named "Fake" or a file named "Fake-*" (a run against a test double, never
    hardware validation) must be a .txt file whose first line starts with FAKE_MARKER.
    This rule is not in `/submit-pr`; this script is its only description.
"""

import json
import re
import subprocess
import sys

CONFORMU_PREFIXES = ("AlpacaCore/conformu/", "AlpacaHTTP/conformu/")

TIMING_OUTSIDE_RE = re.compile(r"OUTSIDE (FAST|STANDARD|EXTENDED) RESPONSE TIME TARGET")
TIMING_LONGER_RE = re.compile(r"took longer than its target response time")
# Both are real, observed ConformU pass phrasings (see the module docstring).
SUCCESS_PATTERNS = (
    "Congratulations, no errors, warnings or issues found",
    "Congratulations there were no errors, issues or information alerts",
)
# ConformU 4.6.0-rc.1 AlpacaProtocolTestManager.cs: the count line of a protocol check that logged anything ("1 error",
# "1 issue" and "1 information message" are singular). Its Error, Issue and Information Message Summary blocks follow
# it. An information message is not a finding: a passing camera has 19.
PROTOCOL_SUMMARY_RE = re.compile(r"Found (\d+) errors?, (\d+) issues? and (\d+) information messages?\.")
# One logged error or issue of a protocol check: time, member (blank for an exception), level, message.
PROTOCOL_FINDING_RE = re.compile(r"^\d\d:\d\d:\d\d\.\d{3} .*? (ISSUE|ERROR) {2,}\S")


# A report made against a test double, not a device, lives in a folder named
# "Fake" or a file named "Fake-*" (AlpacaCore/conformu/Sky-Watcher/Fake/Fake-Linux-arm64.txt)
# and says so on its first line, so no reader takes it for hardware validation
# (SUPPORTED-DRIVERS.md keeps hardware rows apart). A JSON report has no first
# line to carry the marker, so a Fake* path cannot be JSON.
FAKE_MARKER = "FAKE REPORT:"


def is_fake_report(path):
    # A folder named exactly "Fake" or a file named "Fake-*"; a vendor folder
    # such as FakeTec is hardware (issue #2089).
    parts = path.replace("\\", "/").split("/")
    return "Fake" in parts[:-1] or parts[-1].startswith("Fake-")


def check_fake_marker(path, text):
    if text.split("\n", 1)[0].startswith(FAKE_MARKER):
        return []
    return ["%s: a Fake* report must start with a %r line saying it ran against a "
            "test double, not hardware" % (path, FAKE_MARKER)]


# On a pull request a telescope row runs ConformU without its extended rate-offset and pulse-guide tests (issue
# #2568): scripts/run_fake_conformu.sh with FAKE_CONFORMU_PROFILE=pr puts PR_PROFILE_MARKER on the report's first
# line. ConformU logs each omitted test as a configuration alert, so such a run never prints a success line and
# exits non-zero; check_pr_profile_run() is its pass rule. A PR-profile report is not a full test, so check_text()
# refuses one: a committed telescope report comes from a full run (the nightly run or a dispatched one).
PR_PROFILE_MARKER = "PR profile:"
# ConformU 4.6.0-rc.1 TelescopeTester: LogConfigurationAlert() text for the two settings the PR profile turns off.
PR_PROFILE_ALERTS = (
    "Extended rate offset tests were omitted due to Conform configuration.",
    "Extended pulse guide tests were omitted due to Conform configuration.",
)


def check_committed_profile(path, text):
    if PR_PROFILE_MARKER in text.split("\n", 1)[0]:
        return ["%s: a PR-profile report (%r on its first line) is not a full ConformU test; commit the report "
                "of a full run (the nightly run or a dispatched one)" % (path, PR_PROFILE_MARKER)]
    return []


def check_pr_profile_run(report_path, results_path):
    """Pass rule of a PR-profile run: the report says so, no timing finding, and ConformU's results file has
    no error, issue or timing issue and exactly the PR_PROFILE_ALERTS configuration alerts. A run that ignored
    the settings file (a version mismatch resets it to defaults) has no alerts and fails here."""
    try:
        with open(report_path, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError as e:
        return ["%s: could not read file (%s)" % (report_path, e)]
    failures = check_fake_marker(report_path, text)
    if PR_PROFILE_MARKER not in text.split("\n", 1)[0]:
        failures.append("%s: a PR-profile run's report must name %r on its first line"
                        % (report_path, PR_PROFILE_MARKER))
    for lineno, line in enumerate(text.splitlines(), start=1):
        if TIMING_OUTSIDE_RE.search(line) or TIMING_LONGER_RE.search(line):
            failures.append("%s:%d: %s" % (report_path, lineno, line.strip()))
    try:
        with open(results_path, "r", encoding="utf-8-sig") as fh:
            data = json.load(fh)
    except (OSError, json.JSONDecodeError) as e:
        return failures + ["%s: could not read the ConformU results file (%s)" % (results_path, e)]
    if not isinstance(data, dict):
        return failures + ["%s: top-level JSON is not an object" % results_path]
    for field in ("ErrorCount", "IssueCount", "TimingIssuesCount"):
        value = data.get(field)
        if type(value) is not int or value != 0:
            failures.append("%s: %s=%r (must be 0)" % (results_path, field, value))
    alerts = data.get("ConfigurationAlerts")
    values = None
    if isinstance(alerts, list) and all(isinstance(a, dict) for a in alerts):
        values = sorted(str(a.get("Value")) for a in alerts)
    if values != sorted(PR_PROFILE_ALERTS):
        failures.append("%s: the configuration alerts must be exactly %r, got %r"
                        % (results_path, list(PR_PROFILE_ALERTS), alerts))
    return failures


def changed_conformu_files(base_ref):
    merge_base = subprocess.run(
        ["git", "merge-base", base_ref, "HEAD"],
        check=True, capture_output=True, text=True,
    ).stdout.strip()
    out = subprocess.run(
        # --name-status with explicit rename detection: a report renamed
        # without content changes shows as a single R100 entry, which is
        # skipped (nothing new to validate). A rename with edits (R0xx) or a
        # plain add/modify yields the destination path and is checked.
        # --name-only would print the destination in both cases and could
        # not tell them apart (PR #281 review).
        # core.quotePath=false: git would otherwise quote a path with
        # non-ASCII bytes, and the prefix filter below would skip it.
        ["git", "-c", "core.quotePath=false", "diff", "--name-status",
         "--find-renames", "--diff-filter=d", merge_base, "HEAD"],
        check=True, capture_output=True, text=True,
    ).stdout
    paths = []
    for line in out.splitlines():
        fields = line.split("\t")
        if len(fields) < 2:
            continue
        status = fields[0]
        # A pure rename is only "already validated" when the SOURCE was
        # under a validated prefix; a report moved in from anywhere else
        # is new to the gate and must be checked (PR #281 review).
        if status == "R100" and fields[1].startswith(CONFORMU_PREFIXES):
            continue
        paths.append(fields[-1])
    return [p for p in paths if p.startswith(CONFORMU_PREFIXES)
            and p.endswith((".json", ".txt"))]


def check_json(path):
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
    except (OSError, json.JSONDecodeError) as e:
        return ["%s: could not parse as JSON (%s)" % (path, e)]

    if is_fake_report(path):
        return ["%s: a Fake* report must be a .txt file, because only text carries the %r first line"
                % (path, FAKE_MARKER)]

    if not isinstance(data, dict):
        return ["%s: top-level JSON is a %s, not an object -- cannot check "
                "ErrorCount/IssueCount/TimingIssuesCount" % (path, type(data).__name__)]

    failures = []
    for field in ("ErrorCount", "IssueCount", "TimingIssuesCount"):
        # No default: a report missing one of these fields entirely (e.g.
        # truncated/malformed) is a hard failure, not a silent pass -- the
        # whole point of this script is to never let an unclear report
        # through.
        if field not in data:
            failures.append("%s: missing required field %r" % (path, field))
            continue
        value = data[field]
        # Explicit numeric comparison, not truthiness: a real ConformU count
        # is always an int, but `if value:` would wrongly pass a JSON `false`
        # or `null` and wrongly fail a numeric-looking string like "0".
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            failures.append("%s: %s=%r is not a number (must be the integer 0)" % (path, field, value))
        elif value != 0:
            failures.append("%s: %s=%s (must be 0)" % (path, field, value))
    return failures


def check_text(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError as e:
        return ["%s: could not read file (%s)" % (path, e)]

    failures = (check_fake_marker(path, text) + check_committed_profile(path, text)) if is_fake_report(path) else []
    confirmed = any(p in text for p in SUCCESS_PATTERNS)
    protocol_findings = []
    for lineno, line in enumerate(text.splitlines(), start=1):
        if TIMING_OUTSIDE_RE.search(line):
            failures.append("%s:%d: %s" % (path, lineno, line.strip()))
        elif TIMING_LONGER_RE.search(line):
            failures.append("%s:%d: %s" % (path, lineno, line.strip()))
        elif PROTOCOL_FINDING_RE.search(line):
            protocol_findings.append("%s:%d: %s" % (path, lineno, line.strip()))
        summary = PROTOCOL_SUMMARY_RE.search(line)
        if summary:
            confirmed = True
            if int(summary.group(1)) or int(summary.group(2)):
                failures += protocol_findings + ["%s:%d: %s" % (path, lineno, line.strip())]
    if not confirmed:
        failures.append(
            "%s: missing a required success line (looked for any of %r) -- "
            "report does not confirm a clean ASCOM validation pass" % (path, SUCCESS_PATTERNS)
        )
    return failures


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print("usage: check_conformu_reports.py <base-ref> | --self-test", file=sys.stderr)
        return 2
    base_ref = argv[0]

    files = changed_conformu_files(base_ref)
    if not files:
        print("No ConformU report files changed relative to %s -- nothing to check." % base_ref)
        return 0

    failures = []
    for path in files:
        if path.endswith(".json"):
            failures.extend(check_json(path))
        else:
            failures.extend(check_text(path))

    if failures:
        print("ConformU report validation failed:\n")
        for f in failures:
            print("  " + f)
        print(
            "\n%d finding(s). The driver is not validated. Fix the driver, "
            "re-run ConformU until clean, and replace the report on this "
            "branch. A failing ConformU report must never merge -- see "
            "/submit-pr Step 1 (ConformU report validation) and "
            "/driver-build Step 10 (pass criteria)." % len(failures)
        )
        return 1

    print("ConformU report validation OK -- %d file(s) checked: %s"
          % (len(files), ", ".join(files)))
    return 0


def self_test():
    """Regression guard for this script's own rules, run with --self-test.

    The gate's failure mode is silence: main() returns 0 with "nothing to
    check" whenever changed_conformu_files() comes back empty, which is the
    right answer for a PR that touches no report and indistinguishable from
    CONFORMU_PREFIXES, the rename handling or the base-ref resolution having
    broken (issue #449). So this drives three layers:

      * check_json() / check_text() over synthetic reports, one case per
        rule, each asserted to fire on a bad input and stay quiet on a good
        one. Deleting a rule fails here rather than quietly widening the gate.
      * changed_conformu_files() against a REAL temporary git repository,
        because the prefix filter, the R100 rule and the merge-base are all
        decided by what git prints, and a fake would only test the fake.
      * main() end to end over that repository, so the wiring between the
        two is pinned as well (a report that fails check_json() must fail
        main()).
    """
    import hashlib
    import os
    import subprocess as sp
    import tempfile

    checks = []

    def check(name, condition):
        checks.append((name, condition))

    with tempfile.TemporaryDirectory() as tmp:
        # --- check_json(): one case per rule ---------------------------------
        def json_file(name, content):
            path = os.path.join(tmp, name)
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(content)
            return path

        clean = json_file("clean.json",
                          '{"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0}')
        check("check_json passes a clean report", check_json(clean) == [])
        # Spelled as a list, not the checker's own tuple literal, so a
        # search-and-replace that trims the checker's field loop cannot
        # trim this one to match.
        for field in ["ErrorCount", "IssueCount", "TimingIssuesCount"]:
            bad = json_file("bad.json",
                            '{"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0, "%s": 2}'
                            % field)
            found = check_json(bad)
            check("check_json FAILS on %s=2" % field,
                  len(found) == 1 and "%s=2 (must be 0)" % field in found[0])
            missing = json_file("missing.json",
                                '{"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0}'
                                .replace('"%s": 0' % field, '"Other": 0'))
            found = check_json(missing)
            check("check_json FAILS when %s is missing" % field,
                  len(found) == 1 and "missing required field %r" % field in found[0])
        # Truthiness would pass `false`/`null` and fail "0"; all three must
        # be rejected as non-numbers.
        for literal in ("false", "null", '"0"'):
            bad = json_file("type.json",
                            '{"ErrorCount": %s, "IssueCount": 0, "TimingIssuesCount": 0}' % literal)
            found = check_json(bad)
            check("check_json FAILS on ErrorCount=%s (not a number)" % literal,
                  len(found) == 1 and "is not a number" in found[0])
        found = check_json(json_file("list.json", "[]"))
        check("check_json FAILS on a top-level array",
              len(found) == 1 and "not an object" in found[0])
        found = check_json(json_file("broken.json", "{not json"))
        check("check_json FAILS on unparsable JSON",
              len(found) == 1 and "could not parse as JSON" in found[0])
        found = check_json(os.path.join(tmp, "absent.json"))
        check("check_json FAILS on a missing file",
              len(found) == 1 and "could not parse as JSON" in found[0])

        # --- check_text(): one case per rule ---------------------------------
        def text_file(name, content, mode="w", encoding="utf-8"):
            path = os.path.join(tmp, name)
            with open(path, mode, encoding=encoding) as fh:
                fh.write(content)
            return path

        for pattern in SUCCESS_PATTERNS:
            path = text_file("ok.txt", "Conform started\n%s\nConform finished\n" % pattern)
            check("check_text passes with success line %r" % pattern[:24],
                  check_text(path) == [])
        found = check_text(text_file("nosuccess.txt", "Conform started\nConform finished\n"))
        check("check_text FAILS without any success line",
              len(found) == 1 and "missing a required success line" in found[0])
        for tier in ("FAST", "STANDARD", "EXTENDED"):
            line = "Connected  OUTSIDE %s RESPONSE TIME TARGET 1.2s" % tier
            path = text_file("timing.txt",
                             "%s\n%s\n" % (SUCCESS_PATTERNS[0], line))
            found = check_text(path)
            check("check_text FAILS on an OUTSIDE %s RESPONSE TIME TARGET line" % tier,
                  found == ["%s:2: %s" % (path, line)])
        line = "The Connected property took longer than its target response time"
        path = text_file("longer.txt", "%s\n%s\n" % (line, SUCCESS_PATTERNS[1]))
        check("check_text FAILS on a 'took longer than its target' line",
              check_text(path) == ["%s:1: %s" % (path, line)])
        # A protocol check (issue #3992). The lines are ConformU 4.6.0-rc.1's own, from runs against the fakes: the
        # iGuider camera, WeeWX with the #3991 fix taken out, the OnStep mount and the WandererCover.
        info = ("04:27:48.836 GET PercentCompleted                INFO     Good ClientID and ClientTransactionID casing "
                "- Received HTTP status 200 (OK) as expected but the device reported an ASCOM error: 'Device returned "
                "a InvalidOperationException error (0x0000040B) for client transaction: 67890, server transaction: 756. "
                "Error message: PercentCompleted is only valid while an exposure is in progress'")
        protocol_head = "04:27:48.392 Check Alpaca Protocol - Conform Universal 4.6.0-rc.1 (Build 56430.825bb4e) \n"
        summary = "04:27:59.908 Found 0 errors, 0 issues and 19 information messages."
        check("check_text passes a protocol report whose only messages are information messages",
              check_text(text_file("protocol.txt", "%s%s\n%s \n" % (protocol_head, info, summary))) == [])
        check("check_text passes a protocol report with one information message (singular)",
              check_text(text_file("protocol.txt", protocol_head
                                   + summary.replace("19 information messages", "1 information message") + " \n")) == [])
        casing = ("04:41:30.253 PUT AveragePeriod                   ISSUE    Parameter AveragePeriod (Bad casing) - "
                  "Expected HTTP status: 400 (BadRequest) but received status: 200 (OK).")
        summary = "04:41:30.359 Found 0 errors, 1 issue and 4 information messages."
        path = text_file("protocol.txt", "%s%s\n%s \n" % (protocol_head, casing, summary))
        check("check_text FAILS a protocol report with an issue and names it",
              check_text(path) == ["%s:2: %s" % (path, casing), "%s:3: %s" % (path, summary)])
        error = ("04:27:37.100                                     ERROR    ASCOM.DriverException: The GOTO ended 676 "
                 "arcsec from its target; the driver stopped it")
        summary = "04:27:37.102 Found 1 error, 0 issues and 26 information messages."
        path = text_file("protocol.txt", "%s%s\n%s \n" % (protocol_head, error, summary))
        check("check_text FAILS a protocol report with an error and names it",
              check_text(path) == ["%s:2: %s" % (path, error), "%s:3: %s" % (path, summary)])
        issue = ("04:29:52.654 WaitUntil                           ISSUE    The OpenCover operation timed out after "
                 "10 seconds.")
        summary = "04:29:52.666 Found 1 error, 1 issue and 0 information messages."
        path = text_file("protocol.txt", "%s\n%s \n%s\n" % (issue, summary, SUCCESS_PATTERNS[1]))
        check("check_text FAILS a protocol count line with findings even beside a success line",
              check_text(path) == ["%s:1: %s" % (path, issue), "%s:2: %s" % (path, summary)])
        found = check_text(text_file("protocol.txt", protocol_head
                                     + "04:27:59.908 The Alpaca protocol checks were interrupted before completion. \n"))
        check("check_text FAILS an interrupted protocol report",
              len(found) == 1 and "missing a required success line" in found[0])
        # A near-miss must NOT fire: the tier word is part of the pattern.
        path = text_file("near.txt",
                         "%s\nOUTSIDE SLOW RESPONSE TIME TARGET\n" % SUCCESS_PATTERNS[0])
        check("check_text ignores an OUTSIDE line with an unknown tier",
              check_text(path) == [])
        # Reports are opened with errors="replace": a stray non-UTF-8 byte
        # must not turn a timing failure into an unreadable-file failure.
        path = text_file("latin1.txt",
                         b"caf\xe9\nOUTSIDE FAST RESPONSE TIME TARGET\n"
                         + SUCCESS_PATTERNS[0].encode("utf-8") + b"\n",
                         mode="wb", encoding=None)
        found = check_text(path)
        check("check_text still applies its rules to a non-UTF-8 report",
              len(found) == 1 and found[0].startswith("%s:2: OUTSIDE FAST" % path))
        # A Fake* report: marker on the first line, .txt only.
        os.mkdir(os.path.join(tmp, "Fake"))
        good_fake = "%s no hardware\n%s\n" % (FAKE_MARKER, SUCCESS_PATTERNS[0])
        check("check_text passes a Fake* report with the marker on line 1",
              check_text(text_file("Fake/Fake-Linux-arm64.txt", good_fake)) == [])
        found = check_text(text_file("Fake/nomarker.txt", "%s\n" % SUCCESS_PATTERNS[0]))
        check("check_text FAILS a Fake* report without the marker",
              len(found) == 1 and "must start with" in found[0])
        found = check_text(text_file("Fake/late.txt", "header\n" + good_fake))
        check("check_text FAILS a Fake* report whose marker is not the first line",
              len(found) == 1 and "must start with" in found[0])
        found = check_text(text_file("Fake-Name.txt", "%s\n" % SUCCESS_PATTERNS[0]))
        check("check_text FAILS a Fake-* file name without the marker",
              len(found) == 1 and "must start with" in found[0])
        check("check_text does not ask a hardware report for the marker",
              check_text(text_file("hw.txt", "%s\n" % SUCCESS_PATTERNS[0])) == [])
        # Only a folder named exactly "Fake" or a file named "Fake-*" is a fake
        # report; a vendor folder such as FakeTec is hardware (issue #2089).
        os.mkdir(os.path.join(tmp, "FakeTec"))
        check("check_text does not ask a FakeTec/ hardware report for the marker",
              check_text(text_file("FakeTec/Linux-arm64.txt", "%s\n" % SUCCESS_PATTERNS[0])) == [])
        check("is_fake_report: Sky-Watcher/Fake/Fake-Linux-arm64.txt is fake",
              is_fake_report("AlpacaCore/conformu/Sky-Watcher/Fake/Fake-Linux-arm64.txt"))
        check("is_fake_report: FakeTec/Linux-arm64.txt is not fake",
              not is_fake_report("AlpacaCore/conformu/FakeTec/Linux-arm64.txt"))
        check("is_fake_report: FakeTec/Fake-Linux-arm64.txt is fake by file name",
              is_fake_report("AlpacaCore/conformu/FakeTec/Fake-Linux-arm64.txt"))
        found = check_json(json_file("Fake/report.json",
                                     '{"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0}'))
        check("check_json FAILS a Fake* JSON report",
              len(found) == 1 and "must be a .txt" in found[0])
        # The PR profile (issue #2568): a committed report must come from a full run, and a PR-profile run
        # passes only on exactly the two omitted-test alerts.
        pr_head = "%s fake mount, not hardware. %s extended tests off\n" % (FAKE_MARKER, PR_PROFILE_MARKER)
        found = check_text(text_file("Fake/Fake-pr.txt", pr_head + SUCCESS_PATTERNS[0] + "\n"))
        check("check_text FAILS a committed PR-profile Fake* report",
              len(found) == 1 and "not a full ConformU test" in found[0])
        pr_report = text_file("Fake/Fake-pr-run.txt",
                              pr_head + "Your device had 0 issues, 0 errors and 2 configuration alerts\n")

        def results(alerts, **counts):
            data = {"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0,
                    "ConfigurationAlerts": [{"Key": "Conform configuration", "Value": v} for v in alerts]}
            data.update(counts)
            return json_file("results.json", json.dumps(data))

        check("check_pr_profile_run passes the two omitted-test alerts and nothing else",
              check_pr_profile_run(pr_report, results(list(PR_PROFILE_ALERTS))) == [])
        found = check_pr_profile_run(pr_report, results([]))
        check("check_pr_profile_run FAILS a run with no alerts (ConformU ignored the settings file)",
              len(found) == 1 and "configuration alerts must be exactly" in found[0])
        found = check_pr_profile_run(pr_report, results(list(PR_PROFILE_ALERTS)[:1]))
        check("check_pr_profile_run FAILS a run missing one omitted-test alert",
              len(found) == 1 and "configuration alerts must be exactly" in found[0])
        found = check_pr_profile_run(pr_report, results(list(PR_PROFILE_ALERTS) + ["Side of pier tests omitted"]))
        check("check_pr_profile_run FAILS a run with an extra alert",
              len(found) == 1 and "configuration alerts must be exactly" in found[0])
        for field in ["ErrorCount", "IssueCount", "TimingIssuesCount"]:
            found = check_pr_profile_run(pr_report, results(list(PR_PROFILE_ALERTS), **{field: 1}))
            check("check_pr_profile_run FAILS on %s=1" % field,
                  len(found) == 1 and "%s=1 (must be 0)" % field in found[0])
        timed = text_file("Fake/Fake-pr-timed.txt", pr_head + "OUTSIDE FAST RESPONSE TIME TARGET\n")
        found = check_pr_profile_run(timed, results(list(PR_PROFILE_ALERTS)))
        check("check_pr_profile_run FAILS on a response-time finding",
              len(found) == 1 and "OUTSIDE FAST" in found[0])
        found = check_pr_profile_run(text_file("Fake/Fake-full.txt", "%s fake\n" % FAKE_MARKER),
                                     results(list(PR_PROFILE_ALERTS)))
        check("check_pr_profile_run FAILS a report that does not name the PR profile",
              len(found) == 1 and "must name" in found[0])
        found = check_pr_profile_run(pr_report, os.path.join(tmp, "absent.json"))
        check("check_pr_profile_run FAILS without a results file",
              len(found) == 1 and "could not read the ConformU results file" in found[0])
        found = check_text(os.path.join(tmp, "absent.txt"))
        check("check_text FAILS on a missing file",
              len(found) == 1 and "could not read file" in found[0])

        # --- changed_conformu_files() + main() over a real git repository ----
        repo = os.path.join(tmp, "repo")
        os.mkdir(repo)
        env = dict(os.environ,
                   GIT_AUTHOR_NAME="self-test", GIT_AUTHOR_EMAIL="self-test@example.invalid",
                   GIT_COMMITTER_NAME="self-test", GIT_COMMITTER_EMAIL="self-test@example.invalid",
                   GIT_CONFIG_GLOBAL="/dev/null", GIT_CONFIG_SYSTEM="/dev/null")

        def git(*args):
            if args[0] == "mv":
                # git mv does not create the destination directory.
                os.makedirs(os.path.dirname(os.path.join(repo, args[-1])), exist_ok=True)
            return sp.run(["git", "-C", repo] + list(args), check=True,
                          capture_output=True, text=True, env=env).stdout

        def write(rel, content):
            path = os.path.join(repo, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(content)

        clean_json = '{"ErrorCount": 0, "IssueCount": 0, "TimingIssuesCount": 0}\n'

        def clean_txt_for(rel):
            # Each report gets a distinct BODY, not just a distinct path line.
            # With identical files, git's rename detection pairs the deleted
            # report with whichever added one it likes, and the R100 rule
            # below then skips the wrong path; with bodies that differ only in
            # one line the pairing still depends on git's similarity scoring
            # (Removed vs Cafe scored ~93%). Eight lines keyed on the path's
            # hash keep every pair well under the 50% rename threshold.
            digest = hashlib.sha1(rel.encode("utf-8")).hexdigest()
            body = "".join("%s %d %s\n" % (digest, i, rel) for i in range(8))
            return "%s\nreport for %s\n%s" % (SUCCESS_PATTERNS[0], rel, body)

        def write_report(rel, suffix=""):
            write(rel, clean_txt_for(rel) + suffix)
        git("init", "-q", "-b", "base")
        write_report("AlpacaCore/conformu/Vendor/Model/Linux-arm64.txt")
        write_report("AlpacaCore/conformu/Vendor/Renamed/Linux-arm64.txt")
        write_report("AlpacaCore/conformu/Vendor/Edited/Linux-arm64.txt")
        write_report("AlpacaCore/conformu/Vendor/Removed/Linux-arm64.txt")
        write_report("AlpacaCore/conformu/Vendor/OnBase/Linux-arm64.txt")
        write_report("docs/moved-in.txt")
        write("README.md", "base\n")
        git("add", "-A")
        git("commit", "-q", "-m", "base")
        git("checkout", "-q", "-b", "topic")
        # The base branch moves on AFTER the topic branched: a report
        # MODIFIED there must NOT be attributed to the topic, which is what
        # the merge-base (rather than a plain diff against the base tip)
        # buys. It has to already exist at the fork point and be edited here,
        # not merely added here (issue #512): an added-then-diffed-from-tip
        # report shows as a DELETION in a base-tip diff (present on the base
        # tip, absent from the topic tip that never saw the commit that added
        # it) and --diff-filter=d already excludes deletions regardless of
        # whether the diff started from the tip or the merge-base -- so that
        # shape could never fail even with the merge-base logic broken. A
        # modification instead diffs as an M either way: excluded correctly
        # from the merge-base (unchanged there) but wrongly INCLUDED from a
        # plain base-tip diff (different content), which is what gives this
        # case something to actually catch.
        git("checkout", "-q", "base")
        write_report("AlpacaCore/conformu/Vendor/OnBase/Linux-arm64.txt", "changed on base\n")
        git("add", "-A")
        git("commit", "-q", "-m", "base moves on")
        git("checkout", "-q", "topic")

        real_cwd = os.getcwd()
        os.chdir(repo)
        # Git detects renames by default (diff.renames=true since 2.9), which
        # would keep the R100 cases green even with the explicit
        # --find-renames dropped from the diff command. Turn the default off
        # for the child git so the flag is what the rename cases exercise.
        saved_params = os.environ.get("GIT_CONFIG_PARAMETERS")
        os.environ["GIT_CONFIG_PARAMETERS"] = "'diff.renames=false'"
        try:
            check("changed_conformu_files is empty when nothing changed",
                  changed_conformu_files("base") == [])
            check("main() passes with nothing to check", main(["base"]) == 0)

            write_report("AlpacaCore/conformu/Vendor/Model/Linux-arm64.txt", "modified\n")
            write("AlpacaCore/conformu/Vendor/Added/Linux-arm64.json", clean_json)
            write("AlpacaHTTP/conformu/protocol.txt",
                  "%s\n" % SUCCESS_PATTERNS[1])
            write("AlpacaCore/conformu/Vendor/README.md", "not a report\n")
            write("docs/conformu-notes.txt", "outside the prefixes\n")
            write_report("AlpacaCore/conformu/Vendor/Café/Linux-arm64.txt")
            git("mv", "AlpacaCore/conformu/Vendor/Renamed/Linux-arm64.txt",
                "AlpacaCore/conformu/Vendor/RenamedTo/Linux-arm64.txt")
            git("mv", "AlpacaCore/conformu/Vendor/Edited/Linux-arm64.txt",
                "AlpacaCore/conformu/Vendor/EditedTo/Linux-arm64.txt")
            write("AlpacaCore/conformu/Vendor/EditedTo/Linux-arm64.txt",
                  clean_txt_for("AlpacaCore/conformu/Vendor/Edited/Linux-arm64.txt") + "edited\n")
            git("mv", "docs/moved-in.txt", "AlpacaCore/conformu/Vendor/MovedIn/Linux-arm64.txt")
            git("rm", "-q", "AlpacaCore/conformu/Vendor/Removed/Linux-arm64.txt")
            git("add", "-A")
            git("commit", "-q", "-m", "topic")

            files = changed_conformu_files("base")
            expected = [
                "AlpacaCore/conformu/Vendor/Added/Linux-arm64.json",
                "AlpacaCore/conformu/Vendor/Café/Linux-arm64.txt",
                "AlpacaCore/conformu/Vendor/EditedTo/Linux-arm64.txt",
                "AlpacaCore/conformu/Vendor/Model/Linux-arm64.txt",
                "AlpacaCore/conformu/Vendor/MovedIn/Linux-arm64.txt",
                "AlpacaHTTP/conformu/protocol.txt",
            ]
            check("changed_conformu_files reports added, modified, edited-rename, "
                  "moved-in and non-ASCII reports under both prefixes",
                  sorted(files) == expected)
            check("changed_conformu_files skips a pure rename inside the prefixes",
                  not any("RenamedTo" in f for f in files))
            check("changed_conformu_files skips a deleted report",
                  not any("Removed" in f for f in files))
            check("changed_conformu_files skips a non-report extension under the prefix",
                  not any(f.endswith("README.md") for f in files))
            check("changed_conformu_files skips a .txt outside the prefixes",
                  not any(f.startswith("docs/") for f in files))
            check("changed_conformu_files diffs from the merge-base, not the base tip",
                  not any("OnBase" in f for f in files))

            # The wiring: every report above is clean, so main() passes; one
            # bad report of each kind then fails it.
            check("main() passes when every changed report is clean",
                  main(["base"]) == 0)
            write("AlpacaCore/conformu/Vendor/Added/Linux-arm64.json",
                  '{"ErrorCount": 1, "IssueCount": 0, "TimingIssuesCount": 0}\n')
            git("commit", "-q", "-am", "bad json")
            check("main() FAILS when a changed JSON report has ErrorCount=1",
                  main(["base"]) == 1)
            write("AlpacaCore/conformu/Vendor/Added/Linux-arm64.json", clean_json)
            write("AlpacaHTTP/conformu/protocol.txt", "no success line here\n")
            git("commit", "-q", "-am", "bad text")
            check("main() FAILS when a changed text report lacks the success line",
                  main(["base"]) == 1)
            import contextlib
            import io
            with contextlib.redirect_stderr(io.StringIO()):
                check("main() rejects a missing base-ref argument", main([]) == 2)
        finally:
            os.chdir(real_cwd)
            if saved_params is None:
                del os.environ["GIT_CONFIG_PARAMETERS"]
            else:
                os.environ["GIT_CONFIG_PARAMETERS"] = saved_params

    failed = [name for name, ok in checks if not ok]
    for name, ok in checks:
        print("[%s] %s" % ("PASS" if ok else "FAIL", name))
    if failed:
        print("\n%d/%d self-test(s) failed." % (len(failed), len(checks)))
        return 1
    print("\nAll %d self-test(s) passed." % len(checks))
    return 0


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        sys.exit(self_test())
    sys.exit(main())
