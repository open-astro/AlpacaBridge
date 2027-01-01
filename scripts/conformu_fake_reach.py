#!/usr/bin/env python3
"""Select the fake ConformU matrix, or check the workflow paths against the run list (#4176).

Run from the repository root. The PR job writes changed.txt under RUNNER_TEMP.
Without a list (nightly or manual dispatch), every active row runs.
"""

import argparse
import csv
import json
import os
import re
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_contract_sweep import comment_only_change

WORKFLOW = Path(".github/workflows/conformu-fake.yml")
RUNS = Path("scripts/conformu_fake_runs.tsv")
SOURCES = "AlpacaCore/src/vendors/"
HEADERS = "AlpacaCore/include/alpacacore/vendor/"
TESTS = "AlpacaCore/tests/"

BUILT_BY = {"ifr": ["IOPTRON"], "iguider": ["IOPTRON"], "altair": ["TOUPTEK", "ALTAIR"]}
# A row whose driver another vendor's option builds: the iOptron iCAM is the Player One camera driver
# (register_playerone_camera_factories() in playerone_catalog.cpp), so that row builds and is reached by Player One.
# The SV241 Pro power box and the SV242 focuser are their own options, apart from the SVBONY camera SDK.
ROW_BUILT_BY = {
    ("ioptron", "camera"): ["PLAYERONE"],
    ("svbony", "switch"): ["SVBONY_POWER"],
    ("svbony", "focuser"): ["SVBONY_FOCUSER"],
}
ROW_SOURCE_DIRS = {("ioptron", "camera"): ["ioptron", "playerone"]}
# Vendors whose build requires libgpiod >= 2.0, which the runner's apt does not ship (iOptron's is optional).
NEEDS_GPIOD = {"zwo"}
# The iMate and StellaVita switch rows build their power box only with libgpiod; the vendor's other rows (the
# ToupTek thermal switch among them) do not. Keyed on the row's fake.
NEEDS_GPIOD_FAKES = {"fake_ioptron_gpio.h", "fake_touptek_powerbox_sdk.h"}
# Vendors that link the bundled libgphoto2 (scripts/build_bundled_gphoto.sh), never the distro's.
NEEDS_GPHOTO = {"gphoto"}
SOURCE_DIRS = {"ifr": ["ioptron"], "iguider": ["ioptron"], "altair": ["altair", "touptek"]}
# Test files that serve one vendor's rows only, beside its fake_<vendor>_*.h headers, or a few vendors' (a
# tuple). A fake_*.h that is not named for a vendor counts as the vendor of the run row that names it:
# fake_mount_server.h serves the ZWO, Celestron, SynScan and OnStep rows, so a change to it selects those
# rows only by the row's own fake name.
VENDOR_FILES = {"AlpacaCore/tests/onstep_controller_model.h": "onstep",
                "AlpacaCore/tests/conformu_telescope_factories.h": ("ioptron", "synscan", "celestron", "bisque", "zwo",
                                                                    "onstep", "remotealpaca"),
                "AlpacaCore/tests/fake_mount_motion_model.h": ("ioptron", "synscan", "celestron", "bisque", "zwo",
                                                               "onstep", "remotealpaca", "rainbowastro"),
                "AlpacaCore/tests/nexstar_hc_wire.h": ("synscan", "celestron"),
                "AlpacaCore/tests/conformu_skywatcher_factory.h": "skywatcher",
                "AlpacaCore/tests/skywatcher_fake_clock.h": "skywatcher",
                "AlpacaCore/tests/locked_iguider_v4l2.h": "ioptron",
                "AlpacaCore/tests/locked_gphoto_sdk.h": "gphoto",
                "AlpacaCore/tests/fake_raw_decoder.h": "gphoto",
                "AlpacaCore/tests/locked_qhy_sdk.h": "qhy",
                "AlpacaCore/tests/locked_touptek_sdk.h": "touptek",
                "AlpacaCore/tests/fake_timed_completion.h": ("qhy", "playerone", "svbony", "remotealpaca"),
                "AlpacaCore/tests/fake_gpio_line_backend.h": ("ioptron", "touptek"),
                "scripts/build_bundled_gphoto.sh": "gphoto",
                "AlpacaCore/tests/conformu_observingconditions_factories.h": ("remotealpaca", "weewx", "openweather",
                                                                              "openmeteo", "jackery"),
                "AlpacaCore/tests/locked_jackery_ble.h": "jackery",
                "AlpacaCore/tests/conformu_dome_factories.h": "remotealpaca",
                "AlpacaCore/tests/alpaca_upstream_script.h": "remotealpaca",
                "AlpacaCore/tests/zwo_asiair_stubs.cpp": "zwo"}
CELESTRON_TEST_INPUTS = {
    "AlpacaCore/tests/fake_celestron_focuser.h": ("focuser", "fake_celestron_focuser.h"),
    "AlpacaCore/tests/fake_celestron_dew_heater.h": ("switch", "fake_celestron_dew_heater.h"),
    "AlpacaCore/tests/fake_celestron_cgx_mount.h": ("telescope", None),
    "AlpacaCore/tests/fake_celestron_aux_tcp_adapter.h": ("telescope", "fake_celestron_aux_tcp_adapter.h"),
    "AlpacaCore/tests/fake_celestron_handset.h": ("telescope", "fake_mount_server.h"),
    "AlpacaCore/tests/cgx_motion_bridge.h": ("telescope", None),
}


def file_vendors(path):
    owners = VENDOR_FILES.get(path, ())
    return (owners,) if isinstance(owners, str) else owners


@dataclass(frozen=True)
class Row:
    vendor: str
    device: str
    fake: str
    status: str
    report: str

    @property
    def dirs(self):
        return ROW_SOURCE_DIRS.get((self.vendor, self.device), SOURCE_DIRS.get(self.vendor, [self.vendor]))

    def matches(self, path):
        if path in CELESTRON_TEST_INPUTS:
            device, fake = CELESTRON_TEST_INPUTS[path]
            return self.vendor == "celestron" and self.device == device and (fake is None or self.fake == fake)
        if path == TESTS + self.fake or (self.report != "-" and path.startswith(self.report.rsplit("/", 1)[0] + "/")):
            return True
        owners = file_vendors(path)
        return any(d in owners or path.startswith((SOURCES + d + "/", HEADERS + d + "/", TESTS + "fake_" + d + "_"))
                   for d in self.dirs)

    def matrix_entry(self):
        key = f"{self.vendor}/{self.device}/{self.fake}"
        options = ROW_BUILT_BY.get((self.vendor, self.device), BUILT_BY.get(self.vendor, [self.vendor.upper()]))
        legacy = key == "skywatcher/telescope/fake_skywatcher_mount.h"
        return {
            "key": key,
            "options": " ".join(f"-DALPACACORE_ENABLE_{o}=ON" for o in options),
            "slug": self.vendor if legacy else f"{self.vendor}-{self.device}-{self.fake.removesuffix('.h')}",
            "gpiod": self.vendor in NEEDS_GPIOD or self.fake in NEEDS_GPIOD_FAKES,
            "gphoto": self.vendor in NEEDS_GPHOTO,
        }


def parse_rows(text):
    lines = (line for line in text.splitlines() if line.strip() and not line.startswith("#"))
    return [Row(r["vendor"], r["deviceType"], r["fakeHeader"], r["status"], r["reportPath"])
            for r in csv.DictReader(lines, delimiter="\t", quoting=csv.QUOTE_NONE)]


def path_filter(workflow):
    """Read the workflow's literal paths and star globs. Only ** crosses a directory boundary."""
    patterns = {}
    inside = False
    for line in workflow.splitlines():
        item = line.partition("#")[0].strip()
        if not item:
            continue
        if not inside:
            inside = item == "paths:"
        elif item.startswith("- "):
            glob = item[2:].strip().strip("\"'")
            parts = re.split(r"(\*\*|\*)", glob)
            patterns[glob] = re.compile("".join(".*" if p == "**" else "[^/]*" if p == "*" else re.escape(p)
                                                for p in parts))
        else:
            break
    if not patterns:
        raise ValueError(f"No pull request paths found in {WORKFLOW}")
    return patterns


def vendor_specific(path):
    return (path in VENDOR_FILES or path in CELESTRON_TEST_INPUTS
            or path.startswith((SOURCES, HEADERS, "AlpacaCore/conformu/"))
            or (path.startswith(TESTS + "fake_") and path not in {TESTS + "fake_pty_write.h", TESTS + "fake_task_clock.h"}))


def select_rows(rows, patterns, changed, read):
    """Keep run-list order. A listed shared input reaches the entire matrix."""
    active = [row for row in rows if row.status == "run"]
    if changed is None:
        return [row.matrix_entry() for row in active]
    selected = set()
    for path in changed:
        if not any(pattern.fullmatch(path) for pattern in patterns.values()):
            continue
        if path.endswith((".h", ".hpp", ".c", ".cc", ".cpp")) and comment_only_change(
                read("HEAD^1", path), read("HEAD", path)):
            continue
        if not vendor_specific(path):
            return [row.matrix_entry() for row in active]
        selected.update(row for row in active if row.matches(path))
    return [row.matrix_entry() for row in active if row in selected]


def table_errors(tracked):
    """Check even entries that no active row currently uses."""
    vendors = set(BUILT_BY) | set(SOURCE_DIRS) | NEEDS_GPIOD | NEEDS_GPHOTO
    vendors.update(v for v, _ in ROW_BUILT_BY.keys() | ROW_SOURCE_DIRS.keys())
    dirs = {d for v in vendors for d in SOURCE_DIRS.get(v, [v])}
    dirs.update(d for mapped in ROW_SOURCE_DIRS.values() for d in mapped)
    dirs.update(d for path in VENDOR_FILES for d in file_vendors(path))
    for d in dirs:
        if not any(path.startswith(SOURCES + d + "/") for path in tracked):
            yield f"Missing vendor directory: {SOURCES}{d}"

    inputs = VENDOR_FILES.keys() | CELESTRON_TEST_INPUTS.keys()
    inputs.update(TESTS + fake for fake in NEEDS_GPIOD_FAKES)
    inputs.update(TESTS + fake for _, fake in CELESTRON_TEST_INPUTS.values() if fake)
    for path in inputs - tracked:
        yield f"Missing table input: {path}"


def check(rows, patterns, tracked):
    errors = list(table_errors(tracked))
    listed = set()
    for glob, pattern in patterns.items():
        matches = set(filter(pattern.fullmatch, tracked))
        if not matches:
            errors.append(f"{WORKFLOW}: {glob} matches no tracked file")
        listed.update(matches)

    active = [row for row in rows if row.status == "run"]
    for d in {d for row in active for d in row.dirs}:
        for tree in (SOURCES + d + "/", HEADERS + d + "/"):
            files = {p for p in tracked if p.startswith(tree)}
            if not files:
                errors.append(f"Missing directory: {tree}")
            elif not files <= listed:
                errors.append(f"Uncovered tree: {tree} (including {min(files - listed)})")
    for path in {p for row in active for p in (TESTS + row.fake, row.report)} - listed:
        errors.append(f"Uncovered run input: {path}")

    for path in listed:
        if vendor_specific(path) and not any(r.status in {"run", "pending"} and r.matches(path) for r in rows):
            errors.append(f"Listed vendor file selects no run or pending row: {path}")
    return sorted(errors)


def matrix_output(rows, patterns, runner_temp, read):
    """The GITHUB_OUTPUT line for the files in changed.txt under runner_temp (None when it is not set)."""
    changed = None
    if runner_temp is not None:
        listing = Path(runner_temp) / "changed.txt"
        if listing.exists():
            changed = listing.read_text(encoding="utf-8").splitlines()
    return "rows=" + json.dumps(select_rows(rows, patterns, changed, read))


def show(rev, path):
    result = subprocess.run(["git", "show", f"{rev}:{path}"], capture_output=True, text=True)
    return result.stdout if result.returncode == 0 else None


def self_test():
    rows = parse_rows("""vendor	deviceType	fakeHeader	status	reportPath
astroasis	focuser	fake_astroasis_hid.h	run	AlpacaCore/conformu/Astroasis/Fake/report.txt
ifr	focuser	fake_ioptron_ifr.h	run	AlpacaCore/conformu/iOptron/Fake/ifr.txt
iguider	camera	fake_iguider_v4l2.h	run	AlpacaCore/conformu/iOptron/Fake/iguider.txt
ioptron	camera	fake_playerone_sdk.h	run	AlpacaCore/conformu/iOptron/Fake/icam.txt
touptek	camera	fake_touptek_sdk.h	run	AlpacaCore/conformu/ToupTek/Fake/camera.txt
altair	camera	fake_touptek_sdk.h	run	AlpacaCore/conformu/Altair/Fake/camera.txt
celestron	focuser	fake_celestron_focuser.h	run	AlpacaCore/conformu/Celestron/Fake/focus.txt
celestron	switch	fake_celestron_dew_heater.h	run	AlpacaCore/conformu/Celestron/Fake/dew.txt
celestron	telescope	fake_mount_server.h	run	AlpacaCore/conformu/Celestron/Fake/hc.txt
celestron	telescope	fake_celestron_cgx_mount.h	run	AlpacaCore/conformu/Celestron/Fake/cgx.txt
celestron	telescope	fake_celestron_aux_tcp_adapter.h	run	AlpacaCore/conformu/Celestron/Fake/aux.txt
rainbowastro	telescope	fake_mount_server.h	pending	-
""")
    patterns = path_filter("""
on:
  pull_request:
    paths:
      - "AlpacaCore/src/vendors/**"
      - "AlpacaCore/include/alpacacore/vendor/**"
      - "AlpacaCore/tests/*.h"
      - "AlpacaCore/conformu/*/Fake/**"
      - "shared.h"
  schedule:
    - "ignored.h"
""")
    def read(rev, path):
        if path.endswith("comment.cpp"):
            return "int i; // " + rev
        return None

    def selected(paths):
        return [entry["key"] for entry in select_rows(rows, patterns, paths, read)]

    focus = "celestron/focuser/fake_celestron_focuser.h"
    dew = "celestron/switch/fake_celestron_dew_heater.h"
    handset = "celestron/telescope/fake_mount_server.h"
    aux = "celestron/telescope/fake_celestron_aux_tcp_adapter.h"
    mounts = [handset, "celestron/telescope/fake_celestron_cgx_mount.h", aux]
    astro = ["astroasis/focuser/fake_astroasis_hid.h"]
    icam = "ioptron/camera/fake_playerone_sdk.h"
    ioptron = ["ifr/focuser/fake_ioptron_ifr.h", "iguider/camera/fake_iguider_v4l2.h", icam]
    altair = "altair/camera/fake_touptek_sdk.h"
    touptek = ["touptek/camera/fake_touptek_sdk.h", altair]
    all_keys = astro + ioptron + touptek + [focus, dew] + mounts
    cases = [
        (None, all_keys),
        ([], []),
        (["ignored.h", "README.md", TESTS + "nested/fake_astroasis_hid.h"], []),
        (["shared.h"], all_keys),
        ([SOURCES + "astroasis/sub/driver.cpp"], astro),
        ([SOURCES + "astroasis/comment.cpp"], []),
        (["AlpacaCore/conformu/Astroasis/Fake/report.txt"], astro),
        ([HEADERS + "ioptron/sdk.h"], ioptron),
        ([SOURCES + "playerone/driver.cpp"], [icam]),
        ([TESTS + "fake_touptek_sdk.h"], touptek),
        ([SOURCES + "altair/driver.cpp"], [altair]),
        ([TESTS + "fake_celestron_focuser.h"], [focus]),
        ([TESTS + "fake_celestron_dew_heater.h"], [dew]),
        ([TESTS + "fake_celestron_cgx_mount.h"], mounts),
        ([TESTS + "fake_celestron_aux_tcp_adapter.h"], [aux]),
        ([TESTS + "fake_celestron_handset.h"], [handset]),
        ([TESTS + "cgx_motion_bridge.h"], mounts),
        ([TESTS + "fake_celestron_focuser.h", TESTS + "fake_celestron_handset.h"], [focus, handset]),
    ]
    failures = []
    for paths, expected in cases:
        actual = selected(paths)
        if actual != expected:
            failures.append(f"{paths}: expected {expected}, got {actual}")

    # The listing file main() reads, down to the one line GITHUB_OUTPUT takes. None: no changed.txt.
    astro_file = SOURCES + "astroasis/driver.cpp\n"
    listings = [(None, all_keys), ("", []), (astro_file, astro), ("\n", []), ("\n" + astro_file + "  \n\n", astro)]
    with tempfile.TemporaryDirectory() as temp:
        outputs = [("RUNNER_TEMP not set", matrix_output(rows, patterns, None, read), all_keys)]
        for text, expected in listings:
            if text is not None:
                (Path(temp) / "changed.txt").write_text(text, encoding="utf-8")
            outputs.append((f"changed.txt {text!r}", matrix_output(rows, patterns, temp, read), expected))
    for name, output, expected in outputs:
        prefix, _, value = output.partition("=")
        if prefix != "rows" or "\n" in output or [entry["key"] for entry in json.loads(value)] != expected:
            failures.append(f"{name}: expected one rows= line with {expected}, got {output!r}")

    # A cell that starts with a quote must not take in the rows after it.
    quoted = parse_rows("vendor\tdeviceType\tfakeHeader\tstatus\treportPath\treason\n"
                        "one\tfocuser\tfake_one.h\tpending\t-\t\"open quote\n"
                        "two\tfocuser\tfake_two.h\trun\treport.txt\t-\n")
    if [row.vendor for row in quoted] != ["one", "two"]:
        failures.append(f"A cell that starts with a quote hides rows: {quoted}")

    # A single broken checkout must report every kind of drift, even when other tables are incomplete.
    tracked = {SOURCES + "astroasis/a.cpp", HEADERS + "astroasis/b.h", TESTS + "fake_unknown.h",
               TESTS + "fake_rainbowastro_mount.h", TESTS + "fake_astroasis_hid.h", rows[0].report}
    broken = path_filter('paths:\n  - "AlpacaCore/tests/fake_*_mount.h"\n  - "AlpacaCore/tests/fake_unknown.h"\n  - "missing"')
    errors = "\n".join(check(rows, broken, tracked))
    for item in [SOURCES + "astroasis/", HEADERS + "astroasis/", TESTS + "fake_astroasis_hid.h",
                 rows[0].report, "missing matches no tracked file", "Missing table input: " + TESTS + "fake_celestron_focuser.h",
                 "Missing vendor directory: " + SOURCES + "ioptron", "selects no run or pending row: " + TESTS + "fake_unknown.h"]:
        if item not in errors:
            failures.append(f"Missed drift: {item}")
    if "fake_rainbowastro_mount.h" in errors:
        failures.append("A pending vendor is allowed")
    if failures:
        print("\n".join(failures), file=sys.stderr)
        return 1
    print(f"Fake ConformU reach OK ({len(cases)} selection cases, {len(outputs)} output cases, quoting and repository drift checks)")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--self-test", action="store_true")
    mode.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    rows = parse_rows(RUNS.read_text(encoding="utf-8"))
    patterns = path_filter(WORKFLOW.read_text(encoding="utf-8"))
    if args.check:
        tracked = set(subprocess.check_output(["git", "ls-files", "-z"], text=True).split("\0"))
        errors = check(rows, patterns, tracked)
        for error in errors:
            print(error, file=sys.stderr)
        return int(bool(errors))
    print(matrix_output(rows, patterns, os.environ.get("RUNNER_TEMP"), show))
    return 0


if __name__ == "__main__":
    sys.exit(main())
