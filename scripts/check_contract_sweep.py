#!/usr/bin/env python3
"""Contract-sweep registration gate (issue #571).

The cross-driver contract sweep (AlpacaCore/tests/contract_sweep.h +
test_contract_sweep.cpp) runs the ASCOM contract cases over one registry entry
per (vendor, device type) pair the server can construct, through a device-catalog
factory (AlpacaCore/src/vendors/*/*_catalog.cpp); the catalog constructs every pair now
and the router has no vendor arm left. Nothing else makes a new driver join
it: without this gate an 8th telescope driver inherits no contract coverage and
CI stays green, which is the failure the sweep exists to end.

Rules (a "constructed" pair is a router arm's pair, none left now; the catalog's pairs are
checked in C++ by the "Contract sweep - every available catalog descriptor has a
registry entry" case and its reverse in test_contract_sweep.cpp, which read
DeviceCatalog::describe() instead of parsing the *_catalog.cpp files):
  1. Every constructed (vendor, deviceType) pair has an
     `X(<vendor>_<devicetype>)` registry entry, or is in ALLOWLIST with a reason
     (UNSWEPT PAIR). Every create_* backend a router arm calls for a swept pair,
     and every create_* call in a catalog file, is called by some registry
     entry, or is in BACKEND_ALLOWLIST (UNSWEPT BACKEND). A router or registry
     construct the text parser does not follow fails (PARSER LIMIT).
     ALLOWLIST holds router pairs only: a catalog-built pair cannot be
     allow-listed, because the C++ cases that check it have no allow-list.
  2. A stale ALLOWLIST or BACKEND_ALLOWLIST entry fails: the pair or backend is
     now swept, or neither the router nor a catalog file constructs it any more.
  3. A registry entry whose pair the router does not construct fails (orphan),
     unless its vendor owns a catalog file (the C++ reverse case covers those),
     and one registered under a guard that does not name its vendor fails (the
     vendors-off build would sweep the wrong set).
     GUARD_OVERRIDE names the pairs the router itself builds under another
     vendor's flag.
  4. tests/CMakeLists.txt must define every ALPACACORE_* guard the registry uses
     for alpacacore_tests. Those macros are NOT inherited from the vendor
     targets (only AlpacaHTTP/CMakeLists.txt defines them, for the router), so a
     missing definition compiles the registry to zero entries and the sweep
     passes vacuously. Each ALPACACORE_ENABLE_<V> must sit inside
     `if(TARGET alpacacore_<v>)`.
  5. test_contract_sweep.cpp must be in the unconditional TEST_SOURCES list and
     must expand CONTRACT_SWEEP_ENTRIES.
  6. Snapshot adopters (decision 0010 rule 6): the Source column of every `adopted` row in the Adoption table of
     docs/adoption/0010-snapshot-served-state.md and the `source` of every kSnapshotAdopterRoster row in
     contract_sweep.h are the same set (SNAPSHOT ADOPTER UNSWEPT / SNAPSHOT ROSTER ROW NOT ADOPTED), and the roster
     ids and the X(<id>, ...) hooks of the CS3_* macros in test_contract_sweep.cpp are the same set
     (SNAPSHOT HOOK MISSING / SNAPSHOT HOOK NOT IN ROSTER). An empty table, roster or hook list fails.

Run from the repo root:  python3 scripts/check_contract_sweep.py
Self-test (literal fixtures, no repo state):  python3 scripts/check_contract_sweep.py --self-test
"""

from __future__ import annotations

import pathlib
import re
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent

ROUTER = "AlpacaHTTP/src/http/router.cpp"
REGISTRY = "AlpacaCore/tests/contract_sweep.h"
SWEEP_TEST = "AlpacaCore/tests/test_contract_sweep.cpp"
TESTS_CMAKE = "AlpacaCore/tests/CMakeLists.txt"
THIS_SCRIPT = "scripts/check_contract_sweep.py"
SNAPSHOT_ADR = "docs/adoption/0010-snapshot-served-state.md"

ROUTER_FUNCTION = "Router::register_device_from_config("

# (vendor, device_type) -> reason it has no registry entry yet. Empty: every pair
# the router constructs is swept. Adding one needs a reason a reviewer can weigh.
ALLOWLIST: dict[tuple[str, str], str] = {}

# Pairs the router builds under another vendor's build flag.
GUARD_OVERRIDE = {
    ("ioptron", "camera"): "PLAYERONE",  # iCAM cameras are rebadged Player One (playerone_catalog.cpp)
    ("iguider", "camera"): "IOPTRON",  # the iOptron iGuider guide camera's own catalog vendor (ioptron_catalog.cpp)
    ("ifr", "focuser"): "IOPTRON",  # the iOptron iFR focuser-rotator's own catalog vendor (ioptron_catalog.cpp)
    ("ifr", "rotator"): "IOPTRON",
}

# (vendor, device_type, factory) -> reason the router's factory has no registry entry. Empty: every
# backend a swept pair can construct is swept. Factory names are normalised (no _by_index suffix).
BACKEND_ALLOWLIST: dict[tuple[str, str, str], str] = {
    ("celestron", "switch", "create_celestron_dew_heater_switch_manual"): (
        "the same CelestronDewHeaterSwitchDriver the celestron_switch entry builds with "
        "create_celestron_dew_heater_switch(); the Manual flag only stops an empty portPath from auto-detecting "
        "at Connect (it refuses instead), which no swept member reaches before a connect"
    ),
}

FACTORY_RE = re.compile(r"::(?P<f>create_[a-z0-9_]+)\s*\(")
# The vendor id of a catalog file's key: DeviceKey{"<vendor>", DeviceType::X}.
DEVICE_KEY_VENDOR_RE = re.compile(r'\bDeviceKey\s*\{\s*"(?P<v>[^"]*)"')
# Constructs the text parsers cannot follow; seeing one is a failure, not a silent miss. The router
# function is read by regex for arms and factories (raw strings would corrupt strip_comments; a digit separator opens a
# phantom char literal there, which fails loudly as NO ROUTER ARMS FOUND); the registry header's guards are read from #if/#else/#endif only.
REGISTRY_PARSER_LIMITS = ((re.compile(r"^\s*#\s*elif\b", re.M), "#elif"),)
PARSER_LIMITS = (
    (re.compile(r'\bR"[^(\s]*\('), "a raw string literal"),
)

ARM_RE = re.compile(r'vendor\s*==\s*"(?P<v>[a-z0-9]+)"\s*&&\s*device_type_str\s*==\s*"(?P<t>[a-z0-9]+)"')
ENTRY_RE = re.compile(r"\bX\(\s*(?P<id>[a-z0-9]+_[a-z0-9]+(?:_[a-z0-9]+)*)\s*\)")
GUARD_TOKEN_RE = re.compile(r"ALPACACORE_[A-Z0-9_]+")

# open-astro#664: the catalog factories (AlpacaCore/src/vendors/<vendor>/<vendor>_catalog.cpp).
# Only their create_* calls are read here; their pairs come from DeviceCatalog::describe() in C++.
CATALOG_GLOB = "AlpacaCore/src/vendors/*/*_catalog.cpp"


def read_text(path: pathlib.Path) -> str:
    """A seam the self-test does not need: it points ROOT at a temp tree."""
    return path.read_text(encoding="utf-8", errors="replace")


def matching_brace(text: str, open_idx: int) -> int:
    """Index of the `}` closing the `{` at open_idx, skipping string and char
    literals and comments (the router body holds braces in both)."""
    depth = 0
    i = open_idx
    n = len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
            continue
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            i = n if j < 0 else j + 2
            continue
        if c in "\"'":
            quote = c
            i += 1
            while i < n and text[i] != quote:
                i += 2 if text[i] == "\\" else 1
            i += 1
            continue
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return -1


def strip_comments(text: str) -> str:
    """text with // and /* */ comments blanked (string/char literals kept, since
    the router arms are string comparisons). Length-preserving."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append("".join(ch if ch == "\n" else " " for ch in text[i:j]))
            i = j
        elif c in "\"'":
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        else:
            out.append(c)
            i += 1
    return "".join(out)


def comment_only_change(before: str | None, after: str | None) -> bool:
    """True when two versions of a C/C++ file differ only in comments or whitespace. None is a file that is
    absent on that side (added or deleted), which is never comment-only. The ConformU fake workflow's `runs`
    job uses it so a comment edit in a file its paths filter names runs no row.
    shortcut: raw string literals (R"(...)") are not parsed; the nightly run still runs every row."""
    if before is None or after is None:
        return False
    def code(text: str) -> list[str]:
        # Blanked comments leave trailing spaces and empty lines; a mid-line block comment that changes
        # length still reads as a change, which runs the rows (the safe side).
        return [line.rstrip() for line in strip_comments(text).splitlines() if line.strip()]
    return code(before) == code(after)


def router_function_parsed(router_text: str) -> bool:
    """Whether register_device_from_config() was found and its braces matched. Zero arms inside it is
    legitimate once every vendor is a catalog descriptor (open-astro#664 Part D, the last arm left in
    #1228); a function the parser cannot find or match is not."""
    text = strip_comments(router_text)
    start = text.find(ROUTER_FUNCTION)
    if start < 0:
        return False
    open_idx = text.find("{", text.find(")", start))
    return open_idx >= 0 and matching_brace(text, open_idx) >= 0


def router_pairs(router_text: str) -> set[tuple[str, str]]:
    """The (vendor, deviceType) arms inside register_device_from_config()."""
    router_text = strip_comments(router_text)
    start = router_text.find(ROUTER_FUNCTION)
    if start < 0:
        return set()
    open_idx = router_text.find("{", router_text.find(")", start))
    close_idx = matching_brace(router_text, open_idx)
    if open_idx < 0 or close_idx < 0:
        return set()
    body = router_text[open_idx:close_idx]
    return {(m.group("v"), m.group("t")) for m in ARM_RE.finditer(body)}


# Suffixes that select a construction mode of one driver (enumerated index, auto-detected port,
# observing site), not a different driver: create_x_telescope_auto/_with_site sweep as create_x_telescope.
FACTORY_VARIANT_SUFFIXES = ("_by_index", "_by_id", "_auto_network", "_auto", "_with_site")


ARM_TOKEN_RE = re.compile(r'\b(?:vendor|device_type_str)\s*[!=]=\s*"|"\s*[!=]=\s*(?:vendor|device_type_str)\b')


def unparsed_arm_findings(router_text: str) -> list[str]:
    """Every vendor / device_type_str comparison in the router function must be part of an arm
    ARM_RE consumed. A reversed-order or split condition would otherwise drop its pair from the
    gate without a word."""
    text = strip_comments(router_text)
    start = text.find(ROUTER_FUNCTION)
    if start < 0:
        return []
    open_idx = text.find("{", text.find(")", start))
    close_idx = matching_brace(text, open_idx)
    if open_idx < 0 or close_idx < 0:
        return []
    body = text[open_idx:close_idx]
    tokens = len(ARM_TOKEN_RE.findall(body))
    consumed = 2 * len(ARM_RE.findall(body))
    if tokens == consumed:
        return []
    return ["UNPARSED ROUTER ARM: %s %s has %d vendor/device_type_str comparisons but the arm parser "
            "consumed %d (it reads `vendor == \"x\" && device_type_str == \"y\"` only); an arm written any "
            "other way is invisible to this gate -- rewrite it in that form or teach ARM_RE"
            % (ROUTER, ROUTER_FUNCTION.rstrip("("), tokens, consumed)]


def normalise_factory(name: str) -> str:
    for suffix in FACTORY_VARIANT_SUFFIXES:
        if name.endswith(suffix):
            return name[: -len(suffix)]
    return name


def router_backends(router_text: str) -> dict[tuple[str, str], set[str]]:
    """(vendor, deviceType) -> the create_* factories its router arm calls, normalised."""
    router_text = strip_comments(router_text)
    start = router_text.find(ROUTER_FUNCTION)
    if start < 0:
        return {}
    open_idx = router_text.find("{", router_text.find(")", start))
    close_idx = matching_brace(router_text, open_idx)
    if open_idx < 0 or close_idx < 0:
        return {}
    body = router_text[open_idx:close_idx]
    out: dict[tuple[str, str], set[str]] = {}
    for m in ARM_RE.finditer(body):
        arm_open = body.find("{", body.find(")", m.end()))
        arm_close = matching_brace(body, arm_open)
        if arm_open < 0 or arm_close < 0:
            continue
        found = {normalise_factory(f.group("f")) for f in FACTORY_RE.finditer(body[arm_open:arm_close])}
        out.setdefault((m.group("v"), m.group("t")), set()).update(found)
    return out


def find_catalog_files(root: pathlib.Path) -> list[pathlib.Path]:
    """Every AlpacaCore/src/vendors/<vendor>/<vendor>_catalog.cpp under root, sorted."""
    return sorted(root.glob(CATALOG_GLOB))


def catalog_backends(file_texts: dict[str, str]) -> dict[str, set[str]]:
    """repo-relative path -> the create_* factories it calls, normalised."""
    return {path: {normalise_factory(f.group("f")) for f in FACTORY_RE.finditer(strip_comments(text))}
            for path, text in file_texts.items()}


def registry_factories(header_text: str, registered_ids: set[str]) -> set[str]:
    """The create_* factories called inside contract_entry_<id>() for each REGISTERED id.

    A factory that only appears in a function whose X(<id>) line was deleted, or in a
    helper outside any entry function, is not swept."""
    text = strip_comments(header_text)
    out: set[str] = set()
    for eid in registered_ids:
        m = re.search(r"\bcontract_entry_%s\s*\(\s*\)\s*\{" % re.escape(eid), text)
        if not m:
            continue
        close = matching_brace(text, m.end() - 1)
        if close < 0:
            continue
        out |= {normalise_factory(f.group("f")) for f in FACTORY_RE.finditer(text[m.end():close])}
    return out


def registry_entries(header_text: str) -> dict[str, set[str]]:
    """entry id -> the ALPACACORE_* guard tokens of the `#if` conditions that
    enclose its `#define CS_...(X)` list. Only the active (non-#else) branch of a
    condition counts; the #else twin is the empty list."""
    lines: list[str] = []
    buf = ""
    for raw in header_text.splitlines():
        if raw.rstrip().endswith("\\"):
            buf += raw.rstrip()[:-1] + " "
            continue
        lines.append(buf + raw)
        buf = ""
    if buf:
        lines.append(buf)

    entries: dict[str, set[str]] = {}
    stack: list[list] = []  # [tokens, in_else]
    for line in lines:
        s = line.strip()
        m = re.match(r"#\s*(if|ifdef|ifndef|else|endif|define)\b(.*)", s)
        if not m:
            continue
        kind, rest = m.group(1), m.group(2)
        if kind in ("if", "ifdef", "ifndef"):
            stack.append([set(GUARD_TOKEN_RE.findall(rest)), False])
        elif kind == "else" and stack:
            stack[-1][1] = True
        elif kind == "endif" and stack:
            stack.pop()
        elif kind == "define":
            dm = re.match(r"\s*CS_[A-Z0-9_]+\(X\)(.*)", rest)
            if not dm or any(in_else for _, in_else in stack):
                continue
            tokens: set[str] = set()
            for toks, _ in stack:
                tokens |= toks
            for em in ENTRY_RE.finditer(dm.group(1)):
                entries.setdefault(em.group("id"), set()).update(tokens)
    return entries


ROSTER_START_RE = re.compile(r"\bkSnapshotAdopterRoster\s*\[\s*\]\s*=\s*\{")
ROSTER_ROW_RE = re.compile(r'\{\s*"(?P<id>[^"]*)"\s*,\s*"[^"]*"\s*,\s*"(?P<src>[^"]*)"\s*\}')
HOOK_DEFINE_RE = re.compile(r"^#\s*define\s+CS3_[A-Z0-9_]+\(\s*X\s*\)(?P<body>.*)$", re.M)
HOOK_ID_RE = re.compile(r"\bX\(\s*(?P<id>[a-z0-9_]+)\s*,")


def adopted_sources(adr_text: str) -> set[str]:
    """Source column (backticks removed) of each `adopted` row in the ADR's `## Adoption` table."""
    out: set[str] = set()
    in_adoption = False
    source_at, state_at = 1, 2  # a table with no header row keeps the original layout
    for line in adr_text.splitlines():
        if line.startswith("## "):
            in_adoption = line.strip() == "## Adoption"
        if not in_adoption or not line.startswith("|"):
            continue
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if "Source" in cells and "State" in cells:
            source_at, state_at = cells.index("Source"), cells.index("State")
            continue
        if len(cells) > max(source_at, state_at) and cells[source_at].startswith("`") \
                and cells[source_at].endswith("`") and cells[state_at] == "adopted":
            out.add(cells[source_at][1:-1])
    return out


def snapshot_roster(header_text: str) -> dict[str, str]:
    """id -> source of each kSnapshotAdopterRoster row."""
    text = strip_comments(header_text)
    m = ROSTER_START_RE.search(text)
    if not m:
        return {}
    end = text.find("};", m.end())
    body = text[m.end():end if end >= 0 else len(text)]
    return {r.group("id"): r.group("src") for r in ROSTER_ROW_RE.finditer(body)}


def snapshot_hook_ids(sweep_text: str) -> set[str]:
    """The adopter ids in the single-line `#define CS3_<VENDOR>(X) X(<id>, ...)` hook lists."""
    ids: set[str] = set()
    for m in HOOK_DEFINE_RE.finditer(strip_comments(sweep_text)):
        ids.update(h.group("id") for h in HOOK_ID_RE.finditer(m.group("body")))
    return ids


def snapshot_findings(adr_text: str, header_text: str, sweep_text: str) -> list[str]:
    failures: list[str] = []
    adopted = adopted_sources(adr_text)
    roster = snapshot_roster(header_text)
    hooks = snapshot_hook_ids(sweep_text)
    if not adopted:
        failures.append("EMPTY SNAPSHOT ADOPTION TABLE: no `adopted` row parsed from the Adoption table in %s"
                        % SNAPSHOT_ADR)
    if not roster:
        failures.append("EMPTY SNAPSHOT ROSTER: no kSnapshotAdopterRoster row parsed from %s" % REGISTRY)
    if not hooks:
        failures.append("EMPTY SNAPSHOT HOOKS: no CS3_*(X) X(<id>, ...) hook parsed from %s" % SWEEP_TEST)
    roster_sources = set(roster.values())
    for src in sorted(adopted - roster_sources):
        failures.append("SNAPSHOT ADOPTER UNSWEPT: %s is `adopted` in %s but kSnapshotAdopterRoster (%s) has no "
                        "row for it" % (src, SNAPSHOT_ADR, REGISTRY))
    for src in sorted(roster_sources - adopted):
        failures.append("SNAPSHOT ROSTER ROW NOT ADOPTED: kSnapshotAdopterRoster lists %s but %s has no `adopted` "
                        "row for it" % (src, SNAPSHOT_ADR))
    for rid in sorted(set(roster) - hooks):
        failures.append("SNAPSHOT HOOK MISSING: kSnapshotAdopterRoster row %s has no X(%s, ...) hook in %s"
                        % (rid, rid, SWEEP_TEST))
    for rid in sorted(hooks - set(roster)):
        failures.append("SNAPSHOT HOOK NOT IN ROSTER: %s has a hook in %s but no kSnapshotAdopterRoster row"
                        % (rid, SWEEP_TEST))
    return failures


def cmake_defined_guards(cmake_text: str) -> dict[str, set[str]]:
    """guard token -> the set of `if(TARGET alpacacore_<x>)` block names it is
    defined in for alpacacore_tests ('' when defined outside any such block)."""
    defs: dict[str, set[str]] = {}
    pat = re.compile(r"target_compile_definitions\(\s*alpacacore_tests\s+PRIVATE\s+(ALPACACORE_[A-Z0-9_]+)\s*\)")
    blocks = [(m.start(), m.end(), m.group(1)) for m in re.finditer(
        r"if\(\s*TARGET\s+alpacacore_([a-z0-9]+)[^)]*\)(?P<body>.*?)\nendif\(\)", cmake_text, re.S)]
    for m in pat.finditer(cmake_text):
        owners = {name for start, end, name in blocks if start <= m.start() < end}
        defs.setdefault(m.group(1), set()).update(owners or {""})
    return defs


def check(root: pathlib.Path) -> list[str]:
    failures: list[str] = []

    def load(rel: str) -> str | None:
        p = root / rel
        if not p.exists():
            failures.append("MISSING FILE: %s" % rel)
            return None
        return read_text(p)

    router_text = load(ROUTER)
    header_text = load(REGISTRY)
    cmake_text = load(TESTS_CMAKE)
    sweep_text = load(SWEEP_TEST)
    adr_text = load(SNAPSHOT_ADR)
    if (router_text is None or header_text is None or cmake_text is None or sweep_text is None
            or adr_text is None):
        return failures

    pairs = router_pairs(router_text)
    if not pairs and not router_function_parsed(router_text):
        failures.append("NO ROUTER ARMS FOUND in %s (%s): the parser is broken or the function moved"
                        % (ROUTER, ROUTER_FUNCTION))
    failures.extend(unparsed_arm_findings(router_text))
    entries = registry_entries(header_text)
    if not entries:
        failures.append("EMPTY REGISTRY: no X(<vendor>_<type>) entries parsed from %s" % REGISTRY)
    # An id is <vendor>_<devicetype>[_<backend>]: a third segment is a second backend of the same pair.
    entry_pairs: dict[tuple[str, str], list[str]] = {}
    for eid in entries:
        vendor, dtype = eid.split("_")[:2]
        entry_pairs.setdefault((vendor, dtype), []).append(eid)

    # open-astro#664: the catalog factories. Only their create_* calls are read; the catalog's pairs are
    # checked in C++ (module docstring). A vendor that owns a catalog file is named by the file's path.
    catalog_file_texts = {p.relative_to(root).as_posix(): read_text(p) for p in find_catalog_files(root)}
    cat_backends_by_file = catalog_backends(catalog_file_texts)
    catalog_vendors = {pathlib.PurePosixPath(path).parent.name for path in catalog_file_texts}
    # The vendor comes from the directory name; the ORPHAN ENTRY exemption below trusts it, so the
    # file's own DeviceKey vendor ids must agree, or the exemption would go to the wrong vendor.
    for path, text in sorted(catalog_file_texts.items()):
        dir_vendor = pathlib.PurePosixPath(path).parent.name
        key_vendors = {m.group("v") for m in DEVICE_KEY_VENDOR_RE.finditer(strip_comments(text))}
        # A pair built under another vendor's flag (GUARD_OVERRIDE) has its factory in that vendor's file.
        hosted = {pair[0] for pair, flag in GUARD_OVERRIDE.items() if flag.lower() == dir_vendor}
        if not key_vendors:
            failures.append("CATALOG VENDOR UNVERIFIED: %s has no DeviceKey{\"<vendor>\", ...} literal, so its "
                            "directory vendor %s cannot be checked; write the key as a literal" % (path, dir_vendor))
        for key_vendor in sorted(key_vendors - {dir_vendor} - hosted):
            failures.append("CATALOG VENDOR MISMATCH: %s sits in the %s directory but declares DeviceKey vendor "
                            "%s" % (path, dir_vendor, key_vendor))

    # 1 + 2: coverage and stale allow-list.
    for pair in sorted(pairs):
        covered = pair in entry_pairs
        allowed = pair in ALLOWLIST
        if not covered and not allowed:
            failures.append(
                "UNSWEPT PAIR: the router constructs %s/%s but %s has no X(%s_%s) entry and it is not in "
                "ALLOWLIST. Add a registry entry (contract_entry_%s_%s + the CS_ list) or allow-list it "
                "with a reason in %s." % (pair[0], pair[1], REGISTRY, pair[0], pair[1], pair[0], pair[1],
                                          THIS_SCRIPT))
        if covered and allowed:
            failures.append(
                "STALE ALLOWLIST ENTRY: %s/%s is now in the registry -- remove ('%s', '%s') from ALLOWLIST in %s"
                % (pair[0], pair[1], pair[0], pair[1], THIS_SCRIPT))
    for pair in sorted(set(ALLOWLIST) - pairs):
        failures.append(
            "STALE ALLOWLIST ENTRY: %s/%s is no longer constructed -- remove ('%s', '%s') from "
            "ALLOWLIST in %s" % (pair[0], pair[1], pair[0], pair[1], THIS_SCRIPT))

    # 2b: every backend factory a swept pair can construct has a registry entry that calls it.
    have = registry_factories(header_text, set(entries))
    for pair, want in sorted(router_backends(router_text).items()):
        if pair not in entry_pairs:
            continue  # the pair-level check above owns this
        for fac in sorted(want):
            key = (pair[0], pair[1], fac)
            if fac not in have and key not in BACKEND_ALLOWLIST:
                failures.append(
                    "UNSWEPT BACKEND: the router's %s/%s arm constructs %s but no registry entry calls it. Add an "
                    "entry (its id must start %s_%s) or allow-list ('%s', '%s', '%s') with a reason in %s."
                    % (pair[0], pair[1], fac, pair[0], pair[1], pair[0], pair[1], fac, THIS_SCRIPT))
            if fac in have and key in BACKEND_ALLOWLIST:
                failures.append(
                    "STALE ALLOWLIST ENTRY: %s/%s %s is now swept -- remove %r from BACKEND_ALLOWLIST in %s"
                    % (pair[0], pair[1], fac, key, THIS_SCRIPT))
    # A catalog file names no pair here, so its backends are matched by the file's vendor and the
    # factory name; the allow-list key's device type is not checked.
    catalog_allowed = {(key[0], key[2]): key for key in BACKEND_ALLOWLIST}
    for path, want in sorted(cat_backends_by_file.items()):
        vendor = pathlib.PurePosixPath(path).parent.name
        for fac in sorted(want):
            key = catalog_allowed.get((vendor, fac))
            if fac not in have and key is None:
                failures.append(
                    "UNSWEPT BACKEND: %s constructs %s but no registry entry calls it. Add an entry or "
                    "allow-list ('%s', <devicetype>, '%s') with a reason in %s."
                    % (path, fac, vendor, fac, THIS_SCRIPT))
            if fac in have and key is not None:
                failures.append(
                    "STALE ALLOWLIST ENTRY: %s is now swept -- remove %r from BACKEND_ALLOWLIST in %s"
                    % (fac, key, THIS_SCRIPT))
    known = {(v, t, f) for (v, t), fs in router_backends(router_text).items() for f in fs}
    catalog_facs = {(pathlib.PurePosixPath(path).parent.name, fac)
                    for path, facs in cat_backends_by_file.items() for fac in facs}
    known |= {key for key in BACKEND_ALLOWLIST if (key[0], key[2]) in catalog_facs}
    for key in sorted(set(BACKEND_ALLOWLIST) - known):
        failures.append(
            "STALE ALLOWLIST ENTRY: %s/%s %s is no longer constructed -- remove %r from "
            "BACKEND_ALLOWLIST in %s" % (key[0], key[1], key[2], key, THIS_SCRIPT))
    fn_start = router_text.find(ROUTER_FUNCTION)
    fn_open = router_text.find("{", router_text.find(")", fn_start)) if fn_start >= 0 else -1
    fn_close = matching_brace(router_text, fn_open) if fn_open >= 0 else -1
    fn_body = router_text[fn_open:fn_close] if 0 <= fn_open < fn_close else ""
    for rx, what in REGISTRY_PARSER_LIMITS:
        if rx.search(header_text):
            failures.append("PARSER LIMIT: %s contains %s, which registry_entries() does not follow; teach the "
                            "parser before relying on the gate" % (REGISTRY, what))
    for rx, what in PARSER_LIMITS:
        if rx.search(fn_body):
            failures.append("PARSER LIMIT: %s contains %s, which this script's text parser does not follow; "
                            "teach the parser before relying on the gate" % (ROUTER + " " + ROUTER_FUNCTION.rstrip("("), what))

    # 3: orphan entries and guard/vendor mismatch.
    for eid, pair in sorted((eid, pair) for pair, ids in entry_pairs.items() for eid in ids):
        if pairs and pair not in pairs and pair[0] not in catalog_vendors:
            failures.append("ORPHAN ENTRY: %s is in the registry but the router does not construct %s/%s and "
                            "%s owns no catalog file" % (eid, pair[0], pair[1], pair[0]))
        want = "ALPACACORE_ENABLE_" + GUARD_OVERRIDE.get(pair, pair[0].upper())
        if want not in entries[eid]:
            failures.append(
                "GUARD MISMATCH: %s must sit under a condition naming %s (found %s), so a vendors-off build "
                "sweeps only the drivers it has" % (eid, want, sorted(entries[eid]) or "no guard"))

    # 4: the guards must be defined for alpacacore_tests.
    defs = cmake_defined_guards(cmake_text)
    used = set()
    for toks in entries.values():
        used |= toks
    for tok in sorted(used):
        if tok not in defs:
            failures.append(
                "GUARD NOT DEFINED FOR TESTS: %s guards registry entries but %s never runs "
                "target_compile_definitions(alpacacore_tests PRIVATE %s), so the registry compiles to nothing "
                "and the sweep passes vacuously" % (tok, TESTS_CMAKE, tok))
        elif tok.startswith("ALPACACORE_ENABLE_"):
            owner = tok[len("ALPACACORE_ENABLE_"):].lower()
            if owner not in defs[tok]:
                failures.append(
                    "GUARD DEFINED OUTSIDE ITS TARGET: %s must be defined inside if(TARGET alpacacore_%s) in %s "
                    "(found in %s)" % (tok, owner, TESTS_CMAKE, sorted(defs[tok])))

    # 5: the sweep source is compiled unconditionally and expands the registry.
    m = re.search(r"set\(\s*TEST_SOURCES(.*?)\n\)", cmake_text, re.S)
    if not m or "test_contract_sweep.cpp" not in m.group(1):
        failures.append("SWEEP NOT COMPILED: test_contract_sweep.cpp must be listed in the unconditional "
                        "TEST_SOURCES block of %s" % TESTS_CMAKE)
    if "CONTRACT_SWEEP_ENTRIES(" not in sweep_text:
        failures.append("SWEEP DOES NOT EXPAND THE REGISTRY: %s never uses CONTRACT_SWEEP_ENTRIES(...)" % SWEEP_TEST)

    # 6: the snapshot adopter roster agrees with the ADR table and the hooks.
    failures.extend(snapshot_findings(adr_text, header_text, sweep_text))

    return failures


def main() -> int:
    failures = check(ROOT)
    if failures:
        print("Contract-sweep registration check failed:\n")
        for f in failures:
            print("  " + f)
        print("\n%d finding(s)." % len(failures))
        return 1
    pairs = router_pairs(read_text(ROOT / ROUTER))
    print("Contract-sweep registration OK -- %d router pairs and %d catalog files checked, "
          "%d allow-listed as not-yet-swept." % (len(pairs), len(find_catalog_files(ROOT)), len(ALLOWLIST)))
    return 0


# ---------------------------------------------------------------------------
# Self-test (ADR 0003): literal fixtures, one per rule, plus a main-shaped run.
# ---------------------------------------------------------------------------

FIX_ROUTER = '''
bool Router::register_device_from_config(const nlohmann::json& config, std::string& error) {
    if (vendor == "bisque" && device_type_str == "telescope") {
        std::string s = "{ not a brace }";
        auto d = alpacacore::vendor::bisque::create_bisque_telescope_with_site(1);
        return true;
    }
    if (vendor == "gemini" && device_type_str == "switch") {
        // vendor == "ghost" && device_type_str == "comment"  { unbalanced in a comment
        auto h = alpacacore::vendor::gemini::create_gemini_pdh_switch_by_index(2, 0);
        return true;
    }
    if (vendor == "ioptron" && device_type_str == "camera") {
        return true;
    }
    return false;
}
bool Router::other() {
    if (vendor == "zwo" && device_type_str == "camera") { return true; }
}
'''

FIX_HEADER = '''
#ifdef ALPACACORE_ENABLE_BISQUE
#define CS_BISQUE(X) X(bisque_telescope)
#else
#define CS_BISQUE(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#define CS_GEMINI(X) \\
    X(gemini_switch)
#else
#define CS_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#define CS_PLAYERONE(X) X(ioptron_camera)
#else
#define CS_PLAYERONE(X)
#endif
#define CONTRACT_SWEEP_ENTRIES(X) CS_BISQUE(X) CS_GEMINI(X) CS_PLAYERONE(X)
inline ContractEntry contract_entry_bisque_telescope() {
    return make_entry("bisque_telescope", "bisque", "telescope", DeviceType::Telescope,
        [](int n) { return vendor::bisque::create_bisque_telescope(n, conn); }, kSrc);
}
inline ContractEntry contract_entry_gemini_switch() {
    return make_entry("gemini_switch", "gemini", "switch", DeviceType::Switch,
        [](int n) { return vendor::gemini::create_gemini_pdh_switch(n, "/dev/null"); }, kSrc);
}
'''

# A second backend's entry function; whether it is registered is decided by the X(...) list.
FIX_HUB2_FN = '''
inline ContractEntry contract_entry_gemini_switch_b() {
    return make_entry("gemini_switch_b", "gemini", "switch", DeviceType::Switch,
        [](int n) { return vendor::gemini::create_gemini_hub2(n); }, kSrc);
}
'''

FIX_CMAKE = '''
set(TEST_SOURCES
    test_a.cpp
    test_contract_sweep.cpp
)
if(TARGET alpacacore_bisque)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_bisque)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_BISQUE)
endif()
if(TARGET alpacacore_gemini)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_gemini)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_GEMINI)
endif()
if(TARGET alpacacore_playerone)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_PLAYERONE)
endif()
'''

FIX_SWEEP = '''CONTRACT_SWEEP_ENTRIES(CS_T1_INVALID)
#define CS3_BISQUE(X) X(bisque_telescope, snapshot_telescope_getters(false))
#define CS3_GEMINI(X) X(gemini_focuser, snapshot_focuser_getters(true)) X(astroasis_focuser, a)
'''

FIX_ADR = '''
## Adoption

| Driver | Symbol | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- | --- |
| Bisque telescope | `StateSnapshot` | `AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp` | adopted | #1 | n |
| Gemini focuser | `StateSnapshot` | `AlpacaCore/src/vendors/gemini/gemini_focuser_driver.cpp` | adopted | #2 | n |
| Astroasis focuser | `PolledState` | `AlpacaCore/src/vendors/astroasis/astroasis_focuser_driver.cpp` | adopted | #3 | n |
| Planned focuser | `StateSnapshot` | `AlpacaCore/src/vendors/qhy/qhy_focuser_driver.cpp` | planned | #4 | n |

## Other
'''

FIX_ROSTER = '''
inline constexpr SnapshotAdopterRow kSnapshotAdopterRoster[] = {
    {"bisque_telescope", "bisque", "AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp"},
    {"gemini_focuser", "gemini", "AlpacaCore/src/vendors/gemini/gemini_focuser_driver.cpp"},
    {"astroasis_focuser", "astroasis", "AlpacaCore/src/vendors/astroasis/astroasis_focuser_driver.cpp"},
};
'''


# open-astro#664: one catalog file per vendor, AlpacaCore/src/vendors/<vendor>/<vendor>_catalog.cpp,
# holding the create_* calls of that vendor's factories.
CATALOG_ASTROASIS = "AlpacaCore/src/vendors/astroasis/astroasis_catalog.cpp"

FIX_CATALOG = '''
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/vendor/astroasis/astroasis_focuser_driver.h>
namespace alpacacore::catalog {
void register_astroasis_factory(DeviceCatalog& catalog) {
    // vendor::ghost::create_ghost_camera(n) inside a comment is not a backend
    catalog.add(Factory{DeviceKey{"astroasis", DeviceType::Focuser}, [](const DeviceConfig& c, int n) {
        const std::string hid = c.get(kHidPath);
        if (!hid.empty()) return vendor::astroasis::create_astroasis_focuser(n, hid);
        return vendor::astroasis::create_astroasis_focuser_by_index(n, 0);
    }});
}
}
'''

FIX_CATALOG_HEADER = '''
#ifdef ALPACACORE_ENABLE_ASTROASIS
#define CS_ASTROASIS(X) X(astroasis_focuser)
#else
#define CS_ASTROASIS(X)
#endif
inline ContractEntry contract_entry_astroasis_focuser() {
    return make_entry("astroasis_focuser", "astroasis", "focuser", DeviceType::Focuser,
        [](int n) { return vendor::astroasis::create_astroasis_focuser(n, "/dev/hidraw0"); }, kSrc);
}
'''

FIX_CMAKE_ASTROASIS = '''
if(TARGET alpacacore_astroasis)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ASTROASIS)
endif()
'''


def _run(router=FIX_ROUTER, header=FIX_HEADER, cmake=FIX_CMAKE, sweep=FIX_SWEEP,
         catalog: dict[str, str] | None = None, adr=FIX_ADR, roster=FIX_ROSTER) -> list[str]:
    with tempfile.TemporaryDirectory() as d:
        root = pathlib.Path(d)
        header += roster  # the snapshot roster rides on whichever registry text the case mutates
        files = dict(((ROUTER, router), (REGISTRY, header), (TESTS_CMAKE, cmake), (SWEEP_TEST, sweep),
                      (SNAPSHOT_ADR, adr)))
        files.update(catalog or {})
        for rel, text in files.items():
            p = root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(text, encoding="utf-8")
        return check(root)


def self_test() -> int:
    global ALLOWLIST, BACKEND_ALLOWLIST, GUARD_OVERRIDE
    problems: list[str] = []

    def expect(name: str, failures: list[str], needle: str | None):
        if needle is None:
            if failures:
                problems.append("%s: expected clean, got %r" % (name, failures))
        elif not any(needle in f for f in failures):
            problems.append("%s: expected a finding containing %r, got %r" % (name, needle, failures))

    saved = dict(ALLOWLIST)
    saved_backends = dict(BACKEND_ALLOWLIST)
    saved_overrides = dict(GUARD_OVERRIDE)
    try:
        ALLOWLIST = {}
        BACKEND_ALLOWLIST = {}
        # Parser: comment/string braces do not end the function; the second
        # function's arm is not attributed to the first.
        got = router_pairs(FIX_ROUTER)
        if got != {("bisque", "telescope"), ("gemini", "switch"), ("ioptron", "camera")}:
            problems.append("router_pairs parsed %r" % sorted(got))
        ent = registry_entries(FIX_HEADER)
        if set(ent) != {"bisque_telescope", "gemini_switch", "ioptron_camera"}:
            problems.append("registry_entries parsed %r" % sorted(ent))
        if ent.get("gemini_switch") != {"ALPACACORE_ENABLE_GEMINI"}:
            problems.append("continuation-line entry lost its guard: %r" % ent.get("gemini_switch"))

        expect("clean fixture", _run(), None)

        # Rule 6: the snapshot adopter roster, the ADR table and the hooks agree.
        bisque_row = '    {"bisque_telescope", "bisque", "AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp"},\n'
        expect("adopted row without roster row", _run(roster=FIX_ROSTER.replace(bisque_row, "")),
               "SNAPSHOT ADOPTER UNSWEPT: AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp")
        expect("roster row not adopted", _run(adr=FIX_ADR.replace("| adopted | #1 |", "| planned | #1 |")),
               "SNAPSHOT ROSTER ROW NOT ADOPTED: kSnapshotAdopterRoster lists "
               "AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp")
        expect("roster row with an unknown extra", _run(roster=FIX_ROSTER.replace(
            "};", '    {"qhy_focuser", "qhy", "AlpacaCore/src/vendors/qhy/qhy_focuser_driver.cpp"},\n};')),
            "SNAPSHOT ROSTER ROW NOT ADOPTED: kSnapshotAdopterRoster lists AlpacaCore/src/vendors/qhy/")
        expect("roster row without hook", _run(sweep=FIX_SWEEP.replace(
            "X(bisque_telescope, snapshot_telescope_getters(false))", "")),
            "SNAPSHOT HOOK MISSING: kSnapshotAdopterRoster row bisque_telescope")
        expect("hook without roster row", _run(sweep=FIX_SWEEP + "#define CS3_QHY(X) X(qhy_focuser, q)\n"),
               "SNAPSHOT HOOK NOT IN ROSTER: qhy_focuser")
        # comment_only_change: the ConformU fake workflow skips a C/C++ file whose change is only comments.
        code = 'int a = 1; // old note\nconst char* u = "http://x"; /* block */\n'
        if not comment_only_change(code, code.replace("old note", "a much longer new note").replace("block", "b")):
            problems.append("comment_only_change: a comment-only edit was read as a code change")
        if comment_only_change(code, code.replace("a = 1", "a = 2")):
            problems.append("comment_only_change: a code edit was read as comments only")
        if comment_only_change(code, code.replace('"http://x"', '"http://y"')):
            problems.append("comment_only_change: an edit after // inside a string literal was read as comments only")
        if comment_only_change(code, code.replace('"http://x"', '"http://  x"')):
            problems.append("comment_only_change: a whitespace edit inside a string literal was read as comments only")
        if not comment_only_change(code, code.replace("// old note\n", "// old note\n// a second line\n\n")):
            problems.append("comment_only_change: added comment lines were read as a code change")
        if comment_only_change(None, code) or comment_only_change(code, None):
            problems.append("comment_only_change: an added or deleted file was read as comments only")
        expect("empty adoption table", _run(adr="## Adoption\n"), "EMPTY SNAPSHOT ADOPTION TABLE")
        expect("empty roster", _run(roster=""), "EMPTY SNAPSHOT ROSTER")
        expect("no hooks", _run(sweep=FIX_SWEEP.replace("#define CS3_", "#define XX_")), "EMPTY SNAPSHOT HOOKS")

        # Rule 1: a constructed pair missing from the registry.
        expect("missing pair", _run(header=FIX_HEADER.replace("X(gemini_switch)", "")), "UNSWEPT PAIR")
        expect("new router arm", _run(router=FIX_ROUTER.replace(
            "return false;\n}", 'if (vendor == "qhy" && device_type_str == "focuser") { return true; }\n    return false;\n}', 1)),
            "UNSWEPT PAIR: the router constructs qhy/focuser")
        # ... which an allow-list with a reason satisfies.
        ALLOWLIST = {("gemini", "switch"): "reason"}
        expect("allow-listed", _run(header=FIX_HEADER.replace("X(gemini_switch)", "")), None)
        # Rule 2: stale allow-list, both directions.
        expect("stale: now covered", _run(), "STALE ALLOWLIST ENTRY: gemini/switch is now in the registry")
        ALLOWLIST = {("nosuch", "camera"): "reason"}
        expect("stale: no arm", _run(), "STALE ALLOWLIST ENTRY: nosuch/camera is no longer constructed")
        ALLOWLIST = {}
        # Rule 2b: a second backend behind a swept pair, and the variant suffixes that are not one.
        two_backends = FIX_ROUTER.replace(
            "create_gemini_pdh_switch_by_index(2, 0);",
            "create_gemini_pdh_switch_by_index(2, 0); auto k = alpacacore::vendor::gemini::create_gemini_hub2(2);")
        expect("unswept backend", _run(router=two_backends),
               "UNSWEPT BACKEND: the router's gemini/switch arm constructs create_gemini_hub2")
        expect("variant suffix is not a backend", _run(router=FIX_ROUTER.replace(
            "create_bisque_telescope_with_site(1);", "create_bisque_telescope_auto(1); create_bisque_telescope_by_id(1);")), None)
        BACKEND_ALLOWLIST = {("gemini", "switch", "create_gemini_hub2"): "reason"}
        expect("allow-listed backend", _run(router=two_backends), None)
        expect("stale backend: no longer constructed", _run(), "STALE ALLOWLIST ENTRY: gemini/switch create_gemini_hub2 is no longer")
        BACKEND_ALLOWLIST = {("gemini", "switch", "create_gemini_pdh_switch"): "reason"}
        expect("stale backend: now swept", _run(), "STALE ALLOWLIST ENTRY: gemini/switch create_gemini_pdh_switch is now swept")
        BACKEND_ALLOWLIST = {}
        # Parser limits: constructs the text parsers would silently misread.
        expect("registry #elif", _run(header=FIX_HEADER + "#if A\n#elif B\n#endif\n"), "PARSER LIMIT: " + REGISTRY)
        expect("router digit separator fails loudly", _run(router=FIX_ROUTER.replace("return false;\n}", "int n = 1'000; return false;\n}", 1)),
               "NO ROUTER ARMS FOUND")
        expect("router raw string", _run(router=FIX_ROUTER.replace("return false;\n}", 'auto r = R"x(a)x"; return false;\n}', 1)),
               "contains a raw string literal")
        # Ids with a third segment (a second backend of one pair) are parsed and guard-checked too.
        wrong_guard = FIX_HEADER + "#ifdef ALPACACORE_ENABLE_ZWO\n#define CS_B(X) X(bisque_telescope_b)\n#endif\n"
        if "bisque_telescope_b" not in registry_entries(wrong_guard):
            problems.append("three-segment id was not parsed by registry_entries")
        expect("three-segment guard mismatch", _run(header=wrong_guard), "GUARD MISMATCH: bisque_telescope_b")
        expect("three-segment orphan", _run(header=FIX_HEADER.replace(
            "X(bisque_telescope)", "X(bisque_telescope) X(bisque_camera_b)")), "ORPHAN ENTRY: bisque_camera_b")
        # Rule 2b scope: only the body of a REGISTERED entry's function counts. Deleting the X(...) line
        # but keeping the function must not leave its factory looking swept.
        hub2_router = FIX_ROUTER.replace(
            "create_gemini_pdh_switch_by_index(2, 0);",
            "create_gemini_pdh_switch_by_index(2, 0); auto k = alpacacore::vendor::gemini::create_gemini_hub2(2);")
        registered = FIX_HEADER.replace("X(gemini_switch)", "X(gemini_switch) X(gemini_switch_b)") + FIX_HUB2_FN
        expect("backend swept by a registered entry body", _run(router=hub2_router, header=registered), None)
        expect("X line removed, body kept", _run(router=hub2_router, header=FIX_HEADER + FIX_HUB2_FN),
               "UNSWEPT BACKEND: the router's gemini/switch arm constructs create_gemini_hub2")
        # Router arms the parser did not consume: a reversed-order condition would otherwise vanish.
        expect("reversed-order arm is not skipped silently", _run(router=FIX_ROUTER.replace(
            "return false;\n}", 'if (device_type_str == "focuser" && vendor == "qhy") { return true; }\n    return false;\n}', 1)),
            "UNPARSED ROUTER ARM")
        # A compound guard names every macro; each must be defined for the tests.
        compound = FIX_HEADER.replace("#ifdef ALPACACORE_ENABLE_GEMINI\n#define CS_GEMINI",
                                      "#if defined(ALPACACORE_ENABLE_GEMINI) && defined(ALPACACORE_ENABLE_ZWO)\n#define CS_GEMINI")
        if registry_entries(compound).get("gemini_switch") != {"ALPACACORE_ENABLE_GEMINI", "ALPACACORE_ENABLE_ZWO"}:
            problems.append("compound #if guard tokens: %r" % registry_entries(compound).get("gemini_switch"))
        expect("compound guard: second macro undefined for the tests", _run(header=compound),
               "GUARD NOT DEFINED FOR TESTS: ALPACACORE_ENABLE_ZWO")
        # Rule 3: orphan and guard mismatch.
        expect("orphan", _run(header=FIX_HEADER.replace("X(bisque_telescope)", "X(bisque_telescope) X(bisque_camera)")),
               "ORPHAN ENTRY: bisque_camera")
        expect("guard mismatch", _run(header=FIX_HEADER.replace(
            "#ifdef ALPACACORE_ENABLE_GEMINI\n#define CS_GEMINI", "#ifdef ALPACACORE_ENABLE_ZWO\n#define CS_GEMINI")),
            "GUARD MISMATCH: gemini_switch")
        expect("override guard is required", _run(header=FIX_HEADER.replace(
            "#ifdef ALPACACORE_ENABLE_PLAYERONE", "#ifdef ALPACACORE_ENABLE_IOPTRON")), "GUARD MISMATCH: ioptron_camera")
        # Rule 4: the guard is not defined for the tests, or in the wrong block.
        expect("guard undefined", _run(cmake=FIX_CMAKE.replace(
            "    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_GEMINI)\n", "")),
            "GUARD NOT DEFINED FOR TESTS: ALPACACORE_ENABLE_GEMINI")
        expect("guard in wrong block", _run(cmake=FIX_CMAKE.replace(
            "if(TARGET alpacacore_playerone)", "if(TARGET alpacacore_gemini)")), "GUARD DEFINED OUTSIDE ITS TARGET")
        # Rule 5: the sweep source is not compiled / does not expand the registry.
        expect("not compiled", _run(cmake=FIX_CMAKE.replace("    test_contract_sweep.cpp\n", "")), "SWEEP NOT COMPILED")
        expect("not compiled (conditional)", _run(cmake=FIX_CMAKE.replace(
            "    test_contract_sweep.cpp\n", "").replace(
            "if(TARGET alpacacore_bisque)", "list(APPEND TEST_SOURCES test_contract_sweep.cpp)\nif(TARGET alpacacore_bisque)")),
            "SWEEP NOT COMPILED")
        expect("not expanded", _run(sweep="// nothing\n"), "SWEEP DOES NOT EXPAND THE REGISTRY")
        # Robustness: a moved router function is a finding, not a silent pass.
        expect("router moved", _run(router="int x;\n"), "NO ROUTER ARMS FOUND")
        # ... but a router whose function holds no arm at all is the end state of the catalog
        # migration, not a broken parser: it must not raise the finding.
        no_arms = _run(router="bool Router::register_device_from_config(const nlohmann::json& c) {\n    return false;\n}\n")
        if any("NO ROUTER ARMS FOUND" in f for f in no_arms):
            problems.append("armless router: raised NO ROUTER ARMS FOUND, got %r" % (no_arms,))
        expect("empty registry", _run(header="// empty\n"), "EMPTY REGISTRY")
        # open-astro#664: catalog files. Their pairs are checked in C++ (module docstring); here a
        # catalog file supplies backends for UNSWEPT BACKEND and exempts its vendor's entries from
        # ORPHAN ENTRY. `catalog` maps a repo-relative path to file text; None writes no catalog file.
        swept = dict(header=FIX_HEADER + FIX_CATALOG_HEADER, cmake=FIX_CMAKE + FIX_CMAKE_ASTROASIS)
        expect("catalog vendor's entry swept (the commented ghost backend is not one)",
               _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG}, **swept), None)
        expect("entry of a vendor with neither a router arm nor a catalog file", _run(**swept),
               "ORPHAN ENTRY: astroasis_focuser is in the registry but the router does not construct "
               "astroasis/focuser and astroasis owns no catalog file")
        expect("catalog create_* call no registry entry calls", _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG.replace(
            "create_astroasis_focuser_by_index(n, 0)", "create_astroasis_focuser_hid2(n)")}, **swept),
               "UNSWEPT BACKEND: %s constructs create_astroasis_focuser_hid2" % CATALOG_ASTROASIS)
        hid2 = {CATALOG_ASTROASIS: FIX_CATALOG.replace("create_astroasis_focuser_by_index(n, 0)",
                                                       "create_astroasis_focuser_hid2(n)")}
        BACKEND_ALLOWLIST = {("astroasis", "focuser", "create_astroasis_focuser_hid2"): "fixture"}
        expect("catalog backend allow-listed under its own vendor", _run(catalog=hid2, **swept), None)
        BACKEND_ALLOWLIST = {("gemini", "focuser", "create_astroasis_focuser_hid2"): "fixture"}
        expect("catalog backend allow-listed under another vendor", _run(catalog=hid2, **swept),
               "UNSWEPT BACKEND: %s constructs create_astroasis_focuser_hid2" % CATALOG_ASTROASIS)
        expect("catalog backend allow-listed under another vendor is stale", _run(catalog=hid2, **swept),
               "STALE ALLOWLIST ENTRY: gemini/focuser create_astroasis_focuser_hid2 is no longer constructed")
        BACKEND_ALLOWLIST = {("astroasis", "focuser", "create_astroasis_focuser"): "fixture"}
        expect("catalog backend allow-listed but swept", _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG}, **swept),
               "STALE ALLOWLIST ENTRY: create_astroasis_focuser is now swept")
        BACKEND_ALLOWLIST = {("astroasis", "focuser", "create_astroasis_focuser_gone"): "fixture"}
        expect("catalog backend allow-listed but no longer called",
               _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG}, **swept),
               "STALE ALLOWLIST ENTRY: astroasis/focuser create_astroasis_focuser_gone is no longer constructed")
        BACKEND_ALLOWLIST = {}
        expect("catalog DeviceKey vendor differs from its directory",
               _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG.replace('DeviceKey{"astroasis"', 'DeviceKey{"gemini"')},
                    **swept),
               "CATALOG VENDOR MISMATCH: %s sits in the astroasis directory but declares DeviceKey vendor gemini"
               % CATALOG_ASTROASIS)
        expect("catalog file with no DeviceKey literal",
               _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG.replace('DeviceKey{"astroasis", DeviceType::Focuser}',
                                                                    "make_key()")}, **swept),
               "CATALOG VENDOR UNVERIFIED: %s" % CATALOG_ASTROASIS)
        GUARD_OVERRIDE = {**saved_overrides, ("gemini", "focuser"): "ASTROASIS"}
        expect("catalog DeviceKey vendor built under the directory vendor's flag",
               _run(catalog={CATALOG_ASTROASIS: FIX_CATALOG + 'DeviceKey{"gemini", DeviceType::Focuser};\n'},
                    **swept), None)
    finally:
        ALLOWLIST = saved
        BACKEND_ALLOWLIST = saved_backends
        GUARD_OVERRIDE = saved_overrides

    if problems:
        print("check_contract_sweep self-test FAILED:")
        for p in problems:
            print("  " + p)
        return 1
    print("check_contract_sweep self-test OK")
    return 0


if __name__ == "__main__":
    if "--self-test" in sys.argv[1:]:
        sys.exit(self_test())
    sys.exit(main())
