# Shared auto-detect scan

Status: accepted

## Context

Every serial auto-detect driver turns plugged-in ports into an ordered list that an enumeration index names. Issue #179 found nine broken copies of that scan and moved its low-level reads into `util/serial_by_id_scan.h` (`list_serial_by_id()`, `read_raw_tty_usb_descriptor()`, `usb_tty_descriptor_matches()`, `path_exists()`). The loop around those reads stayed in each wrapper, and the serial and auto-detect instructions told the next vendor to copy it. By December 2026, 23 scan functions in 21 files repeat the same steps by hand: walk `/dev/serial/by-id` filtered by name tokens, resolve and dedup canonical paths, walk raw `ttyUSB`/`ttyACM` nodes filtered by USB descriptor, classify each candidate with `util::serial_candidate_use()` ([decision 0017](0017-serial-port-ownership.md) rule 3), probe, and emit results in candidate order with a placeholder for a port a connected sibling holds.

The copies have drifted:

- Seven scans probe one port at a time, although issue #218 made concurrent probing the rule: iOptron mount, Celestron, SynScan, Sky-Watcher, OnStep, ZWO mount and the four WandererAstro scans. Each costs one full handshake timeout per foreign adapter on the bus.
- The WandererAstro scans walk `ttyUSB` only, PrimaLuceLab walks both, OnStep walks every node with no 0-9 cap, and the ZWO mount walks `ttyACM0`-`3` only when by-id found nothing.
- PrimaLuceLab ECCO rewrote PrimaLuceLab's own `detail::scan_ports` instead of calling it.
- Tests redirect the scan four different ways: `catalog::AttachedDeviceRoots`, per-vendor `set_*_scan_roots_for_testing` setters, `set_*_scan_hooks_for_testing`, and OnStep's `detail::SerialScanForTesting`.

PrimaLuceLab's `detail::ScanSpec` and `detail::scan_ports` (`AlpacaCore/src/vendors/primalucelab/primalucelab_transport.cpp`) already do the whole scan behind one call, for three products.

## Decision

- **One deep module, `util::scan_serial_ports<Info>(roots, spec)`** in `util/serial_scan.h` (new), promoted from PrimaLuceLab's `scan_ports`. The spec, `util::SerialScanSpec<Info>`, carries the owner name (decision 0017 rule 4), the vendor's by-id token list, the raw-node filter (the vendor's `usb_tty_descriptor_matches()` over its own `<x>_usb_tokens()`), the log noun, and a probe that returns `std::optional<Info>`. The result is the candidates in scan order as `{path, by_id_name, std::optional<Info>}`; `std::nullopt` marks a port a connected device of the same owner holds, counted and never opened.
- **Behind the seam**: the by-id walk, canonical dedup, the raw walk over every `ttyUSB*` and `ttyACM*` node in numeric order, the decision 0017 rule 3 classification, one thread per free candidate (issue #218), and ordered emission. A vendor writes only its tokens, filter and probe. Extra probe inputs (the QHY CFW3 boot timeout, the SV241 task clock, OnStep's DTR waits) are captured by the probe closure.
- **The only test seam is `catalog::AttachedDeviceRoots`.** Per-vendor root setters and `SerialScanForTesting` roots go. A driver-level hook that replaces the whole scan (an `enumerate` or `on_probe` hook a driver test installs) sits above this module and may stay.
- **Picking the auto-detect index stays in the driver**, inside its `util::ConnectionResolver`.
- **Probes always run concurrently.** Each probe holds a probe claim on its own port (decision 0017 rule 2), so concurrent probes never share a port; the by-id/raw dedup is what keeps two threads off one port.
- **Adoption is per vendor**, one slice per PR; the [roster](../adoption/0029-shared-auto-detect-scan.md) lists every scan. Sky-Watcher (probes at 9600 then 115200 and interleaves `ttyACM`/`ttyUSB` order) and the ZWO mount (raw walk only as a by-id fallback, plus a Wi-Fi TCP probe) are `planned` rows, each with an issue that decides how it fits (#3582, #3583).

## Rules

The rules a change is checked against. Each names where it applies and what checks it; the reasoning is in the Decision above.

1. A serial auto-detect scan collects, classifies and probes its candidates through the one shared scan module; no wrapper walks `/dev/serial/by-id` or raw tty nodes and probes them in its own loop. Scope: `AlpacaCore/src/vendors/**`, `AlpacaCore/include/alpacacore/vendor/**`. Checked by: review (a `list_serial_by_id()` call, a raw `ttyUSB`/`ttyACM` loop or a `serial_candidate_use()` call in a vendor file), `scripts/check_docs_drift.py` check 23 (the roster).
2. The shared scan probes every free candidate concurrently and emits results in candidate order, so an enumeration index names the same port whatever order the probes finish in. Scope: `AlpacaCore/include/alpacacore/util/*.h`. Checked by: review (a probe run inside the candidate loop, or results emitted in completion order).
3. The shared scan walks every `ttyUSB*` and `ttyACM*` node that passes the vendor's USB descriptor filter, in numeric order, after the by-id pass, and skips a node whose canonical path the by-id pass already took. Scope: `AlpacaCore/include/alpacacore/util/*.h`. Checked by: review (a fixed node count, one prefix only, or a raw node probed twice).
4. A scan's test redirects it through `catalog::AttachedDeviceRoots`; a vendor adds no scan-root setter of its own. Scope: `AlpacaCore/src/vendors/**`, `AlpacaCore/include/alpacacore/vendor/**`. Checked by: review (a new `set_*_scan_roots_for_testing` function or a scan-roots struct in a vendor file).

## Alternatives rejected

- **A candidate collector only**, with each vendor keeping its probe loop. A smaller module, but the probe-pool copies and their drift (sequential vs concurrent) stay in 23 places.
- **Options for every misfit** (a baud list, an interleaved raw order, a raw-only-as-fallback switch, a TCP pre-pass) so Sky-Watcher and the ZWO mount fit on day one. Each option serves one consumer and must be tested both ways; the two follow-up issues decide whether either earns one.
- **A string identity from the probe**, as `ScanSpec` returns today. Vendors whose probe yields a struct (iOptron, QHY CFW3, Sky-Watcher) would re-parse it or keep a side table.
- **A per-spec concurrency flag**, to keep today's sequential scans. No sequential scan carries a hardware reason for it; the DTR-reset and boot-wait comments argue for concurrency (#218).
- **Instructions only, no record.** The behaviour change (seven scans go concurrent, WandererAstro gains `ttyACM`, every raw walk loses its 0-9 cap) and the roster need a reviewer-visible rule.

## Consequences

- An auto-detect connect over several foreign adapters costs one probe timeout, not one per adapter, on the seven scans that probe sequentially today.
- WandererAstro devices behind a CDC-ACM bridge become visible to auto-detect.
- A scan behaviour fix (a new node prefix, a dedup bug) lands once and reaches every adopted vendor; a regression does too, so `test_serial_scan.cpp` pins ordering, dedup, sibling placeholders, `HeldByOther` skips and concurrency, and each vendor's tests keep only its probe.
- The "Serial auto-detect scan" section of the [serial and auto-detect instructions](../../.github/instructions/serial-autodetect.instructions.md) points at the module instead of describing the loop to copy.

## How to reverse

Reverting a vendor restores its own `enumerate_*_ports()` loop from the commit before it moved; other vendors are unaffected, since the module holds no vendor state. Reversing the whole record restores PrimaLuceLab's `detail::scan_ports` as the vendor-private copy it was, moves the roster rows back to hand-written scans and sets this record to `superseded`. Clients see the same port order either way for up to ten nodes per prefix; a scan that goes back to sequential probing connects more slowly again.

## Links

- Adoption roster: [docs/adoption/0029-shared-auto-detect-scan.md](../adoption/0029-shared-auto-detect-scan.md).
- [Serial port ownership](0017-serial-port-ownership.md) (rules 2, 3 and 4), [Designs to avoid](0013-designs-to-avoid.md) (section 7: this module never sees an fd and is no `ByteChannel`; section 5: a free function, not a base class).
- Issues #3580 (the migration), #3582 (Sky-Watcher), #3583 (ZWO mount); #179 (the low-level helpers), #218 (concurrent probing).
- Rules owner: [serial and auto-detect instructions](../../.github/instructions/serial-autodetect.instructions.md).
