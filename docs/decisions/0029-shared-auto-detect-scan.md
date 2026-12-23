# Shared serial auto-detect scan

Status: proposed

## Context

A saved serial enumeration index depends on which ports a scan counts and in what order.
Two adapters can share a by-id name, one adapter can have several aliases, and opening
a serial port can reset the device. A connected sibling must keep its slot even though
probing it would disrupt the connection. Sharing filesystem helpers alone left drivers
with different node limits, missing ACM adapters and sequential handshake waits.

## Decision

Use one ordered serial scan in AlpacaCore. Vendors supply their USB identity, owner
and bounded handshake. The driver selects the configured unit at connect time.
The passive attached-device catalog shares the filesystem readers and never probes.

## Rules

1. Serial auto-detect uses `util::scan_serial_ports` with the vendor's owner, by-id tokens, raw USB descriptor filter, log noun and bounded probe. Scope: `AlpacaCore/src/vendors/**`. Checked by: `scripts/check_docs_drift.py` check 23 and review (the wrapper passes its catalog USB identity and takes a SerialLink probe claim).
2. Visit matching by-id links in name order, then all matching raw ttyUSB nodes followed by ttyACM nodes in numeric order within each family, counting a canonical path once. Keep a same-owner link in place without probing and skip other owners' links. Scope: `AlpacaCore/include/alpacacore/util/serial_scan.h`, `AlpacaCore/include/alpacacore/util/serial_by_id_scan.h`. Checked by: `AlpacaCore/tests/test_serial_scan.cpp`.
3. Launch free-port probes concurrently and emit successful probes and sibling placeholders in candidate order. The driver's connection resolver selects the index. Scope: `AlpacaCore/include/alpacacore/util/serial_scan.h`, `AlpacaCore/src/vendors/**`. Checked by: `AlpacaCore/tests/test_serial_scan.cpp` and review (index selection stays in the driver).
4. Redirect scan filesystem access in tests only through `catalog::AttachedDeviceRoots`. A driver test may replace an entire scan. Scope: `AlpacaCore/src/vendors/**`, `AlpacaCore/include/alpacacore/vendor/**`, `AlpacaCore/tests/**`. Checked by: review (pass roots into the scan and keep vendor-specific root setters out of wrappers).

## Alternatives rejected

- Copy the loop per vendor. A port omitted by one copy can change the meaning of a saved index.
- Probe one port at a time. Each silent adapter adds another full handshake timeout.
- Use completion order. A slow first device would change places with a faster sibling.

## Consequences

Concurrent probing needs one worker per free candidate. A scan waits for the slowest
probe, and each vendor must make its handshake safe on independent links. Removing
duplicate aliases and including previously missed nodes can change a saved index.

## How to reverse

Capture each adopter's ordered results on a tree with duplicate links, raw adapters and
a held sibling. Move the walk, claim classification and joining of probes into each
wrapper, compare those results and connect deadlines, then remove the shared scan after
the last caller moves. Document any index migration before release.

## Links

- [Adoption roster](../adoption/0029-shared-auto-detect-scan.md)
- [Serial port ownership](0017-serial-port-ownership.md)
- [Serial auto-detect instructions](../../.github/instructions/serial-autodetect.instructions.md)
- [Shared scan and rollout](https://github.com/open-astro/AlpacaBridge/issues/3580)
- [Concurrent probes](https://github.com/open-astro/AlpacaBridge/issues/218)
