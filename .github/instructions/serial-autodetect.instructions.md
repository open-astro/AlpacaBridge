---
applyTo: "AlpacaCore/src/vendors/**,AlpacaCore/include/alpacacore/vendor/**,AlpacaCore/include/alpacacore/util/**,AlpacaCore/tests/*fake*,AlpacaCore/tests/*pty*"
---

## Serial I/O and auto-detect

Shared rules for every vendor, moved verbatim from `AGENTS.md`, which keeps the
core rules and routes here. A rule that applies to a second vendor belongs in
the matching shared file, not in a vendor file.

### Serial / socket I/O: always use the shared helpers (`util/serial_io.h`)

**Open every serial port with `util::SerialLink` (`util/serial_link.h`, issue #1202).** Many vendors ship
the same CH340 adapter, so one vendor's auto-detect probe matches every other vendor's device. When only
some wrappers used the in-use registry, a Gemini flat panel scan opened the connected Gemini PDH's port at
its own baud rate and the hub stayed faulted until restart, and a port retuned to `VMIN=1` by another
program parked a WandererRotator monitor and an OnStep drain in `n_tty_read`, hanging Disconnect.
`SerialLink::open(path, kind, owner, configure, &error)` claims the port (`util/serial_port_registry.h`),
takes `TIOCEXCL`, applies the line settings and keeps the fd **non-blocking**; `close()` releases all three.
Rules ([decision 0017](../../docs/decisions/0017-serial-port-ownership.md)):

- **The connected link** opens with `SerialClaimKind::Link`. A port another connected device holds is
  refused with a message that names the holder; put it in the connect refusal.
- **A probe** opens with `SerialClaimKind::Probe` for exactly the probe's duration. Before probing,
  `enumerate_*_ports()` classifies each candidate with `util::serial_candidate_use(path, owner)`: a port held
  by another kind of device is skipped without being opened, and a port held by a connected device of the
  same kind stays in the results at its scan position without being probed, so an auto-detect index still
  names the same device while its sibling is connected. Probes that collide on a port take turns (the claim
  waits, bounded by `kSerialProbeClaimWait`); they never skip each other.
- **One owner name per wrapper**, shared by its probe and its link (`"Gemini focuser"`): it is what the
  sibling test compares and what a refused operator reads.
- **Reads go through `util::tty_read(fd, buf, n, timeout_ms)` and writes through `util::tty_write_all()`.**
  Both are `poll()`-bounded. `VMIN`/`VTIME` do nothing on the non-blocking fd, so a retune cannot park a
  reader, and a bare `read()` returns `EAGAIN` at once. A read timeout also checks the line settings and puts
  back any another program changed. A streaming reader whose link-health latch trips calls
  `util::restore_serial_line_settings(fd)`, since a stream at the wrong baud delivers garbage, not silence.
- **The link owns the lost-link verdict** (#2262, [decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)
  point 2a): a migrated wrapper reads and writes through `SerialLink::read()`, `SerialLink::write_all()` and
  `util::read_until(SerialLink&, ...)`, which classify a failure with `util::is_serial_loss_errno()` (`EIO`, `ENXIO`,
  `ENODEV`, `EBADF`; an `EBADF` logs one error line, since an unusable fd is our bug) and latch `lost()`. The wrapper
  reads `lost()` for `link_alive()` and `fault()` for `link_fault()`, keeps its own `close()` under its I/O lock, and
  calls `clear_loss()` on Disconnect and after a connect's handshake (a hangup its retries absorbed is not a loss).
  No wrapper keeps its own latch, fault mutex or errno list once migrated.
- **A reply is read with `util::read_until(fd, ReadSpec, deadline)`** (`util/serial_read.h`), not a hand-written loop
  around `tty_read()`; `read_until_socket()` is the same read over a TCP fd. It stops on a terminator set, a length,
  an idle gap or the first of a terminator and an idle gap, drops CR/LF, caps the length, keeps one `steady_clock`
  deadline (with `late_byte_grace` set it can run up to one grace past it, and a `Length` read up to one
  grace per late byte, since the grace restarts after each) and returns `LinkDead` with the errno for a hangup. It never latches, closes, throws, sleeps or flushes:
  the wrapper keeps its flush, command delay and exception text and decides what `LinkDead` means. It is two concrete
  overloads, not a `ByteChannel` (decision 0013 section 7). The rule binds new reads and the ones migrated so far: the
  Gemini focuser and flat panel and the iOptron iEAF and iEFW `read_response()` and ack drains (both ack drains
  report a hangup as a lost link, decision 0009), the serial auto-detect probe and handshake loops
  (Gemini, iEAF/iEFW, iOptron, Celestron, SynScan, ZWO mount, OnStep, Sky-Watcher probe, the four Wanderer handshakes), the
  SynScan handset probe and the QHY CFW3 `read_reply`, and the connected-path `read_response()` of the iOptron mount,
  Celestron NexStar, SynScan, ZWO mount and OnStep, over serial and TCP, with the OnStep `drain_stale()` after a blind
  command (`read_until()` / `read_until_socket()`; the iOptron
  serial blind-command ack drain, which reads on past its wait until 100 ms of silence once an ack byte came, and the
  iOptron TCP `flush_input()`, which still waits one 200 ms read slice for each of up to 16 stale bytes). A read there that does not require the `#` still ends at the `#`
  (`TerminatorOrIdleGap`). When their timeout runs out, the next byte within one read slice (100 ms over serial,
  the socket's `SO_RCVTIMEO`, 200 ms, over TCP) settles the reply, as the old loop's last read did: a late `#` ends its own reply, any other byte
  is a timeout. The Celestron, iOptron, SynScan and OnStep wrappers set `ReadSpec::late_byte_grace` to their read slice and
  `read_until()` does the wait (#1686). The ZWO mount still reads the late byte itself, because it reads in slices to
  see `closing_`. `ReadSpec::cancel` is the shared form of that check: a flag another thread sets ends the read
  (between waits of at most `cancel_poll`, 20 ms) with outcome `Cancelled`, and the wrapper decides what it means.
  The SynScan wrapper points it at its `set_interrupt()` flag, which the driver raises for a disconnect, so a
  disconnect never waits out a silent handset's response timeout behind the wrapper's lock (#2070); its interrupted
  read throws `NotConnected` with no fault text and no link loss. For the Celestron and SynScan binary payloads, a `Length`
  read, the same field keeps each payload byte within one read slice of the last, so a payload that starts after the
  timeout is read whole. A wait in `tty_read()`/`read_until()` rounds up to the next whole millisecond, never down
  to a zero `poll()` that spins (#1696). On those five a hangup is not a timeout: the Celestron NexStar, iOptron mount and
  SynScan wrappers lose the link on the tty (decision 0009, `NotConnected`, port released; the iOptron serial
  blind-command ack drain and the SynScan fire-and-forget reply drain too) and, since #2718, over TCP too ("<mount>
  network link lost (hangup): <errno text>", socket released, `NotConnected`; a read hears EOF or `ECONNRESET`, a send
  `util::socket_hangup_errno()`, and a reply timeout, `EHOSTUNREACH` and `ENETUNREACH` stay a failed exchange), and the ZWO mount feeds
  it to `note_transport_error()` so `link_lost()` latches; the ZWO wrapper still reads in 100 ms slices so `closing_`
  is noticed. OnStep keeps its decision 0009 loss on the tty (`lose_link_locked("read failed: <errno text>")`,
  `NotConnected`; a read that ends on silence checks the node, as each empty read slice did) and, since #2220, over
  its TCP network link too: a hangup there, on a reply read or in a drain, is a lost link at once ("the controller at
  <host>:<port> closed the connection"), and `link_alive()` polls the socket for one with no wait; its
  drain after a blind command waits one read slice (a run of TCP stops shares a single drain, #3062) and ends after a quiet one, or at its 2 s cap on a line that never goes
  quiet (#1449). Each probe judges the bytes it got, as its old loop did, and a hangup means "not this device", except
  the Wanderer cover and filter wheel probes, which back off 50 ms and keep listening until their deadline as before.
  The Gemini focuser, iEAF, iEFW, Sky-Watcher and ZWO mount probes parse a partial or overflowed reply as it stands;
  the Wanderer probes drop an overflowed token and keep listening. Still on their own loops, moving in later slices
  (upstream issue #1604): the Q-Focuser JSON reader, the ZWO owed-reply drain and pre-flush peek, the iOptron TCP ack drain
  (`drain_network_stale`), and the iOptron and ZWO mount TCP probes (`probe_ioptron_network`, `probe_network_mount`).
  The Sky-Watcher connected path and the Celestron CGX loops (decision 0017 rule 9) and the stream readers (Wanderer,
  Gemini PDH) keep their own shape.
- **A drain goes through `util::tty_drain_bounded(fd, timeout_ms)`** (`serial_link.h`), never a bare
  `tcdrain()` (#2030, #2038). `tcdrain()` has no timeout: a USB bridge whose endpoint has stopped taking data
  (a Q-Focuser enumerated without its 12 V supply) never empties its transmit queue, and the call parked the
  connect forever with the port held, so only a replug cleared it. The helper polls `TIOCOUTQ` to a deadline
  and flushes what is left; a probe treats a stall as "not this device", a connected exchange throws
  `DriverException` naming the replug (the Q-Focuser and the QHY CFW3 wrappers), and the iOptron mount's
  disconnect drain is the same helper at 250 ms. A pty always drains, so a hardware-free test of the stall
  installs a queue-depth probe with `util::tty_outq_probe_for_testing()` (#2040) for the length of an `alpacacore::test::StalledOutqGuard` (`AlpacaCore/tests/stalled_outq_probe.h`, the one copy every test file includes).
- `scripts/check_serial_port_ownership.py` (the `static-checks` CI job and pre-flight gate 2e2)
  fails on a raw `O_NOCTTY` open, `tcsetattr`, `TIOCEXCL`, a `c_cc[VTIME]`/`c_cc[VMIN]` assignment, a
  pre-#1202 `mark_serial_port_*` call, a bare `tcdrain()` or a raw `read()`/`write()` on a link's fd (`x.fd()`,
  `x->fd()`, `serial_fd_`) anywhere under `AlpacaCore/src` or `AlpacaCore/include` outside the two helper headers.
  Only the Sky-Watcher and Celestron CGX wrappers may use raw `read`/`write` (their `poll()`-bounded loops
  behind test seams); the allowance is per rule, so the other rules still apply to them. `TIOCEXCL` is
  best effort: a refusal logs a warning and the open goes on, unless the link opts in to
  `SerialExclusive::Required` (decision 0017). The `write_all`/`clear_nonblocking` advice below now applies to sockets and to
  non-tty fds only.
- A by-id name does not identify a CH340 device (they carry no serial number): the connect-time handshake
  is what proves which device is on a port, so every serial driver must check its handshake reply.

POSIX serial and socket code has several easy-to-get-wrong patterns that must not
be hand-rolled in a wrapper. Use `alpacacore/util/serial_io.h`:

- **`util::connect_tcp()`** (`util/tcp_connect.h`) for every new outbound TCP connect in a
  wrapper (every mount wrapper's connect uses it since #2712; iOptron's two discovery scans, which wait on many sockets together, do not), or `util::lookup_tcp_host()` + `util::connect_tcp_address()` when the address
  is needed between the two (the endpoint claim below). The host name lookup and the
  non-blocking connect end by one deadline, a cancel flag is checked every 50 ms, and
  every failure has a reason text. A bare blocking `connect()` to a host that never
  answers waits the kernel's ~127 s TCP timeout with the wrapper's lock held (#2711).
- **`util::NetworkEndpointClaim`** (`util/network_endpoint_claim.h`) when a mount wrapper must keep two
  configured devices, or an auto-detect probe and a link, off one TCP endpoint (ZWO AM mount, Rainbow Astro;
  promoted from ZWO's file-local class on its second user, decision 0013 section 3). Resolve with
  `util::resolve_ipv4_endpoint()` (first IPv4 address, by the connect's deadline), claim before the
  socket opens and hold the claim until the socket closes. Kinds: `Probe` and `ExclusiveLink` are
  refused while anyone holds the endpoint; `SharedLink` shares with another `SharedLink`, is refused by
  an `ExclusiveLink`, and waits for a probe up to 1500 ms or the caller's deadline, checking its
  cancel flag every 50 ms. The registry is process-wide across vendors, so a ZWO entry and a Rainbow
  Astro entry on one endpoint exclude each other. Its mutex is a leaf: memory work only, no DNS,
  socket I/O, logging, other lock or join under it; the caller holds no driver state lock while it
  waits. The caller names its log component (`NetworkEndpointClaim{"ZWO"}`). Not the Celestron
  adapter claim, which stays vendor-local, and not decision 0017 (serial paths only).
- **`util::write_all(fd, data, len)`** instead of a bare `write()`. `write()` may
  satisfy only part of the payload (`0 < n < len`) or be interrupted (`EINTR`);
  treating any non-negative return as success silently drops trailing bytes (e.g.
  a command terminator). `write_all` loops until the whole payload is written and
  treats a `0` return as a hard error (no infinite spin).
- **`util::send_all(fd, data, len, MSG_NOSIGNAL)`** for every socket `send()`. The
  socket analogue of `write_all`; **always pass `MSG_NOSIGNAL`** so a peer drop
  mid-send returns an error instead of delivering `SIGPIPE` (which would kill the
  server). A short send that isn't completed corrupts the next command's framing.
- **`util::poll_until(fds, count, deadline)`** (`util/serial_read.h`) for a `poll()` outside
  `read_until()` and `read_until_socket()`. A signal, or a stop and continue of the process, can
  end a wait with `EINTR`. That is not a timeout or a lost link: wait again until the same
  deadline (#4069). A `recv()` loop with `SO_RCVTIMEO` does the same.
- **`util::clear_nonblocking(fd)`** / **`util::set_nonblocking(fd)`** instead of a
  raw `fcntl(F_GETFL)`+`F_SETFL`. A failed `F_GETFL` returns `-1`; feeding that into
  `F_SETFL` can leave the fd in the wrong mode (a stuck-non-blocking fd spins a
  reader at 100% CPU; a stuck-blocking connect socket hangs for the full ~127s TCP
  timeout). Both helpers check both `fcntl` calls and return false on failure.

On a serial port these apply only through `SerialLink`'s own helpers: a tty fd is
non-blocking, so its reads go through `util::tty_read()` and its writes through
`util::tty_write_all()`, never a bare `read()`, `write_all()` or `clear_nonblocking()`.
`write_all`, `send_all` and the `fcntl` helpers remain the rule for sockets and other
fds. The non-blocking, `poll()`-bounded shape started as the Sky-Watcher driver's
exception (some USB CDC-ACM ports ignore `VMIN`/`VTIME`, and a blocking `read()` on a
board that went quiet parked forever in `n_tty_read`); #1202 made it the rule for every
serial driver, probes included. Two links keep their own `poll()`-bounded loops on the
same non-blocking fd: Sky-Watcher, because they are the path through its
`serial_read_`/`serial_write_` test seams, and the Celestron CGX AUX link (mount and
focuser), whose `read()`/`write()` run only after its own `poll()` on the exchange deadline
([decision 0017](../../docs/decisions/0017-serial-port-ownership.md) rule 5). Neither
restores retuned line settings on a timeout the way `tty_read()` does; the CGX link opens
with `SerialExclusive::Required`, so no other program can open its port to retune it.

### Auto-detect failure message (`util/auto_detect.h`)

When an auto-detect driver finds no ports, throw
`util::serial_auto_detect_failed_message("<device label>")` rather than a
hard-coded "no device found" string, so every auto-detect driver reports the
same message.

### Auto-detect resolves at connect, never in a factory (`util/connection_resolver.h`)

A persisted device is constructed at server start-up, and the hardware is often
not there yet: a Wi-Fi mount is still joining the access point, a USB adapter is
powered after the SBC. Every auto-detect factory (`create_*_auto`,
`_auto_network`, `_by_index`) used to run its serial probe or subnet sweep at
construction, so the factory threw, the router logged "Failed to load persisted
device", the web UI showed `(failed to load)`, and nothing ever retried (issue
#659, iOptron HAE over Wi-Fi on the Pi rig). Rules:

- **The factory hands the driver a `util::ConnectionResolver<Info>`** (the
  scan as a callable that returns the endpoint or throws the operator-facing
  refusal) and constructs without touching the bus. The scan body stays a
  plain function (`resolve_<vendor>_<mode>(index)`) so it is reusable and
  testable on its own.
- **The connect path calls `util::connect_resolved(info_, resolved_, resolver_,
  try_connect)`** under whatever lock it already holds. `try_connect` throws on
  failure (the existing `if (!protocol.connect(info)) throw ...` moved into the
  lambda). The helper retries the last resolved endpoint before scanning again,
  so repeated ConformU / NINA connects stay under the Platform 7 5 s `Connect()`
  budget. **Re-scanning is opt-in**: the retry falls through to the resolver
  only when the lambda throws `util::StaleEndpoint`, which it does for a
  vanished serial or HID node (`util::device_node_missing()`), a serial port
  another connected device now holds (#1202: after a replug or a change of plug
  order the remembered name can belong to another CH340 device; serial drivers
  check both with `util::serial_endpoint_stale()`), a refused network
  connect, or a failed identity gate (SynScan's echo test). Every other
  exception propagates: a scan DTR-resets every CP210x / CH340 device on the
  box, so a wheel still homing or a handshake that missed once must never start
  one (review of #660). The scan's own message propagates as the connect
  refusal (#358), so it reaches the client and `LastConnectError`. **The first
  connect after a service restart pays the scan** (5.5 s for the iOptron Wi-Fi
  sweep, up to two boots for the CFW3 probe) inside the Platform 7 `Connecting`
  window, unless the driver remembers its location (next section), so before a
  ConformU run against a freshly restarted service connect the device once from
  the web UI, or give it an explicit port or host. A
  connect that finds another device's probe on its serial port waits for that
  probe too (up to `util::kSerialProbeClaimWait`, sized for the CFW3 probe,
  #1202), which can likewise outlast the 5 s window.
- **Every driver converted from a construction-time scan (the ten in #660)
  exposes a `create_*_deferred(device_number, resolver, ...)` seam** and ships
  the cases in `tests/deferred_connect_cases.h` over its fake:
  refused (construction succeeds, the refusal is the connect error, sync and
  async), reused (one scan across a reconnect), re-resolved (the fake behind the
  resolved endpoint dies, a new one appears, the driver reaches it). A driver
  whose deferred factory cannot take a fake (Astroasis: its HID fake is injected through `create_astroasis_focuser`, not the resolver factory) ships the refusal case alone and says so.
  Put the vendor's cheap identity gate (SynScan's echo test) INSIDE the
  `try_connect` lambda: the helper only re-scans when the lambda throws, and a
  stale port another adapter now owns still opens.
- Drivers that resolve inside `set_connected(true)` by hand (iEFW
  `resolve_serial_port_locked()`, Gemini PDH / flat panel) already
  meet the rule; do not move them back into a factory. A new `_auto` or
  `_by_index` factory that scans at construction is a review-blocking regression.

### Remembered auto-detect location (`util/device_location_store.h`)

Issue #1452: a reconnect that runs the full search again (about 8 s for a
Gemini hub, 5-13 s for a Gemini flat panel, 2-5 s for an iOptron Wi-Fi sweep)
misses the client's 5 s `Connect()` budget. A driver that adopts the store
(today the Gemini PDH, the three Gemini flat panel models and the iOptron
mount, serial and network) follows these rules:

- **The store is `util::DeviceLocationStore`**: one flat JSON object of strings
  in `config/device_locations.json`, runtime state kept apart from
  `registered_devices.json` (the [decision 0008](../../docs/decisions/0008-rotator-sync-offset-persistence.md)
  pattern: temp file plus rename, other keys kept, a missing or corrupt file
  means no remembered location, a failed save logs a WARNING and never fails
  the connect). No getter touches it ([decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md)).
- **The key is `util::location_key(get_unique_id(), index)`, `<id>#<index>`**:
  the persisted unique ID ([decision 0018](../../docs/decisions/0018-persisted-unique-id.md))
  plus the enumeration index. The ID survives an edit of the entry, so without
  the index a renumbered entry would take the old index's unit.
- **The value is the location**: the `/dev/serial/by-id/...` path when one
  resolves to the port (`util::serial_location_for()`, it survives a replug
  under another `ttyUSBn`), else the raw node; `host:port` for a network device.
- **Connect tries the remembered location once, then searches**: a serial
  driver calls `util::recall_serial_location()`, which runs the device's own
  identity handshake on that one port through a `SerialLink` probe claim and
  never probes a port a connected driver holds ([decision 0017](../../docs/decisions/0017-serial-port-ownership.md)).
  Any failure runs the full search as before. Save only after the connect
  succeeded and only for an auto-detected device: a configured port or host
  never reads or writes the store.
- **Same-model units**: a handshake that returns a model code only cannot tell
  two units apart, so the recall relies on the same index order as the full
  search; the vendor file says what its handshake carries.
- Tests point the store at a temp directory with `TempLocationDir`
  (`tests/device_location_test_dir.h`) in every case that connects an
  auto-detected driver, so no test writes `config/device_locations.json` in
  the build tree.

### Serial auto-detect scan (`util/serial_scan.h`)

Call `util::scan_serial_ports<Info>(roots, spec)` from the vendor enumerator.
[Decision 0029](../../docs/decisions/0029-shared-auto-detect-scan.md) and its
[roster](../../docs/adoption/0029-shared-auto-detect-scan.md) track adoption.
Use `catalog::AttachedDeviceRoots` for test directories. Driver tests can also
replace a whole scan. Leave index selection and the out-of-range error in the
driver's connection resolver.

- Supply the link's owner name, by-id tokens, raw-node filter, log noun and a
  bounded probe, and set `log_tag` to the vendor name (the scan's lines otherwise
  go under the owner name). The probe takes a `SerialLink` probe claim, returns
  `std::optional<Info>` (empty on a miss) and can capture extra handshake inputs.
  Probes run concurrently on distinct ports so silent adapters cost one wait
  (#218). Keep mutable handshake state local to each probe.
- Filter raw nodes before opening. Opening an unrelated CH340/CH341 can reset
  it through DTR. Require a descriptor and call
  `usb_tty_descriptor_matches(descriptor, <x>_usb_tokens())` with the same list
  registered by the vendor catalog's `add_usb_serial_identity` (#2312, docs
  drift check 29). The helper handles both udev names like `USB_Serial` and
  sysfs values like `USB Serial` (#181).
- The scanner reads by-id links in name order and always adds raw ttyUSB then
  ttyACM nodes in numeric order. Identical adapters can share one by-id name.
  Canonical deduplication prevents two probes from resetting one device. The
  filesystem readers in `util/serial_by_id_scan.h` use error-code overloads
  throughout traversal and resolution so a disappearing link preserves earlier
  results (#179). Keep that behavior, including `util::path_exists` for
  additional presence checks.
- Results keep candidate order. Under [decision 0017](../../docs/decisions/0017-serial-port-ownership.md)
  rule 3, a connected sibling retains its path and by-id name with empty
  `info`. Other owners' ports and unsuccessful probes produce no entry; a probe that
  throws counts as unsuccessful and logs a WARN line.
