---
applyTo: "AlpacaHTTP/**"
---

## Alpaca Protocol Conformance (AlpacaHTTP)

Related decisions and failures — read when changing the behavior they explain:

- [Server-thread ownership decision](../../docs/decisions/0002-server-thread-ownership.md)
- [LAN surface threat model](../../docs/decisions/0007-lan-surface-threat-model.md): trust statement, per-surface bounds and the reviewer check for a new route or persisted config field
- [Failed-bind thread failure](../../docs/failures/0005-server-failed-bind-thread.md)
- [Release-build assertion failure](../../docs/failures/0004-ndebug-disabled-http-assertions.md)


These rules come straight from the ASCOM Alpaca API definition (https://ascom-standards.org/api/) and are enforced by ConformU. Do not regress them:

- **A GET query name matches in any case; a PUT body name only in its exact case** (issue #3991, decided 2026-12-23). ConformU enforces both.
  - GET: Alpaca API Reference s2.2.2, "The parameter key is case insensitive" (`Request::get_query_param`/`has_query_param`).
  - PUT form body: s2.2.3, "Clients must case Form parameter names as specified in the online API Definition". A parameter present only in another casing is HTTP 400, also an optional one (`Raw`, the `Parameters` of an Action), so it is never replaced by a default (`DeviceCall::form_field`). A miscased `ClientID` or `ClientTransactionID` is ignored: HTTP 200, `ClientTransactionID` 0 (`get_form_value`). The introduction of the online API definition says "Parameter names are not case sensitive"; do not follow it for PUT.
  - The URL query of a device PUT is a source too, as a deliberate extension of the Alpaca protocol (owner decision, 2026-12-24): a parameter read through `DeviceCall::get_*`/`find_*` may come in the query, its name in any case. `DeviceCall::find_raw` takes the first source that has the name: the query, then the JSON body, then the form body. A query value wins over the body also when it is empty or does not parse (HTTP 400), and the body name is then not checked, its case included. These come from the body only, a query value for them is ignored: `ClientID` and `ClientTransactionID`, `Action` and `Parameters`, `Command` and `Raw`, and the filter wheel `Names` and `FocusOffsets` (JSON body only). Do not remove the extension as a defect. Test: `case_query_before_json` in `test_device_call.cpp`.
  - A JSON body on a device PUT is an AlpacaBridge extension and follows the same exact names, but an optional parameter in another casing is not detected there. The AlpacaBridge-only management requests keep the spellings each one lists, and take `ClientTransactionID` in any case.
  - A new PUT member needs its row in `kPutBodies` (`AlpacaHTTP/tests/router_route_table_fixture.h`); `test_route_table` check H fails without it.
- **Parameter lookup.** A parameter is read under its own name only: `Value` is `SetSwitchValue`'s and `SetAsyncValue`'s parameter, never another name for a missing one (issue #3922). Never special-case behavior on `User-Agent` (e.g. a "strict only for ConformU" path) — test behavior must equal production behavior.
- **URLs are case-sensitive and lowercase.** Device type and method path segments must be lower-case; that check stays.
- **HTTP status codes:**
  - `200` — request was interpreted and reached the driver. Driver exceptions (NotImplemented, InvalidValue, NotConnected, etc.) ride in the JSON `ErrorNumber`/`ErrorMessage` fields with a `200`. `apply_error_status` exists to keep these at 200 — never downgrade a driver error to 4xx/5xx.
    A value that parses but is out of range for the device (the driver's or the router's range check) is answered the same way: HTTP 200 with `InvalidValue` (0x401). A parameter that is missing, or whose value does not parse as the required type, is not: see `400` below.
  - `400` — "the device could not interpret the request e.g. an invalid device number or misspelt device type." Use 400 (not 404) for unknown device type, unknown method, a known method on a verb it does not accept (after the cross-origin 403), a device number that is not a whole number in 0..4294967295 (`-1`, `abc`), and unregistered device number. Also 400: a required parameter that is missing, or a value that cannot be parsed as the required type (`Position=abc`, `TempComp=maybe`, a JSON field of the wrong type, a non-whole or out-of-`int` integer); the Device API 400 text says "insufficient information" and Alpaca API Reference s2.5 sends it before the driver. The parse helpers (`parse_int_value`, `parse_bool_value`, `parse_double_value`, `json_int_value`, behind `DeviceCall::get_*`/`find_*` in `device_call.cpp`) throw `RequestNotInterpretable`, which `DeviceCall::run` turns into 400, never reaching the driver. Every Device API 400 body is `text/plain` with a short message, no JSON envelope (built by `DeviceCall::run` for a dispatcher arm and by `set_bad_request_text` for the routing-level 400s); the 400s of the AlpacaBridge-only management requests (`description` write, `configuredevice`, `update/channel`) keep the JSON envelope ([ADR 0007](../../docs/decisions/0007-lan-surface-threat-model.md)). Decided 2026-10-21 on issue #1476; the `test_routing` target (`test_routing_requests_and_telescope_motion.cpp` the 400s, `test_routing_paths_and_camera_images.cpp` the 404s) and `test_route_table.cpp` pin both. A genuinely unroutable URL (no device/management match) stays 404.
    `DeviceCall::run` (`AlpacaHTTP/src/http/device_call.cpp`) is the one place that decides 400 text versus an Alpaca error for a device call: a `RequestNotInterpretable` becomes the 400, an `AlpacaException` the mapped error number with a `200` (`util::map_error_code()`: a number it knows and the whole driver-specific range 0x500 to 0xFFF go out unchanged, any other becomes 0x500), and any other `std::exception` `DriverError` (0x500) with its `what()`. A dispatcher arm reads scalar parameters through `DeviceCall::get_*`/`find_*` and answers through `ok()`/`ok_void()`; the arms that take a structured or raw field (action, command*, filter wheel names/focusoffsets, ObservingConditions) read it through `DeviceCall::json_field`/`form_field`. No arm parses the body with `parse_json`, catches these exceptions or copies the transaction ids itself.
    `ManagementCall` (`AlpacaHTTP/src/http/management_call.h`, issue #2486) is the same for a management handler: it reads `ClientTransactionID` from the query (a non-zero JSON body ID replaces it once the handler reads the body through `json_body()`), finds a body field by its accepted spellings (`json_field`), and builds the envelope (`ok()`, `error()`, `failure()` for a caught exception). The log endpoints use it; a management handler moved onto it parses no `ClientTransactionID` itself.
  - `403` — a `Host` header that is not allowed, only when `http.host_check_enabled` is true (off by default; issue #392, checked in `Router::route()` before static files and routing: IP literals, `localhost`, this machine's hostname, `*.local`/`*.home.arpa`/`*.internal` and `http.allowed_hosts`; a missing `Host` passes), or a cross-origin state-changing request. Both carry the Alpaca envelope with `InvalidValue` and echo `ClientTransactionID` by the rule of the refused request (`refused_client_tx_id`, issue #4021): under `/api/` as `DeviceCall` reads it, else a non-zero query ID, then the JSON body's in any case; a test that sends another `Host` gets the 403 only with the check enabled (`Router::set_host_check_enabled(true)`).
  - `500` — unexpected internal error only.
- **The Alpaca `Value` is structured JSON, never a re-parsed string.** `AlpacaResponse::value` is `std::optional<nlohmann::json>` and `to_json` emits it verbatim. Handlers assign the real type directly — scalar, string, array, or object (e.g. `alpaca_response.value = actions;` for `SupportedActions`, **not** `actions.dump()`; `make_success_response(..., gains)` where `gains` is a `nlohmann::json` array). Do NOT serialize a structured payload to a string and rely on it being re-parsed downstream. The old `to_json` ran `json::parse()` on every string `Value` and substituted the result if it parsed — which (a) corrupted scalar string properties whose text is valid JSON (`"12345"` → number, `"true"` → bool, wrong ASCOM type on the wire) and (b) forced every array/object endpoint to round-trip through `.dump()`. That heuristic bit `SupportedActions`/`DeviceState` (every device) plus camera `Gains`/`Offsets`/`ReadoutModes`, telescope `AxisRates`, and filter `Names`/`FocusOffsets` — ConformU rejected the stringified arrays ("could not be converted to IList`<String>`"). The web UI mirror (`web/app.js parseResponseValue`) only parses a string that begins with `{`/`[`, never a bare scalar. The large camera image payload uses its own `build_image_*_payload` path and never goes through `Value`.
- **The router's `Connected=false` wait must poll `get_connecting()`, never
  `get_connected()`** (QHY ConformU session, 2026-07). The `PUT /connected`
  handler synchronously waits for an async disconnect to finish before
  replying. `get_connected()` is not a valid completion signal for that wait:
  per the [Handles/locks rule](driver-lifecycle.instructions.md#driver-concurrency--lifecycle-read-before-writing-a-driver), `set_connected(false)` correctly clears
  `connected_` at the *start* of teardown (so a throwing close can't leave
  the driver looking half-connected), which means `get_connected()` can read
  `false` while the disconnect task is still running. A wait that polled
  `device->get_connected() && device->get_connecting()` exited the instant
  `connected_` flipped — well before the task actually finished — so the
  handler replied "done" early, and the client's very next `Connect()` raced
  the still-running disconnect and was silently dropped by
  `AsyncConnectable`'s then-current connect-vs-in-flight-disconnect rule
  (a racing connect is now queued via `pending_connect_`, but the wait must
  still poll the right flag — an early "done" reply is wrong either way).
  `get_connecting()`
  alone is the one signal the base class guarantees stays true for a task's
  entire lifetime, across every driver that inherits it — see
  `test_async_connectable.cpp` for the regression test. This is a router bug,
  not a driver bug: no per-driver fix can work around a caller that trusts
  the wrong flag.
- **The router must never call `get_connected()` while `get_connecting()` is
  true — the connect side of the rule above** (SynScan hand controller,
  2026-09, issue #130). A driver that answered `get_connected()` under the
  state mutex that its `set_connected(true)` holds for the entire handshake
  would make a
  `get_connected()` call from the `PUT connected` wait or from a `GET
  connected` blocked for the whole connect and the wait's deadline (8 s then)
  never fired (25 s on a silent handset: five 5 s query timeouts). The
  wrapper-backed switch drivers (iMate PowerBox, StellaVita, ASIAIR, ASIAIR
  Plus) used to block too, inside the wrapper's `is_open()`; since issue #382
  each wrapper publishes its open state as an atomic written only inside its
  own `open()`/`close()` critical sections, `is_open()` is a lock-free read,
  and `check_docs_drift.py` classifies those drivers as lock-free only while
  that stays true. The rule applies to every driver; it would turn urgent for any
  driver whose getter took the mutex again (the blocking list is empty
  today). Every router
  site now reads `get_connecting()` first and short-circuits; while a task
  is in flight `Connected` reports false. A connect request that arrives
  mid-task is still passed to `device->connect()` so `AsyncConnectable` can
  queue it against an in-flight disconnect or drop it against an in-flight
  connect. Driver side, prefer an atomic `connected_` with a lock-free
  getter (every driver does; `async_connectable.h`'s blocking telescope list is
  empty today, as the Bisque and iOptron getters became lock-free in #910, and
  the drift gate keeps it empty; a driver that took the mutex again would
  rely on the router rule). The wrapper-backed switch list is empty since #382
  and the gate keeps it so.
  **`async_connectable.h`'s comment is the single source for both lists, it is
  gated, and no count is stated anywhere** (issue #381):
  `scripts/check_docs_drift.py` classifies every `get_connected()` override
  under `AlpacaCore/src/vendors/` by its body and fails if a blocking one is
  missing from `async_connectable.h`'s list, if a lock-free one is still named
  there, or if one cannot be classified at all. Bare numbers used to be
  restated in four places, had nothing tying them to the code, and drifted
  repeatedly — including a fresh stale count introduced by the PR that was
  correcting the others. State the rule, not the arithmetic. Regression tests:
  the `test_routing` cases over the mutex-holding slow stub in
  `AlpacaHTTP/tests/test_routing_support.h`, and
  `AlpacaCore/tests/test_synscan_async_park.cpp`.
  **`PUT connected` returns the outcome (issue #776).** It waits for the
  connect task to end (bounded by `Router::connect_wait_limit()`, 60 s) and
  replies success only when the device is connected; a failed connect is a
  `DriverException` carrying the driver's reason (ASCOM `Connected`: "Do not
  use a NotConnectedException here"), and a connect still running at the limit
  is a `DriverException` and is withdrawn when no other client holds the
  device. The old 8 s reply with the connect still proceeding is gone. After a
  failed Platform 7 `Connect()`, `GET connecting` raises the stored failure
  (`AlpacaDriver::get_connecting_error()`, kept by `AsyncConnectable`) as a
  `DriverException` on every read until the client's next accepted Connect or
  Disconnect, and for 30 s at most (`AsyncConnectable::kConnectingErrorHold`,
  issue #3619: a client that reads `Connecting` before it connects, as
  ConformU does, must not be turned away by an earlier attempt's failure);
  `LastConnectError` on the management API is separate and keeps
  the reason across a Disconnect.
  **Known gap (narrow, code review on PR #3):** `get_connecting()` and
  `get_connected()` are two separate calls, not one atomic snapshot — if a
  connect task starts in the gap between them, the `get_connected()` call
  could still block on a mutex-holding driver's handshake (none today; the list is empty).
  Far narrower than the bug this rule fixes (needs a second request to land
  in a specific few-instruction window, not just a slow connect), and not
  worth a structural fix here: closing it means every driver exposing one
  atomic "get state" call instead of two, a bigger change than this PR's
  scope. Left as a known risk rather than solved.
- **`Connected` is per-client, refcounted by the router — never wire an
  endpoint straight to `device->connect()`/`disconnect()`** (issue #160).
  Alpaca is designed for several clients sharing one device (imaging app +
  guider on the same mount), so the router keeps a per-device registry of
  connected clients keyed by a length-prefixed `<addrlen>#<addr>#<ClientID>`
  composite (issue #163: the server stamps `Request::remote_address()` from
  `getpeername`, so ClientID-less clients on different hosts get distinct
  anonymous slots; the length prefix keeps a client-supplied ClientID from
  forging a collision with another (address, ClientID) pair, and an empty
  address degrades to ClientID-only; `ClientConnectionLedger::client_key`) in
  `ClientConnectionLedger` (`src/http/client_connection_ledger.h`, issue #2521,
  tested alone in `test_client_connection_ledger.cpp`): first client in powers the upstream link, `PUT connected=false`
  (and Platform 7 `disconnect`) only tears it down when the LAST registered
  client leaves, and `GET connected` answers the *caller's* registration
  AND-ed with device state (ClientID-less requests read raw device state on
  GET). Supporting rules: a dead upstream link
  (`!get_connected() && !get_connecting()`) clears the whole registry so
  every client observes the failure; a failed connect drops the caller's
  registration; any request from a client refreshes its registration, and
  registrations idle >10 min expire so vanished clients can't pin the
  device connected; a device holds at most 256 registrations and one address
  (one /64 for IPv6) at most 48 of them, past which `Connected=true` is
  `InvalidOperation`; device removal clears the registry entry (the map is
  keyed by driver pointer — a later driver at a recycled address must not
  inherit registrations). A per-device connection-op mutex
  (`ClientConnectionLedger::op_mutex`) serializes the whole decision + driver call
  so a client connecting during another client's last-out teardown can't
  register against a link about to drop; it is held across the blocking
  connect/disconnect waits (same-device ops queue) while the registry mutex
  itself still never spans driver calls — and `ClientConnectionLedger::clear`
  must never erase the op-mutex entry (it runs under the op mutex; erasing
  would let a concurrent op mint a fresh mutex and bypass serialization) —
  op-mutex entries are reaped only by `ClientConnectionLedger::purge`,
  called in `handle_remove_device` AFTER the op lock is released and the
  device is out of the DeviceRegistry (issue #162); `device_is_current`
  guards every map insertion so a straggler request that fetched the device
  shared_ptr before a removedevice can't re-insert entries nobody will reap
  (registering handlers throw InvalidOperation, the op-mutex accessor hands
  back an ephemeral mutex). If you add any new
  endpoint that connects or disconnects a device, route the decision
  through this registry and take the op mutex.
  The same registry feeds the web UI's activity dot (issue #1764):
  `configureddevices` reports per device `ActiveClients` (registrations
  refreshed inside the 10 minute window) and `LastClientRequestAgeMs` (age
  of the newest, absent when none) from `ClientConnectionLedger::activity`, which reads
  the map only and never calls the driver. A device request carrying
  `X-AlpacaBridge-Client: web-ui` (the web UI's own, `WEB_UI_CLIENT_HEADER` in
  `web/format.js`) skips the per-request refresh in `handle_device`; a
  `Connected` GET or PUT still registers or refreshes as before, and the web
  UI sends neither (its only device request is the Celestron calibration
  action). The header is the web UI's alone: an Alpaca client that copies it
  stops refreshing its own registration, which then expires after 10 minutes.
  The registry clock is
  injectable (the ledger takes it at construction; a router test passes it as
  `Router`'s third constructor argument); the 10 minute window is unchanged.
- **Parse every request body with `parse_json()`** (`json_utils.h`), never with
  `nlohmann::json::parse()`: it refuses more than 64 nested levels. Copying and
  `dump()` recurse once per level, so one 60 KB body of brackets in an Action's
  `Parameters` overflowed the stack and ended the process. Tests: the nesting
  cases in `test_json.cpp` and `test_router_management.cpp`.
- **An imagearray body is shared and counted** (`build_shared()`,
  `src/http/image_payload.h`, issue #1716). One image is built at a time; GETs
  of one frame share one encoded body, during the build and for as long as a
  response still holds it. A camera names its frame by its LastExposure pair
  while ImageReady is true, and any non-GET on that camera ends the sharing
  (`ImageBuildEpoch`). No image is built while unsent bodies fill
  a quarter of the memory of the host (256 MiB to 1 GiB): the GET waits up to 30 s,
  then gets `DriverException`. Do not hand out an encoded image as a plain
  `std::string` body: it would not be counted. Tests: `test_image_payload.cpp`
  and the imagearray cases in `test_routing_paths_and_camera_images.cpp`.
- **Connections are persistent (HTTP keep-alive) — never emit
  `Connection: close` on a normal response** (2026-09-07). `Response::to_string()`
  defaulted to `Connection: close`, and `Server::handle_connection` served one
  request per TCP connection — real non-compliance with the README's existing
  keep-alive claim, and unnecessary overhead for every long-lived Alpaca
  client (NINA, PHD2, ConformU). Connections now persist across requests
  (`Server::serve_one_request` serves one; the reactor, below, holds the
  connection between them) (RFC 7230 §6.3: HTTP/1.1 persists unless the client sends
  `Connection: close`, HTTP/1.0 closes unless it sends `Connection: keep-alive`),
  carries pipelined surplus bytes into the next request, marks the
  response `Connection: keep-alive`, respects a handler-set `Connection`
  header, and drops an idle connection after `kKeepAliveIdleSeconds` (15 s,
  well under the per-request slowloris bound) so idle clients cannot pin the
  worker pool. Error responses (`send_error`) still close. Regression tests:
  the keep-alive cases in `AlpacaHTTP/tests/test_server_socket.cpp`.
  **Not a fix for ConformU FAST-target misses** (Raspberry Pi 3B, ZWO
  ASI533MC Pro and Sky-Watcher EQM-35): three properties per device
  (`CameraState`/`CameraXSize`/`SensorType`; `DeviceState`/`AlignmentMode`/
  `EquatorialSystem`) deterministically miss the 0.1 s FAST target by
  ~150-200 ms across every run, while the server itself answers in 2-8 ms and
  ~50 other FAST members on the same run are within 20 ms — so it looked like
  a transport cost, and an initial `strace` on both processes (server, and
  ConformU under strace) showed the gap followed by a `socket()`/`connect()`
  pair, which read as ConformU stalling before opening its next connection.
  That reading was wrong: re-run after this fix, with `strace` confirming a
  single `accept()` for the entire 274-request run (one TCP connection, real
  keep-alive), reproduced the identical three misses at the identical
  magnitudes. Correlated tracing during a live miss showed the server idle in
  `recvfrom` the whole gap while ConformU's only activity was
  `futex`/`epoll_pwait` — a stall entirely inside ConformU's own .NET process,
  unrelated to sockets. Diagnostic rule this earns: a FAST miss on a constant
  getter that curl answers in ~2 ms is not driver latency, but don't assume
  transport either — the `socket()`/`connect()` adjacency in the first trace
  was coincidental, not causal; correlate both processes on one clock and
  confirm before writing up the mechanism. **Resolved 2026-09-12**: the stall
  was ConformU 4.5.0's own arm64 release bug, not AlpacaBridge or a Pi 3B
  hardware limit. The official `linux-arm64.tar.xz` 4.5.0 asset ships without
  `PublishReadyToRun`, so .NET JIT-compiles each generic-over-value-type
  instantiation on first use, charging the first member of each response
  type ~130-220 ms regardless of how fast the driver answers
  ([ConformU#31](https://github.com/ASCOMInitiative/ConformU/issues/31),
  fixed in 4.5.1; see `SUPPORTED-DRIVERS.md`'s General Notes). Confirmed on
  this exact rig, same driver build, only ConformU swapped for 4.5.1 (PR
  #462): `CameraState` 0.187s→0.015s, `CameraXSize` 0.168s→0.005s,
  `SensorType` 0.172s→0.004s. The 4.5.1 side is the report PR #462 committed at
  `AlpacaCore/conformu/ZWO/ASI/ASI533MC Pro/Linux-arm64.txt` (merge `8bd5f157e`;
  a later run has replaced that file, so read it from git history); the 4.5.0
  before-numbers exist only in PR #462's discussion. The mount's identical three-member signature is
  presumed the same cause, not independently re-confirmed on a Pi 3B. No
  Pi 5 needed — install 4.5.1 and re-run.
- **Persistent connections are capped at `kMaxRequestsPerConnection` (1000
  requests)** (2026-09-08). Making connections persistent removed the
  per-request handshake cost, but also removed the only thing that used to
  free a worker automatically: with a fixed 32-thread pool and no
  backpressure on `connection_queue_`, a handful of clients that simply keep
  a connection alive (sending a request at least every `kKeepAliveIdleSeconds`)
  — accidentally, from several long-lived Alpaca clients, or adversarially —
  could each pin one worker indefinitely. `handle_connection` now forces
  `keep_alive = false` once a connection has served this many requests,
  which cannot be overridden back to keep-alive by the client or a handler's
  own `Connection` header. The reconnect this costs a well-behaved long-lived
  client (PHD2 autoguiding, ConformU) is negligible next to the per-request
  handshake this whole feature exists to avoid. **Also capped by wall clock**:
  `Config::keep_alive_lifetime_seconds` (300 s default; settable so the cap
  can be tested, see the lifetime-cap case in `test_server_socket.cpp`)
  forces the same reconnect regardless of request count, since the count cap
  alone still lets a connection that sends one request every
  `kKeepAliveIdleSeconds` stay persistent for up to ~4 hours (1000 × 15s)
  and simply reconnect afterward (PR #2 review, round 2). **The lifetime cap
  is enforced only on a response** (`Connection: close` on the first one
  past it), never by closing an idle socket the moment the cap passes: that
  would race a polling client's next request, which would meet EOF instead
  of an answer, and .NET `HttpClient` does not retry a PUT on a dead pooled
  connection. An idle connection past the cap just runs out its idle gap.
  The handler-set `Connection` header comparison (`server.cpp`) is
  case-insensitive for the same reason `wants_keep_alive` is on the request
  side. The outgoing
  `Connection` header is now always rewritten to match the final `keep_alive`
  decision, rather than only set when absent -- a handler that had set
  `Connection: keep-alive` before the count/lifetime caps forced closure
  would otherwise leave that stale header on the wire, telling the client
  keep-alive while the server closes right after (review round 3). Not
  reachable via any handler today, fixed defensively.
- **`kMaxRequestsPerConnection` hardware-validated** (2026-09-09, EQM-35 rig
  Pi 3B, `astropi`): a standalone build of this branch was run on a spare
  port (6900, discovery off, no vendor devices attached — the live
  `alpacabridge.service` on 6800 and the mount's serial port were untouched
  throughout) and driven with a script sending 1000 requests down one TCP
  connection. Requests 1-999 each answered `Connection: keep-alive`; request
  1000 answered `Connection: close` and the server actually closed the
  socket (confirmed via a follow-up `recv` returning EOF, not just the
  header). All 1000 requests completed in 0.33s with no dropped or stuck
  connection, and a fresh reconnect immediately after got `keep-alive`
  again, confirming the server isn't left in a bad state post-cap. Only
  the x86 loopback unit test (`test_server_socket.cpp`) had exercised this
  before; this is the first real-network, real-hardware confirmation the
  count-based cap actually fires.
- **No ConformU run**, deliberately: this change touches only `AlpacaHTTP`'s
  connection-handling layer, not any device driver, so there is no new
  device behavior to conformance-check.
- **The keep-alive loop checks `running_` and closes on the next response
  once `stop()` has begun** (2026-09-09, final review pass). `stop()` joins
  every worker, and a worker only leaves `handle_connection`'s loop when the
  connection ends — so an ACTIVE client (NINA/PHD2 polling every second)
  held its worker, and therefore `stop()`, until the 300s lifetime cap.
  systemd's default 90s `TimeoutStopSec` would SIGKILL the service first,
  and the same applies to the management restart/shutdown endpoints: the
  router's delayed thread (Router-owned, joined at teardown) always calls `stop()` for a restart, and for a
  shutdown only when no shutdown callback is installed (otherwise the
  embedder's own `stop()` is the call that blocks). Before keep-alive a
  worker only ever held one request, so this was a genuine regression the
  caps did not cover: they bound how long a connection may live, not
  whether it outlives the server. Measured with a client sending every
  2s: `stop()` blocked 26,006 ms and served 13 further requests before
  the check, 1 ms after.
  With the reactor (below) no worker is ever parked, so `stop()` no longer
  waits out an idle gap at all: a request in flight is answered with
  `Connection: close`, a request that has arrived in full at the reactor's final
  zero-timeout poll is handed to the draining workers and answered the same
  way, and idle connections are all sent FIN at once, given one shared
  100 ms window, drained and closed (measured: 114 ms with three parked
  clients; 14 s on the pre-reactor design with two). Regression test:
  the "stop() must not wait out an ACTIVE keep-alive client" case in
  `AlpacaHTTP/tests/test_server_socket.cpp`. It stops the server that the
  cases above it share; every case after it starts its own.
- **`stop()` ends a connection that a slow peer holds** (issue #3918).
  `kStopGrace` (2 s) after it wakes the workers, `cut_slow_connections()`
  shuts down the socket of a response still being sent. A request that is
  still arriving holds no worker: the reactor closes it at its last look, and
  one that arrived in full, perhaps an AbortSlew, is still served. A response
  begun after the stop has the
  grace as its own send deadline, so the short reply to a slow driver call
  still goes out. A running handler is not ended: its driver call has its own
  bound. Order: reactor, workers, then `rtc_probe_thread_`, which enforces the
  MoveAxis leases until no request can reach a driver, then the listener.
- **A process that ends calls `Server::shut_down()`, not `stop()`** (issue
  #3918). It sets `final_stop_`, which `start()` and `start_async()` honour,
  joins the router's delayed restart, then stops. A plain `stop()` can overlap
  a restart, which then starts the server again below the embedder's driver
  teardown.
- **`Response` header names compare case-insensitively** (2026-09-09, review
  round 5). `Response::headers_` was a plain case-sensitive map while
  `Request` lowercases its keys on parse, so the keep-alive override's
  `get_header("Connection")` / `set_header("Connection", ...)` would have
  missed a handler's `connection: keep-alive` and emitted BOTH lines — the
  stale-keep-alive-on-a-closing-socket bug (round 3) back through a different
  door. `set_header` now replaces any other spelling of the field (keeping
  the caller's casing for the wire), `get_header` and `to_string()`'s
  default-`close` check match case-insensitively. No handler sets a
  `Connection` header today; the override exists precisely for the day one
  does. Test: the `Response` case in `test_routing_clock_check_wifi_and_responses.cpp`.
- **A worker gets only requests that have arrived in full.** The reactor
  collects the headers and the body with `RequestCollector`
  (`request_collector.h`: framing only, no I/O, never waits) and queues a
  connection once its request is complete or refused. So clients that never
  finish a request, from any number of addresses, cost a connection each and no
  worker: a per-address limit alone did not help, since ten addresses filled
  the pool. Never read a client socket in a worker. Rules this earns:
  - A connection that holds a complete pipelined request is never parked (issue
    #234): the reactor polls the *socket* and would not see it, so the worker
    serves it at once. One that holds only the beginning of a request goes back
    to the reactor, which collects the rest.
  - Each phase has its own deadline, set when the phase begins and enforced by
    the reactor (`arm_request_deadline()`): 15 s for the first byte of the next
    request (`kKeepAliveIdleSeconds`; 30 s, `kSocketTimeoutSeconds`, for the
    first request), 10 s from there to the end of the headers
    (`kHeaderDeadlineSeconds`, issue #1694), 30 s from there to the end of the
    body (`kBodyDeadlineSeconds`). An idle connection is closed with no answer,
    a request in progress is answered 408. A received byte never moves the
    deadline. A stray CRLF between requests is padding, not a request.
  - Requests in progress hold at most 16 KiB each plus 16 MiB together
    (`kFreeCollectedBytes`, `kMaxCollectedBytes`); a larger request over that is
    answered 503. The count ends when a worker takes the request.
  - Workers take complete requests before refused and expired connections, whose
    graceful close can hold a worker for 400 ms: a crowd of slow clients expires
    at the same time.
  Tests: `test_request_collector.cpp`; the slow-body, pre-carried-headers,
  header-deadline, body-deadline, 300-connection, expired-crowd and memory cases
  in `test_server_socket.cpp`.
- **Persistence is opt-in: a connection may only stay open for an exchange we
  framed correctly** (2026-09-08, PR #233 review). Keep-alive turned every
  latent framing gap into a stream desync, because leftover or mis-framed
  bytes are now read as the *next* request instead of dying with the
  connection. `may_persist(request, response)` in `server.cpp` is the single
  gate: an unknown method or a response without `Content-Length` is answered
  normally and then closed. Do not add a per-bug patch for each new framing
  construct — widen the gate instead, so the failure mode of anything we do
  not understand is one extra TCP handshake rather than a client reading our
  bytes as the head of its next response. In particular **do not add `HEAD` to
  `Request::parse_method`**: it would route, and the router answers with a
  body that a HEAD client must not receive. Tests: the HEAD and chunked cases
  in `test_server_socket.cpp`, and the `Content-Length` default case in
  `test_routing_clock_check_wifi_and_responses.cpp` (every `Response::to_string()` emits exactly one).
- **`Transfer-Encoding` is rejected with 501, not ignored** (same review; listed as a deliberate departure in [the LAN surface threat model](../../docs/decisions/0007-lan-surface-threat-model.md)).
  `RequestCollector` frames bodies from `Content-Length` only, so a chunked body
  read as zero-length left its chunk framing on the wire to be parsed as the
  next request — request-smuggling-shaped behind any intermediary that does
  understand chunked. If chunked support is ever added, it must be added to
  the body reader *and* the gate above, together. Test: the chunked case in
  `test_server_socket.cpp`.
- **Close the write side and drain before `close()`** (same review). On Linux
  `close()` on a socket with unread bytes queued sends RST, and the peer's
  stack then discards its receive buffer — including a response we sent that
  it has not read. Keep-alive makes this ordinary: at the request-count and
  lifetime caps and on the `stop()`/restart path, a polling client usually has
  its next request already in flight. Use `util::socket_close_graceful`, never
  a bare `util::socket_close`, on a **client** socket. The drain budget is
  deliberately short (100 ms x 4) so it cannot become the worker-pinning
  problem it sits next to. `Server::close_connection` is the single
  client-close site (it also keeps `live_connections_` honest). The two
  non-graceful calls, both from the reactor, are safe because nothing is
  queued, so `close()` sends FIN: at `stop()` for a socket it has just drained,
  and when a recv reported that the peer closed or reset the connection. The listener closed by `stop()` is not a client connection. Test: the
  graceful-close case in `test_server_socket.cpp` (a `Connection: close`
  request with 10 KB of trailing bytes the server never reads; on Linux a
  bare `close()` still delivered the queued response but ended the
  connection in `ECONNRESET` instead of EOF, and Windows stacks discard the
  queued response outright).
- **Idle connections live on the reactor, never on a worker; `thread_pool_size`
  bounds concurrent REQUESTS** (2026-09-08, issue #234, replaces the #233
  reserve stopgap). `Server::reactor_loop` (one thread) parks every
  connection without a complete request on a `poll()` set with a self-pipe for
  wakeups; when a request is complete it goes to `ready_queue_`, a worker serves
  exactly one request (`serve_one_request`), keeps going only while the next
  one is complete, then hands the connection back (`park_connection`). A
  `Connection` (fd, remote address, collected bytes, request count, open time,
  deadline) has exactly one owner at a time and moves by `unique_ptr`. Rules
  this earns:
  - Never block in the reactor; it receives with `MSG_DONTWAIT`. Expired connections are handed to a worker
    marked `close_only` so the graceful drain happens off the poll thread,
    and the hardware-RTC probe (#314), which can sit on a wedged I2C bus for
    about a second, runs on its own low-frequency timer thread rather than
    between two `poll()` calls.
    The one exception is the final pass at `stop()`: after a zero-timeout
    poll hands already-arrived requests to the draining workers, every
    remaining idle socket gets `shutdown(SHUT_WR)`, one shared 100 ms
    `poll()` so peers can react to the FIN and in-flight bytes can land,
    then a non-blocking drain and `close()`. That is `socket_close_graceful`
    applied to all of them in parallel; a plain `close()` straight after the
    zero-timeout poll left a microsecond window for an RST (PR #235 review).
  - Workers carry a generation number (`worker_generation_`, bumped by every
    `run_server()`, waits notified). A worker that detached itself because
    `stop()` was called on it (no current handler does; the management
    endpoints restart on the Router's delayed thread) exits on the generation check
    instead of surviving as an extra thread once `start()` clears
    `shutdown_workers_`. Wake permits are released per live worker
    (`worker_count_`), not per `thread_pool_size`, so any number of detached
    stale workers get their wake-and-exit. **Count at spawn, not in the
    thread body**: a `stop()` landing before a new thread executes its first
    instruction would otherwise undercount, leave that thread with no permit,
    and hang the join (PR #235 review round 4). `run_server()`'s spawn phase
    and `stop()`'s reactor/worker teardown are serialized by
    `lifecycle_mutex_`; `stop()` releases it before joining the server
    thread (which may be about to take it), and the spawn phase bails out
    under it when `running_` is already false, so `start_async()` followed
    at once by `stop()` is safe. Test: the churn case in
    `test_server_socket.cpp` (20 start/stop pairs with no settle time, then
    a served request). The reactor keeps a self-detach branch too, but it runs
    no handler code and cannot be the caller.
  - The reactor's wake pipe is created once in the constructor and closed
    only in the destructor. It is read lock-free by `wake_reactor()` from
    any thread, and a worker orphaned across a restart could still call
    that while a per-start recreation was in flight (PR #235 review round
    3); immutable descriptors have no such race.
  - **No server thread is ever detached on the self-join path.** A thread
    `stop()` cannot join because it is running on it (a handler calling
    `stop()` synchronously; no current handler does) goes into
    `orphaned_threads_`, and the next `stop()` from another thread or the
    destructor joins it. The threads this covers are the accept/server
    thread, the reactor, the worker pool and the RTC probe timer
    (`rtc_probe_thread_`, #314) -- the last spawns alongside the reactor, is
    joined after the workers and takes no lock `stop()` holds. Since #547 the same thread also
    ticks the client-silence motion watchdog every second
    (`Router::run_motion_watchdogs`); it rides this thread rather than the
    reactor or a thread per device for the identical reason the RTC probe
    does -- its mount I/O (`Slewing`/`AbortSlew`) must never block `poll()`.
    So nothing can touch a
    `Server`'s members, the wake pipe included, after the destructor returns
    (review round 5). Destroying a `Server` from inside one of its own
    handlers is not supported.
    **Exception (issue #507, `join_or_abandon()`):** if `pthread_join` fails
    on any of these threads on the CROSS-thread path (`ESRCH`/`EINVAL` --
    `EDEADLK`, the self-join case, is excluded, since it never reaches
    `join_or_abandon()`), the thread IS detached rather than retried: a
    second `join()` on a handle that already failed once is not provably
    non-blocking (`docs/decisions/0002-server-thread-ownership.md`), so
    retrying it from `join_orphaned_threads()`, which runs under
    `lifecycle_mutex_`, risks a deadlock instead of a clean failure. This is
    a fault path, not normal operation -- neither the original PR nor its
    review could demonstrate it reachable through the current test harness
    -- but if it fires, the invariant above is void for that one thread: it
    can still touch `this` (the wake pipe included) after `~Server()`
    returns. `close_wake_pipe()` racing a detached worker's `wake_reactor()`
    is the concrete consequence; nothing currently guards it.
  - The reactor enforces the arrival deadlines above and nothing else. Caps that should end with a
    `Connection: close` response (request count, lifetime) belong in
    `serve_one_request`, see the lifetime note above.
  - `Config::max_connections` (512 default; `RLIMIT_NOFILE` is 1024 on a
    typical systemd unit and the other half is for SDKs, serial ports and
    logs) bounds live connections across all owners. Both it and
    `keep_alive_lifetime_seconds` are settable from the config file
    (`http:` section keys of the same name) and the environment
    (`ALPACAHTTP_MAX_CONNECTIONS`, `ALPACAHTTP_KEEP_ALIVE_LIFETIME_SECONDS`),
    routed through the clamping setters so every path clamps alike; tested
    in `test_config.cpp`. At the bound the accept
    loop pauses and new clients wait in the listen backlog (64) rather than
    being refused; an idle connection expires within 15 s.
  - `Config::max_connections_per_ip` (32 default, 0 = off; `http:` key of the
    same name, `ALPACAHTTP_MAX_CONNECTIONS_PER_IP`) caps open connections per
    peer address. It is counted at accept and released in `close_connection`;
    a connection over it is closed at once with no response, logged at INFO
    at most once a minute. An IPv6 host picks its own addresses inside its /64,
    so the network is counted too, with 4 times the cap
    (`kNetworkConnectionFactor`). Every response send is bounded by
    `kSendDeadlineSeconds` (120 s) or the response's size at
    `kSendMinBytesPerSecond` (64 KiB/s), whichever is longer
    (`util::send_budget`, `socket_send_allv`'s `deadline`), giving large images
    a larger finite allowance on slow links; past it the
    connection is closed, as is one that makes no progress for
    `kSocketTimeoutSeconds` (30 s, the `stall` argument); tested in
    `test_server_socket.cpp`.
  - `Config::motion_watchdog_seconds` (open-astro#547; 30 s default, matching
    AlpacaCore's `kClientSilenceStopInterval` in `util/motion_policy.h`; 0
    disables) is settable the same way, from the config file (`server:`
    section) and the environment (`ALPACAHTTP_MOTION_WATCHDOG_SECONDS`),
    routed through its clamping setter (negative -> 0); tested in
    `test_config.cpp`.
  - **One peer address holds at most half the workers**
    (`worker_share_per_address()`, 16 of the default 32, at least 2), and one
    IPv6 /64 at most three quarters (`worker_share_per_network()`). A queued
    connection over the share waits in `ready_queue_`; it is never refused or
    closed, and a stop ignores the share. A slow reader counts like any other
    request, since the count ends after the send. A worker that finds only
    held-back connections records its permit in `withheld_permits_`, and
    `finish_serving()` returns it; drop neither half, or a queued request waits
    forever. Tests: the worker-share cases in `test_server_socket.cpp`.
  - Apart from that share, do not reintroduce a worker-side counter or reserve:
    the previous design counted busy workers as parked and pushed clients to
    close-per-request at exactly the busiest moments (review of #233).
  - `live_connections_` is exact by construction (one increment at accept,
    one decrement in `close_connection`) and is **never reset**; a
    connection that straddles a management restart balances in whichever
    generation it closes. `reset_queues_for_start()` closes anything left in
    `ready_queue_`/`reactor_incoming_` through `close_connection` rather than
    clearing it. (PR #235 review flagged a start-time reset as an underflow
    that would gate `accept()` forever; the restart endpoint runs `stop()` on
    the router's delayed thread, so every connection is already closed and
    the count already zero before the reset ran, but the reset was wrong on
    principle and is gone.)
  - Restart-path tests must not use `is_running()` as a readiness signal:
    since #713 it stays true for the whole of a restart, so it never tells
    the OLD generation from the new one, and a client connecting before
    `stop()` lands in a listener about to close and reads a reset. Wait for
    a parked bystander to see EOF (proof `stop()` ran), then for
    `restart_in_progress_for_test()` to clear (`wait_for_restart_done()`:
    `start_async()` has returned), then for `bound_port()` to be non-zero
    (`wait_for_bound_port()`; the new listener is bound after
    `start_async()` returns), and retry `connect()`. And lines "missing" from a test log after an
    `EXPECT` abort are usually buffered stdout lost at `abort()`, not a hang;
    confirm with a backtrace (`pidof test_server_socket`, never `pgrep -f`
    with a pattern that matches your own shell) before chasing one.
  Tests in `test_server_socket.cpp`: the reactor pool case (2 workers, 4
  idle keep-alive connections all kept alive and all served again, 3
  connect-and-never-send clients, a late client still served), the
  lifetime-cap case (2 s cap, own server), the max-connections case (bound
  of 2, third client waits in the backlog and is served once one is
  released), the restart case (two management restarts back to back on a
  bounded server, each with a parked bystander closed and three fresh
  clients served afterwards), and the idle-parked assertions in the final
  `stop()` case. On
  the pre-reactor design the pool case fails at its second keep-alive
  assertion and the `stop()` case fails on a 14 s stop.
- **Test-suite hygiene for socket tests** (same review). `peer_closed()` must
  save and restore `SO_RCVTIMEO` — leaving its short budget on the socket made
  every later `read_one_response()` flaky on loaded CI and reported a slow
  response as "server closed". The test `send_all` must pass `MSG_NOSIGNAL`,
  since several cases deliberately provoke a server-side close and the suite
  installs no SIGPIPE handler.
- Regression tests for the above live in the `test_routing` target (`AlpacaHTTP/tests/test_routing*.cpp`) and run vendor-free.
