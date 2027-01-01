---
applyTo: "AlpacaHTTP/**,docs/wifi-*.md"
---

### WiFi manager (AlpacaHTTP, 3.4.0)

Related decision: [LAN surface threat model](../../docs/decisions/0007-lan-surface-threat-model.md) (who may reach the Wi-Fi API and what it can change).

- NM D-Bus property types matter: `ActiveConnection`, `Ip4Config`, and
  `ActiveAccessPoint` are object paths ("o"), not strings — reading them
  with `sd_bus_get_property_string` fails sd-bus's type check silently
  (empty result, no error), which presented as "hotspot shows off while
  broadcasting". Use a dedicated "o"-typed reader.
- Shared-mode (hotspot) activation needs polkit
  `org.freedesktop.NetworkManager.wifi.share.protected` in
  addition (never `.share.open`: the server never starts an open hotspot, #1715) to `network-control` — the failure ("Not authorized to share
  connections via wifi") only appears at ActivateConnection time and was
  found by live-testing the endpoint, not by review.
- NM `Update()` with a `802-11-wireless-security` section declaring
  `key-mgmt` but omitting `psk` PRESERVES the stored secret
  (hardware-verified on the Pi 5 rig). `GetSettings()` never returns
  secrets, so this cannot be confirmed from read-back — verify on hardware
  when in doubt.
- `Update()` replaces the whole profile, so an edit of a stored profile goes
  through `patch_connection()`, the hotspot in `set_ap()` too: an image's
  profile carries settings the board needs (without `pmf=1` the iMate's
  hotspot did not start, issue #4355). `SVal::removed()` drops a key. A key the
  old replacement dropped by accident may have to go on purpose: a pin to an
  interface that is gone, a `key-mgmt` that is no passphrase hotspot, and the
  legacy `ipv4.addresses`, which NetworkManager lists beside `address-data` and
  prefers when both are sent. What a hotspot save writes is in
  [`docs/wifi-api.md`](../../docs/wifi-api.md); a new owned key goes there too.
- "Not running" is not "must never start" (issue #4414): with one radio the
  hotspot is off whenever the device is on a network. A save sends the stored
  `Autoconnect` back unless the user used the switch; `Enabled` is only about now.
- NetworkManager keeps no record of a failed join: by the next request the device
  is at disconnected or hosts the hotspot again (issue #4415). `activate_join()`
  matches the device's `StateChanged` signal for the time of one join. Signals
  wait on the connection until `sd_bus_process()` in `alive()` reads them, so no
  thread waits; release the match once the join has settled, or dbus-daemon
  queues signals for a page nobody opens. A wrong passphrase mostly shows as
  reason 7 (`no-secrets`), on WPA3 also as 53 (`ssid-not-found`), and a timed-out
  association gives 7 too: word a reason as probable. It is logged at INFO.
- A lost reply to `PUT /wifi/connect` is not a refusal: with one radio the browser's
  network can go first. The page follows the join all the same (`wifiStartJoin`).
- One `sd_bus*` connection is not thread-safe: every method serializes on
  one mutex. A wait between bus calls must not carry anything read from the
  bus across an unlock (a review round caught an unlock-during-sleep race).
  `scan()` waits 1.5 s for the driver with the mutex free, so other calls go
  on, and afterwards it opens the bus and resolves the device again. One scan
  runs at a time (`scan_mutex_`, only ever tried, taken before `mutex_`): a
  parallel one returns `last_scan_`, or before any scan has ended the list
  NetworkManager holds. Each of them would hold a server worker for the wait
  otherwise, and one address may send enough to take them all. Blocking work
  that touches no bus state (nl80211 netlink) belongs outside that mutex,
  on its own serialization if ordering matters.
- Vendor driver capability reports lie: RK3568 `bcmdhd` tells NM 2.4-only
  while 5 GHz hotspots work; iMate `unisoc_wifi` returns nothing to
  unprivileged `iw` and rejects wpa_supplicant's WPA2 group-key install
  (hostapd's sequence works). Board matrix in `docs/wifi-manager-design.md`.
- 5 GHz AP init fails under the WORLD/00 regdom on some drivers — the
  persisted country must be applied at daemon startup (main.cpp), BEFORE
  NM's boot-time AP autoconnect, not lazily on first request.
- Even when 5 GHz AP init *succeeds* under WORLD/00, the AP can beacon on a
  world-domain-forbidden channel (seen live: NM auto picked ch 149 on the
  OPi 4 Pro) that clients refuse to see or join — "the network disappeared".
  `set_ap` therefore rejects band "a" until a country is persisted, and the
  web UI front-runs that with a message pointing at the country selector
  (3.5.1). 2.4 GHz is exempt: ch 1-11 are world-domain legal, which is why
  the shipped images default to 2.4 GHz ch 6.
- `WifiManager`'s profile test seam
  (`AlpacaHTTP/include/alpacahttp/wifi_manager.h`, in `util::detail`) is
  borrowed, test-only injection for `save_profile()`'s connection lookup,
  device-role lookup (which carries the adapter list and each permanent MAC,
  issue #856), add and patch operations, and for exactly two more operations:
  `set_client_adapter()` with its re-pin of saved client profiles, and the
  re-pin `connect_profile()` does before it activates (the activation itself
  needs the real bus and refuses an injected backend). The fake must outlive the
  manager. Do not add production backends or route unrelated operations through
  it; injected instances refuse other operations before opening the system bus.
- The manager opens its own connection with `sd_bus_open_system()`, never the
  per-thread `sd_bus_default_system()`: requests run on many threads, and
  releasing a default connection writes to the thread that opened it, which may
  have ended. Every operation starts with `ensure_bus_locked()`, which lets
  sd-bus notice a dropped connection (`sd_bus_process()`) and opens a new one,
  so a restarted system bus needs no server restart (issue #3922).
- Everything else is tested over a fake NetworkManager, not the profile seam:
  `AlpacaHTTP/tests/fake_nm_bus.cpp` defines every sd-bus call
  `wifi_manager.cpp` makes, and `socket(AF_NETLINK, ...)`, `send` and
  `if_nametoindex` for nl80211, over the model in `fake_nm_bus.h` (issue
  #2898; a shared system library stubbed inside its one test binary, as
  hidapi is for Astroasis). `test_wifi_manager` links no libsystemd and a
  case checks it, so no test reaches the host's bus, NetworkManager or
  regulatory domain. A new sd-bus or netlink call in the manager gets its
  definition and model there, answered as NetworkManager and the kernel do,
  on the harsher side ([decision 0015](../../docs/decisions/0015-sdk-seams.md)
  rule 4). The scan's settle wait goes through the `TaskClock` the
  constructor takes; tests step it with `FakeTaskClock`.
- Every nl80211 request asks for an ACK, and the kernel sends it as its own
  datagram after the reply; `genl_send_recv` reads through it, or the next
  request on the socket reads that ACK as its answer (issue #2898: the
  country write reported success on a refusal, and the AP-type check never
  matched).
- The client adapter preference is the adapter's permanent MAC
  (`PermHwAddress`, a typed "s" property, accepted only as six hex pairs),
  never an interface name (issue #856). An absent preferred adapter falls back
  to the automatic pick and is logged at INFO once per change, not as an error.
- The review bot login is `github-actions`; every push restarts a full
  review round — batch fixes. Test rig persisted-device state makes
  `test_routing` fail with "already registered". Since #274 each of the two
  router-backed binaries runs in its own ctest `WORKING_DIRECTORY`, so the
  files to clear are `AlpacaHTTP/build/test_routing_cwd/config/` and
  `AlpacaHTTP/build/test_persisted_devices_cwd/config/`, not
  `build/config/`.
