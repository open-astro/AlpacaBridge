---
applyTo: "AlpacaCore/src/vendors/jackery/**,AlpacaCore/include/alpacacore/vendor/jackery/**,AlpacaCore/tests/*jackery*,AlpacaCore/conformu/Jackery/**"
---

### Jackery

Devices: SafetyMonitor and a read-only Switch for the Jackery Explorer 1000 v2 power station (app model code 8),
both from one unit over Bluetooth LE. The design and its rules are
[decision 0028](../../docs/decisions/0028-bluetooth-le-through-bluez.md); this file holds the how-to.

Protocol: worked out from the Jackery Android app (v2.5.0) and checked against a real unit on 2026-12-07 and
2026-12-08 (BlueZ 5.82, Debian 13, run as the `alpacabridge` service user). Not validated by ConformU on hardware yet.

- **Advert.** The unit advertises service data under 16-bit UUID `0xBDEE` (14 bytes) and its 15-character serial in
  the manufacturer data (the company id's high byte is the first serial character). The service data is RC4 plus
  CRC-16/MODBUS; it gives the model code, a 6-byte GUID, the battery % and a reset mark.
- **Session key.** Derived offline from the serial and this scan's GUID. No cloud call, account or pairing.
- **Characteristics.** EE01 (write without response) takes the query; EE02 (notify) carries replies and pushes.
- **Frames.** Plain frames start `DF EC`. The status query is `DF EC 00 FC 03 00`, salted, CRC'd, then RC4'd
  (`encrypt_status_query`). A reply is message type 3, usually two pages (160 and 57 body bytes); the body is compact
  JSON. The unit also pushes message type 4 frames on its own (for example `{"sltb":2}`) when its state changes;
  a push merges into the last reply, a reply replaces it.
- **Fields used.** `rb` battery %, `ip`/`op` input/output watts, `bt` battery temperature in tenths of a degree C,
  `ot`/`it` hours to empty/full in tenths (999 means "not discharging" / "not charging"), `ec` fault code.

#### Read-only allowlist

The only bytes ever written to a unit are `encrypt_status_query` output
([decision 0028](../../docs/decisions/0028-bluetooth-le-through-bluez.md) rule 7). There is no function that takes a
message type, action id or body. Never add a builder for any of these, which the app can send:

- message type 4 setters (AC/DC output, charge limits, screen and light settings);
- action 96 (reboot) and action 97 (power off);
- Wi-Fi, MQTT, firmware update, time zone (message type 8) and schedule writes;
- the FF01 heartbeat. FF01 and the `0xBDFF` UUID are left out on purpose.

`Action` and `Command*` keep the `AlpacaDriver` defaults.

#### Connect

A client Connect on either device opens the shared session: check the adapter, scan for a fresh advert whose serial
matches, stop the scan, connect (retrying `le-connection-abort-by-local`), wait for services, find EE01 and EE02,
`StartNotify`, check model code 8, derive the key, then send the first query. `Connected` turns true only after a real
reply. The open budget is 60 s and 128 attempts (`JackeryLinkTiming`): on the rig a connect took 15-26 s after 30-48
aborts. The scan checks its window and the open budget after each advert that is not this unit's, so adverts that keep
arriving do not extend it (#3922). Every wait of the open checks the cancel flag at least every 50 ms; the cleanup calls (`StopDiscovery`,
`StopNotify`, `Device1.Disconnect`) do not, so a cancel never skips them, and their own 1-2 s timeouts bound them.

- **A unit with its wireless asleep** (rig 2026-12-10) went silent for minutes, or sent its serial with no `0xBDEE`
  service data, even with its screen on; a screen-button press did not wake it. Without service data there is no
  GUID and so no key: the scan skips that advert and, if no full one follows, the refusal says the unit was heard and
  names the screen's Wi-Fi/Bluetooth icon. The full advert came back once that icon blinked.
  Seen once: on 2026-12-20 (7.0 test plan #3489) cold connects on two ASIAIR Plus boards (CM4 and RK3568) all
  succeeded within 3 to 28 s with the screen off and the Wi-Fi/Bluetooth icon off, so neither turns the advert off
  on its own. Keep the refusal; do not treat the screen or icon as a wake rule.
- **A unit BlueZ already holds connected** (left by a crashed bridge or another client) stops advertising. The scan
  offers its cached advert from `GetManagedObjects` first; a device that is not connected waits for a fresh advert.

- **MTU is never checked.** BlueZ sometimes reports MTU 23 right after connect while 173-byte pages still arrive
  intact. Read it if present and log it at DEBUG only.
- **Refusals** are `NotConnected` and name the fix: no D-Bus (install `bluez`), no adapter, adapter blocked
  (`sudo rfkill unblock bluetooth`), adapter off (`sudo bluetoothctl power on`), serial not seen in a 30 s scan, serial heard without service data (the unit's wireless asleep), model
  code not 8, unexpected EE01/EE02 layout, budget spent, or the cancel text. `JackeryLink` logs its refusal at DEBUG;
  the connect task then reports the failure at ERROR, as for every driver. A link that opens but gets no valid first
  status reply fails the Connect with `DriverException`.
- The daemon never writes `Adapter1.Powered`, never calls `RemoveDevice` and never touches rfkill (rule 8).

#### Sharing one unit

The SafetyMonitor and the Switch share the field `serialNumber` (upper-cased) and meet at Connect in the
`JackeryLink` registry, keyed by serial. The first Connect opens the radio; the other device attaches. The radio
closes when the last attached device disconnects, on that device's own thread; a getter's copy of the link never
closes it.

- A status reply less than 2 s old on the caller's task clock is reused, so the two devices together send one query
  per 5 s poll.
- A second unit's Connect, or the sibling's Disconnect, never waits behind an open: the registry lock is not held
  while a session opens. A waiter whose opener was cancelled becomes the opener.

#### Locks

Order, outer to inner: the driver's `transition_mutex_`; the registry mutex (taken only inside `acquire()`, never
while waiting or doing I/O); `JackeryLink`'s `io_mutex_` (the per-link wire lock of
[decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md); the opener holds it for the whole open).
Leaves, which take no other lock and do no I/O: the link's `open_state_mutex_` (with its condition variable),
`holds_mutex_` and `fault_mutex_`; the session holder's `stamp_mutex_` (the `LinkLostStamp` lock under it); the
`PolledState` internals; the `AsyncOperation` slot mutex. The drivers need no `mutex_`; if one is added it is a leaf.
In tests, `LockedJackeryBle`'s mutex sits above the `FakeJackeryUnit` mutex.

The BlueZ adapter starts no thread. It processes bus messages only inside its own calls, on the calling thread: the
opener during the open, then only under `io_mutex_`.

#### Served state and link health

Both drivers poll through one `util::PolledState` (period 5 s, three failures latch a fault, frame `max_age` 8 s,
loss bound `util::kLinkStalenessBound`). Getters read only the frame and atomics.

- **IsSafe.** Hysteresis on `rb`: unsafe below `unsafeBelowPercent` (default 20), safe again at
  `unsafeBelowPercent + hysteresisPercent` (default 25). The first frame after Connect needs the higher mark, so it
  fails closed. A stale frame is served as the last verdict up to the loss bound. A latched fault throws
  `DriverException`; a lost link reads `false` with no throw; after an explicit Disconnect it throws `NotConnected`.
- **Switch gauges** (ids 0-5): Battery %, Input Power W, Output Power W, Battery Temperature (0.1 deg C), Hours To
  Empty and Hours To Full (0.1 h; 99.9 means not discharging or not charging). All read-only. A stale frame is served
  as the last value up to the loss bound. A gauge the unit never sent throws `DriverException`, never a made-up 0.
  Writes answer `NotImplemented` (read-only); async writes and renames answer `MethodNotImplemented`.
- **Loss evidence** (rule 9): Device1 `Connected` false, the device, a characteristic or the adapter removed (an
  `InterfacesRemoved` that names `Device1`, `GattCharacteristic1` or `Adapter1`; another interface leaving is not),
  adapter power leaving on, `org.bluez` losing its bus owner, `Notifying` false on EE02, a write refused as not
  connected, and a failed `sd_bus_process`. It is seen at the next drain or write, so within one 5 s poll; both
  devices are lost at once.
- **Failed exchange** (feeds the latch): no complete reply within 5 s, a non-zero result code, unparsable JSON or no
  `rb`, a battery charge outside 0-100 (so a sentinel never reads safe), a reply over 8192 bytes or 64 pages. Frames
  that fail RC4, CRC, `DF EC` or page checks are dropped at DEBUG and show up only as the timeout.
- **No autonomous reconnect.** After a loss nothing scans, connects or calls BlueZ. The next client Connect opens
  fresh: a new scan, a new GUID and a new key.

#### Privacy

Never commit a real unit's serial, GUID, MAC address or captured ciphertext, and never put the key, the GUID or the
full serial in a log line, error text, Description or LinkFault, and never put a unit's Bluetooth address in any of
them (rule 11). The Description and the connect log line show only the serial's last four characters
(`serial_tail()`). Tests and fakes use only synthetic identities: the serial `TESTJACKERY0001` (`TESTJACKERY0002`
where a case needs a second unit), made-up GUID bytes and addresses of the form `AA:BB:CC:DD:EE:Fx`.

#### Host setup

- Raspberry Pi OS soft-blocks Bluetooth by default and `/dev/rfkill` is root-only. The operator runs
  `sudo rfkill unblock bluetooth` once; `scripts/host_setup.sh` prints that hint when it sees the block.
- A Pi 4 shares one radio between Wi-Fi and Bluetooth. On the rig it connected only with the hotspot off. A USB
  Bluetooth adapter helps.
- The StellaVita (CM4) on-board radio also serves its hotspot. Outdoors on 2026-12-10, among many Wi-Fi networks and
  with the mount on the hotspot, it heard other Bluetooth devices but no advert from a unit one foot away, while a
  Mac beside it heard that unit's full advert about 17 times a second. Restarting `bluetooth`, power-cycling the unit
  and turning off a nearby router's 2.4 GHz did not help. Recommend a USB Bluetooth adapter for field use.
- Before you call a unit silent, listen with a second radio (another computer or a phone scanner app). A board
  that does not hear the unit looks the same to the driver as a unit whose wireless is asleep.
- `bluez` is a `Recommends` in `debian/control`. The stock D-Bus policy lets the service user scan, connect and
  write; no group or polkit rule is needed.
- `debian/alpacabridge.service` sets no `RestrictAddressFamilies`. If one is ever added it must keep `AF_UNIX`, or
  the system D-Bus is unreachable.

#### Tests

- `AlpacaCore/tests/test_jackery_protocol.cpp`: the codec, with test-side encoders for adverts and frames.
- `AlpacaCore/tests/test_jackery_bluez_link.cpp`: the real BlueZ adapter in `alpacacore_jackery_c_api_tests`, over
  the link-time fake libsystemd `AlpacaCore/tests/fake_jackery_bluez_bus.cpp` (single-threaded, never blocks; rule 12).
  That executable links neither libsystemd nor `alpacacore_jackery`.
- `AlpacaCore/tests/fake_jackery_ble.h`: `FakeJackeryUnit` (real RC4, CRC and paging; a violation ledger that fails
  any write that is not the status query) and `FakeJackeryBle`, wrapped in `AlpacaCore/tests/locked_jackery_ble.h`.
  The link, driver, stress, contract-sweep and fake ConformU tests run over it.
- `alpacacore_tests` and the fake ConformU server link the real adapter and real libsystemd. Never connect a
  production-built Jackery driver in a test: on a dev Pi near a unit it would reach the radio.
