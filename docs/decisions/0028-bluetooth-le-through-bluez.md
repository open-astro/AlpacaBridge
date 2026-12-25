# Bluetooth LE through BlueZ over the system D-Bus

Status: accepted

## Context

The Jackery Explorer 1000 v2 power station (#3345) is the first Bluetooth device in AlpacaCore, and the first AlpacaCore code to use D-Bus. An EcoFlow power station (#501) is planned next. Issue #3184 asked how the bridge can be a Bluetooth LE client on the Pi, and #3187 settled where the transport lives: BlueZ with sd-bus, for listening to adverts. A GATT session is new: the bridge connects, subscribes and writes.

The unit speaks Bluetooth LE only. It has a write characteristic (EE01, write without response) and a notify characteristic (EE02). Each frame is encrypted with RC4 under a key the bridge derives from the unit's advert, so no cloud account is needed.

Rig evidence, 2026-12-07 and 2026-12-08, on a StellaVita board (Raspberry Pi CM4) with Debian 13 and BlueZ 5.82, run as the `alpacabridge` service user, which is not in group `bluetooth`:

- Scan, `Device1.Connect`, `StartNotify` and `WriteValue` with `type=command` all worked under the stock default-context D-Bus policy.
- A connect took 15 to 26 s. BlueZ reported 30 to 48 `le-connection-abort-by-local` failures before a connection held.
- BlueZ sometimes reported an MTU of 23 right after connect, yet 173-byte notifications arrived intact; the MTU exchange finishes later.
- A status reply came in two pages (160 and 57 body bytes). The unit also pushed frames on its own when its state changed.
- The link stayed up for more than 3 minutes idle, with one query per minute.
- Raspberry Pi OS soft-blocks Bluetooth with rfkill by default, and `/dev/rfkill` is root-only.
- A Pi 4 connected only with its Wi-Fi hotspot off: one radio serves Wi-Fi and Bluetooth.

Before this record, sd-bus was used only in AlpacaHTTP (`AlpacaHTTP/src/util/wifi_manager.cpp`, `AlpacaHTTP/src/util/software_update.cpp`).

## Decision

1. **BlueZ over D-Bus.** The bridge reaches Bluetooth only through `org.bluez` on the system D-Bus, with libsystemd's sd-bus. libsystemd is already a build dependency.
2. **One seam per Bluetooth vendor.** The Jackery vendor has its own [decision 0015](0015-sdk-seams.md) seam, `JackeryBle`, with one sd-bus implementation file linked PRIVATE into `alpacacore_jackery`. A second Bluetooth vendor may lift the BlueZ code into `util/` as a member it composes, never as a base class ([decision 0013](0013-designs-to-avoid.md)).
3. **One private connection per unit, no thread.** Each unit session opens its own `sd_bus_open_system` connection. The adapter starts no thread and runs no event loop of its own. It processes bus messages only inside the session's own calls, under the session's I/O lock. So loss evidence is seen at the next exchange, as a TCP peer close is ([decision 0009](0009-link-loss-and-relink-policy.md) point 2a). With two devices polling every 5 s, that is within 5 s.
4. **Outbound client traffic only.** A scan and a GATT session are opened by a client Connect. The bridge does not listen, accept or bind, and parses no inbound request ([decision 0023](0023-outbound-clients-in-vendor-wrappers.md) rule 1).
5. **No new privilege.** The stock D-Bus policy is enough. The package adds no group, polkit rule, capability or process start ([decision 0025](0025-daemon-privilege.md)). `bluez` is a Recommends. The daemon never unblocks rfkill or powers the adapter; Connect fails with the one-time root command instead.
6. **Read-only by construction.** The only frame the code can build is the status query. No setter, reboot, power-off, Wi-Fi, firmware or schedule frame exists.
7. **BLE evidence maps onto decision 0009.** BlueZ signals that the device, the adapter or BlueZ itself went away lose the link. A silent or garbled reply is a failed exchange, which feeds the fault latch and then the 30 s bound. Nothing reconnects on its own.
8. **MTU is not checked.** The MTU BlueZ reports is logged at DEBUG only, because it can read 23 while full pages arrive.
9. **Coverage from a link-time fake.** The sd-bus adapter is tested against a fake libsystemd in its own test executable, so no test reaches a real bus.

## Rules

The rules a change is checked against.

1. Bluetooth is reached only through org.bluez over the system D-Bus with sd-bus; no AF_BLUETOOTH socket, no process start and no BlueZ command-line tool. Scope: `AlpacaCore/src/vendors/jackery/*.cpp`. Checked by: review (a `socket(AF_BLUETOOTH` call, a fork, exec, popen or system call, or a D-Bus destination other than org.bluez and org.freedesktop.DBus).
2. Only `jackery_bluez_link.cpp` includes `<systemd/sd-bus.h>`, and libsystemd links PRIVATE to `alpacacore_jackery` only. Scope: `AlpacaCore/src/vendors/jackery/*`, `AlpacaCore/include/alpacacore/vendor/jackery/*.h`, `AlpacaCore/CMakeLists.txt`. Checked by: review (an sd-bus include or a libsystemd link elsewhere in AlpacaCore), and the `alpacacore_jackery_c_api_tests` link, which links no libsystemd.
3. Each unit session opens its own connection with sd_bus_open_system and never calls sd_bus_default; one thread at a time uses it, under the session's I/O lock once the session is shared; the adapter starts no thread. Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`, `AlpacaCore/src/vendors/jackery/jackery_protocol_wrapper.cpp`. Checked by: review (every JackeryBle call sits in the open or in a JackeryLink method that holds io_mutex_; no std::thread or AsyncOperation in these files).
4. Every D-Bus method call the adapter waits for carries an explicit timeout between 1 microsecond and 20 s; signal matches are installed with sd_bus_add_match_async and never waited for. Every wait of the session open (start_scan's calls, the advert wait and its GetAll, Device1.Connect, service resolution, the characteristic lookup and StartNotify) checks the cancel flag at least every 50 ms. The cleanup calls (StopDiscovery, StopNotify, Device1.Disconnect) and the exchanges after the open (WriteValue, the reply wait) do not, so a cancel never skips a cleanup; their own timeouts bound them (at most 2 s for a cleanup call). Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`. Checked by: `AlpacaCore/tests/test_jackery_bluez_link.cpp` (the fake fails a zero or oversized timeout; the cancel cases).
5. Input is bounded: a notification over 512 bytes is dropped, at most 256 notifications are held between reads, and a reply over 8192 bytes or 64 pages is dropped. Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`, `AlpacaCore/src/vendors/jackery/jackery_protocol.cpp`. Checked by: `AlpacaCore/tests/test_jackery_bluez_link.cpp`, `AlpacaCore/tests/test_jackery_protocol.cpp`.
6. The bridge registers no GATT application, advertisement or agent, never pairs, and scans or connects only inside a client Connect. Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`, `AlpacaCore/src/vendors/jackery/jackery_protocol_wrapper.cpp`. Checked by: review (RegisterApplication, RegisterAdvertisement, RegisterAgent or Pair; a JackeryBle call reachable outside JackeryLink's open, status or close), and `AlpacaCore/tests/test_jackery_link.cpp` (the ledger stays frozen after a loss).
7. The only bytes written to a unit are `encrypt_status_query` output, and the vendor has no frame builder that takes a message type, action id or body. Scope: `AlpacaCore/include/alpacacore/vendor/jackery/jackery_protocol.h`, `AlpacaCore/src/vendors/jackery/jackery_protocol.cpp`, `AlpacaCore/src/vendors/jackery/jackery_protocol_wrapper.cpp`. Checked by: `AlpacaCore/tests/test_jackery_protocol.cpp` (every salt decrypts to DFEC00FC0300), and `AlpacaCore/tests/test_jackery_link.cpp` (the FakeJackeryUnit violation ledger stays empty).
8. The daemon never writes Adapter1.Powered, never calls Adapter1.RemoveDevice and never touches rfkill; a blocked or powered-off adapter fails Connect with text that names the one-time root step. Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`. Checked by: `AlpacaCore/tests/test_jackery_bluez_link.cpp` (the blocked and off cases; no Powered Set or RemoveDevice in the ledger).
9. Device1 Connected false, InterfacesRemoved naming Device1 on the device, GattCharacteristic1 on EE01 or EE02, or Adapter1 on the adapter (another interface leaving, such as Battery1, is not a loss), adapter power leaving on, org.bluez losing its owner, Notifying false on the notify characteristic, a write refused as not connected and a failed sd_bus_process lose the link at the first read or write that sees them; a reply timeout, bad CRC or non-zero result code is a failed exchange. Scope: `AlpacaCore/src/vendors/jackery/jackery_bluez_link.cpp`, `AlpacaCore/src/vendors/jackery/jackery_protocol_wrapper.cpp`. Checked by: `AlpacaCore/tests/test_jackery_bluez_link.cpp`, `AlpacaCore/tests/test_jackery_link.cpp`.
10. Connect retries run only inside a client Connect, bounded by 60 s, 128 attempts and the cancel flag, and the registry lock is never held while a session opens. Scope: `AlpacaCore/src/vendors/jackery/jackery_protocol_wrapper.cpp`. Checked by: `AlpacaCore/tests/test_jackery_link.cpp` (the 128-abort and waiter-cancel cases).
11. No session key, GUID, full serial or Bluetooth address appears in a log line, error text, Description, LinkFault or committed report, and tests and fakes use only synthetic identities: the serial TESTJACKERY0001 (TESTJACKERY0002 where a case needs a second unit), made-up GUID bytes and addresses of the form AA:BB:CC:DD:EE:Fx. Scope: `AlpacaCore/src/vendors/jackery/*.cpp`, `AlpacaCore/tests/*jackery*`. Checked by: `AlpacaCore/tests/test_jackery_link.cpp` (every thrown text and log line scanned for them), and review (log arguments, the Description, and any other serial, address or captured ciphertext in a test file).
12. The sd-bus adapter is tested over a single-threaded, never-blocking link-time fake libsystemd in an executable that links neither libsystemd nor alpacacore_jackery. Scope: `AlpacaCore/tests/fake_jackery_bluez_bus.cpp`, `AlpacaCore/tests/CMakeLists.txt`. Checked by: the `alpacacore_jackery_c_api_tests` link (a missing fake symbol fails it), and review (no thread or blocking wait in the fake).

## Alternatives rejected

- **Raw HCI or L2CAP sockets.** They need `CAP_NET_RAW`, a new privilege ([decision 0025](0025-daemon-privilege.md)).
- **Running `bluetoothctl`, `gatttool` or `rfkill`.** The daemon starts no process (decision 0025 rule 2).
- **SimpleBLE.** Its BUSL-1.1 licence does not fit the project's AGPL.
- **`sd_bus_default_system` instead of a private connection.** That connection belongs to the thread that opened it, and more than one thread uses a unit session. The Wi-Fi manager in AlpacaHTTP opens its own connection for the same reason (#3969), so there is none to share.
- **A pump thread per unit with signal callbacks.** It needs a multi-threaded fake, and coverage would depend on timing.
- **AcquireNotify (a notify file descriptor).** It is unproven on this unit's ESP32-C3, while StartNotify is rig-proven. It can come later behind the seam.
- **A function-pointer table over sd-bus.** It adds indirection in production, and a missed field would silently use the real bus.
- **A private dbus-daemon in CI.** It is not installed, its timing varies, and it cannot reach the error branches.
- **A shared `util` Bluetooth layer now.** One user is not enough to shape it ([decision 0013](0013-designs-to-avoid.md) section 1).
- **RemoveDevice before each scan.** It changes the host's BlueZ state.
- **The daemon unblocking rfkill or powering the adapter.** It changes the host's radio state without the operator, and needs root.
- **Refusing a connect on a small MTU.** BlueZ reported MTU 23 on the rig while full pages arrived.
- **Reconnecting in the background.** [Decision 0009](0009-link-loss-and-relink-policy.md) rule 4 forbids it.

## Consequences

- AlpacaCore links libsystemd only when `ALPACACORE_ENABLE_JACKERY` is on.
- `alpacacore_tests` and the fake ConformU server carry the real adapter, so no test may connect a production-built Jackery driver.
- `test_router_management` binds some adapter symbols to the NetworkManager fake bus and the rest to the real libsystemd. That is safe while no case there connects a Jackery.
- A lost link is seen at the next exchange, within one 5 s poll, not at the instant BlueZ signals it.
- Pi users clear the rfkill block once, as root.
- On a Pi 4 the Wi-Fi hotspot and Bluetooth share one radio. A USB Bluetooth adapter helps.
- A worst-case Connect takes 60 s. A client with a short connect timeout may need it raised.
- A distro that gates org.bluez on group `bluetooth` needs an amendment to decision 0025.
- An EcoFlow driver either widens these Scope globs (with a new authorization) or lifts the adapter into `util/`.

## How to reverse

Delete `AlpacaCore/src/vendors/jackery/`, `AlpacaCore/include/alpacacore/vendor/jackery/`, and the Jackery tests and fakes. Remove the CMake option and its all-vendors line, the catalog registrations, the web form block, the fixture entries, and the contract-sweep and fake ConformU rows. Drop `bluez` from Recommends in `debian/control`. Mark this record superseded.

## Links

- Issues #3345 (the Jackery driver), #501 (EcoFlow), #3184 (a Bluetooth LE client on the Pi), #3187 (where the Bluetooth transport lives).
- [Device catalog](0004-device-catalog.md), [Task clock](0005-task-clock.md), [Async operation ownership](0006-async-operation-ownership.md), [LAN surface threat model](0007-lan-surface-threat-model.md), [Link-loss and relink policy](0009-link-loss-and-relink-policy.md), [Snapshot-served state](0010-snapshot-served-state.md), [Designs to avoid](0013-designs-to-avoid.md), [SDK seams](0015-sdk-seams.md), [Getters never wait on device I/O](0016-getters-never-wait-on-device-io.md), [Outbound clients in vendor wrappers](0023-outbound-clients-in-vendor-wrappers.md), [Daemon privilege](0025-daemon-privilege.md).
- How-to rules for the vendor: [Jackery instructions](../../.github/instructions/jackery.instructions.md).
- Adoption: the `JackeryBle` row in [the SDK seams roster](../adoption/0015-sdk-seams.md).
