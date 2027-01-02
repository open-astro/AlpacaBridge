# WiFi Management API

Stable HTTP/JSON contract for controlling the SBC's WiFi, as shipped in
AlpacaBridge 3.4.0. This is the interface the web portal's WiFi section uses and
the one client apps (e.g. OpenAstro Ara) should build against. Design
background and per-board validation live in `wifi-manager-design.md`.

All endpoints live under `/management/v1/wifi/` on the Alpaca port (default
6800) and return the standard Alpaca envelope:

```json
{ "Value": ..., "ErrorNumber": 0, "ErrorMessage": "",
  "ClientTransactionID": 0, "ServerTransactionID": 42 }
```

`ErrorNumber != 0` means the operation failed and `ErrorMessage` says why.
Requests and responses are `application/json`. The endpoints are
unauthenticated (trusted-LAN model, like all management endpoints) with one
guard: see "Cross-origin protection" below.

## Endpoints

A verb a known sub-path does not take (a `PUT` on `status`, a `GET` on `connect`) is answered HTTP 405 with
`Allow` and `ErrorNumber` 1035 (`InvalidOperation`), after the cross-origin guard below; an unknown sub-path is
HTTP 200 with `ErrorNumber` 1025 and "Unknown wifi endpoint or method: <sub>".

### GET /management/v1/wifi/status

The one call a client needs for its WiFi UI state.

```json
{
  "Available": true,
  "Device": "wlan0",
  "ApDevice": "ap0",
  "DeviceCount": 3,
  "Adapters": [
    { "Interface": "wlan0", "Mac": "dc:a6:32:00:00:01", "IsAp": false },
    { "Interface": "ap0", "Mac": "dc:a6:32:00:00:01", "IsAp": true },
    { "Interface": "wlan1", "Mac": "9c:ef:d5:00:00:02", "IsAp": false }
  ],
  "PreferredMac": "",
  "WirelessEnabled": true,
  "State": "connected",
  "ConnectionId": "HomeNet",
  "ConnectionUuid": "639bae67-...",
  "ApActive": true,
  "Ssid": "HomeNet",
  "SsidHex": "486f6d654e6574",
  "FrequencyMhz": 5200,
  "SignalPercent": 62,
  "Ip4Address": "192.168.1.50",
  "Capabilities": { "Freq2GHz": true, "Freq5GHz": true, "Ap": true },
  "ScanSees5GHz": true,
  "Country": "US"
}
```

- `Available: false` means no WiFi adapter (or no NetworkManager) — hide the
  WiFi UI entirely. All other fields may be absent in that case.
- `ApActive` is the authoritative "hotspot vs client" flag. Do NOT infer it
  by comparing `ConnectionId` to a well-known name; renamed hotspot profiles
  are supported.
- `State`, `ConnectionId`, `ConnectionUuid`, `Ssid`, `SsidHex`, `FrequencyMhz`,
  `SignalPercent` and `Ip4Address` describe `Device`, the client adapter. On a
  board with a separate hotspot interface (`ApDevice` differs from `Device`)
  they never describe the hotspot, also when `ApActive` is `true`; read the
  hotspot from `GET /management/v1/wifi/ap`. On a board with one adapter they
  describe the hotspot while it runs. The connection and SSID fields are absent
  when `Device` is idle.
- `SsidHex` is the lowercase hexadecimal encoding of the exact SSID bytes.
  `Ssid` is display text and invalid UTF-8 bytes appear as U+FFFD; use
  `SsidHex` for identity and round-tripping.
- **5 GHz gating rule**: offer 5 GHz options when
  `Capabilities.Freq5GHz || ScanSees5GHz`. Some vendor drivers (ASIAIR Plus
  RK3568 `bcmdhd`) under-report capabilities while 5 GHz works.
- `State`: `connected`, `disconnected`, `connecting`, `deactivating`,
  `unavailable`.
- `Country`: ISO 3166-1 alpha-2, or `""` when never set.
- `JoinFailure` is there only when the last `PUT /management/v1/wifi/connect` of a
  client network failed after it was accepted (issue #4415):
  `{ "Uuid": "…", "Ssid": "HomeNet", "SsidHex": "486f6d654e6574", "Reason": "password" }`.
  `Reason` is `password` (NetworkManager has no passphrase that works: mostly a wrong
  one, sometimes a weak signal), `not-found` (out of range, or a wrong passphrase on a
  WPA3 network), `no-address` (joined, but DHCP gave no address) or `other`. So offer
  to change the passphrase for each of them. It stays
  through the hotspot's return, so a client that lost the device during the join
  reads it afterwards. It goes away when a new join is asked for, when a status
  request finds the device on that network after all, when its profile is deleted or
  when the service restarts. Ask
  for the passphrase again and save it with `PUT /management/v1/wifi/profiles`: a
  second `connect` alone uses the stored one again.
- `Device` is the client adapter: the one status, scan and join use. With a
  `PreferredMac` set and that adapter present it is that adapter; otherwise
  the automatic pick (the first Wi-Fi device that is not the hotspot's).
- `Adapters` lists every Wi-Fi device NetworkManager reports, with its
  permanent MAC (`""` when it reports none, as a virtual interface may; such
  an adapter cannot be chosen) and `IsAp` for the dedicated hotspot interface.
  `PreferredMac` is the stored client adapter choice, `""` when none is set
  (issue #856).

### GET /management/v1/wifi/scan

Triggers a scan (best-effort; ~1.5 s) and returns visible networks, strongest
first, deduplicated by SSID, hidden SSIDs omitted. One scan runs at a time. A
request that arrives during a scan does not wait for it: it gets the list of the
last scan, or the list NetworkManager holds when no scan has ended yet. Every
other Wi-Fi request is answered during a scan too:

```json
[ { "Ssid": "HomeNet", "SsidHex": "486f6d654e6574", "FrequencyMhz": 5200, "SignalPercent": 71,
    "Security": "WPA2" } ]
```

`Security` is `Open`, `WPA`, `WPA2`, `WPA3`, or `WPA2/WPA3` (transition
mode). Scanning while the hotspot is active returns the cached BSS list on
most drivers — results may be stale in AP mode.

### GET /management/v1/wifi/profiles

Saved connections (client networks AND the hotspot profile):

```json
[ { "Id": "HomeNet", "Uuid": "…", "Ssid": "HomeNet", "SsidHex": "486f6d654e6574",
    "Mode": "infrastructure", "Autoconnect": true, "Priority": 0,
    "Active": false } ]
```

`Mode` is `infrastructure` (client) or `ap` (hotspot). Passphrases are never
returned by any endpoint.

`Id` is the NetworkManager connection name. A new profile uses the SSID text
when it is valid UTF-8 and contains no NUL byte. Otherwise, its ID is
`Wi-Fi <SsidHex>`. Updating an existing profile keeps its current `Id`.

### PUT /management/v1/wifi/profiles

Create or update a client profile: `{ "Ssid": "HomeNet", "Passphrase":
"secret123", "Autoconnect": true, "Priority": 0 }`.

For arbitrary SSID bytes, send `SsidHex` instead of `Ssid`, for example
`{ "SsidHex": "ff00fe", "Passphrase": "secret123" }`. It is an even-length
hex string encoding 1–32 bytes. When both fields are supplied, `SsidHex` is
authoritative. Legacy clients may continue to send `Ssid` text; that form cannot
represent arbitrary invalid UTF-8 bytes.

- `Passphrase` empty or omitted: open network for a NEW profile; "keep the
  existing secret" when the profile already has one. A secured profile can
  never be silently converted to open — delete and re-add instead.
- Passphrase must be 8–63 chars when present; SSID is 1–32 bytes.
- Updating matches by SSID (client profiles only).
- `Autoconnect` and `Priority` are not kept when you omit them: an update without
  them saves `true` and `0`. Send the current values from `GET` to keep them. A
  value of the wrong JSON type is treated as omitted.
- A new profile uses a safe `Id` as described above. An update keeps the existing
  profile `Id`.

### DELETE /management/v1/wifi/profiles/{uuid}

Forget a saved network. Refuses to delete any hotspot (`ap`-mode) profile so
a device can't be stranded unreachable; hotspot config goes through `ap`.

### PUT /management/v1/wifi/connect

`{ "Uuid": "…" }` — activate a saved profile now. Returns
`{"Connecting": true}` immediately; the association proceeds asynchronously.
**The response races the network switch** — see "Connection-drop pattern".

### GET /management/v1/wifi/ap

```json
{ "Configured": true, "Ssid": "OpenAstro-65CD", "SsidHex": "4f70656e417374726f2d36354344", "Band": "a",
  "Channel": 36, "Autoconnect": true, "Active": false,
  "Ip4Address": "172.24.1.1" }
```

`Configured: false` when no hotspot profile exists yet. The hotspot serves
DHCP on the fleet-wide subnet `172.24.1.0/24`; the portal is always at
`http://172.24.1.1:6800/` while the hotspot runs.

### PUT /management/v1/wifi/ap

`{ "Ssid": "…", "Passphrase": "…", "Band": "a"|"bg", "Channel": 36,
"Enabled": true, "Autoconnect": true }`

- Creates or updates the hotspot profile and immediately activates
  (`Enabled: true`) or deactivates (`Enabled: false`) it.
- `Autoconnect` is whether the hotspot starts by itself: after a reboot, and when
  no saved network is in range. Left out, it is set to the value of `Enabled`.
  A device with one adapter has its hotspot off (`Active: false`) while it is on a
  network. To change the name, passphrase or band then, send `Enabled: false` with
  the `Autoconnect` from `GET`; without it the hotspot never starts again (issue
  #4414). NetworkManager does not start a hotspot by itself after `Enabled: false`
  stopped it while it ran, whatever `Autoconnect` is, until the device restarts or
  `Enabled: true` starts it.
- Only the passphrase is kept when you omit it. An omitted `Band`, `Channel` or
  `Enabled` is set to `"a"`, `0` or `true`, whatever the profile had. Send the
  current values from `GET` to keep them. `Ssid` or `SsidHex` is always required.
- `Band`: `"a"` = 5 GHz, `"bg"` = 2.4 GHz; an omitted `Band` means `"a"`.
  5 GHz is refused until the regulatory country is set (`PUT /management/v1/wifi/country`), so
  set the country first or send `"Band": "bg"`. `Channel: 0` lets
  NetworkManager pick.
- An existing profile is edited in place. A save writes the profile name
  (`OpenAstro-AP`), autoconnect, SSID, mode, band, channel and the shared
  address `172.24.1.1/24`, plus the passphrase when you send one, and keeps
  every other setting NetworkManager stores (`pmf`, `autoconnect-priority`,
  `ipv6.method` and so on), with these exceptions:
  - Channel: a `Channel` of 0 or left out removes a stored channel. To keep it,
    send the `Channel` from `GET`. The web UI does that while the band is
    unchanged, and sends 0 when the band changes.
  - Interface: on a board with more than one Wi-Fi device the profile is pinned
    to the hotspot interface. With one device, a pin that names it stays and any
    other is removed.
  - Security: a stored `key-mgmt` of `wpa-psk` or `sae` stays; any other becomes
    `wpa-psk`. A profile with none of `proto`, `pairwise` and `group` gets `rsn`,
    `ccmp` and `ccmp` (WPA2 with CCMP only); a stored value of any of the three
    is not changed. A new hotspot gets the same three values.
  - The legacy `ipv4.addresses` is removed; NetworkManager would use it instead
    of the address above.
- A new hotspot, or one whose profile has no security (an open hotspot from an
  earlier release), requires a passphrase of 8–63 chars; an empty one is refused,
  except with `Enabled: false` and no `Autoconnect: true` on an existing profile,
  which turns it off.
  An empty `Passphrase` keeps the stored secret only on a secured profile.
- Upgrade note: on a device with an open hotspot from an earlier release, the
  API can no longer start it, but NetworkManager still starts it at boot while
  its autoconnect is on. Send `PUT` with a passphrase, or with `Enabled: false`
  to turn it off.
- `SsidHex` may be supplied instead of `Ssid` with the same encoding and
  precedence rules as `PUT /profiles`. This lets clients preserve a configured
  SSID while changing other AP settings.
- The web UI preserves the configured `SsidHex` when the displayed SSID text is
  unchanged. Change the text to set a new SSID.

### PUT /management/v1/wifi/adapter

`{ "Mac": "9c:ef:d5:00:00:02" }` — choose the client adapter by its permanent
MAC (six hex pairs, either case; stored in lower case). `{ "Mac": "" }`
clears the choice and returns to the automatic pick. The choice is stored with
the Wi-Fi settings and survives a reboot and an interface rename; an interface
name is never stored. Refused before anything changes: a malformed MAC, a MAC
no listed adapter reports, and the hotspot's own interface on a board with a
dedicated AP interface. On a board with more than one Wi-Fi device, every saved
client profile is re-pinned (`connection.interface-name`) to the chosen
adapter, and no other setting of the profile is touched; the hotspot profile is
never changed. If the chosen adapter is later unplugged, the server logs it and
uses the automatic pick. Returns `{"PreferredMac": "…", "Device": "…"}`.
**Re-pinning can move a joined network** — see "Connection-drop pattern".

Connecting a saved profile (`PUT …/connect`) on such a board also re-pins it
when its interface name differs from the client adapter, as after a udev
rename.

### PUT /management/v1/wifi/radio

`{ "Enabled": true }` — WiFi radio on/off (NetworkManager
`WirelessEnabled`). Some images ship with the radio soft-disabled; a client
setting up WiFi for the first time should enable it here first.

### GET / PUT /management/v1/wifi/country

`{ "Alpha2": "US" }` — the wireless regulatory domain. Setting it applies
immediately (nl80211) and persists across reboots (re-applied at daemon
startup, before the hotspot autoconnects). Required before 5 GHz hotspot
operation in some regions/drivers; prompt for it during first-time setup
when `status.Country` is `""`. After changing it, legal AP channels change —
refresh any channel pickers.

## Cross-origin protection

Every request except `GET` that carries a browser `Origin` header not
matching the request's `Host` is rejected with HTTP 403. That covers the
state-changing methods these endpoints accept (`PUT`/`POST`/`DELETE`) and
anything unrecognised, which the server treats as an unknown method and the
guard refuses before the endpoint's own method check runs -- with one
exception: on the `logfiles` collection the guard sits inside the `DELETE`
branch, so a cross-origin `PUT /management/v1/logfiles` is answered by the
method check (405 with `Allow: GET, DELETE` and `INVALID_OPERATION`)
rather than 403, while
`PUT /management/v1/logfiles/<name>` is refused at 403. Neither mutates
anything, so the difference is in the status code only. This
blocks drive-by CSRF from malicious websites open on a LAN browser. It does
not affect native clients (no `Origin` header is sent — Ara over HTTP is
unaffected) or the same-origin web portal. Every Device API request except
`GET` takes the same guard before the router's verb check (decision 0007
rule 2): a PUT that would reach the driver (a slew, an exposure,
`Connected`, `UTCDate`, the `Site*` setters) and a verb the method does not
accept (a POST or DELETE, or a PUT to a GET-only property) both get 403 with
"Cross-origin device method requests are not allowed" before the driver runs
or the 400 the verb check would return.

Since issue #348 this is not specific to the WiFi endpoints: every
state-changing management endpoint carries the same guard — `synctime`,
`restart`, `shutdown`, `configuredevice`, `updatedevice`, `removedevice`, `loglevel`, the
`description` `PUT`/`POST` (as with `configuredevice`, `updatedevice` and `removedevice`, the
handler accepts both and the guard covers both), and both
`DELETE /management/v1/logfiles` (all files) and
`DELETE /management/v1/logfiles/<name>` (one file), and since 4.2.0 the
software-update endpoints `POST /management/v1/update/check`,
`POST /management/v1/update/install` and `POST /management/v1/update/channel` ([software-update.md](software-update.md)),
and the suite-install endpoints `POST /management/v1/suite/check` and
`POST /management/v1/suite/install` ([suite-install.md](suite-install.md)),
and the remote access endpoints `POST /management/v1/tailscale/on`, `off` and
`unlink` ([remote-access.md](remote-access.md)).
The rejection message names the endpoint.

The guard compares the request's `Origin` against the request's own `Host`,
which stops a page served from an attacker-controlled origin. It does not
stop DNS rebinding, where the attacker's hostname resolves to the device and
both headers agree; see issue #392.

## Connection-drop pattern (important for clients)

Any operation that changes what the radio is doing (`connect`, `ap` with
`Enabled`, joining after a profile save) can drop the very link the client
is using — e.g. a phone on the hotspot telling the device to join home WiFi.

The robust client flow:

1. Warn the user which network the device is moving to.
2. Fire the request; treat a timeout/socket error after acceptance as
   expected, not as failure.
3. Re-locate the device on the new network: Alpaca UDP discovery
   (UDP port 32227 unless `discovery.port` changed it), mDNS hostname, or `172.24.1.1` when the hotspot is/returns
   active.
4. Poll `status` until it reflects the new state.

Wired ethernet connections are never affected by any of these operations.

## Related: clock sync API

Not WiFi, but the companion field-setup call (shipped 3.3.0) that clients
like Ara typically use in the same onboarding flow — an internet-less SBC
has no NTP, so the client's clock becomes the time source:

- `GET /management/v1/synctime` — `Value` = the server's current Unix epoch
  (seconds, UTC). Poll it to show a live server clock or detect drift
  against the client's clock. Outside the sanity range 2000-01-01..2100-01-01
  UTC it answers ErrorCode `INVALID_OPERATION` with no `Value` field.
- `POST/PUT /management/v1/synctime` with `{"Epoch": 1786298276}` (or
  `{"Value": …}`) — sets the SBC's system clock. Rejected outside the
  sanity range 2000-01-01..2100-01-01 UTC. Send the client's epoch captured
  at request time; add half the observed round-trip if you want to be exact.
  Since 3.6.0 this also takes the cross-origin guard above: a browser-based
  client posting from a different origin gets HTTP 403 without the request being
  acted on. `GET` is unaffected, so a live-clock poll works from any origin.

Same Alpaca envelope, same trusted-LAN model as the WiFi endpoints.

Since 3.6.0 the manual call is rarely needed: a client's
`PUT /api/v1/telescope/{n}/utcdate` (NINA, SkySafari and PHD2 send it on
connect) steps the SBC clock itself whenever the kernel reports the clock
undisciplined (`adjtimex` `STA_UNSYNC`, the permanent state of an SBC without
NTP or RTC). It never overrides NTP/chrony/GPS, applies the same 2000-2100
window, ignores sub-second deltas, does not depend on the device accepting the
write (a Bisque mount that refuses every `UTCDate` write, or a telescope not yet
connected, still gets the host step, and the client still receives the device's
result: most drivers throw NotConnected before connect, while the ZWO AM mount
caches an offline write and succeeds), and logs every step with the delta and the
client address. `GET /management/v1/description` reports the state:
`ClockSynchronized` (kernel-disciplined), `ClockSource` (`ntp` | `client` |
`rtc` | `none`), `SyncSystemClockFromClients` and `TimeZone` (the host's IANA
zone name, e.g. `America/Denver`, or `""` when it cannot be determined; the web
UI's clock renders in it); `PUT` `SyncSystemClockFromClients` as a boolean to
opt out (persisted as `sync_system_clock_from_clients` under `server:` in the
config file). A telescope connecting while the clock is `none` always logs a
WARN. On an `rtc` host the line is an INFO only while something can still
correct the clock: it goes back to a WARN if `SyncSystemClockFromClients` is
off, and also if a client's `UTCDate` write or a Sync Time press (`POST
/management/v1/synctime`) has already been refused (no `CAP_SYS_TIME`), because
then nothing in the service can set the clock at all
and the message says to set it from outside instead. A Sync Time press (`POST /management/v1/synctime`)
counts as a client step: `ClockSource` reads `client` afterwards.

`rtc` means the kernel loaded system time from a hardware RTC at boot: the
`/sys/class/rtc/rtc*` device whose `hctosys` reads 1, whose `since_epoch` is
after 2020-01-01 (a battery-less Raspberry Pi 5 RTC reads 2000-01-01 and does
not count). It is a statement about where the clock came from, not about how
accurate it is: nothing on an NTP-less host verifies the RTC, so it may still
be wrong or drifting, and the telescope connect line says so.

After the service steps the system clock (a client's `UTCDate` write or a Sync
Time press) it writes the new system time into that same RTC
(`ioctl(RTC_SET_TIME)`, UTC, like `hwclock --systohc`), so the correction
survives a power cycle, and forgets the settled probe so the next periodic
re-read lets a battery-less RTC that held 2000-01-01 report `rtc` instead of
`none`. The write is rounded to the nearest second. A step that was skipped or
failed writes nothing, and so does either path while `sync_system_clock_from_clients`
is off, and a host with no RTC the kernel booted from is left alone.
The package ships a udev rule (`/usr/lib/udev/rules.d/60-alpacabridge.rules`)
that gives the `alpacabridge` group write access to `/dev/rtc*`; without it the
write fails once with a WARN naming the errno and the clock stays corrected for
that session only. From a source install, set the device group by hand.
A working RTC reads `none` whenever the kernel was not the one that loaded it:
a userspace `hwclock --hctosys` under a non-systemd init, or a kernel without
`CONFIG_RTC_HCTOSYS`. `rtc` is a new value on a published field, so an older
client that switches on `ClockSource` should treat any unknown value as
"not NTP".

### Host check (`HostCheckEnabled`, `AllowedHosts`) and `DiscoveryPort`

`GET /management/v1/description` also carries `DiscoveryPort` (integer, default
32227), the saved UDP port of the discovery responder (the responder binds it at the next restart), and the two settings of the Host
header check, a guard against DNS rebinding. The two Host check settings are persisted under `http:` in
the config file (`host_check_enabled`, `allowed_hosts`) and have no environment
override; `DiscoveryPort` is persisted as `discovery.port` and also has
`ALPACAHTTP_DISCOVERY_PORT`.

- `HostCheckEnabled` (boolean, default `false`): when `true`, every request
  whose `Host` header is not allowed is refused with HTTP 403, an Alpaca error
  body with `ErrorNumber` 1025 (`InvalidValue`) and the message `Host '<name>'
  is not allowed; open the web UI by IP address and add it under Allowed host
  names, or add it to http.allowed_hosts`. When `false`, any Host name is
  served. A missing or empty `Host` header is always allowed.
- `AllowedHosts` (string, default `""`): extra host names accepted while the
  check is on, comma-separated, written as `a.lan, b.lan` (comma plus space) in
  `GET` and in the config file. The `PUT` reader splits on commas and trims
  each entry, so any spacing is accepted and empty entries are skipped. Entries
  are lowercased and a trailing dot is removed. A leading dot allows the domain
  and every name under it (`.lan` allows `lan` and `pi.lan`). Always allowed
  without an entry: IP addresses, `localhost` and `*.localhost`, this machine's
  host name and `<host name>.local`, `*.local`, `*.home.arpa` and `*.internal`.
  The field only matters while `HostCheckEnabled` is `true`.

`PUT`/`POST` accept either field alone or both, in the same body as the other
description fields:

| Field | Accepted names | Value |
|---|---|---|
| `HostCheckEnabled` | `HostCheckEnabled`, `hostCheckEnabled`, `host_check_enabled` | boolean, or the string `true`, `false`, `1` or `0` (case-insensitive) |
| `AllowedHosts` | `AllowedHosts`, `allowedHosts`, `allowed_hosts` | one string, comma-separated; `""` clears the list |
| `DiscoveryPort` | `DiscoveryPort`, `discoveryPort`, `discovery_port` | JSON integer, or a string of 1 to 5 digits, from 1 to 65535 |

If a body holds several spellings of one field, the first in the order listed
is used. Values are checked before anything is applied or saved. Errors:

- A value of the wrong type (`AllowedHosts` not a string, `HostCheckEnabled` not
  a boolean or string): HTTP 400, `ErrorNumber` 1025, `Invalid value for
  <name>`. A string that is not one of the four accepted for
  `HostCheckEnabled`: HTTP 400, `ErrorNumber` 1025, `Invalid value for
  parameter: <name>`.
- A `DiscoveryPort` that is not an integer from 1 to 65535: HTTP 400,
  `ErrorNumber` 1025, `DiscoveryPort must be an integer from 1 to 65535`.
- More than 64 entries in `AllowedHosts`: HTTP 400, `ErrorNumber` 1025,
  `AllowedHosts holds more than 64 entries`.
- An entry that is not a host name: HTTP 400, `ErrorNumber` 1025,
  `AllowedHosts entry '<entry>' is not a host name` (the entry is cut to 80
  characters, non-printable characters shown as `?`). A host name is an
  optional leading dot and dot-separated labels of `a-z`, `0-9`, `_` and `-`
  (1 to 63 characters each, 253 in all), or a bracketed IPv6 literal. An
  optional `:port` of 1 to 5 digits is accepted and dropped. A URL such as
  `http://x.lan` is refused.
- No self-lockout: a request that turns the check on, or edits the list while
  it is on, is refused when its own `Host` header would not pass the resulting
  settings: HTTP 400, `ErrorNumber` 1025, `Host '<name>' would be refused by
  these settings; add it to the allowed host names or use the IP address`.
  Nothing is changed. Use the server's IP address or add the name in the same
  request.
- A body with none of `Location`, `ProfileName`, `SyncSystemClockFromClients`,
  `HostCheckEnabled`, `AllowedHosts` or `DiscoveryPort`: HTTP 400, `ErrorNumber` 1026 (`ValueNotSet`).
- The config file cannot be written: `ErrorNumber` 1280 (`DriverException`),
  `Failed to persist server settings: <reason>`; the running settings are not
  changed.

The `PUT` response is the new `description` payload. The change is logged at
INFO with the client address. It takes effect at once, except `DiscoveryPort`:
that is saved under `discovery.port` and the responder uses it after the next
restart.

## Related: build info

- `GET /management/v1/buildinfo` (3.6.0) — `Value` carries `Version` plus the
  git state captured when the binary was configured: `GitBranch`,
  `GitCommit`, `GitDirty`, `GitIsRelease` and `GitRemoteUrl`. Read-only, same
  envelope and trusted-LAN model as the calls above. Any other verb is HTTP 405
  with `Allow: GET`, as on `/api`. It is kept out of
  `description`, whose payload the ASCOM spec fixes; the web UI reads it to
  badge a build that did not come from a release tag. A detached checkout
  reports `GitBranch` as the literal `HEAD`, which says nothing about whether
  the build is a release — `GitIsRelease` is the only field that does.

## Feature detection

- Old server (pre-3.4.0): the routes return "Endpoint not found" —
  treat as feature absent.
- 3.4.0+ without a wifi adapter: `status` answers with
  `{"Available": false}` — feature present, hardware absent.
