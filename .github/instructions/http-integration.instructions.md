---
applyTo: "AlpacaHTTP/**,AlpacaCore/src/vendors/*/*_fields.h,AlpacaCore/src/vendors/*/*_catalog.cpp,AlpacaCore/src/vendors/*/*_schema.cpp,AlpacaCore/src/catalog/**"
---

## AlpacaHTTP integration, web UI and logging

Shared rules for every vendor, moved verbatim from `AGENTS.md`, which keeps the
core rules and routes here. A rule that applies to a second vendor belongs in
the matching shared file, not in a vendor file.

## AlpacaHTTP Integration Checklist (Required for New Vendor/Device Types)

With the device catalog (decision 0004), adding a vendor or device type is one descriptor and its tests:

1. **Write one descriptor** — `AlpacaCore/src/vendors/<vendor>/<vendor>_fields.h` (fields), `<vendor>_schema.cpp` (schema, compiled in every build, no vendor header) and `<vendor>_catalog.cpp` (factory, compiled only under `ALPACACORE_ENABLE_<VENDOR>`), registered in `AlpacaCore/src/catalog/builtin_catalog.cpp`. `Router::register_device_from_config` has no vendor arm: it consults the catalog. The catalog sanitizes saved config from the declared fields, so declare every persisted non-secret field or it is dropped. A USB-serial device also registers its wrapper's `<x>_usb_tokens()` with `add_usb_serial_identity()` there, and a HID device a lister with `add_hid_lister()`, so `attacheddevices` lists it (issue #2312). A network device whose adapter announces itself on the LAN registers a finder with `add_network_adapter_finder()` for its form's Find button, `GET /management/v1/networkadapters?vendor=<v>` (the Celestron CGX SkyPortal beacon): the finder blocks its worker for a bounded listen and sends nothing, the route holds no router lock and runs one search at a time (a second is refused at once with `InvalidOperation`, so clicks cannot pin the worker pool), and a found address only fills the form.
2. **Read fields through `DeviceConfig::get()` / `find()`, never raw JSON** (#388): a JSON `null` counts as absence and a wrong type becomes an `AlpacaException` naming the field.
3. **No vendor include in `router.cpp` or the `routes/` sources** — the router and its per-type `src/http/routes/<type>_routes.cpp` dispatch sources include no `<alpacacore/vendor/...>` header (`scripts/check_layering.py` scans all of AlpacaHTTP, baseline 0); the factory file is the only place the driver header is included.
4. **Web UI, what the catalog does not cover** — add the vendor's `<option>` to `#vendor` in `AlpacaHTTP/web/index.html` (the device types that offer it come from the descriptor's `available` flag), and put each vendor-specific form field inside a `data-vendor` / `data-device-type` scope `<div>` with `data-config-key="<catalog field key>"`. `AlpacaHTTP/tests/web/catalog_form_drift.test.js` fails on a form field the catalog does not declare, on a catalog field no form field names, and on a control that does not fit the field's type or role. Editing a device fills every mapped field from the saved config with no `app.js` code (`editAssignments()` in `catalog_schema.js`); a field that needs a conversion carries `data-config-fill="manual"` and its fill goes in `startEditDevice` (`catalog_edit_fill.test.js`).
5. **Index inputs** — an SDK enumeration index input gets a **unique vendor-prefixed `name`** and `type="number"` with a `data-config-key` naming an `EnumerationIndex` field; see "Enumeration index fields" below.
6. **Tests** — add the descriptor's tests and any routing/config tests in `AlpacaHTTP/tests/`; `ALPACACORE_ENABLE_<VENDOR>` must reach AlpacaHTTP (see the packaging rules).
7. **Fake ConformU row** (#2078) — every `kFakeConnectableRoster` row in `AlpacaCore/tests/contract_sweep.h` has a record in `scripts/conformu_fake_runs.tsv`: `run` with its committed `Fake` report, or `pending` with the #2078 slice that runs it and the reason it does not run yet (the fake's parity gap, or the simulator it needs). A driver with no fake gets a `no-fake` record. Docs-drift check 30 fails a PR that adds a roster row without one.

### FilterWheel vendors — required web UI (slot count + filter name pickers)

Every filterwheel vendor's config form MUST include the standard slot UI, not just a
names textarea. It consists of: a **slot-count select listing the manufacturer's actual
wheel lineup** plus a Custom option, the per-slot filter dropdowns (LRGB/narrowband/Sloan
presets + Custom), and the "Advanced: edit filter names as lines" textarea. The whole
widget is one reusable component — instantiate `createFilterwheelSlotUI({...})` in
`AlpacaHTTP/web/app.js` with vendor-prefixed element IDs and copy the markup pattern from
an existing vendor in `index.html`. The component keeps the slot rows and the textarea in
sync; the form submit reads the textarea.

**Single-token shorthand expansion** (shared by `parseFilterNamesInput` in `app.js` and
`util::FilterWheelSlots` in `filterwheel_slots.h`, which every filter wheel driver uses): a lone name with no
delimiters whose length equals the slot count expands to one character per slot (`LRGB` →
`L,R,G,B`). Guard it with **"no lowercase letters"** so ordinary names like `Clear` or
`Ha_NB` that happen to match the slot count are NOT exploded — a bot-review foot-gun. Keep
the JS and C++ conditions in step (both layers run the same rule).

- **When building a new filterwheel driver, ask the user what slot counts the
  manufacturer offers** and put exactly those in the select (with model names in the
  labels where known). Known lineups: ZWO EFW 5/7/8; Player One Phoenix Wheel 5/7/8
  (PW5/PW7/PW8).
- Use unique, vendor-prefixed form field `name`s (e.g. `playerOneFilterwheelIndex`,
  `playerOneFilterNames`) — the
  [Enumeration index fields](#enumeration-index-fields--unique-names--auto-numbering-all-vendors)
  FormData-collision rule.
- When editing an existing device, the edit fill sets the textarea from `config.filterNames`
  through its `data-config-key`; `startEditDevice` then calls the instance's `syncSlotsFromTextarea()` so the dropdowns reflect the saved names.

### Enumeration index fields — unique names + auto-numbering (all vendors)

Many vendors connect by an SDK **enumeration index** (camera/focuser/filterwheel/rotator
index — "which unit on the bus", numbered from 0). Two rules keep these working; a new
vendor that ignores either ships a silently broken form:

- **Each index input MUST have a unique, vendor-prefixed `name`** — e.g.
  `playerOneCameraIndex`, `qhyCameraIndex`, `touptekFocuserIndex`, `geminiFocuserIndex` —
  and the submit handler MUST read that exact name. Hidden vendor sections are **not**
  disabled, so every index input is still in the form's `FormData`. A generic `name` like
  `cameraIndex`/`focuserIndex` collides: `formData.get('cameraIndex')` returns the **first**
  such field in DOM order (ZWO's, which appears first), so the value you typed into a
  later vendor's field is discarded and `0` is saved instead. This is exactly why a
  Player One/QHY/SVBONY/ToupTek camera index could not be changed from 0. ZWO keeps the
  bare `cameraIndex`/`focuserIndex`/`filterwheelIndex`/`rotatorIndex` names (it's the
  canonical first block); **every other vendor must prefix**. Element `id`s can stay
  descriptive (`playerone-camera-index`) — the edit fill and auto-fill key off `id`, the
  collision is purely about the `name` used in `FormData`. **This applies to EVERY shared
  field name, not just the `*Index` ones** — the `*Id` binding fields
  (`cameraId`/`focuserId`/`filterwheelId`/`rotatorId`) and discriminator selects
  (`switchType`) collide the same way. ToupTek's focuser-id (`touptekFocuserId`), filter-wheel-id
  (`touptekFilterwheelId`), and switch-type (`touptekSwitchType`) are all prefixed for this
  reason; a bare `name="focuserId"` on a non-ZWO input silently returns ZWO's value. When you add
  ANY input whose name matches a field ZWO already uses, prefix it and read the prefixed name in
  the submit handler.
- **Give the input `data-config-key`** naming its catalog field, inside a `data-vendor` / `data-device-type` scope `<div>`, so the form drift check finds it.
- **Make it a catalog index field.** A `type="number"` input whose `data-config-key` names an
  `EnumerationIndex` field of the descriptor is an index field; `app.js` derives the list with
  `deriveIndexFields()` (`catalog_schema.js`), so there is no table to edit. That derivation
  drives auto-increment (so a second device of the same vendor/type doesn't reuse index 0)
  **and** the manual-edit tracking. It pairs the input with the descriptor's `DeviceId` field,
  else its `PortPath` field, that has the same `appliesWhen`: a value typed there pins a
  specific unit, so no index is imposed. The index is scoped per `(vendor, deviceType)` — each
  SDK enumerates from 0 independently, so a ZWO camera and a Player One camera are both
  index 0. An index box that sits behind a camera picker opts out of auto-numbering with
  `data-auto-number="off"` (`maybeAutoFillIndexFields`; the ZWO camera form, #1970): a count of
  saved devices says nothing about which cameras are plugged in. This is distinct from the Alpaca **device number** (auto-assigned per device
  type, vendor-agnostic, and what clients address). Serial/network devices (port path or
  host) have no index and belong in neither place.
- **Declare EVERY persisted field in the vendor's catalog schema, per device type (`sanitize_device_config` in `router.cpp` keeps exactly the declared fields)**
  (bit us three times: ZWO ASIAIR PWM ports, ToupTek `switchType`, ToupTek AFW filter fields).
  `sanitize_device_config` is a strict allowlist. It keeps the vendor-agnostic keys it names
  (`vendor`, `deviceType`, `deviceNumber`, the site and timing keys) and, for everything else,
  exactly the fields the device's catalog descriptor declares in
  `AlpacaCore/src/vendors/<vendor>/<vendor>_fields.h` (`sanitize_fields_json`; a `Secret` field
  is never written). An undeclared key is silently dropped on save, so the config round-trips
  lossily and the setting reverts (a filter-wheel binding resets to index 0, custom filter names
  vanish, PWM toggles revert). When the factory in `<vendor>_catalog.cpp` reads a new config key,
  you MUST declare that field in `<vendor>_fields.h` for every device type that reads it: the
  descriptor is per (vendor, device type), so a field declared only for the camera is dropped
  from the focuser's saved config. Cross-check the keys each factory reads against its
  descriptor's field list; they must match. There is no vendor branch in
  `sanitize_device_config` and no registration arm to edit any more (the last, iOptron, moved
  in #1228).

- **A URL field is `Role::Url`.** The catalog then refuses another scheme and an endless one from the API, and the
  router masks its password (`http://user:********@host/`, `util/url_password.h`) in `configureddevices` and
  `faileddevices`. `configuredevice` puts the stored password back into a masked URL only for the scheme, user,
  host and port it was saved for; for any other it asks for the password, so no client can send it elsewhere. Keep
  the URL out of driver errors, descriptions and log lines. A key in the path or query is not masked.
- **An edit is one `configuredevice` request with `replaces`** (`{"deviceType", "deviceNumber"}` of the saved
  device, which the new config may move to another type or number). The server takes the old device out while the
  new one registers and puts it back when the config is refused (`Router::DeviceBeingReplaced`). Never remove a
  device first and add it after: a refused config, a closed browser or a server that stops then loses it. Tests:
  the `replaces` case in `test_router_management.cpp` and the edit case in `sky_watcher_vendor.test.js`.
  For camera edits the form includes the original `vendor`, `uniqueId` and `serialNumber` in `replaces`, plus
  the original selectors when there is no serial. Only a non-string serial uses `damagedSerial` instead.
  Preserve malformed strings for comparison. Clearing a serial requires an explicit selector,
  also when the edit moves the entry to another camera vendor (#4329). The server
  refuses stale camera edits and edits during a connection transition with `InvalidOperation` (#4330).
- **A call that changes a configured device holds a `Router::DeviceEdit` for each device it names** (issue #4021):
  `configuredevice` (the new and the replaced one), `removedevice` and `updatedevice`. Calls for one device run one
  after the other, so the registry and the stored list change together; calls for other devices do not wait, because
  a call can wait for a slow Connect while it holds one. Declare the driver that leaves the registry before the
  `DeviceEdit`: its destructor can take long and must run after the hold ends. No driver destructor, bind hook or
  Connect may wait for a `DeviceEdit`. Tests: the #4021 cases in `test_router_management.cpp`.
- **A stored value that a driver or a device request writes does not wait for a `DeviceEdit`** (issue #4033): a site
  PUT and config learned at a Connect go to `PersistedConfigStore::edit_entry_of()` or `update_fields()` with the
  driver object, never its number or unique ID: another device can take both. `register_device_from_config()` tells the
  store the entry of each driver (`set_driver()`); a driver that a test puts in the registry itself has none. While a
  `configuredevice` call registers or replaces that device, the store also keeps the write and runs it again on the
  new entry, so the value written last is stored. After the call, a replaced driver writes to the new entry; the
  driver of a removed device writes to none. The write runs later on another thread: capture by value.
  Learned config is not stored when the edit selected another unit: `BindContext::learned_at_connect` gets all the
  identity keys that the driver knows, not only the new ones. Tests: the #4033 cases in `test_router_management.cpp`.

## Logging, Threading, and Errors

- Use AlpacaCore logging sink flow; do not use ad-hoc stdout/stderr logging in runtime paths.
- Avoid global mutable state; protect shared state with mutexes.
- Use `AlpacaException` for error paths; AlpacaHTTP maps exceptions to Alpaca error responses.
- **Disconnect paths must be exception-safe** (also in the concurrency checklist): in ref-counted SDK wrappers, erase the usage bookkeeping **before** the SDK close call so a throwing close (device unplugged) cannot leave a zero-count entry that turns later closes into no-ops; in driver `set_connected(false)`, clear driver state (`connected_`, handle/id, cached info) **before** the SDK close so a throw cannot trap the driver half-connected. The PlayerOne PW + ZWO EFW/EAF/CAA wrappers and drivers are the template.
- AlpacaHTTP must return Alpaca-style JSON envelopes and stable error mapping behavior.
- On-disk logging writes daily files `alpacabridge-YYYY-MM-DD.log` to `logging.directory` (default `/var/log/AlpacaBridge`, per-config override, env `ALPACAHTTP_LOG_DIRECTORY`). The sink falls back to `$XDG_STATE_HOME/AlpacaBridge/logs` (or `~/.local/state/AlpacaBridge/logs`) when the configured path is not writable. systemd unit uses `LogsDirectory=AlpacaBridge`; the deb postinst pre-creates the directory for non-systemd starts. There is no in-memory log buffer — `/management/v1/logs` reads today's daily file directly from disk.
- Retention: `logging.retention_days` (default 90, 0 = forever, env `ALPACAHTTP_LOG_RETENTION_DAYS`) auto-deletes daily files whose embedded date is older than `today − retention_days`, unless two logged days are further apart than the retention (a clock jump, such as a far-future `synctime`, or a rig left off that long): then the days logged since the gap count as if they had followed the last day logged before it, so the earlier files stay until that many days of newer logs exist (`retention_cutoff_locked()`, #2292). Pruning runs once on startup and again on day-rollover inside the file sink. Today's active file is never pruned.
- Size cap: `logging.max_file_size_mb` (default 5, 0 = off, env `ALPACAHTTP_LOG_MAX_FILE_SIZE_MB`; a negative or unparsable value keeps the yaml/default value) caps one log file. File logging never stops at the cap: when the next line would not fit, the sink renames the day's file to part `alpacabridge-YYYY-MM-DD.1.log` (older parts shift up to `.999`, `util::kMaxRotatedLogFiles`; the part past it is deleted) and writes the line to a fresh file. A line longer than the cap is still written, alone in its file; a failed rename keeps logging into the full file. Parts are log files like any other: `is_valid_log_filename` accepts `.1`..`.999`, `list_log_files` lists a day's current file first and then its parts in number order (`.1`, `.2`, ..., `.10`), and retention prunes them by their date. The default fits the web viewer's 5 MiB inline view (`INLINE_VIEW_MAX_BYTES` in `app.js`); above 10 MiB `read_log_file` rejects a file over `kMaxLogFileReadBytes`, so the viewer and the archive show an error instead of its content. stderr and the external sink are unchanged.
- Total cap: `logging.max_total_size_mb` (default 1024, 0 = off, env `ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB`, same bad-value rule) bounds all log files together, across days (#2422). Over it `prune_to_total_size_locked()` deletes the oldest files first: oldest date first, within a date the highest part first and the day's current file last (the reverse of `list_log_files`), so a night that crosses midnight is kept whole and the newest lines survive; the open file is counted but never deleted. It runs after every rotation, at day rollover and in `prune_old_log_files()` (start-up), so with `max_file_size_mb: 0` it applies only at rollover and start-up. The part ceiling is a backstop, not the working limit: per day it is the file cap × (1 + `kMaxRotatedLogFiles`). The open file is counted but only checked at those points, so with a file cap the worst-case disk use is min(total cap + one file cap, file cap × (1 + `kMaxRotatedLogFiles`) × `retention_days`): the fresh file grows by up to one file cap between rotations. With `max_file_size_mb: 0` there is no bound until midnight: today's open file is never deleted and nothing rotates it, so it can grow past the total cap for the rest of the day. At rollover it becomes an ordinary file, and the rollover prune deletes it whole, after the files with older dates, if the total is still over the cap. Ordering is by the date in the name, except that the day being written (`g_log_file_date`) always goes last: a file dated after today (a clock that jumped ahead and came back) or a boot with a clock behind the files on disk would otherwise have every rotation delete the session's own part `.1` while the other-dated files stayed for good. File names stay `alpacabridge-YYYY-MM-DD[.N].log`, uncompressed: Ara's bug-report collector globs `alpacabridge-*.log` and redacts the text line by line.
- Web portal exposes `GET /management/v1/logfiles`, `GET /management/v1/logfiles/{name}[?download=1]`, and `DELETE /management/v1/logfiles/{name}`. Filenames are validated against the daily pattern to prevent path traversal. `util::read_log_file` enforces a 10 MiB per-request cap; web viewer warns and suggests download above 5 MiB.
- Log level set via `POST/PUT /management/v1/loglevel` is persisted to `config/runtime_state.json` and reapplied on the next start (overrides `default.yaml`'s `logging.level`). Delete that file to fall back to the YAML default. Persistence failures are logged at WARNING and never block the API response.
- `POST`/`PUT /management/v1/updatedevice` (AlpacaBridge-only, also `/management/updatedevice`) sets a registered telescope's `apertureDiameter` and `focalLength` (metres, finite, `>= 0`) in place: the live driver's setters run, the matching persisted entry is updated (no write when unchanged), and the driver is not re-registered, so the connection and `uniqueId` stay (decision 0018). Any other key is refused with the allowed keys named; refusals are HTTP 200 with `ErrorNumber != 0`. Behind the cross-origin guard. `learnSiteFromClient` does not apply to these keys (issue #2057).
- Alpaca-style management responses (including the new logfile endpoints) return HTTP 200 even when `ErrorNumber != 0` — clients must inspect the body, not the HTTP status. The exceptions (the `configuredevice` hardware refusals, issue #765, and the update channel body check, issue #1103, both HTTP 400) and their reasons are listed under Deliberate departures in [the LAN surface threat model](../../docs/decisions/0007-lan-surface-threat-model.md); a new one goes there first.
