# Troubleshooting

Common build and runtime issues for AlpacaBridge.

## Build issues

### CMake not found

**Error**: `cmake: command not found`

**Solution**: Install CMake via `sudo apt install cmake`. Verify: `cmake --version` (3.20 or later required).

### Test framework not found

**Warning**: `Catch2 not found. Install Catch2 (v2 or v3) to build AlpacaCore tests.`

**Solution**: `sudo apt install catch2`. A manual CMake configure can opt out instead with
`cmake -S AlpacaHTTP -B AlpacaHTTP/build -DALPACACORE_BUILD_TESTS=OFF`, but `run_all_tests.sh` and a full pre-flight
(`PREFLIGHT_FULL=1 scripts/ci_preflight.sh`) always build the tests, so Catch2 is required for
those. The default quick pre-flight builds nothing.

### Vendor SDK not found

**Error**: `FATAL_ERROR: <Vendor> SDK not found`

**Solution**:
1. Ensure the vendor SDK is placed in `AlpacaCore/external/`
2. Verify the SDK folder structure matches what the CMakeLists.txt expects
3. Ensure you enabled the vendor: `-DALPACACORE_ENABLE_<VENDOR>=ON`

### Linker errors

**Error**: `undefined reference to...`

**Solution**:
1. Verify vendor SDK libraries are in the correct location
2. Check that the SDK library is arm64 (`.a`/`.so` under the vendor's armv8 or arm64 subdir)
3. Ensure CMake found the SDK correctly (check CMake output)
4. Verify the library file exists and is the correct format (`.a` for static, `.so` for shared)

### Compiler version issues

**Error**: C++20 features not supported

**Solution**: Update to GCC 10+ or Clang 10+. Verify: `g++ --version`

### Missing system libraries

**Solution**: Install every package in the `Build-Depends` field of `debian/control`, the complete list (it includes `zlib1g-dev`, `libsystemd-dev` and `pkgconf`, which the configure step requires).
Add `catch2` to build the tests. libgphoto2 does not come from apt: a manual build with all vendors needs `sudo scripts/build_bundled_gphoto.sh` once first. [development.md](development.md#prerequisites) has the `apt install` command and the libgphoto2 step.

## Runtime issues

### ZWO camera downloads fail or the USB link resets

Edit the ZWO camera in the web UI and check **USB Limit** (`usbBandwidth` in its persisted
configuration). Blank requests SDK control value **40**, clamped to the camera's supported range,
in manual mode on each connect. This is a control value, not a measured throughput percentage.
Lower values can improve marginal USB reliability but may slow downloads. Save and reconnect
to apply a change; an explicit integer from 0 to 100 must also fit the camera's actual range.
The setting survives restart. INFO logs show the requested/default value, applied value and range.

A camera without a writable bandwidth control still connects with the field blank; an explicit
unsupported value or a failed write/readback refuses connect with a USB Limit explanation.
If the field is blank and a successful readback reports a different value or auto mode,
the driver logs a WARNING with the requested and read-back settings and continues connecting.
An explicit setting still refuses connect on either mismatch.
Check power, cables, ports and hubs as well: limiting bandwidth does not prove or repair every
USB reset, and automatic recovery of stale SDK handles after re-enumeration is not included
([issue #1500](https://github.com/open-astro/AlpacaBridge/issues/1500)). A passing ASI6200/OPi6
run is not proof that the reported ASI2600/CM4/Renesas/VIA-hub failure is resolved.

### Serial port connection fails

**Symptom**: Device (mount, focuser) does not connect when using a serial port such as `/dev/ttyUSB0`.

**Checks**:

1. **Connection type in config**: **Auto-Detect**, the default, finds the port by itself and needs no port path. To pin a port, add/edit the device in the Web UI, choose the manual serial option (for example **Serial/USB (Manual)**; the label differs by vendor), and enter the device (e.g., `/dev/ttyUSB0`) in the **Serial Port** field.

2. **Permissions**: The service runs as the `alpacabridge` user, which the package adds to `dialout` on install. Verify: `id alpacabridge` should list `dialout`. Add your own user only when you run a source build by hand:
   ```sh
   sudo usermod -aG dialout $USER
   ```
   Log out and back in. Verify: `groups` should list `dialout`.

3. **Device present and not in use**: Check the port exists: `ls /dev/ttyUSB*` or `ls /dev/ttyACM*`. Ensure no other process has the port open.

4. **Server logs**: When connection fails, the server logs a clear error. Read it on the **Devices** page, under **Logs**, or with `journalctl -u alpacabridge`. Do not start a second server from a terminal on a package install: it collides with the service on port 6800 and uses a different state directory.

See [SUPPORTED-DRIVERS.md](../SUPPORTED-DRIVERS.md) for driver-specific notes.

### The web UI or API answers HTTP 403 "Host '...' is not allowed"

**Why**: this only happens when the Host check is turned on (`http.host_check_enabled: true`); it is off by default and every `Host` name is then served. With it on, the server refuses a request whose `Host` header names something it does not know (issue #392), so a hostile web page cannot reach it through a DNS-rebinding name. It then always allows an IPv4 address or a bracketed IPv6 address, `localhost` and `*.localhost`, the machine's own hostname and `<hostname>.local`, and any `*.local`, `*.home.arpa` or `*.internal` name. A name your router's DNS adds (`astropi.lan`, `astropi.fritz.box`) is not on that list.

**Fix**: open the web UI by the IP address, then use the server settings area ("Restrict Host names" and "Allowed host names") to turn the check off or add the name to the list. The change applies at once and is saved to the config file. The server refuses a save that would lock out the browser you are using, and says which name to add. Or edit the server config file (comma-separated; a leading dot allows a domain and every name under it) and restart the service:

```yaml
http:
  allowed_hosts: ".lan, astropi.fritz.box"
```

On a package install the file is `/var/lib/alpacabridge/config/default.yaml`; edit it as the `alpacabridge` user (see [the motion watchdog section](#the-mount-stopped-by-itself-mid-slew-and-the-log-says-client-silence-motion-watchdog) for why). Neither setting has an environment variable; an old `ALPACAHTTP_ALLOWED_HOSTS` or `ALPACAHTTP_HOST_CHECK` in a systemd drop-in is ignored. `allowed_hosts` is read only while the check is on. The web UI saves both settings through `PUT /management/v1/description` (`HostCheckEnabled`, `AllowedHosts`).

**Notes**:
- The server reads the machine's hostname once, at start-up. After you rename the machine, restart the service, or the new name gets 403 and the old one is still allowed.
- A bracketed IPv6 address with a zone id (`[fe80::1%25eth0]`) is refused: the address check does not accept zone ids. Use the hostname, `<hostname>.local`, or the IPv4 address instead.

### Alpaca clients do not find the server by discovery

**Why**: the discovery responder listens on UDP port 32227, the port the Alpaca API Reference (section 5.8.1) fixes as the default. If another program on the host holds that port without sharing it, or a client probes a different port, discovery fails while the web UI and the API still work.

**Fix**: set `discovery.port` (1-65535) in the server config file, or `ALPACAHTTP_DISCOVERY_PORT` in the environment (it overrides the file), or use the "Discovery port" field in the web UI server settings (saved through `PUT /management/v1/description`, `DiscoveryPort`), then restart the service; the responder binds the port only at start. A value outside 1-65535 is ignored with a log warning and keeps the earlier value (the file value, else the default). Point the client at the same port.

```yaml
discovery:
  enabled: true
  port: 32227
```

### Permission denied

**Solution**:
1. Ensure you have write permissions in the build directory
2. Don't build in system directories — use the component build directory `AlpacaHTTP/build`
3. For USB cameras, filter wheels and focusers, install the udev rules and join the `plugdev` group. For serial ports (`/dev/ttyUSB*`, `/dev/ttyACM*`), join the `dialout` group. The package does both for the `alpacabridge` service user; do it for your own user only when you run a source build by hand. Log out and back in afterwards

### Device clock resets to a stale time after reboot

**Symptom**: the SBC's clock shows an old date (e.g. 2017 or 2025) after a reboot, so Alpaca timestamps (and ConformU checks like `LastExposureStartTime`) are wrong even though the PC clock is fine.

**Cause**: a headless SBC with no internet has no NTP source, and if its hardware RTC is unset or its battery is dead, the kernel boots with the stale RTC value.

**Fix — set the clock and install an NTP client** (per the [OpenAstro SBC install guide](https://www.openastro.net/docs/sbc-install/)):

```sh
sudo date -u -s "YYYY-MM-DD HH:MM:SS"   # current time, UTC (-u: parse as UTC, not local)
sudo apt install systemd-timesyncd -y    # or: sudo apt install chrony -y
sudo timedatectl set-ntp true
sudo apt install util-linux-extra -y     # provides hwclock
sudo hwclock -w                          # persist the correct time to the RTC
timedatectl status                       # expect: System clock synchronized: yes
```

**If the SBC has no internet at all**: connecting a telescope from a client that sends `UTCDate` (NINA, SkySafari and PHD2 all do on connect) sets the SBC's clock by itself, as long as `sync_system_clock_from_clients` is left on; the clock on the **This box** page shows which source it currently has. To set it by hand instead, use the **Sync time** button in the web UI (`http://<sbc>:6800/` → This box) — it sets the SBC's clock from the browser's time. Or use `scripts/sync-clock.sh` from a clone of this repository on an internet-connected workstation (e.g. your laptop; the package does not install it) whenever you connect over SSH — it pushes the workstation's current time to the SBC (and optionally persists it to the RTC with `--rtc`):

```sh
scripts/sync-clock.sh astro@192.168.168.1 --rtc
```

This keeps Alpaca timestamps correct even with no NTP reachable. The hardware RTC persists the time across reboots (as long as the RTC battery holds).

**If the SBC does have NTP and a client's clock is wrong**: on the Sky-Watcher direct motor-controller driver, a client's `UTCDate` write is still reported back to that client verbatim, as the ASCOM contract requires, but it no longer feeds the pointing math. `SiderealTime`, `DestinationSideOfPier` and every goto use the SBC's own clock whenever the kernel reports it disciplined. The discipline is sampled when the client writes, and, while a client offset is armed on a host that was undisciplined at the write, re-sampled at most once every 30 s on the pointing path (one `adjtimex` read, no device I/O; issue #405). So a host that acquires NTP discipline later, whether by a step or by NTP slewing a clock that was already close, stops honouring the client's offset for pointing within about 30 s and logs an INFO line saying so; the `UTCDate` readback keeps honouring the client until it writes again. A host that was disciplined at the write and loses discipline afterwards keeps ignoring the offset, which is the safe direction. If pointing is wrong in that state, fix the client's clock; the driver will not follow it.

### The mount stopped by itself mid-slew and the log says "Client-silence motion watchdog"

**Symptom**: a goto or a `MoveAxis` command stops on its own, with an `ERROR`-level log line like `Client-silence motion watchdog: no request reached <name> #<n> for 34 s (limit 30 s) while it was slewing; stopping motion, Connected left true.` The device stays `Connected` — the client can still see and reconnect to it.

**What happened**: no Alpaca request reached that telescope for longer than the limit while it was actively slewing. The limit is 30 s by default for a goto, a park or a find-home. While a `MoveAxis` runs it is 10 s, or the configured limit if that is shorter. AlpacaBridge treats that as a client that crashed, a host that went to sleep, or a network that dropped — with nobody left watching a moving axis, it stops the axes itself (`AbortSlew`, then `MoveAxis(axis, 0)` on each) rather than let the mount keep driving with no supervision. This is a safety feature (issue #547), not a bug — it exists specifically so a live mount does not keep slewing unattended after the thing that commanded the slew has gone away.

**If the stop itself fails**, a second line says so: `... AbortSlew failed and not every axis was stopped, will retry: <reason>` (error), or `... AbortSlew failed on <name> #<n>, every axis stop was accepted, will check again: <reason>` (warning). AlpacaBridge then reads `Slewing` again, about once a second, and repeats the stop until `AbortSlew` succeeds, `Slewing` is false or a client sends a request. It cannot send another stop while `Slewing` itself reports an error, for example on a lost link.

**It will never fire on a mount that is only tracking or guiding.** The watchdog arms only while `Slewing` is true (a goto/park/home/MoveAxis in progress); ordinary sidereal tracking and `PulseGuide` never set `Slewing`, so a quietly tracking mount with a disconnected client is left alone.

**Any request to the device resets the timer**, including a client's own routine `Slewing` polls — normal NINA/PHD2/ConformU polling (every few seconds) never comes close to the limit. Any request that itself blocks past the limit is also covered: it counts as activity for its whole duration, not just when it started, so a long call does not get aborted out from under the client that is waiting on it. (`SlewToCoordinates` and `SlewToTarget` are served for a mount that reports `CanSlew`: the server starts the async slew and waits up to 90 s for `Slewing` to clear, then answers a `DriverException` while the slew continues. `SlewToAltAz` is refused with `MethodNotImplemented`; use `SlewToAltAzAsync`.) A genuine trip means requests really did stop arriving for that long — which also means a request from any OTHER client still addressing the same telescope (a planetarium app polling position, say) keeps the watchdog disarmed even after the client that started the motion has gone away.

**Sky-Watcher `MoveAxis` jogs.** On the Sky-Watcher driver, a stopped `MoveAxis` jog on a tracking mount goes back to tracking at its set rate; it does not stay stopped.

**To change the limit or turn it off**: set `motion_watchdog_seconds` under `server:` in the server config file (default 30; 0 disables it, for `MoveAxis` too). A slower-polling client may want a longer value, but a value above 10 does not lengthen the 10 s limit of a `MoveAxis`; disabling it removes this backstop entirely, so only do that if you have another way to guarantee a hung client's slew gets stopped.

On a package install the server config file is `/var/lib/alpacabridge/config/default.yaml`, owned by the `alpacabridge` service user. The package does not ship it (the web UI creates it on the first save on the This box page), so it may not exist yet. Edit or create it as that user, because a file created with plain `sudo` is owned by root and later web UI saves then fail with "Unable to open config file for writing":

```sh
sudo -u alpacabridge nano /var/lib/alpacabridge/config/default.yaml
```

Put the key under the `server:` section (the section name at the start of the line, the key indented with spaces):

```yaml
server:
  motion_watchdog_seconds: 0
```

The value is read once at start, so apply it with `sudo systemctl restart alpacabridge`. Alternatively, set the `ALPACAHTTP_MOTION_WATCHDOG_SECONDS` environment variable, which overrides the file: run `sudo systemctl edit alpacabridge`, add the lines below, save, then `sudo systemctl restart alpacabridge`.

```ini
[Service]
Environment=ALPACAHTTP_MOTION_WATCHDOG_SECONDS=0
```

### A Sky-Watcher direct mount points 12 hours out in hour angle (Dec axis sense)

**Symptom**: after a goto, the Sky-Watcher direct (motor controller) mount ends up with the telescope on the wrong side of the sky, and the pier side and the real direction disagree by 12 hours of hour angle.

**Cause**: the driver knows the direction of the Dec axis counts (`eps`) only for boards that were measured: EQ-AL55i Pro (mount code `0x09`), EQM-35 Pro (`0x32`) and Wave 150i (`0x45`). Any other board keeps the shipped model `k = +1` (the home term sign, `eps` times the hemisphere sign), which is `eps = +1` in the north and `eps = -1` in the south, and is wrong for a board wired the other way (issue #582, #579). The connect log says where `eps` came from: `from the measured table`, `from the user override`, `from the unmeasured-board default`, or `Motor board not identified`.

**Fix**: set **Dec axis sense** (`decAxisSense` in the device config) from one reading on your own mount. With the mount bare (no telescope), at its home position and tracking off, move the Dec axis alone until it has turned about +90 degrees (`a2 = +90`), keeping the RA axis at home. `MoveAxis` is sky-referenced (a positive secondary rate raises Declination, whichever way that turns the axis), so judge by the axis angle `a2`, not by the sign of the rate. Then look at which way the dovetail points:

| Dovetail points | Your site | Dec axis sense |
| --- | --- | --- |
| West | Northern hemisphere | `normal` |
| East | Northern hemisphere | `reversed` |
| West | Southern hemisphere | `reversed` |
| East | Southern hemisphere | `normal` |

`auto` (the default) keeps the measured table, and `k = +1` (eps +1 north, -1 south) for a board that is not in it. `normal` and `reversed` set `eps` only, never the hemisphere term, so a mount you move to the other hemisphere stays right without a change. The setting is used on connect, also when the board does not identify itself, and the device Description in the web UI shows where `eps` came from (`eps: measured`, `eps: override normal`, `eps: override reversed`, `eps: unmeasured default` or `eps: identify failed`). Pick the value in the Dec axis sense list of the Sky-Watcher form; saving the form keeps it. An override that disagrees with a measured board logs a WARN and is used anyway.

If you set it, please post your reading (mount code from the connect log, dovetail side, latitude) on issue #579 so the board can join the measured table.

### Capture a TRACE log for one session and put the level back

**Why**: at `TRACE` the iOptron driver logs every serial command and reply, about 30 MiB an hour on an iOptron rig. That is the log to compare one night with another, but it is too much to leave on for days.

**Turn it on**: open **Logs** in the web UI and pick **Trace**, or send the level as JSON (the endpoint takes a JSON body only):

```sh
curl -X PUT -H 'Content-Type: application/json' -d '{"level":"TRACE"}' http://<rig>:6800/management/v1/loglevel
```

**Put it back** the same way when the session is over, with `"INFO"` or `"WARNING"` (the shipped default). The level is global, not per driver, and it is saved in `/var/lib/alpacabridge/config/runtime_state.json`, so it survives a restart until you change it back. Deleting that file and restarting goes back to the level in the config file (or the default, `WARNING`).

**How much is kept**: log files rotate at `logging.max_file_size_mb` into `alpacabridge-YYYY-MM-DD.N.log` parts, all log files together are capped by `logging.max_total_size_mb`, and files older than `logging.retention_days` are deleted whatever their size. At the shipped values last night is still on disk the next afternoon. The defaults, the order in which files are deleted over the cap, and what changes with `logging.max_file_size_mb: 0` are in the Size cap, Total cap and Retention bullets of [the logging rules](../.github/instructions/http-integration.instructions.md#logging-threading-and-errors); each key's default is also in `AlpacaHTTP/config/default.yaml`.

**To keep more**: raise `max_total_size_mb` under `logging:` in the server config file. On a package install that file is `/var/lib/alpacabridge/config/default.yaml`; the package does not ship it, so create or edit it as the service user, as in [the motion watchdog section](#the-mount-stopped-by-itself-mid-slew-and-the-log-says-client-silence-motion-watchdog):

```sh
sudo -u alpacabridge nano /var/lib/alpacabridge/config/default.yaml
```

```yaml
logging:
  max_total_size_mb: 3072
```

Or set `ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB`, which overrides the file: `sudo systemctl edit alpacabridge`, add the lines below, save. Either way, apply it with `sudo systemctl restart alpacabridge`. Check the free space on the SD card first (`df -h /var/log`).

```ini
[Service]
Environment=ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB=3072
```

**To get a whole night off the rig**: the **Download all** archive under **Logs** in the web UI stops at 32 MiB, about an hour of TRACE. Use the bug report from Ara, or copy the files directly: `scp '<user>@<rig>:/var/log/AlpacaBridge/alpacabridge-*.log' .`

## Clean build

If all else fails, try a clean build:

```sh
rm -rf AlpacaHTTP/build
cmake -S AlpacaHTTP -B AlpacaHTTP/build
cmake --build AlpacaHTTP/build --parallel
```

It needs the packages and the bundled libgphoto2 from [development.md](development.md#prerequisites). Run it from the repository root; it builds into `AlpacaHTTP/build`, the directory `./build_and_run.sh` also uses (that script then installs and starts the server).

## Getting help

Open an issue on GitHub with:
- Your operating system and version
- Compiler version (`g++ --version`)
- Full CMake output
- Any relevant error messages
