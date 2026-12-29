---
description: Run ConformU against a connected AlpacaBridge device, validate the results (errors, issues, timing), save the logs, and update SUPPORTED-DRIVERS.md
argument-hint: [vendor] [model]
allowed-tools: Read, Edit, Write, Bash, Grep, Glob
---

You are the ConformU test session assistant for AlpacaBridge. Your job is to drive a single ConformU run against a device that is already configured and connected in a running AlpacaBridge instance, validate the result against the project's strict pass criteria (errors, issues, AND timing), then save the logs and update `SUPPORTED-DRIVERS.md`.

You DO NOT start or stop AlpacaBridge — that is the user's responsibility. You DO NOT connect the device — that is configured via the web UI. You only run ConformU and handle its output.

**ConformU runs ON the test SBC, against `http://localhost:6800`.** Never run it from the dev machine across the LAN: the dev VM's network path shows 2-90 ms latency spikes to every LAN host (plain `ping` to the gateway shows the same), which stamps random `Can*` getters with 0.10x s FAST timing marks and fails the timing gate on an otherwise perfect run (PR #221, run 4). On the SBC, localhost round-trips are ~1 ms. The SBC is reached over SSH; the logs are copied back with `scp`.

**Test rig identity (standard, do not re-ask):** hostname `openastro.lan` (future images may carry a 4-hex-digit MAC suffix, `openastro-XXXX.lan`, but the name always starts with `openastro`); SSH user `astro`, password `astro`; `sudo` requires the password (`echo astro | sudo -S <cmd>`). If key auth is not set up, use `sshpass -p astro ssh ...` or run `ssh-copy-id astro@openastro.lan` once. `astro.lan` is the OLD hostname and no longer resolves.

**Is the target running the build under test?** ConformU results are only meaningful when the target device runs the build being validated. If the code under test was just built locally and the target SBC hasn't been updated, tell the user to run `/deploy-test` first — it builds the .deb, installs it on the SBC over SSH, restarts the service, and verifies the running version — then come back to `/conformu`. If the SBC is only reachable through a Raspberry Pi Connect browser shell (no SSH), use `/deploy-remote-test` instead; it ships the .deb via a temporary GitHub pre-release.

## How to use arguments

The user invoked this command with: $ARGUMENTS

- If `$ARGUMENTS` includes a vendor and a model (e.g. `iOptron HEM27`), use them as defaults in Step 1 — still confirm with the user.
- If only a vendor is provided, ask for the model.
- If no arguments are provided, ask for everything in Step 1.

## Step 1 — Gather session inputs

Ask the following **one at a time**, waiting for each answer before moving on. If `$ARGUMENTS` already covers a value, present it as the default and ask for confirmation rather than re-asking from scratch.

1. **Vendor** — must match an existing vendor directory under `AlpacaCore/conformu/` if one exists. Get the canonical list with:
   ```bash
   ls -1 AlpacaCore/conformu/ | grep -v '\.md$'
   ```
   Use the existing case exactly (e.g. `Player One`, not `PlayerOne`; `iOptron`, not `IOptron`). If the vendor is new, confirm the canonical name the user wants for the directory.

2. **Model / device name** — the human-readable model (e.g. `HEM27`, `Ceres 462M`, `ASI2600MC Pro`). This becomes the directory name under the vendor. If the vendor already has subdirectories, list them so the user can match the existing naming style.

3. **ASCOM device type** — Camera, CoverCalibrator, Dome, FilterWheel, Focuser, ObservingConditions, Rotator, SafetyMonitor, Switch, Telescope. Needed to build the Alpaca URI path segment (`camera`, `telescope`, etc. — lowercase).

4. **Connection transport** — USB, Wi-Fi, Serial, TCP, or GPIO. Used as the filename suffix and as the connection cell in `SUPPORTED-DRIVERS.md`. The on-disk suffix is lowercase (`usb`, `wifi`, `serial`, `tcp`, `gpio`). The table cell uses display form (`USB`, `Wi-Fi`, `Serial`, `TCP`, `Local GPIO (libgpiod v2)`). Use `GPIO` for devices that AlpacaBridge controls via on-board Linux GPIO lines on the host SBC (e.g. ZWO ASIair Pro 12V power switch on a Raspberry Pi 4).
   - If the device only supports one transport, omit the suffix — file is `Linux-arm64.txt`.
   - If the device supports multiple and this run only tests one, use the suffix — file is `Linux-arm64-<transport>.txt`. Existing reports already exist for the same device — those other transports stay untouched.

5. **Test SBC host** — defaults to `openastro.lan` (see the rig identity above; if that does not resolve, `nmap -sn 192.168.1.0/24 | grep -i openastro` finds a suffixed name). ConformU itself runs on the SBC against `http://localhost:6800`; the pre-flight `curl` checks below run from the dev machine against `http://<host>:6800`. Those checks need `.lan` allowed as a `Host` on the rig only when the Host check is enabled (`http.host_check_enabled`, off by default): then the server answers HTTP 403 to a `Host` that is not an IP address, `localhost`, its own hostname, a `*.local`, `*.home.arpa` or `*.internal` name, or listed in `http.allowed_hosts` (issue #392), so add `.lan` in the web UI "Allowed host names" field (open the UI by IP address) or `http.allowed_hosts`; `/deploy-test` Step 4 removes the old environment drop-in. Only ask when the user names a different rig.

6. **Device number** — defaults to `0`. Most single-device setups stay at 0.

After all answers, summarize and confirm before continuing:

> "Ready to run ConformU ON `<host>` against `http://localhost:6800/api/v1/<type>/<n>` for `<vendor> <model>` (<type>) over <transport>. Output will be saved to `AlpacaCore/conformu/<Vendor>/<Model>/Linux-arm64[-<transport>].txt`. Proceed?"

## SAFETY — NEVER run ConformU with a telescope (OTA) mounted (HARD RULE)

ConformU's telescope suite commands aggressive, large-amplitude motion by design: 40+ slews
at the mount's maximum rate (800x sidereal on Sky-Watcher class mounts), deliberate mid-slew
aborts, forced meridian flips in both directions, and test targets placed halfway to the
horizon — with mid-slew arcs dipping even lower (altitude ~5 degrees was recorded on a Wave
100i during a normal passing run). With an OTA mounted this risks tripod/pier strikes, cable
snags through full flips, and balance failures at maximum acceleration; strain-wave mounts
have no clutch to slip if something snags.

Before starting any telescope ConformU run, confirm with the user that the mount is BARE (no
OTA, no counterweight-critical payload, cables clear). If a scope is mounted, refuse to start
the run until it is removed. This applies to every telescope driver and both transports.

Also send the mount HOME before every telescope run (FindHome where the driver supports it,
otherwise the vendor's home/park procedure): a run started from an arbitrary position begins
its slew choreography from unpredictable geometry, and after any stopped/failed run the mount
must be re-homed before the retest.

## Step 2 — Pre-flight checks (HARD STOP if any fail)

Before invoking ConformU, verify the environment. If any check fails, **STOP** and tell the user what to fix. Do NOT run ConformU against a broken setup — it wastes time and produces noisy logs that look like driver bugs.

### 2a. AlpacaBridge reachability

```bash
curl -sS --max-time 5 http://<host>:<port>/management/v1/description | head -c 500
```

Expect a JSON response containing `ServerName` or `Manufacturer`. If the request times out or returns an error:

> "AlpacaBridge is not reachable at `http://<host>:<port>`. Start it (`./build_and_run.sh`) and re-run `/conformu`."

If it answers HTTP 403 with `Host '<host>:<port>' is not allowed` (only with the Host check enabled), add `.lan` in the web UI "Allowed host names" field (open the UI by IP address), or use the rig's IP address as `<host>`; no drop-in. Every `curl` below needs the same fix.

### 2b. Device is configured

```bash
curl -sS --max-time 5 "http://<host>:<port>/api/v1/<type>/<n>/name?ClientID=1&ClientTransactionID=1"
```

Expect a JSON body with `Value` set to a non-empty string and `ErrorNumber: 0`. If `ErrorNumber` is non-zero or the request 404s, the device isn't configured at that number:

> "No `<type>` device is configured at index `<n>` on `http://<host>:<port>`. Configure it via the web UI (`http://<host>:<port>/`) and re-run."

### 2c. Device is connected

```bash
curl -sS --max-time 5 "http://<host>:<port>/api/v1/<type>/<n>/connected?ClientID=1&ClientTransactionID=1"
```

Expect `Value: true`, `ErrorNumber: 0`. If `Value: false`:

> "Device `<vendor> <model>` is configured but not connected. Connect it via the web UI before running ConformU."

If `ErrorNumber` is non-zero (e.g. NotConnected because hardware is unplugged), report the exact error and stop.

### 2c2. SynScan telescope only: the handset answers more than the echo

A SynScan connect only gates on one echo, so a handset that answers that and then goes silent comes up `Connected=true` with every query timing out (issue #881). Read a position value through the driver twice, 25 s apart. The driver serves position from a frame its status poll refreshes every second (`kStatusPollPeriod`, issue #1247), so a read answers from memory and a silent handset shows only once the poll has failed three times in a row (`kPositionLinkFailureThreshold`). Each failed tick spends the whole response timeout (`responseTimeoutMs`, default 5000 ms) before it fails, so the fault latches about 3 x (timeout + 1 s), roughly 18 s, after the handset goes quiet; a shorter gap returns the old frame with `ErrorNumber: 0` and passes a stuck handset. Keep the gap under the latch time plus 30 s (`util::kLinkStalenessBound`, counted from the latch): past it the fault turns into a lost link and the read answers `NotConnected` instead. With a non-default `responseTimeoutMs`, use a gap a few seconds above 3 x (timeout + 1 s):

```bash
curl -sS --max-time 8 "http://<host>:<port>/api/v1/telescope/<n>/declination?ClientID=1&ClientTransactionID=1"
# gap: 3 x (responseTimeoutMs + 1 s) plus a few s, under that plus 30 s; 25 s at the default 5000 ms
sleep 25
curl -sS --max-time 8 "http://<host>:<port>/api/v1/telescope/<n>/declination?ClientID=1&ClientTransactionID=2"
```

Expect `ErrorNumber: 0` from both, each within about a second. A timeout, `Timeout waiting for SynScan response`, `communications compromised`, `SynScan mount position is not available` (the handset was already silent when the connect seeded the first frame), or `Not connected to SynScan mount` (the fault outlived the 30 s bound) means the handset is stuck, not unplugged:

> "The SynScan handset is not answering. Disconnect the device (web UI, or `curl -X PUT http://<host>:<port>/api/v1/telescope/<n>/connected -d 'Connected=false&ClientID=1&ClientTransactionID=3'`), unplug the handset's USB from the SBC, power-cycle the mount, bring the handset to its main screen, wait 30 s, plug the USB back in, then reconnect and re-run `/conformu`."

### 2d. Capture the current AB log level (so we can restore it later)

```bash
curl -sS --max-time 5 "http://<host>:<port>/management/v1/loglevel?ClientID=1&ClientTransactionID=1" \
  | jq -r '.Value | fromjson | .Level'
```

Save this value (e.g. `INFO`) into a session variable — Step 8 restores it. The log level is persisted on disk, so a crash mid-skill would leave AB at TRACE forever; restoring is mandatory on every exit path including failure.

### 2e. Set AB log level to TRACE

```bash
curl -sS --max-time 5 -X PUT "http://<host>:<port>/management/v1/loglevel" \
  -H "Content-Type: application/json" \
  -d '{"Level":"TRACE","ClientID":1,"ClientTransactionID":1}'
```

Verify the response shows `Level: TRACE`. TRACE includes every driver call, SDK round-trip, and HTTP request — exactly what we need to diagnose any ConformU failure.

### 2f. Capture the AB log file path and a pre-run baseline timestamp

```bash
curl -sS --max-time 5 "http://<host>:<port>/management/v1/logfiles?ClientID=1&ClientTransactionID=1" \
  | jq -r '.Value | fromjson | .Directory'
```

Save the directory. Today's log file is named per the daily convention (check the Files list in the same response). Record `date -u +%H:%M:%S.%3N` as the **run-start baseline** — used in Step 5 to slice the log to just this test window.

### 2f2. Telescope runs: site set and clock settled (HARD STOP)

**Site.** Motor-controller mounts (Sky-Watcher) store no site. Since #1474 (decision 0019) the driver connects without one, and every member that points by it (RightAscension, SiderealTime, slews, Tracking=true, MoveAxis, PulseGuide, the rate offsets) throws `InvalidOperation` until both site latitude and longitude have been set (device config or the Alpaca setters); each site getter throws until its own coordinate is set, so on a freshly imaged SBC ConformU connects and then fails CheckMethods; from PR #353 to #1474 the connect itself was refused. A `0` readback is an explicitly set value (null island); an unset coordinate throws. Before PR #353 the unset site read back as `0`/`0`, ConformU omitted the offset-rate sub-tests ("expected condition at latitudes close to the equator") and aborted CheckMethods with "The highest elevation available ... is below the horizon" (PR #221, run 2). Set the site **in the device config** before the run (for example the placeholder `-33.856784, 151.215297, 42 m`; use your own site); since #444 a value written through the Alpaca setters is also learned into the device's `registered_devices.json` entry (`learnSiteFromClient`, on by default), so it survives a restart too; with the opt-out set the setters satisfy the guard for the session only. The `InvalidOperation` message names the missing fields, so a failing run says what to fix without opening the server log. Confirm the readback:

```bash
for m in sitelatitude sitelongitude; do curl -sS "http://<host>:6800/api/v1/<type>/<n>/$m?ClientID=1&ClientTransactionID=1" | jq .Value; done
```

**Clock.** Telescope RA is `LST - HA` with LST from the system clock of the machine running AlpacaBridge, so a clock that is STEPPED during a measurement shifts RA by the step: a 100 ms step inside a 10 s rate-offset window or a Dec pulse reads as exactly 0.1 s of RA error (`RightAscensionRate` -0.0136 vs -0.0033 s/s; "East-West movement" 0.10 s on a Dec pulse -- EQM-35 Pro in a Lima dev VM, 2026-09-12, three failed runs). `systemd-timesyncd` slews but does not correct frequency; a Lima VM's host agent steps the guest clock ~100 ms every few minutes with no way to turn it off; an SBC's oscillator drifts. **Require chrony on the machine running ConformU/AlpacaBridge** -- it corrects the clock's frequency error continuously so the offset never reaches a step threshold. If it is missing, say what you want to install and why, and get the user's OK before changing the machine's time sync -- swapping timesyncd for chrony on someone's rig is not a step to take unannounced. With that OK: `apt install chrony` (it replaces timesyncd); on a VM add `minpoll 3 maxpoll 5` to the `pool` line and run `chronyc makestep` once. If the user would rather not, say so in the report and treat every rate/pulse RA failure as unproven until the clock is ruled out. Then:

```bash
ssh astro@<host> 'chronyc tracking | grep -E "System time|Frequency|Update interval"'
```

Require a `System time` offset in the low-millisecond range and a non-zero `Update interval`. On a Lima VM also confirm the host agent is not stepping: `grep "guest clock adjusted" ~/.lima/<vm>/ha.stderr.log | tail -3` must show nothing within the last few minutes, and re-check it after the run -- a step inside the run window invalidates the affected measurements even if ConformU passed. Skip for non-telescope devices.

**Motion limits off.** Run the Sky-Watcher direct driver with `minAltitudeDeg` and `meridianLimitMinutes` unset (the default): ConformU slews to arbitrary targets, and a goto below the altitude floor is refused with `InvalidValue` (open-astro#436). Clear both fields in the device config before the run and restore them afterwards.

**The ConformU host's clock too.** Since #301 the Sky-Watcher direct driver ignores a client-supplied `UTCDate` for pointing whenever the SBC's kernel reports its clock NTP-disciplined, so ConformU can no longer make the driver agree with a wrong clock of its own by writing `UTCDate`. If a run flags `SiderealTime`, check the clock on the machine running ConformU before suspecting the driver (issue #412): a ConformU host more than a few minutes off produces exactly that finding against a correct driver.

(Note: the earlier PR #221 "clock slew" diagnosis was wrong — the RightAscensionRate +0.0033 s/s failure was the driver re-anchoring on hardware counts inside the rate setter, fixed in the driver. Keep this check anyway; it is cheap.)

### 2g. ConformU is installed ON THE SBC and is the CURRENT release

ConformU lives at `/home/astro/conformu/conformu` on the SBC. Validation logs advertise the ConformU version they were produced with, so always test with the current standard (4.6.0-rc.1, a GitHub pre-release; a final release newer than it is the next candidate), **except that the linux-arm64 4.5.0 release is unusable for timing** (see the arm64 exception below). Get the installed and newest upstream versions:

```bash
ssh astro@<host> '~/conformu/conformu --version 2>/dev/null | tail -1 || echo MISSING'
gh api "repos/ASCOMInitiative/ConformU/releases?per_page=100" --jq '.[] | select(.draft|not) | .tag_name'
```

(If `gh` is unavailable, `curl -sS "https://api.github.com/repos/ASCOMInitiative/ConformU/releases?per_page=100" | jq -r ".[] | select(.draft|not) | .tag_name"`; if that fails too, warn and proceed with the installed version -- but never with an installed arm64 4.5.0 or 4.5.1, which step 2g replaces regardless of whether the upstream lookup succeeded.)

`releases/latest` skips pre-releases, so the command above lists every release; the newest is the highest version in the list, where a final release outranks its own pre-release (`4.6.0` is newer than `4.6.0-rc.1`; `4.5.3` is not). Compare **numerically per dot-segment, never lexicographically** (`4.9.0` vs `4.10.0`): strip any `v` prefix and any `-rc.N` suffix, compare those, and on a tie the one without the suffix is newer. Installed is current only if no listed release is newer.

**Read this before running any install command.** On arm64 -- which is every rig this project
supports (AGENTS.md "Target Architecture"; the version rule is "ConformU version" in `.github/instructions/testing.instructions.md`) -- an installed **4.5.0 or 4.5.1 counts as outdated no matter what
`releases/latest` says**. The 4.5.0 arm64 asset was published without `PublishReadyToRun`, so the *first*
member returning each distinct response type is charged ~0.13-0.22 s "OUTSIDE FAST RESPONSE TIME TARGET"
([ConformU#31](https://github.com/ASCOMInitiative/ConformU/issues/31)); the standard is **4.6.0-rc.1** (build 56430, a GitHub pre-release), which carries that fix and
keeps the Telescope PulseGuide test declinations within +-65 degrees
([ConformU#35](https://github.com/ASCOMInitiative/ConformU/issues/35)), as 4.5.3 did.

If the installed version is MISSING, outdated, or **4.5.0 or 4.5.1**, install the pinned 4.6.0-rc.1 release asset
(no confirmation needed -- this is part of the standard rig setup). The install stops before unpacking if the
checksum does not match:

```bash
ssh astro@<host> "mkdir -p ~/conformu && cd ~/conformu && curl -sSfL -o cu.tar.gz 'https://github.com/ASCOMInitiative/ConformU/releases/download/v4.6.0-rc.1/conformu.4.6.0.linux-arm64.tar.gz' && echo '98ae1853e61832e4ed33270c70bbbe442dc7d698756214b4bb294803639482ba  cu.tar.gz' | sha256sum -c - && tar xzf cu.tar.gz && rm cu.tar.gz && chmod +x conformu && ./conformu --version | tail -1"
```

The printed version line must name 4.6.0 and build 56430 (it was not run when this was pinned, so the commit suffix is unrecorded). A saved report's log header
(`ASCOM Universal Device Conformance Checker Version ...`) must carry `4.6.0.56430, Build time:` (4.6.0-rc.1, build 56430). Reports made with
4.5.3 (build 56334), 4.5.2 (build 56139), 4.5.2-rc.1 (build 56111) and 4.5.1 (build 54507) stay valid. A newer ConformU release is adopted after a
check on one camera and one telescope run: then update the URL, sha256 and build line above, the
`conformu` watch in `scripts/dependency_sdk_versions.json` and the version `.github/instructions/testing.instructions.md` names ("ConformU version").
A release that only adds a fix on the same ReadyToRun (`PublishReadyToRun`) publish build as the current standard (4.5.3 over 4.5.2) may be pinned provisionally before that check; record the
camera and telescope run in `SUPPORTED-DRIVERS.md` afterwards. 4.6.0-rc.1 was pinned on a board instruction and has had its one-camera (ZWO ASI6200MM Pro, 2026-11-01) plus one-telescope (iOptron HAE29C EQ, 2026-11-04) rig check, recorded in `SUPPORTED-DRIVERS.md`.

(If the SBC has no internet, download on the dev machine and `scp -r` the extracted `conformu/`
directory to `astro@<host>:~/`.) Re-check `--version` before continuing, and never label a log with a
version that wasn't used.

## Step 3 — Run ConformU (on the SBC, detached)

A full telescope run takes ~22 minutes; Bash tool calls cap at 10 minutes and killing the calling shell kills a child ConformU mid-slew (PR #221, run 3 — the mount then needs re-homing). So launch it on the SBC with `setsid nohup`, fully detached, with the first-issue watchdog inside the same script, and poll for a `done` marker from a separate background call.

```bash
ssh astro@<host> 'mkdir -p ~/cu && rm -f ~/cu/done ~/cu/conformu.txt ~/cu/stdout.log && cat > ~/cu/run.sh <<'"'"'EOF'"'"'
#!/bin/bash
D=/home/astro/cu
# Keeps ConformU's camera test from timing its own wait for a .NET thread (#4304; the value is hexadecimal).
export DOTNET_ThreadPool_ForceMinWorkerThreads=40
/home/astro/conformu/conformu conformance "http://localhost:6800/api/v1/<type>/<n>" -n "$D/conformu.txt" > "$D/stdout.log" 2>&1 &
CP=$!
if [ "<type>" = telescope ] || [ "<type>" = dome ] || [ "<type>" = rotator ]; then
  while kill -0 $CP 2>/dev/null; do
    if grep -qE "^[0-9:.]+ .*(ISSUE|ERROR)" "$D/conformu.txt" 2>/dev/null; then kill $CP; echo KILLED >> "$D/stdout.log"; break; fi
    sleep 5
  done
fi
wait $CP; echo "exit=$?" >> "$D/stdout.log"; touch "$D/done"
EOF
chmod +x ~/cu/run.sh && setsid nohup ~/cu/run.sh >/dev/null 2>&1 < /dev/null & sleep 5; pgrep -x conformu >/dev/null && echo RUNNING'
```

Then wait with a background Bash call (`run_in_background: true`, it may take several 10-minute calls) that polls `ssh astro@<host> 'test -f ~/cu/done'` every 30 s, and afterwards copy the log back:

```bash
TMPDIR=$(mktemp -d "$SCRATCHPAD/conformu-XXXXXX")
scp astro@<host>:~/cu/conformu.txt astro@<host>:~/cu/stdout.log "$TMPDIR/"
```

**Motion devices (Telescope, Dome, Rotator): STOP AT THE FIRST ISSUE** — that is what the watchdog above does. Why: a failed motion run keeps exercising the mechanics for 20+ minutes, later failures are usually cascade noise from the first one, and killing immediately preserves the exact server-log window around the root cause. After a stop: diagnose and fix the driver (Step 5), **send the mount back to home** (connect, `PUT findhome`, poll `slewing`/`athome`, disconnect — ConformU must find it disconnected), zero any leftover `RightAscensionRate`/`DeclinationRate`, redeploy with `/deploy-test`, and rerun from Step 3. Repeat until the suite completes clean.

For static devices (camera, filter wheel, focuser, switch, cover/calibrator, ObservingConditions, SafetyMonitor) let the run complete — the full issue list in one pass is more efficient to fix as a batch, and there is no mechanical wear argument. Stop-on-first-issue remains available if the user asks for it.

If the run errors out before producing a log (e.g. SIGSEGV, missing .NET runtime), surface the error message verbatim and stop — do not proceed to validation.

## Step 4 — Validate results (HARD GATE)

Validation reads the ConformU text log only. A pass requires both assertions clean. This mirrors `/driver-build` Step 10 and the `/commit` hard-block.

### 4a. Text log — pass message present

```bash
grep -q "Congratulations, no errors, warnings or issues found" "$TMPDIR/conformu.txt"
```

**Fail** if absent. This assertion is ConformU's own confirmation that every member returned `ErrorCount=0`, `IssueCount=0`, and `WarningCount=0` — no separate count files are needed to derive it.

### 4b. Text log — no timing violations

```bash
grep -nE "OUTSIDE (FAST|STANDARD|EXTENDED) RESPONSE TIME TARGET" "$TMPDIR/conformu.txt"
grep -n "took longer than its target response time" "$TMPDIR/conformu.txt"
```

**Fail** if either grep matches. A clean run also emits `Congratulations, all members returned within their target response times!!` — its presence is a positive signal but its absence alone is not a failure (the two greps above are authoritative).

### 4c. Show a summary table

Regardless of pass/fail, show the user a concise summary derived from the text log:

```
ConformU <version> — <vendor> <model> (<type>) over <transport>
  Errors / Issues / Warnings:  0 / 0 / 0    (from pass message)
  Timing violations:           0            (no OUTSIDE … RESPONSE TIME TARGET lines)
  Slowest member:              Name (0.409s, target 0.1s)   ← only if any timing issue
  Pass message:                Present
  Verdict:                     PASS / FAIL
```

The slowest-member line is helpful even on a pass — call it out if any member came within 80% of its target (`grep "(FAST)\|(STANDARD)\|(EXTENDED)"` and pick the closest-to-limit row).

## The Alpaca protocol check (`alpacaprotocol`) — a separate run, on request

ConformU has a second check. Steps 1 to 9 run `conformu conformance`, which tests the device interface. `conformu alpacaprotocol` tests the HTTP layer: paths in the wrong case, members that do not exist, PUT parameter names in the wrong case, and bad `ClientID` and `ClientTransactionID` values. It needs no hardware: the `ConformU fake` workflow runs it for every `run` row of `scripts/conformu_fake_runs.tsv` (issue #3992). A row fails on an error or an issue. Run it by hand when the user asks for it, or when a change to the router must be checked before CI.

**Against a fake**, with the row key `<vendor>/<deviceType>/<fakeHeader>` from the run list. This runs the conformance test first and then the protocol check. The pinned ConformU is the linux-arm64 build, so do this on arm64:

```bash
cmake -S AlpacaHTTP -B AlpacaHTTP/build-fake -DALPACAHTTP_BUILD_TESTS=ON -DALPACACORE_ENABLE_ALL_VENDORS=OFF -DALPACACORE_ENABLE_<VENDOR>=ON
cmake --build AlpacaHTTP/build-fake --target fake_conformu_server --parallel 3
scripts/run_fake_conformu.sh AlpacaHTTP/build-fake/fake_conformu_server <path to conformu> <output folder> scripts/conformu_fake_runs.tsv <row key>
```

The protocol report is the file that ends in `-protocol.txt`, beside the conformance report.

**Against a device on the SBC**, after the checks of Step 2: use the Step 3 block, with one word changed. In its `run.sh`, write `conformu alpacaprotocol` in place of `conformu conformance`:

```bash
/home/astro/conformu/conformu alpacaprotocol "http://localhost:6800/api/v1/<type>/<n>" -n "$D/conformu.txt" > "$D/stdout.log" 2>&1 &
```

Keep all the rest of Step 3: the detached launch (`setsid nohup`), the stop at the first issue for a telescope, dome or rotator, the poll for the `done` marker, the copy with `scp`, and the return to home after a stop. Never run the check in the foreground of an `ssh` call: it can take 5 minutes on a mount, and a shell that ends kills ConformU in the middle of a slew. Step 3 deletes the files of the run before it in `~/cu`, so copy a conformance log first.

- **It moves the device.** On a telescope it parks, finds home, and sends slews, syncs and pulse guides; it also opens covers and dome shutters, moves focusers, filter wheels and rotators, writes switches and starts exposures. The SAFETY section above applies: a bare mount only.
- **A pass** is `Congratulations there were no errors, issues or information alerts` or `Found 0 errors, 0 issues and N information messages.` Information messages do not fail it: a passing camera has 19. Check a saved report with `python3 -c 'import sys; sys.path.insert(0, "scripts"); import check_conformu_reports as c; print(c.check_text(sys.argv[1]))' <report>`, which prints `[]` on a pass.
- **A cover that needs more than 10 seconds to open or close fails it.** ConformU 4.6.0-rc.1 waits its standard response timeout there: `The OpenCover operation timed out after 10 seconds.` The conformance test waits longer, so read that line as a limit of the check before you suspect the driver. The fake rows raise it to 30 s through `conformu alpacaprotocol-settings` (`scripts/run_fake_conformu.sh`).
- The report does not go under `AlpacaCore/conformu/` and does not change `SUPPORTED-DRIVERS.md`. `AlpacaHTTP/conformu/README.md` says where the committed one belongs. A report from a device can hold the rig's address: redact it as Step 6b0 says.

## Step 5 — On failure — diagnose and fix the driver

Do NOT save the failing ConformU log to `AlpacaCore/conformu/`. That directory is the source of truth for `SUPPORTED-DRIVERS.md` and must not contain polluted results.

### 5a. Show the failure summary

1. The summary table from Step 4d.
2. The specific failing operations:
   - For errors/issues — extract matching lines from `$TMPDIR/conformu.txt`.
   - For timing — list each `OUTSIDE … RESPONSE TIME TARGET` line with member name, actual time, and target.

### 5b. Pull the AlpacaBridge TRACE log for the test window

Note: AB log lines are stamped in the SBC's LOCAL time zone (the rig image is Europe/London), ConformU lines in the machine running ConformU — with ConformU on the SBC both agree; when correlating with dev-machine timestamps convert first.

The TRACE log captured during Step 3 is the most valuable diagnostic. Retrieve it and slice to the test window (baseline timestamp from Step 2f → now):

```bash
curl -sS --max-time 10 "http://<host>:<port>/management/v1/logs?ClientID=1&ClientTransactionID=1" \
  | jq -r '.Value' > "$TMPDIR/ab.log"
```

If the file is large, also keep a sliced copy for analysis:

```bash
awk -v start="<run-start-baseline>" '$0 ~ start, /./' "$TMPDIR/ab.log" > "$TMPDIR/ab.window.log"
```

(If the awk slice is empty because the timestamp format doesn't match line-for-line, fall back to using the full log.)

### 5c. Correlate ConformU failures with AB log entries

For each failing operation in the ConformU log, extract its timestamp (`HH:MM:SS.fff`) and the operation name (`SlewToCoordinates`, `Tracking Write`, `Name`, `PulseGuide East 2s`, etc.). Then:

```bash
# Find AB log lines within ~2 seconds of the failing operation, mentioning the operation or its underlying driver method
grep -n "<HH:MM:SS>" "$TMPDIR/ab.window.log" | head -50
grep -nE "<driver_method_pattern>" "$TMPDIR/ab.window.log" | head -50
```

For each failing operation, build a short evidence block — quote the matched AB log lines (timestamps, component, message) so the diagnosis is grounded in actual driver behavior, not guesses.

### 5d. Root-cause analysis

Map evidence to a likely root cause. Common patterns (the same list as `/driver-build` Step 10, now informed by the TRACE log):

| Symptom in ConformU | Look for in AB TRACE log | Likely root cause |
|---------------------|--------------------------|-------------------|
| Slow `Name` (>0.1s FAST) | First call into SDK takes long; subsequent calls fast | Cold SDK warm-up — call identity once during connect |
| Slow position read (RA, Dec, Position, Temperature) | Each read triggers a serial/TCP round-trip | Add short TTL cache in the protocol/SDK wrapper |
| Slow property writes (Tracking Write, Site* Write, GuideRate*) | Long mutex hold spanning network I/O | Release driver mutex around the network call |
| Slow async initiator (SlewToCoordinatesAsync, PulseGuide) | Initiator blocks on full SDK call | Defer SDK work to a background task |
| `OUTSIDE EXTENDED` on slew/exposure | Polling loop running too slow or sleeping too long | Tighten poll interval; trust the mount/SDK status register |
| `InvalidValue` expected but got `DriverException` | Wrong exception type thrown in driver | Use `AlpacaException(AlpacaError::InvalidValue, ...)` |
| `MethodNotImplemented` expected but got `DriverException` | Capability check missing or wrong code | Return correct `AlpacaError` for unsupported features |
| State machine mismatch (Slewing, IsPulseGuiding, CameraState) | Flag never set/cleared; race condition | Audit the state transitions and mutex coverage |

For each failing operation, state the diagnosis as: **`<member>` failed with `<symptom>`. AB TRACE shows `<quoted evidence>`. Root cause: `<one-line>`. Fix: `<specific change to specific file>`.**

### 5e. Locate the driver source and propose the fix

```bash
ls AlpacaCore/src/vendors/<vendor>/
ls AlpacaCore/include/alpacacore/vendor/<vendor>/
```

For each diagnosed issue, identify the exact file + function + lines to change, and draft the patch. Show the proposed diff to the user (with surrounding context) and ask for approval before applying.

Honor the project rules from `/driver-build`:
- Don't touch the Alpaca interface header (`AlpacaCore/include/alpacacore/<device>_driver.h`) unless the spec genuinely demands it.
- Driver `.cpp` calls the wrapper; the wrapper does protocol/SDK I/O. Don't add raw SDK calls to the driver.
- AGPL license headers stay intact.
- Don't add error handling or fallbacks for scenarios that can't happen — fix the actual cause.

### 5f. Apply the fix

After user approval, apply each edit. If multiple files are touched, group them logically. Run the unit tests for the vendor:

```bash
cd AlpacaCore && cmake -B build-vendors -DALPACACORE_ENABLE_<VENDOR>=ON && cmake --build build-vendors --target alpacacore_tests && ./build-vendors/tests/alpacacore_tests "[<vendor>]"
```

Build into `build-vendors`, not `build`. From #588 until #1251 a default pre-flight left
`AlpacaCore/build` holding the ASan+UBSan, **vendors-OFF** binary from its last pass (since #1251
a full pre-flight, `PREFLIGHT_FULL=1`, builds in `AlpacaHTTP/build` and deletes `AlpacaCore/build`,
and the default quick run builds nothing; but a `build` from an older run or
a manual configure can still be there), so reusing it here rebuilds a
tree with no driver compiled in: the `"[<vendor>]"` filter matches nothing and Catch2 exits rc 2,
a failure that says nothing about the fix. A **fresh** `build-vendors` would have the driver
anyway -- `ALPACACORE_ENABLE_ALL_VENDORS` defaults ON (`AlpacaCore/CMakeLists.txt:22`) -- so the
`-D` is insurance for the case that actually bites: a `build-vendors` left from an earlier
vendors-OFF configure, where the umbrella option is cached OFF and the per-vendor option it does
not force off (`AlpacaCore/CMakeLists.txt:22-45`) is what puts your driver back. The separate
directory is what keeps the cached
`-fsanitize` flags out: CMake seeds `CMAKE_CXX_FLAGS` from `CXXFLAGS` on the first configure of a
directory and caches it, so a reconfigure of `build` would stay sanitized whatever you pass.

If unit tests pass, tell the user:

> "Fix applied to `<files>`. Unit tests pass. To verify against hardware: rebuild AlpacaBridge (`./build_and_run.sh`), wait for the device to reconnect, then re-run `/conformu <vendor> <model>`. The log level is still TRACE — Step 8 will restore it after the next successful run, or run `/conformu` again to keep iterating."

Do NOT rebuild AlpacaBridge from this skill (matches the "assume running" decision in Step 2). Do NOT auto-restart the process. The user owns AB's lifecycle.

### 5g. If diagnosis is unclear

If TRACE evidence is thin or contradictory, do NOT guess a fix. Tell the user honestly:

> "ConformU shows `<failure>` but the AB TRACE log doesn't clearly explain it. I can see `<observations>`. Options: (1) add more logging in `<driver function>` and re-run, (2) reproduce manually with curl against the same endpoint, (3) check existing INDI/INDIGO drivers for how they handle this method. Which would you like?"

Do NOT save the failing ConformU log. Do NOT update SUPPORTED-DRIVERS.md. Stop after the diagnosis is delivered.

## Step 6 — On pass — sanity-check AB logs, then save

### 6a. Scan AB TRACE log for hidden warnings or errors

Even when ConformU passes, the AB log can reveal latent issues — silently swallowed exceptions, retried SDK calls, surprise reconnects. Fetch the log and grep:

```bash
curl -sS --max-time 10 "http://<host>:<port>/management/v1/logs?ClientID=1&ClientTransactionID=1" \
  | jq -r '.Value' > "$TMPDIR/ab.log"
grep -nE "WARN|ERROR|CRITICAL|exception|retry|timeout|reconnect" "$TMPDIR/ab.log" | head -30
```

If matches appear, show them to the user. A passing ConformU with a stack trace in the AB log is still a yellow flag — ask the user whether to proceed with saving or to investigate first. Default to proceeding only after the user confirms the matches are benign (e.g. expected NotConnected errors during a controlled disconnect test).

### 6b0. Redact site and site-derived values from the report (MANDATORY before saving)

`AlpacaCore/conformu/` is committed and published upstream. A telescope ConformU run
records the observing site read straight off the mount, and values that follow from it.
Rounding does not hide a site (a whole degree still names a region), so redact: replace
each value with the marker `<redacted: site>`, and each local-time value with
`<redacted: local time>`. Keep every PASS/FAIL/ISSUE word and the summary counts.

Redact all of these, using the committed `AlpacaCore/conformu/Sky-Watcher/EQM-35 Pro/Linux-arm64-direct.txt`
as the model:

- `SiteLatitude`, `SiteLongitude` and `SiteElevation`: the Read line, the "Current value"
  line and the "restored original" line. ConformU also writes DERIVED "Test value"
  coordinates (the real value shifted by 10 degrees); those leak the original too.
- Values that follow from the local sidereal time or the site: `SiderealTime` (both the
  scope and the ASCOM value), `RightAscension`, `Altitude`, `Azimuth`, the `DeviceState`
  copies of those, and the absolute RA and Dec that the slew and sync tests print
  (`Actual RA`, `Target RA`, `TargetRightAscension`, and the sync Dec values). The
  ConformU slew targets are placed relative to the local sidereal time.
- `UTCDate`, `TimeStamp`, the `TimeCheck` time zone and UTC lines, which with the log's
  local clock give the UTC offset and so the region.

Differences (the PulseGuide change lines, rate deviations) are not absolute positions and
stay. A decimal separator may be `.` or `,` (ConformU formats with the SBC's locale), so
match both. Then read the saved file for anything left: grep it for the real site's
degrees in every form (whole degree, one decimal, degrees-minutes-seconds), the time zone
name and the offset. The grep must print nothing. Never paste the real values into a
ticket, commit message or comment; write "the board's site".

### 6b. Save logs

Compute the destination directory:

```
AlpacaCore/conformu/<Vendor>/<Model>/
```

- `<Vendor>` uses the canonical case from Step 1.
- `<Model>` uses the canonical case from Step 1.
- Some vendors group by SDK family (e.g. `ZWO/ASI/`, `ZWO/EAF/`). Check existing subdirs under the vendor before creating a new top-level model dir; ask the user if a grouping subdir applies.

Filenames:
- Single transport: `Linux-arm64.txt`
- Multiple transports: `Linux-arm64-<transport>.txt` (lowercase: `usb`, `wifi`, `serial`, `tcp`, `gpio`)
- Sky-Watcher (both drivers share `AlpacaCore/conformu/Sky-Watcher/<Model>/`): `Linux-arm64-<synscan|direct>[-<transport>].txt`, the driver first: `synscan` for the SynScan hand-controller driver, `direct` for the EQMOD direct driver.

```bash
mkdir -p "AlpacaCore/conformu/<Vendor>/<Model>"
cp "$TMPDIR/conformu.txt" "AlpacaCore/conformu/<Vendor>/<Model>/Linux-arm64[-<transport>].txt"   # Sky-Watcher: Linux-arm64-<synscan|direct>[-<transport>].txt
```

The text log alone is sufficient: it carries the `Congratulations, no errors, warnings or issues found` assertion (covers Errors / Issues / Warnings) and any `OUTSIDE … RESPONSE TIME TARGET` lines (covers timing). Do **not** generate or save a JSON report — the `-r` flag was dropped from the ConformU invocation in Step 3 precisely so the text log is the single source of truth and there is no parallel JSON to drift out of sync.

If a file with the same name already exists, show the user the new pass message and any timing lines vs the old, and ask whether to overwrite. Overwriting a passing result with another passing result is usually fine (e.g. re-validating against a newer ConformU); overwriting a passing result for a different transport is a mistake.

## Step 7 — Update SUPPORTED-DRIVERS.md (and the lines that described a replaced report)

Read `SUPPORTED-DRIVERS.md` and locate the section for this device type (`## Camera Drivers`, `## Telescope Drivers`, etc.).

### 7a. Table row

Find the vendor's `### <Vendor>` subsection in that device-type section. Sky-Watcher has one heading per driver: `### Sky-Watcher (SynScan hand controller)` for synscan reports, `### Sky-Watcher (EQMOD direct)` for direct reports; both link `AlpacaCore/conformu/Sky-Watcher/<Model>/`. If absent, create a new vendor subsection following the existing format:

```
### <Vendor>

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| <Model> | <Transport> | ✓ | [ConformU Validation](AlpacaCore/conformu/<Vendor>/<Model>/) |
```

URL-encode spaces in the path link as `%20` (e.g. `Player%20One`, `Ceres%20462M`).

If a row for this exact model already exists:
- If it was previously `pending arm64 re-validation` or had no ✓, update the row to add the ✓ and the link.
- If it already had ✓ and a link, no change needed (the log file was just refreshed).
- If the connection cell needs to gain a second transport (e.g. `USB` → `USB, Wi-Fi`), update it.

### 7b. Driver Notes

After the table, find the `### <Vendor> Driver Notes` (or `### <Vendor> <DeviceType> Driver Notes`) section. If absent, add one in the existing format:

```
### <Vendor> <DeviceType> Driver Notes

- **SDK**: <SDK name + version> (or **Protocol**: <spec version> for non-SDK devices)
- **Connection**: <Transport> (<details, e.g. baud rate, default IP>)
- **Validated models**: the table above is the list; every validated row links to its own ConformU report, which carries the ConformU version and pass counts for that model.
```

#478 (issue #466) removed one specific per-model `Tested model`/`ConformU` line — the ZWO camera's,
which only re-enumerated two of the table's nine already-validated model names and added no
information beyond the table plus its linked report. That narrow case is what to avoid repeating:
do not add a new per-model line whose only content is model names, a version number, and pass
counts already covered by the table row and its linked report.

A per-model `Tested model`/`ConformU` line that carries provenance the table and linked report
don't — firmware/board revision, cable/adapter/chipset details, baud rate, clock discipline, which
host ConformU ran on, mount/model codes, or other rig specifics — is not the thing #478 removed.
Those lines are legitimate, may be extended when a new run adds to that provenance, and a brand
new one may be added when a validation surfaces this kind of detail (see the Sky-Watcher
`Tested model (EQ class)` and `ConformU` lines in the Sky-Watcher (EQMOD direct) Driver
Notes for the shape).
Read what an existing line actually says before touching it — its presence alone doesn't mark it
for removal.

Do not perform a blanket conversion of existing per-model lines to the `Validated models` pointer.
Converting a line that carries provenance loses that information permanently, which is a human
decision, not something to do automatically while updating a table row. If a vendor's notes
predate #478 and their only per-model content is redundant with the table (the #466 shape), replace
it with the `Validated models` pointer; otherwise leave the existing lines alone. The template
above (single `Validated models` line, no per-model lines) is for a Driver Notes section being
created for the first time, where there is no existing provenance to preserve — ask the user for
SDK/protocol version details in that case if you don't already have them from the session.

### 7b2. A replaced report: rewrite every line that described the old one

When 6b overwrote an existing report, every line that names that file as a particular run now
describes a file that is gone. Find them all before writing anything. Search for the model name
and for the report's path segment, since prose can use the series name or the URL-encoded path
(`Ceres%20462M`) instead of the directory name:

```bash
git grep -n -F -e "<Model>" -e "conformu/<Vendor>/<Model>" -e "<Model with spaces as %20>" -- \
  SUPPORTED-DRIVERS.md .github/instructions/ docs/adoption/ docs/decisions/ \
  AlpacaCore/src/vendors/<vendor>/ AlpacaCore/include/alpacacore/vendor/<vendor>/ AlpacaCore/tests/
```

and read each hit that mentions ConformU, a version, a run date or a figure taken from a report.
Then, in the same change (except `docs/decisions/`, below):

- **Only the new run is "the committed report".** Rewrite an older claim ("The committed report is
  from ConformU 4.6.0-rc.1 ... 2026-12-05", "the linked report is this run") as history, keeping
  its provenance: "A 6.0 run with ConformU 4.6.0-rc.1 (... 2026-12-05) was also 0 errors, 0 issues,
  0 timing issues." Appending the new run after the old sentence leaves the line naming two
  different files as the committed one.
- **Re-read every figure quoted from the old report out of the new one**: the slowest move or slew,
  a timing, a count, a firmware or driver version. A comment in driver code can quote one too (a
  timeout justified by "the slowest move of the report took 5.2 s").
- **Do not edit a hit in `docs/decisions/`.** A change to a decision record needs an
  `ADR authorized <sha>` comment and a code-owner approval (`docs/decisions/README.md`, "Changing a
  record"), which would hold a routine validation PR. List each stale decision-record line in the
  Step 9 hand-off for the user to change in a separate PR. Adoption rows in `docs/adoption/` need no
  authorization: rewrite those here.

All five 7.0 validation PRs on 2026-12-13 (#3646, #3647, #3648, #3650 and #3651) each lost one or
more review rounds to exactly this: an older line still claimed the replaced report, or a code
comment still quoted the old report's slowest move.

### 7c. Updated date

Leave the `## Updated YYYY-MM-DD` line near the top of the file alone: `/bump-release` sets it at
each release (its Step 2.5). A date line every validation PR moved made open PRs conflict on it.

### 7d. Confirm before writing

Show the user the exact diff that will be applied (added row, added Driver Notes lines, and every line 7b2 rewrote) and confirm before saving.

## Step 8 — Restore the original AB log level (MANDATORY — every exit path)

Whether the run passed, failed, or was aborted mid-flow, restore the log level captured in Step 2d. The persisted setting would otherwise leave AB at TRACE indefinitely, bloating disk and slowing all subsequent operations.

```bash
curl -sS --max-time 5 -X PUT "http://<host>:<port>/management/v1/loglevel" \
  -H "Content-Type: application/json" \
  -d "{\"Level\":\"<original-level>\",\"ClientID\":1,\"ClientTransactionID\":1}"
```

If AB is unreachable at this point (crashed during the test), tell the user explicitly:

> "Could not restore AB log level — AlpacaBridge is not reachable. When you restart AB, run: `curl -X PUT http://<host>:<port>/management/v1/loglevel -H 'Content-Type: application/json' -d '{\"Level\":\"<original-level>\"}'`"

This restore step runs at the end of every Step 5 failure path AND at the end of every Step 6/7 success path. Do not skip it.

## Step 9 — Hand off to /commit (pass path only)

After files are saved and `SUPPORTED-DRIVERS.md` is updated, tell the user:

> "ConformU validated — 0 errors, 0 issues, 0 timing issues. Saved to `AlpacaCore/conformu/<Vendor>/<Model>/`. SUPPORTED-DRIVERS.md updated. AB log level restored to `<original-level>`. Run `/commit` to stage and commit these changes — the hard-block in `/commit` Step 3 will re-verify the report counts as a final safety net before the commit lands."

When Step 7b2 rewrote lines outside `SUPPORTED-DRIVERS.md`, add to that message the files it changed
(instruction files, adoption rows, driver or test comments), so `/commit` groups them with the
report, and any stale `docs/decisions/` lines it left for a separate PR.

Do NOT run `git add` or `git commit` from this skill. Leave staging and commit message authoring to `/commit`, which has the proper component grouping, changelog fragment handling, and the redundant ConformU validation gate.

## Workflow notes

- This skill assumes Linux arm64 only. AlpacaBridge does not support amd64; do not save reports under any other platform name.
- If the run is interrupted (Ctrl-C, network drop, AlpacaBridge crash), discard the partial logs in `$TMPDIR` and start over after fixing the cause.
- Never edit a saved ConformU log by hand to "fix" timing or counts — that is the worst possible thing to do to the validation record. If a log is wrong, delete it and re-run.
