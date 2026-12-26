# Setting up Ara on the board

A board that has AlpacaBridge can get the rest of the OpenAstro suite from it.
The Ara app finds the board, asks AlpacaBridge what is missing and tells it to
install that. The suite is three packages, always these:

| Package | Shown as | Port it answers on |
|---|---|---|
| `alpacabridge` | AlpacaBridge | 6800 (or the configured one) |
| `openastroara-server` | Ara Server (includes Ara Solver) | 5555 |
| `openastro-guider` | Ara Guider | 4400 |

It installs **missing** parts only. It does not update a part that is already
there; AlpacaBridge's own update is [Software update](software-update.md) in
the web UI. Nothing runs on its own: a client starts every check and every install.
The web UI does not offer it.

## Privilege model

The same shape as the [software update](software-update.md#privilege-model)
(decision [0025](decisions/0025-daemon-privilege.md)):

- **The daemon needs no privilege for the status and the check.** It reads
  `/var/lib/dpkg/status` for the installed versions, and fetches the
  repository's `Packages` index over HTTPS with libcurl, in-process.
- **The install runs in a root-owned oneshot unit**,
  `alpacabridge-suite.service`, whose `ExecStart` is fixed to
  `/usr/libexec/alpacabridge/suite-install`. The daemon asks systemd over
  D-Bus to start it and passes nothing. The three package names are fixed in
  the helper; a request cannot name a package, a version or an address.
- **The polkit rule** (`50-alpacabridge-update.rules`) names the unit by exact
  string and allows the `start` verb only.

`debian/rules` keeps the unit out of `dh_installsystemd`, so no package upgrade
starts, stops or enables it.

## What the helper does

Six steps, in this order. Everything that can fail without harm comes first.

1. **check**: stops when another update runs. Finishes packages that a power
   cut left half configured. Stops when `/usr` or `/var` has less than 200 MB
   free, because the package lists need room too. Refreshes the OpenAstro
   package list, and only that one, with `--error-on=any`. Stops when a missing
   part is not on the server, or when the server has an Ara Server older than
   0.9.0. Then simulates the installation and stops when apt would remove a
   package, touch a kernel or boot firmware package, or upgrade an installed
   part. A system library that a part needs in a newer version is upgraded.
   Last, it compares the free space with what the plan needs plus 200 MB.
2. **download**: fetches every package. This is the only long step that has a
   time limit (one hour).
3. **prepare**: asks AlpacaBridge once more whether the rig works now. The
   download may have taken long enough for a session to begin. No answer after
   three tries counts as a working rig (`busy`), unless the AlpacaBridge
   service does not run.
4. **install**: installs from the downloaded files, without the network and
   without a time limit. A shutdown waits up to five minutes for it, because a
   killed `dpkg` leaves half-installed packages.
5. **start**: starts the three services.
6. **verify**: waits up to 90 seconds for each part to answer on its port.

The Debian package lists are refreshed only when the parts cannot be installed
with the lists the board has (a new image has none, and old lists name files
that are gone). When a list cannot be read and the parts cannot be installed,
the network is the reason that is given (`server_unreachable`, `no_internet` or
`clock_wrong`), not `apt_refused`.

A second run repairs a first one that was cut off. When nothing is missing it
starts the services and checks that they answer.

AlpacaBridge does not restart during an install.

The transcript is `/var/log/alpacabridge-update/suite.log`, truncated at the
start of each run, in the same root-owned directory as the update transcript
and for the same reason. The daemon reads three kinds of line from it:

```
=== STEP: <step> <time>
=== RESULT: success <time> <text>
=== RESULT: failure <time> code=<code> <text>
```

A transcript that has no `RESULT` line while the unit does not run means that
the run was cut off (`interrupted`). When systemd says that the unit failed, two
more reasons are possible: `not_enough_space` when the log's disk has less than
200 MB free, since a full disk takes no result line either, and `internal` when
the transcript is empty.

## API

The endpoints live under `/management/v1/suite/` (the unversioned
`/management/suite/` alias works too), use the standard Alpaca envelope and
follow the rules of [`/management/v1/update/`](software-update.md#api): `PUT`
or `POST` for writes, the cross-origin guard on writes, HTTP 405 for a verb a
sub-path does not take. No endpoint reads a body.

- `GET /management/v1/suite/status`: what is installed, what the last check
  found and how the installer stands. No network fetch and no side effect.
- `POST /management/v1/suite/check`: fetches the package index once, then
  answers the same payload. A second check during the first returns at once
  with `CheckInProgress: true`. A check that fails still answers
  `ErrorNumber` 0; `CheckError` and `BlockedCode` say what went wrong.
- `POST /management/v1/suite/install`: starts the unit and answers the same
  payload with `Installer.State` `running`. It answers `ErrorNumber` 1035
  (`InvalidOperation`) with the text of `BlockedText` when `BlockedCode` is
  set, 1024 (`NotImplemented`) when the unit is not installed (a source build),
  and 1280 when systemd refuses the start.

```json
{
  "ContractVersion": 1,
  "Packages": [
    {"Name": "alpacabridge", "Title": "AlpacaBridge", "InstalledVersion": "7.1.0", "LatestVersion": "7.1.0"},
    {"Name": "openastroara-server", "Title": "Ara Server", "InstalledVersion": null, "LatestVersion": "0.9.0"},
    {"Name": "openastro-guider", "Title": "Ara Guider", "InstalledVersion": null, "LatestVersion": "3.1.0"}
  ],
  "Missing": ["openastroara-server", "openastro-guider"],
  "CheckedAt": 1790535600,
  "CheckInProgress": false,
  "CheckError": null,
  "CanInstall": true,
  "BlockedCode": null,
  "BlockedText": null,
  "Installer": {
    "State": "idle",
    "Step": null,
    "StepIndex": 0,
    "StepCount": 6,
    "FailureCode": null,
    "Detail": "",
    "Log": ""
  }
}
```

`Packages` always has these three, in this order. `InstalledVersion` is null
when the part is not installed. `LatestVersion` is null before the first check
and when the server does not have the part. The check follows the host's
[update channel](software-update.md#update-channel) and `update_packages_url`.
When that setting is empty the check reads nothing and reports no error; the
install still works, because the helper reads the server through apt.

`Installer.State` is `idle`, `running`, `succeeded`, `failed` or `unavailable`.
`Installer.Step` is one of the six step names above, `StepIndex` its number
from 1, and null and 0 when idle. `Installer.Log` is the end of the transcript.

`AlpacaHTTP/tests/fixtures/suite_status.json` holds three complete samples.
The Ara app's tests use a copy of it.

### Codes

`BlockedCode` says why an install is refused now, `Installer.FailureCode` why
the last one failed. A client words its own text from the code; `BlockedText`
and `Installer.Detail` are short English for a client that has none.

| Code | Meaning |
|---|---|
| `busy` | A camera exposes or reads out, or the mount slews or pulse guides, or one of them, or AlpacaBridge itself, cannot say what it does |
| `tracking` | The mount is tracking |
| `other_update_running` | This installer, the software update, the channel switch, an Ara Server update or another apt runs |
| `nothing_missing` | All three are installed (only as `BlockedCode`; after a failed run an install may start again) |
| `not_on_server` | The download server does not have a missing part, or (only as `FailureCode`) has only an Ara Server older than 0.9.0 |
| `no_internet` | The board cannot reach the internet |
| `server_unreachable` | The download server does not answer as it should |
| `clock_wrong` | The board's clock is wrong, so the server's certificate or list is refused |
| `not_enough_space` | Too little free disk space |
| `apt_refused` | apt cannot install the parts, or it would remove a package, touch a kernel or upgrade an installed part |
| `start_failed` | The parts are installed, but one does not start or does not answer |
| `interrupted` | The run was cut off (a shutdown, a power cut) |
| `internal` | Anything else, for example no apt source for `apt.openastro.net` on this board |

The software update and the channel switch are refused with `ErrorNumber` 1035
while the suite install runs, and the suite install while one of them runs.

A board whose AlpacaBridge is older than these endpoints answers a non-zero
`ErrorNumber`; update AlpacaBridge first, through `/management/v1/update/`.

## Testing

- `AlpacaHTTP/tests/test_suite_install.cpp` covers the daemon's half over a
  scripted backend, and checks that the helper, the unit and the daemon name
  the same packages, steps, codes and paths.
- `scripts/tests/suite_install/run.sh [CASE...]` runs the real helper, as the
  real unit, in a systemd container without a network. A small local server
  plays `apt.openastro.net` with fake packages. Among its cases: a new board,
  one part missing, nothing missing, a part that is not on the server, no
  internet, no Debian server, a wrong clock, a full disk, a removal, a kernel,
  a rig that works or cannot be asked, a service that does not start, a second
  start, a stop during the download, and a kill in the middle of the unpacking.
  It needs Docker and takes some minutes; CI does not run it. Run it after every
  change to the helper or the unit.
