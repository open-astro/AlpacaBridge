# Setting up and updating Ara on the board

A board that has AlpacaBridge can get the rest of the OpenAstro suite from it,
and all three parts are updated together. The Ara app finds the board, asks
AlpacaBridge what is missing or old and tells it to install that. The suite is
three packages, always these:

| Package | Shown as | Port it answers on |
|---|---|---|
| `alpacabridge` | AlpacaBridge | 6800 (or the configured one) |
| `openastroara-server` | Ara Server (includes Ara Solver) | 5555 (or the one in `/etc/openastroara/server.env`) |
| `openastro-guider` | Ara Guider | 4400 |

One run installs the **missing** parts and brings the installed ones to the
newest version on the download server, AlpacaBridge too. A part that is newer
than the released one stays as it is. When an update does not work, the old
versions and their settings come back by themselves, as far as the old packages
can still be had ([the way back](#the-way-back)). AlpacaBridge's own update is
also [Software update](software-update.md) in the web UI. A client starts every
check and every install. Only the way back after a power cut runs on its own.
The web UI does not offer the installation of the parts.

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
- **The repair unit**, `alpacabridge-suite-repair.service`, runs the same unit
  when an update was cut off. The daemon cannot start it.

`debian/rules` keeps both units out of `dh_installsystemd`, so no package
upgrade starts, stops or enables them. The package ships the link that starts
the repair unit with the board.

## What the helper does

Six steps, in this order. Everything that can fail without harm comes first.

1. **check**: stops when another update runs, and when `/usr`, `/var` or `/opt`
   has less than 200 MB free, because the package lists need room too. Finishes
   packages that a power cut left half configured (see below). Asks which of
   the three parts answer now. Refreshes the OpenAstro package list, and only
   that one, with `--error-on=any`, and compares the versions. Stops when a
   missing part is not on the server; an Ara Server older than 0.9.0 counts as
   not there. Then simulates the installation, one part after the other, and
   stops when apt would remove a package, touch a kernel or boot firmware
   package, or change one of the three parts before its turn. A system library
   that a part needs in a newer version is upgraded. Last, it compares the free
   space with what the plan needs plus 200 MB. For an update that includes the
   old packages, and the settings twice.
2. **download**: fetches every new package, and for the way back the installed
   version of each part that will change. This is the only long step with a time
   limit: one hour for each download.
3. **prepare**: asks once more whether the rig works now, and whether another
   update runs. The download may have taken long enough for a session to begin.
   It asks AlpacaBridge for its own cameras and mounts, and Ara Server. When an
   installed part gets a new version, it then stops Ara Server and Ara Guider
   and saves the [settings](#the-settings) of all three.
4. **install**: installs from the downloaded files, without the network and
   without a time limit. A shutdown waits up to five minutes for it, because a
   killed `dpkg` leaves half-installed packages. In an update the parts come one
   after the other: AlpacaBridge, Ara Guider, Ara Server. AlpacaBridge and Ara
   Guider must answer before the next one is touched. Ara Server comes last,
   because other devices connect to it by themselves and use it at once.
5. **start**: starts the three services. One that already ran while nobody
   listened on its port is restarted.
6. **verify**: waits up to 90 seconds for each part to answer on its port.

apt is given all three names every time, the parts that stay with the version
they have. Nothing relies on a recommended package: some board images turn
those off.

**Is the rig free?** While the AlpacaBridge service runs, no answer from it after
three tries counts as a working rig (`busy`). An answer of Ara Server that is not
clear counts as `busy` too, also from one that is too old to know the question.
It counts as not running only when nobody listens on its port for 30 seconds. The
helper never stops the mount, an exposure or a plan.

**Packages that were left half configured.** Until dpkg has finished them, apt
does nothing at all, not even a download, whatever package it is. So this is the
one thing that changes the board before step 4. It runs after the free space and
the rig were checked, and only when there is such a package, or when dpkg was cut
off before it wrote its own list. It is `dpkg --configure -a`: it finishes every
package that dpkg was working on, which can be another one than the three, also
a kernel, and it can restart services. When dpkg cannot finish a package that is
not one of the three, nothing is installed: the run ends in step 1 with
`apt_refused` and names that package, before any service is stopped.

**A part that is there by half.** A power cut or a failed script can leave Ara
Server or Ara Guider half installed. dpkg then does not call it installed, so it
counts as missing. apt would finish it first, whatever it is asked for, and so
before its turn. So apt plans and downloads as if it were not there, and the helper
stops it, when it runs, and removes what is left of it at the start of step 4.
AlpacaBridge is never removed: it comes first anyway. Such a part can work all
the same. When it answered in step 1, an update that fails puts it back like the
others.

**Another package tool is at work.** The helper waits up to five minutes for
dpkg's lock, in step 1, in step 4 and on the way back. In step 1 it asks the rig
again before each try. A run that never gets the lock ends with
`other_update_running`. For the way back, see below.

The Debian package lists are refreshed only when the parts cannot be installed
with the lists the board has (a new image has none, and old lists name files
that are gone). When a list cannot be read and the parts cannot be installed,
the network is the reason that is given (`server_unreachable`, `no_internet` or
`clock_wrong`), not `apt_refused`.

A second run repairs a first one that was cut off. When nothing is missing and
nothing is newer, it starts the services and checks that they answer. It does
that also without a network, when a part did not answer in step 1.

A part that has no new version and did not answer before the run is no reason
to stop: the others get their new version, and the run ends with `start_failed`.

AlpacaBridge restarts only when it gets a new version.

### The settings

Saved in `/var/lib/alpacabridge-suite/settings`, one archive for each
directory, with owners, modes, ACLs and times. Only root can read them.

| Directory | Not saved, and left alone on the way back |
|---|---|
| `/var/lib/alpacabridge` | `web` |
| `/var/lib/openastroara` | `sky-data`, `logs`, `backups`, `bug-reports`, `frames`, `updates` |
| `/etc/openastroara` | |
| `/var/lib/openastro-guider` | `PHD2` (its logs) |

An archive gets its name when it is whole and on the disk, so one that a power
cut left half written is never used. The archives of the last update stay until
the next one replaces them, so they do not pile up. The packages are
deleted at the end of every run.

When `OPENASTROARA_PROFILE_DIR` names another directory, an update stops before
the download: its settings would not be saved. The helper finds it in
`/etc/openastroara/server.env` and in the `Environment=` lines of
`openastroara-server.service`, also of a drop-in.

What is on another disk that is mounted somewhere in these directories is not
saved, and it stays as it is on the way back.

### The way back

When a step or a health check fails after the first installed part changed, the
helper puts back every part that this run updated, AlpacaBridge too, and the
settings of all of them. Ara Server and Ara Guider only ever go back as a pair.
A part that was missing before the run stays.

AlpacaBridge is the way in for the app. When it had no new version, it runs on,
and its settings stay. The same is true when it answers and there is no old
package of it. In every other case it is started again at the end, also when
dpkg does not call it installed. Ara Guider and Ara Server are started that way
too, when they were there before the run.

The settings are unpacked first, in a directory of root. Then everything in the
service's directory goes, also what the new version added, and the old files
take its place. So a database never meets the write-ahead log (`-wal`, `-shm`)
of another version. When that fails, the archives are kept in
`/var/lib/alpacabridge-suite/settings-not-restored-<start of the run>`, and no
later run touches them.

The old packages come from the download server, or from apt's own cache. When
there is no old package of a part, the update goes on without it. The other
parts go back all the same, and the way back then counts as failed.

AlpacaBridge is stopped only after dpkg is done, right before its settings go
back, so a client can follow the run while the helper waits for another package
tool.

**When another package tool holds dpkg's lock for more than five minutes**,
nothing can go back. The services are started as they are, old and new, and what
happens next depends on whether they answer:

- All of them answer: it stays so, and the run is over. It ends as failed, with
  `PutBack` `failed`, and names the parts that kept the new version. Nothing goes
  back later, so nobody loses what is done with the rig from then on. The next
  update brings the rest.
- One does not answer: the run ends the same way, but the file `put-back`, the
  old packages and the settings of the changed parts stay. The next start of the
  helper goes on, when a client starts it again or when the board starts. It
  first looks whether everything answers now, since somebody may have repaired
  the parts by hand. Then nothing goes back, and the run ends as `succeeded`.

The settings of a part that had not changed yet never go back that late. Those of
a part that did change do: what somebody changes in them between the two runs is
lost, because the old version may not be able to read what the new one wrote.

### A power cut

The helper writes the file `/var/lib/alpacabridge-suite/put-back` right before
the first installed part changes, and deletes it at the end. While it is there,
every start of the helper goes back and does nothing else (but see above for one
that another package tool kept out).
`alpacabridge-suite-repair.service` starts the helper when the board starts and
the file is there. Ara Guider and Ara Server wait for it, so nobody uses the rig
before the old versions are back. It needs no network. The same unit runs when
the helper itself was killed or stopped, up to three times.

Before the first change nothing has to go back, and no file is written: a board
that loses its power then starts with the old versions as they were.

### The transcript

The transcript is `/var/log/alpacabridge-update/suite.log`, truncated at the
start of each run, in the same root-owned directory as the update transcript
and for the same reason. A repair after a power cut continues the one of its
run; one that goes on after another package tool kept it out begins a new one,
because the first has its result. The daemon reads these kinds of line from it:

```
=== AlpacaBridge suite install started <time>
=== STEP: <step> <time>
=== PUT BACK: <running|done|failed> <time>
=== RESULT: success <time> <text>
=== RESULT: failure <time> code=<code> <text>
```

`RESULT` is the last one. Each is on the disk before the work it names begins.
During an update the daemon and the helper can be of two versions, so a later
version still writes and reads these lines, and the helper still finds
`BlockedCode` in the status.

A transcript that has no `RESULT` line while the unit does not run means that
the run was cut off (`interrupted`). When systemd says that the unit failed, two
more reasons are possible: `not_enough_space` when the log's disk has less than
200 MB free, since a full disk takes no result line either, and `internal` when
the transcript is empty. While the file `put-back` is there, the daemon says
that the way back runs. When the unit does not run for a minute, it says that the
update failed and that the old versions are not back, and a client can start it
again.

## API

The endpoints live under `/management/v1/suite/` (the unversioned
`/management/suite/` alias works too), use the standard Alpaca envelope and
follow the rules of [`/management/v1/update/`](software-update.md#api): `PUT`
or `POST` for writes, the cross-origin guard on writes, HTTP 405 for a verb a
sub-path does not take. No endpoint reads a body.

- `GET /management/v1/suite/status`: what is installed, what the last check
  found and how the installer stands. Nothing is fetched from the internet and
  nothing changes. When there is something to install and no run is going, it
  asks Ara Server on `127.0.0.1:5555` whether it is busy, for two seconds at
  most.
- `POST /management/v1/suite/check`: fetches the package index once, then
  answers the same payload. A second check during the first returns at once
  with `CheckInProgress: true`. A check that fails still answers
  `ErrorNumber` 0; `CheckErrorCode` and `CheckError` say what went wrong.
- `POST /management/v1/suite/install`: starts the unit and answers the same
  payload with `Installer.State` `running`. It answers `ErrorNumber` 1035
  (`InvalidOperation`) with the text of `BlockedText` when `BlockedCode` is
  set, 1024 (`NotImplemented`) when the unit is not installed (a source build),
  and 1280 when systemd refuses the start.

```json
{
  "ContractVersion": 2,
  "Packages": [
    {"Name": "alpacabridge", "Title": "AlpacaBridge", "InstalledVersion": "7.1.0", "LatestVersion": "7.2.0", "UpdateAvailable": true},
    {"Name": "openastroara-server", "Title": "Ara Server", "InstalledVersion": "0.9.0", "LatestVersion": "0.9.1", "UpdateAvailable": true},
    {"Name": "openastro-guider", "Title": "Ara Guider", "InstalledVersion": "3.1.0", "LatestVersion": "3.1.0", "UpdateAvailable": false}
  ],
  "Missing": [],
  "UpdateAvailable": true,
  "CheckedAt": 1798215600,
  "CheckInProgress": false,
  "CheckError": null,
  "CheckErrorCode": null,
  "CanInstall": true,
  "BlockedCode": null,
  "BlockedText": null,
  "Installer": {
    "State": "idle",
    "Step": null,
    "StepIndex": 0,
    "StepCount": 6,
    "StartedAt": null,
    "PutBack": null,
    "FailureCode": null,
    "Detail": "",
    "Log": ""
  }
}
```

`Packages` always has these three, in this order. `InstalledVersion` is null
when the part is not installed. `LatestVersion` is null before the first check,
after a check that failed, and when the server does not have the part.
`UpdateAvailable` says that the part is installed and the server's version is
higher, by dpkg's order; it is false when one of the two is not known. The
daemon keeps the check in memory, so a restart forgets it. The check follows the
host's [update channel](software-update.md#update-channel) and
`update_packages_url`. After a switch of the channel, `CheckedAt`, `CheckError`
and `CheckErrorCode` are null until the next check. When `update_packages_url` is
empty the check reads nothing and reports no error; the install still works,
because the helper reads the server through apt.

`Installer.State` is `idle`, `running`, `succeeded`, `failed` or `unavailable`.
`Installer.Step` is one of the six step names above, `StepIndex` its number
from 1, and null and 0 when idle. `Installer.StartedAt` is when the run began,
in Unix seconds; it tells one run from the next. `Installer.Log` is the end of
the transcript. `Installer.PutBack` is null as long as nothing goes back:

| `State` | `PutBack` | Meaning |
|---|---|---|
| `succeeded` | null | All three parts answer |
| `failed` | null | Nothing had to go back |
| `running` | `running` | The old versions are being put back, now or after a power cut |
| `failed` | `done` | The versions and settings from before the run are back, and they answer |
| `failed` | `failed` | Not all of them came back or answer |

While the old versions go back, `Installer.Step` stays at the step that failed,
and `FailureCode` is still null. It comes with the result, and says why the
update failed, not why the way back did. When `PutBack` is `failed`, `Detail`
ends with the parts that are not as they were before the run. With
`start_failed`, `Detail` begins with the name of the part (its `Title`).

Version 2 of the contract added the five fields `UpdateAvailable` (for a part
and for the whole), `CheckErrorCode`, `StartedAt` and `PutBack`, and the update.
A client of version 1 still installs missing parts.

`AlpacaHTTP/tests/fixtures/suite_status.json` holds eight complete samples.
The Ara app's tests use a copy of it.

### Codes

`BlockedCode` says why an install is refused now, `Installer.FailureCode` why
the last one failed. A client words its own text from the code; `BlockedText`
and `Installer.Detail` are short English for a client that has none. For
`apt_refused` and `internal` a client shows them: only they say which package or
which setting it is.

| Code | Meaning |
|---|---|
| `busy` | A camera exposes or reads out, the mount slews or pulse guides, a plan runs or waits in Ara Server, or one of these, or AlpacaBridge itself, cannot say what it does |
| `tracking` | The mount is tracking, and nothing else goes on |
| `other_update_running` | This installer, the software update, the channel switch, an Ara Server update or another apt runs |
| `nothing_missing` | All three are installed and nothing newer is known (only as `BlockedCode`; after a failed run an install may start again) |
| `not_on_server` | The download server does not have a missing part, or has only an Ara Server older than 0.9.0 |
| `no_internet` | The board cannot reach the internet |
| `server_unreachable` | The download server does not answer as it should |
| `clock_wrong` | The board's clock is wrong, so the server's certificate or list is refused |
| `not_enough_space` | Too little free disk space for the packages, the old packages and the settings |
| `apt_refused` | apt cannot install the parts, or it would remove a package or touch a kernel |
| `start_failed` | The parts are installed, but one does not start or does not answer |
| `interrupted` | The run was cut off (a shutdown, a power cut) |
| `internal` | Anything else, for example no apt source for `apt.openastro.net` on this board |

The first that applies is given, in this order: no helper (`internal`), a run is
going, `nothing_missing`, `busy` or `tracking`, another update, and only when a
part is missing the reason why the last check failed and `not_on_server`. After
`nothing_missing` nobody looks at the rig.

The daemon asks Ara Server on port 5555 only, because the file that sets another
port is readable for root and Ara Server alone. When Ara Server uses another
port, the status shows it as free, and the helper, which reads that file, stops
in `prepare`.

The software update and the channel switch are refused with `ErrorNumber` 1035
while the suite install runs, and the suite install while one of them runs.

A board whose AlpacaBridge is older than these endpoints answers a non-zero
`ErrorNumber`; update AlpacaBridge first, through `/management/v1/update/`.

## Testing

- `AlpacaHTTP/tests/test_suite_install.cpp` covers the daemon's half over a
  scripted backend, and checks that the helper, the units and the daemon name
  the same packages, steps, codes and paths.
- `scripts/tests/suite_install/run.sh [CASE...]` runs the real helper, as the
  real units, in a systemd container without a network. A small local server
  plays `apt.openastro.net` with fake packages. The cases of the first install
  are in that file, those of the update, the way back and the power cut at each
  step in `update_cases.sh` beside it. It needs Docker. In CI it is the workflow
  `.github/workflows/suite-install.yml`, which runs when a pull request changes
  the helper, its units or these tests.
- A power cut is played by killing the container. The kernel under it keeps
  running, so these cases do not show what a disk loses that was not written yet.
