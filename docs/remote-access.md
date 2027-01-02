# Remote access with Tailscale

AlpacaBridge can connect the board to the owner's Tailscale network, so the web
UI, the Ara app and every Alpaca client reach it from anywhere without an open
port on the router. Tailscale is a separate program from its own maker. Nothing
of it is in the AlpacaBridge package, and nothing is installed or connected
before somebody turns remote access on.

The switch is **Remote access** on the **This box** page, and the Ara app has
the same. Turning it on installs Tailscale, which needs internet on the board,
then shows a login link and the same link as a QR code. The board joins the
account that is used to log in. The other device needs Tailscale too, with a
login to the same network. There, **type the address** that the page shows: the
Alpaca discovery is a broadcast, and Tailscale does not carry it.

## Who gets access

- **Everybody in that Tailscale network can use the board**, the mount
  included, as if they were on its own network. Alpaca has no login
  ([decision 0007](decisions/0007-lan-surface-threat-model.md)). Limit it with
  the access rules of the Tailscale account.
- **Everybody on the board's own network can turn remote access on and off and
  link the board to an account**, also to their own. AlpacaBridge does not
  check who somebody is. It shows the linked account whenever Tailscale
  answers, and anybody on the network can unlink it. Give the WiFi and the hotspot a good password.
- **The login link is a key.** Whoever uses it first links the board to their
  account. It is in the status while somebody has to log in. AlpacaBridge
  writes it to none of its logs, but **Tailscale writes it to the system
  journal** (`AuthURL is ...`): do not share the journal while a login is open.
  **Cancel** makes an unused link useless.

Tailscale's settings on a board that AlpacaBridge links: no shell on the board
(`--ssh=false`), and the board's name servers and routes stay as they are
(`--accept-dns=false`, `--accept-routes=false`). A board that somebody linked by
hand keeps its own settings, with one exception: a login link is never given
while Tailscale SSH is on, because whoever uses the link decides who gets a
shell. Turning remote access on without a good login turns SSH off first. A
login that somebody began by hand with SSH on is shown without its link, and
can be cancelled.

The login expires after the time that the Tailscale account sets, 180 days by
default. Then somebody has to log in again **on the board's own network**. The
page shows the day. For a board far away,
[turn the expiry off](https://tailscale.com/docs/features/access-control/key-expiry)
in the Tailscale account.

With the Host check on (`http.host_check_enabled`), the board's own
`*.ts.net` name is allowed while Tailscale is connected. When Tailscale does not
answer, the last name stays allowed until it answers again. Only the board's own
name; nobody else can make that name point elsewhere.

## Privilege model

The same shape as the [software update](software-update.md#privilege-model)
(decision [0025](decisions/0025-daemon-privilege.md)):

- **The daemon only reads.** Tailscale answers
  `GET /localapi/v0/status?peers=false` and `prefs` on
  `/run/tailscale/tailscaled.sock` to every local user. It does not take a command from the `alpacabridge` user.
- **Three root-owned oneshot units do the work**:
  `alpacabridge-tailscale@on.service`, `@off.service` and `@unlink.service`,
  one template that runs `/usr/libexec/alpacabridge/tailscale <instance>`. The
  daemon takes the unit from a fixed table, the polkit rule names the three by
  exact string with the `start` verb only, and the helper refuses every other
  argument.
- **The transcript** is in the unit's own directory, which only root can write:
  `/var/log/alpacabridge-tailscale/tailscale.log`.

## What the helper does

**on** installs Tailscale when it is missing, then connects:

1. Stops when the board cannot run it (`/dev/net/tun`), or has less than 200 MB
   free.
2. Adds `https://pkgs.tailscale.com/stable/debian` for Debian 12 or 13, signed
   by Tailscale's key, which the AlpacaBridge package carries
   (`debian/tailscale-archive-keyring.asc`, fingerprint
   `2596 A99E AAB3 3821 893C 0A79 458C A832 957F 5868`). A source that is in use
   already stays as it is. Before that, it finishes an installation that a power
   cut left half done, except one of AlpacaBridge or Ara: that one restarts
   services, so it is left to the [suite install](suite-install.md). An
   installation that is still running has dpkg's lock, and is waited for.
3. Refreshes that source alone, simulates the installation, and stops when apt
   would remove a package. Then installs `tailscale`. While another package
   tool works, it waits up to two minutes.
4. Starts `tailscaled` and runs `tailscale up`. It ends as soon as the board is
   connected or Tailscale has a login link; `tailscaled` keeps the link and
   finishes by itself when somebody has logged in. A linked board without a
   network counts as done too: it connects when the network is back. On a linked
   board `tailscale up` has no option, because with one it refuses unless it
   repeats every setting. With an expired login it refuses even then, except on a
   board that is off, so the helper turns Tailscale off first and restarts
   `tailscaled`: a board that started with the expired login is off only then.

**off** runs `tailscale down`. The link to the account stays. **unlink** runs
`tailscale logout`. Both wait two seconds first, because the answer to the
request may travel through Tailscale. An unlink needs Tailscale's server. Without
it the board is off but keeps its key, and **on** would join the same account
again without a login. So that is a failure, the board stays `Linked`, and
**unlink** has to be tried again. When Tailscale does not answer, they
restart `tailscaled`, and fail when that does not help: a board that does not
answer may be connected, now or after the next start. Neither command takes back a login link
that nobody used (checked with Tailscale 1.94.2 and 1.106.6), so the helper restarts
`tailscaled` then.

Tailscale gets its updates with the other packages of the system
(`apt upgrade`), not with an AlpacaBridge update. Removing AlpacaBridge leaves
Tailscale and its package source on the board.

An update and the suite install are refused while **on** runs, and **on** is
refused while one of them runs. **off** and **unlink** are never held back.

## API

All under `/management/v1/tailscale/`, in the Alpaca envelope. Older versions
answer HTTP 404. No request has a body, and every answer has the same `Value`.

- `GET status`: changes nothing.
- `POST on`, `POST off`, `POST unlink` (or `PUT`): start the unit and answer at
  once. Poll `status` every 2 seconds while `Action` is set or the state
  moves. What is done already, or runs already, succeeds and starts nothing.

| Field | Meaning |
|---|---|
| `ContractVersion` | 1 |
| `State` | see below; treat an unknown one as "update the app" |
| `Action` | `on`, `off` or `unlink` while that unit runs, else null |
| `ErrorCode`, `ErrorText` | why the last action failed, or null. Never set in `connected` |
| `Linked` | the board has a login, also an expired one or while it is off |
| `LoginUrl` | the `https` link, in `needs_login` only. Null there when somebody began the login by hand with Tailscale SSH on: **on** turns SSH off and gives the link. Never log it |
| `Account`, `DnsName`, `Addresses` | of the linked board; null or empty when not known. After a restart of the board, an off or expired one may name its `Account` only |
| `KeyExpiresAt` | Unix seconds, or null |
| `KeyNeverExpires` | the expiry is turned off in the account |
| `ViaTailscale` | this request came through Tailscale, so `off` and `unlink` cut it off. Also set in `not_answering` |

| `State` | |
|---|---|
| `unavailable` | the units are not installed (a source build) |
| `not_installed` | there is no Tailscale on the board |
| `installing` | on its way |
| `connecting` | on its way. A linked board that started without internet stays here until it has some, then connects by itself |
| `needs_login` | somebody has to open `LoginUrl`, or can take the login back with `off` |
| `needs_approval` | an administrator of the Tailscale network has to approve the board |
| `connected` | |
| `not_answering` | Tailscale is installed and does not answer, or not fully, so nobody knows whether the board is connected. Every action can be tried. One slow answer is enough for it, so keep polling |
| `off` | `Linked` says whether `on` needs a login |
| `expired` | `on` gives a new login link |

`ErrorCode`: `no_internet`, `server_unreachable`, `clock_wrong`,
`not_enough_space`, `not_supported`, `other_update_running`, `apt_failed`,
`start_failed`, `interrupted`, `internal`.

Refusals are Alpaca errors: `0x40B` while another action runs, or for `on` while
an update runs; `0x400` when the units are not installed. A page from another
origin gets HTTP 403.

`AlpacaHTTP/tests/fixtures/tailscale_status.json` has sample answers. The Ara
app tests against the same ones.

## Tests

- `AlpacaHTTP/tests/test_tailscale.cpp`: the status, the policy, the endpoints
  and the socket.
- `scripts/tests/test_tailscale_helper.py`: the helper over stand-ins for apt,
  systemd and Tailscale.
- `AlpacaHTTP/tests/web/tailscale.test.js`: the page and the QR code.

The states after a login were checked with Tailscale 1.106.6 and a private
[Headscale](https://github.com/juanfont/headscale) server, which needs no
account. That is also how to check a change to the helper: link a container to
one, then go through on, off, an expired login and unlink.
