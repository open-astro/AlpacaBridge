# Remote access with Tailscale

AlpacaBridge can connect the board to the owner's Tailscale network, so the web
UI, the Ara app and every Alpaca client reach it from anywhere without an open
port on the router. Tailscale is a separate program from its own maker. Nothing
of it is in the AlpacaBridge package, and nothing is installed or connected
before somebody turns remote access on.

The switch is **Remote access** on the **This box** page, and the Ara app has
the same. Turning it on installs Tailscale, then shows a login link and the
same link as a QR code. The board joins the account that is used to log in.
The other device needs Tailscale too, with a login to the same network.

## Who gets access

- **Everybody in that Tailscale network can use the board**, the mount
  included, as if they were on its own network. Alpaca has no login
  ([decision 0007](decisions/0007-lan-surface-threat-model.md)). Limit it with
  the access rules of the Tailscale account.
- **Everybody on the board's own network can turn remote access on and off and
  link the board to an account**, also to their own. AlpacaBridge does not
  check who somebody is. It always shows the linked account, and anybody on
  the network can unlink it. Give the WiFi and the hotspot a good password.
- **The login link is a key.** Whoever uses it first links the board to their
  account. It is in the status while somebody has to log in, and in no log.
  **Cancel** makes an unused link useless.

Tailscale's settings on a board that AlpacaBridge links: no shell on the board
(`--ssh=false`), and the board's name servers and routes stay as they are
(`--accept-dns=false`, `--accept-routes=false`). A board that somebody linked by
hand keeps its own settings.

The login expires after the time that the Tailscale account sets, 180 days by
default. Then somebody has to log in again **on the board's own network**. The
page shows the day. For a board far away,
[turn the expiry off](https://tailscale.com/docs/features/access-control/key-expiry)
in the Tailscale account.

With the Host check on (`http.host_check_enabled`), the board's own
`*.ts.net` name is allowed while Tailscale is connected. Only the board's own
name; nobody else can make that name point elsewhere.

## Privilege model

The same shape as the [software update](software-update.md#privilege-model)
(decision [0025](decisions/0025-daemon-privilege.md)):

- **The daemon only reads.** Tailscale answers
  `GET /localapi/v0/status?peers=false` on `/run/tailscale/tailscaled.sock` to
  every local user. It does not take a command from the `alpacabridge` user.
- **Three root-owned oneshot units do the work**:
  `alpacabridge-tailscale@on.service`, `@off.service` and `@unlink.service`,
  one template that runs `/usr/libexec/alpacabridge/tailscale <instance>`. The
  daemon takes the unit from a fixed table, the polkit rule names the three by
  exact string with the `start` verb only, and the helper refuses every other
  argument.
- **Transcript and saved status** are in directories of the unit that only root
  can write: `/var/log/alpacabridge-tailscale/tailscale.log` and
  `/var/lib/alpacabridge-tailscale/status.json`.

## What the helper does

**on** installs Tailscale when it is missing, then connects:

1. Stops when the board cannot run it (`/dev/net/tun`), or has less than 200 MB
   free.
2. Adds `https://pkgs.tailscale.com/stable/debian` for Debian 12 or 13, signed
   by Tailscale's key, which the AlpacaBridge package carries
   (`debian/tailscale-archive-keyring.asc`, fingerprint
   `2596 A99E AAB3 3821 893C 0A79 458C A832 957F 5868`). A source that is there
   already stays as it is.
3. Refreshes that source alone, simulates the installation, and stops when apt
   would remove a package. Then installs `tailscale`. While another package
   tool works, it waits up to two minutes.
4. Starts `tailscaled` and runs `tailscale up`. It ends as soon as the board is
   connected or Tailscale has a login link; `tailscaled` keeps the link and
   finishes by itself when somebody has logged in. A linked board without a
   network counts as done too: it connects when the network is back.

**off** runs `tailscale down`. The link to the account stays. **unlink** runs
`tailscale logout`. Both wait two seconds first, because the answer to the
request may travel through Tailscale. Neither command takes back a login link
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
| `LoginUrl` | the `https` link, in `needs_login` only. Never log it |
| `Account`, `DnsName`, `Addresses` | of the linked board; null or empty when not known |
| `KeyExpiresAt` | Unix seconds, or null |
| `KeyNeverExpires` | the expiry is turned off in the account |
| `ViaTailscale` | this request came through Tailscale, so `off` and `unlink` cut it off |

| `State` | |
|---|---|
| `unavailable` | the units are not installed (a source build) |
| `not_installed` | there is no Tailscale on the board |
| `installing`, `connecting` | on its way |
| `needs_login` | somebody has to open `LoginUrl` |
| `needs_approval` | an administrator of the Tailscale network has to approve the board |
| `connected` | |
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

The states after a login need a real account: check them on a board.
