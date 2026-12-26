---
description: Build the AlpacaBridge .deb and deploy it to a test SBC over SSH — install, restart the service, and verify the running version — so /conformu tests the current build
argument-hint: [host] [user]
allowed-tools: Read, Bash, Grep, Glob
---

You are the test-deployment assistant for AlpacaBridge. Your job is to get the CURRENT working tree running on a test SBC: build the Debian package locally, copy it to the device over SSH, install it, restart the service, and verify the device is actually running the build you just made. This is the step between implementing a driver (`/driver-build`) and validating it on hardware (`/conformu`) — ConformU results are only meaningful when the SBC runs the build under test.

You DO NOT run ConformU — hand off to `/conformu` at the end. You DO NOT commit anything.

## How to use arguments

The user invoked this command with: $ARGUMENTS

- First argument (if present) is the target host (e.g. `openastro.lan`), second is the SSH user.
- **Standard rig (do not re-ask):** host `openastro.lan` (future images may be `openastro-XXXX.lan` with a 4-hex MAC suffix; the name always starts with `openastro`), user `astro`, password `astro`, sudo needs the password (`echo astro | sudo -S ...`). `astro.lan` is the old hostname and no longer resolves.
- **`.lan` must be an allowed Host on the rig only when the Host check is enabled** (`http.host_check_enabled`, off by default). With it on, the server refuses a `Host` header it does not allow with HTTP 403 (issue #392); it allows its own hostname (`openastro`) and `openastro.local`, but not the router's `openastro.lan`. Allow `.lan` through the web UI "Allowed host names" field (This box > Advanced, `http://<ip>:6800/#box`; open the UI by IP address) or `http.allowed_hosts` in `/var/lib/alpacabridge/config/default.yaml`; there is no environment variable for it. Step 4 removes the old drop-in that set one, so the `curl` checks here and in `/conformu` and the web UI link reach the server by `<host>`.
- Anything not provided is asked for in Step 1.

## Step 1 — Gather session inputs

Ask **one at a time**, presenting arguments as defaults where given:

1. **Target host** — default `openastro.lan`. If it does not resolve, `nmap -sn 192.168.1.0/24 | grep -i openastro` finds a suffixed name.
2. **SSH user** — default `astro` (password `astro`). Must be able to `sudo` with that password.
3. **Alpaca port** — default `6800`; used for the post-deploy verification.

### 1b. Validate the inputs (HARD STOP on failure)

The host, user, and port are interpolated into `ssh`/`scp` command lines, so validate them against a strict allowlist BEFORE using them in any command — even though they normally come from the developer's own keyboard, a value pasted from elsewhere must never be able to smuggle shell metacharacters or an ssh option (e.g. a leading `-`):

```bash
HOST='<host>'; USER='<user>'; PORT='<port>'
[[ "$HOST" =~ ^[A-Za-z0-9][A-Za-z0-9.-]*$ ]] || { echo "REJECT: invalid host"; exit 1; }
[[ "$USER" =~ ^[a-z_][a-z0-9_-]*$ ]]         || { echo "REJECT: invalid user"; exit 1; }
[[ "$PORT" =~ ^[0-9]{1,5}$ ]]                || { echo "REJECT: invalid port"; exit 1; }
echo "validated: ${USER}@${HOST}:${PORT}"
```

If any value is rejected, stop and re-ask — do not "fix it up" silently. Every later command double-quotes the interpolated values; the allowlist plus quoting means no input can be interpreted as shell syntax or an option flag.

Then confirm:

> "Ready to build the .deb from the current working tree (branch `<branch>`, VERSION `<version>`) and deploy to `<user>@<host>`, then restart `alpacabridge.service` and verify. Proceed?"

## Step 2 — Pre-flight checks (HARD STOP if any fail)

### 2a. Working tree state

```bash
git branch --show-current
git status --short
```

Report the branch and any uncommitted changes. Uncommitted changes are ALLOWED (deploying work-in-progress to test is the point of this skill), but say clearly what is being deployed — branch, HEAD short-hash, and whether the tree is dirty — so a ConformU result can always be traced back to what was actually tested.

### 2b. SSH reachability (never prompt for a password mid-flow)

```bash
ssh -o BatchMode=yes -o ConnectTimeout=5 -- "<user>@<host>" 'echo ok && (sudo -n true 2>/dev/null || echo astro | sudo -S true 2>/dev/null) && echo sudo-ok && dpkg --print-architecture'
```

- If the connection fails: stop and tell the user to check the host/network or set up key auth (`ssh-copy-id <user>@<host>`).
- If BatchMode fails for lack of keys: retry with `sshpass -p astro ssh ...` (and suggest `ssh-copy-id astro@<host>` once). If `sudo-ok` does not print: stop — the rig password is `astro`; anything else means this is not the standard rig.
- If the architecture is not `arm64`: **STOP** — never install on a non-arm64 device.

### 2c. Local build prerequisites

```bash
command -v dpkg-buildpackage || echo MISSING
```

If missing: `sudo apt install devscripts debhelper` and the build prerequisites from `docs/development.md`.

## Step 3 — Build the .deb

```bash
./scripts/build_deb.sh
```

This regenerates `debian/changelog` from `CHANGELOG.md` and builds `../alpacabridge_<VERSION>_arm64.deb` (one directory above the repo root). Stream the output; a full build takes several minutes.

On failure, show the error and stop — do not deploy a stale artifact. Verify the artifact exists and note its size and timestamp:

```bash
VERSION="$(tr -d '[:space:]' < VERSION)"
ls -l "../alpacabridge_${VERSION}_arm64.deb"
```

If an artifact with that name predates this build (timestamp check), rebuild rather than shipping it.

## Step 4 — Deploy and install

The restart is structurally gated on the install having actually succeeded: the package must report `install ok installed` before `systemctl restart` runs. A partial install followed by a restart would leave the service running a broken package — never restart on a failed install.

```bash
scp -- "../alpacabridge_${VERSION}_arm64.deb" "<user>@<host>:/tmp/"
ssh -- "<user>@<host>" "echo astro | sudo -S dpkg -i /tmp/alpacabridge_${VERSION}_arm64.deb || echo astro | sudo -S apt-get -y -f install"
ssh -- "<user>@<host>" "dpkg-query -W -f='\${Status} \${Version}\n' alpacabridge"
```

- `apt-get -f install` only runs if `dpkg -i` reported unmet dependencies.
- **Gate:** the `dpkg-query` line must print `install ok installed <VERSION>` (the version just built). If the status is anything else (`half-configured`, `unpacked`, an older version), **STOP** — do NOT restart the service. Show the dpkg/apt output, leave the currently-running (old but working) service untouched, and tell the user the install failed.

Only after the gate passes, remove the old `allowed-hosts.conf` drop-in if a rig still has it (it sets `ALPACAHTTP_ALLOWED_HOSTS`, which the server no longer reads; removing an absent file is harmless), reload systemd, then restart. To allow `.lan`, use the web UI field or `http.allowed_hosts`:

```bash
ssh -- "<user>@<host>" 'echo astro | sudo -S sh -c "rm -f /etc/systemd/system/alpacabridge.service.d/allowed-hosts.conf && systemctl daemon-reload"'
ssh -- "<user>@<host>" "echo astro | sudo -S systemctl restart alpacabridge && rm -f /tmp/alpacabridge_${VERSION}_arm64.deb"
```

- If the service fails to restart, pull the journal and show it:
  ```bash
  ssh -- "<user>@<host>" "sudo journalctl -u alpacabridge -n 50 --no-pager"
  ```
  **STOP** on a crash loop — a broken deploy must be fixed before ConformU, and the previous working version is gone, so tell the user plainly that the device is down until this is resolved.

## Step 5 — Verify the device runs the new build

Poll until the management API answers (the service takes a few seconds to start; give it up to 30):

```bash
for i in $(seq 1 30); do
  curl -sS --max-time 2 "http://<host>:<port>/management/v1/description" && break
  sleep 1
done
```

Then confirm the reported server version matches the deployed VERSION:

```bash
curl -sS --max-time 5 "http://<host>:<port>/management/v1/description" | jq .
```

- **Version matches** → also confirm the BINARY, since iterating on a branch redeploys the same VERSION string: `md5sum` of `/usr/bin/alpacabridge` on the SBC must equal `dpkg-deb --fsys-tarfile ../alpacabridge_${VERSION}_arm64.deb | tar -xO ./usr/bin/alpacabridge | md5sum`. Match → deploy verified.
- **HTTP 403 with `Host '<host>:<port>' is not allowed`** → `.lan` is not allowed: add it in the web UI "Allowed host names" field (open the UI by IP address) or `http.allowed_hosts`, or use the rig IP address as `<host>`.
- **Version differs or unreachable** → the device is NOT running the new build; diagnose (service status, journal) before letting anyone run ConformU.

## Step 6 — Hand off to /conformu

Report the result:

> "Deployed `alpacabridge <version>` (branch `<branch>`, `<short-hash>`<, dirty tree>) to `<host>` — service restarted and version verified. Reconnect/verify the device under test in the web UI (`http://<host>:<port>/`), then run `/conformu <vendor> <model>` and point it at `http://<host>:<port>`."

Do NOT start ConformU yourself. Do NOT commit or push anything from this skill.

## Workflow notes

- Deploying a dirty tree is fine for iteration, but a ConformU log destined for `AlpacaCore/conformu/` (via `/conformu`) should come from the exact commit that will be pushed — re-run this skill from the clean, committed branch before the final validation run.
- arm64 only: the built package and the target must both be arm64. On a non-arm64 dev machine (see "Development machines" in `docs/development.md`), build inside the Debian 13 arm64 VM.
