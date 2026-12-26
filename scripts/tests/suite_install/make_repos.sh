#!/bin/bash
# Runs once, while the image is built: the fake packages, one signed repository
# per situation under /t/repos, the TLS certificates and the server's unit.
set -euo pipefail

arch="$(dpkg --print-architecture)"
export GNUPGHOME=/t/gnupg
mkdir -p "$GNUPGHOME" /t/repos /t/www /t/tls /t/pkg
chmod 700 "$GNUPGHOME"

# --- the archive key and the certificates
gpg --batch --quiet --passphrase '' --quick-generate-key 'Suite install test' rsa2048 sign never
gpg --export >/usr/share/keyrings/openastro-archive-keyring.gpg
openssl req -x509 -newkey rsa:2048 -nodes -days 3650 -subj "/CN=Suite install test" \
    -keyout /t/tls/ca.key -out /usr/local/share/ca-certificates/suite-install-test.crt 2>/dev/null
update-ca-certificates >/dev/null
certificate() { # certificate <name> <not before> <not after>
    openssl req -newkey rsa:2048 -nodes -subj "/CN=apt.openastro.net" -keyout "/t/tls/$1.key" -out /t/tls/csr 2>/dev/null
    openssl x509 -req -in /t/tls/csr -CA /usr/local/share/ca-certificates/suite-install-test.crt -CAkey /t/tls/ca.key \
        -not_before "$2" -not_after "$3" -extfile <(echo "subjectAltName=DNS:apt.openastro.net") -out "/t/tls/$1.pem" 2>/dev/null
}
certificate server 20200101000000Z 20490101000000Z
certificate future "$(date -u -d '+300 days' +%Y%m%d%H%M%SZ)" 20490101000000Z

# --- what the packages and their services call
# event <text>: one line in /t/events, to check the order of things.
printf '%s\n' '#!/bin/sh' 'echo "$*" >>/t/events' >/usr/bin/event
# hold <point>: when /t/hold names this point, stop here, once, until somebody ends the sleep. Then run.sh cuts the power.
# shellcheck disable=SC2016 # expanded by the script
printf '%s\n' '#!/bin/sh' '[ "$(cat /t/hold 2>/dev/null)" = "$1" ] && [ ! -e /t/held ] || exit 0' \
    'touch /t/held' 'sleep infinity || true' >/usr/bin/hold
# package-tool <seconds>: another package tool that works for so long, so nobody else gets a lock.
cat >/usr/bin/package-tool <<'PY'
#!/usr/bin/python3
import fcntl, sys, time
files = "/var/lib/apt/lists/lock", "/var/cache/apt/archives/lock", "/var/lib/dpkg/lock-frontend", "/var/lib/dpkg/lock"
locks = [open(file, "w") for file in files]
for lock in locks:
    fcntl.lockf(lock, fcntl.LOCK_EX)
time.sleep(float(sys.argv[1]))
PY
chmod 755 /usr/bin/event /usr/bin/hold /usr/bin/package-tool

# --- packages: package <repo> <name> <version> [<daemon code or ''> [<control line>...]]
# PREINST, FIRST_IN_POSTINST: more lines for its scripts.
package() {
    local repo="$1" name="$2" version="$3" code="${4:-}" dir verb=restart
    shift 3
    [ "$#" -eq 0 ] || shift
    dir="$(mktemp -d)"
    chmod 755 "$dir"
    mkdir -p "$dir/DEBIAN" "$dir/usr/share/$name" "/t/repos/$repo/pool"
    echo "$version" >"$dir/usr/share/$name/version"
    printf '%s\n' "Package: $name" "Version: $version" "Architecture: $arch" "Maintainer: Test <test@example.com>" \
        "Description: fake package of the suite install test" "$@" >"$dir/DEBIAN/control"
    if [ -n "$code" ]; then
        mkdir -p "$dir/usr/lib/systemd/system"
        printf '%s\n' "$code" >"$dir/usr/share/$name/daemon.py"
        printf '%s\n' "[Service]" "ExecStartPre=/usr/bin/event start $name $version" \
            "ExecStart=/usr/bin/python3 /usr/share/$name/daemon.py" "ExecStopPost=/usr/bin/event stop $name $version" \
            "Restart=on-failure" "RestartSec=3" "[Install]" "WantedBy=multi-user.target" \
            >"$dir/usr/lib/systemd/system/$name.service"
        # As the real ones: Ara Server is stopped before and started after, the others are restarted after.
        if [ "$name" = openastroara-server ]; then
            verb=start
            printf '%s\n' "#!/bin/sh" "[ ! -d /run/systemd/system ] || systemctl stop $name.service || true" >"$dir/DEBIAN/prerm"
            chmod 755 "$dir/DEBIAN/prerm"
        fi
        printf '%s\n' "#!/bin/sh" "set -e" "event configure $name $version" "hold $name-$version-postinst" \
            "${FIRST_IN_POSTINST:-}" "systemctl enable $name.service" \
            "if [ -d /run/systemd/system ]; then systemctl daemon-reload; systemctl $verb $name.service || true; fi" \
            >"$dir/DEBIAN/postinst"
        chmod 755 "$dir/DEBIAN/postinst"
    fi
    printf '%s\n' "#!/bin/sh" "event unpack $name $version" "hold $name-$version-preinst" "${PREINST:-}" >"$dir/DEBIAN/preinst"
    chmod 755 "$dir/DEBIAN/preinst"
    dpkg-deb --build --root-owner-group "$dir" "/t/repos/$repo/pool/${name}_${version//:/%3a}_${arch}.deb" >/dev/null
}

# web <port> <path>: answers it with /t/<port>.json, or "ok", after the seconds in /t/<port>-delay. Ara Server answers
# /api/v1/server/busy that way, and its health always with "ok". /t/hang-<port>: it runs and does not listen, once.
web() {
    cat <<PY
import http.server, os, time
if os.path.exists("/t/hang-$1"):
    os.remove("/t/hang-$1")
    time.sleep(100000)
class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        time.sleep(float(open("/t/$1-delay").read()) if os.path.exists("/t/$1-delay") else 0)
        question = self.path in ("/management/v1/suite/status", "/api/v1/server/busy")
        body = b"ok"
        if question:
            os.system("event asked $1")
            body = open("/t/$1.json", "rb").read()
        self.send_response(200 if question and body.startswith(b"{") or self.path.startswith("$2") else 404)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)
class Server(http.server.ThreadingHTTPServer):
    allow_reuse_address = True
Server(("127.0.0.1", $1), Handler).serve_forever()
PY
}
BRIDGE="$(web 6800 /management/)"
SERVER="$(web 5555 /healthz)"
GUIDER='import socketserver
socketserver.TCPServer.allow_reuse_address = True
socketserver.TCPServer(("127.0.0.1", 4400), socketserver.BaseRequestHandler).serve_forever()'
DEAD='raise SystemExit(1)'
# What the first start of a new version does to the settings: it changes, adds and deletes.
changes() { # changes <directory>
    cat <<PY
import os, shutil
for root, _, files in os.walk("$1"):
    for name in files:
        path = os.path.join(root, name)
        if not os.path.islink(path):
            open(path, "a").write("changed by the new version\n")
            os.chmod(path, 0o666)
shutil.rmtree("$1/config", ignore_errors=True)
for name in ("added", "openastroara.db-wal", "openastroara.db-shm", "sequences/added"):
    os.makedirs(os.path.dirname("$1/" + name), exist_ok=True)
    open("$1/" + name, "w").write("of the new version\n")
PY
}
# What AlpacaBridge and Ara Server answer while the helper runs and the rig does nothing.
echo '{"Value":{"BlockedCode":"other_update_running"}}' >/t/6800.json
echo '{"busy":false,"reason":null}' >/t/5555.json

index() { # index <repo>: Packages (the same in main and beta), Release and InRelease
    local dists="/t/repos/$1/dists/trixie" component
    for component in main beta; do
        mkdir -p "$dists/$component/binary-$arch"
        (cd "/t/repos/$1" && apt-ftparchive packages pool >"$dists/$component/binary-$arch/Packages")
    done
    (cd "$dists" && apt-ftparchive -o APT::FTPArchive::Release::Codename=trixie -o APT::FTPArchive::Release::Suite=trixie \
        -o APT::FTPArchive::Release::Origin=Test release . >/tmp/Release && mv /tmp/Release Release)
    gpg --batch --quiet --yes --clearsign -o "$dists/InRelease" "$dists/Release"
}

# Every repository has the installed AlpacaBridge and, unless it says otherwise, both other parts.
common() { package "$1" alpacabridge 7.1.0 "$BRIDGE"; }
guider() { package "$1" openastro-guider 3.1.0 "$GUIDER"; }
server() { package "$1" openastroara-server 0.9.0 "$SERVER" "Depends: fake-debian-lib"; }

for repo in base no-server old-server too-big removes kernel dead newer needs-newer future slow slow-unpack; do common "$repo"; done
guider base && server base
guider no-server
guider old-server && package old-server openastroara-server 0.8.9 "$SERVER"
guider too-big && package too-big openastroara-server 0.9.0 "$SERVER" "Installed-Size: 99999999999"
server removes && package removes openastro-guider 3.1.0 "$GUIDER" "Breaks: old-guider (<< 2.0.0)" "Replaces: old-guider (<< 2.0.0)"
guider kernel && package kernel openastroara-server 0.9.0 "$SERVER" "Depends: linux-image-fake"
package kernel linux-image-fake 6.12
guider dead && package dead openastroara-server 0.9.0 "$DEAD"
guider newer && server newer && package newer alpacabridge 7.2.0 "$BRIDGE"
guider needs-newer && package needs-newer alpacabridge 7.2.0 "$BRIDGE" &&
    package needs-newer openastroara-server 0.9.0 "$SERVER" "Breaks: alpacabridge (<< 7.2.0)"
guider future && server future
once='[ -e /t/once ] || { touch /t/once; sleep 6; }'
server slow && FIRST_IN_POSTINST="$once" guider slow
server slow-unpack && PREINST="$once" guider slow-unpack
package debian fake-debian-lib 1.0
package debian-later fake-debian-lib 1.1
package debian-future fake-debian-lib 1.0
package local old-guider 1.0

# --- updates: update <repo> <bridge code> <guider code> <server code>: the installed versions and a newer one of each
new_bridge() { package "$1" alpacabridge 7.2.0 "$2"; }
new_guider() { package "$1" openastro-guider 3.1.1 "$2"; }
new_server() { package "$1" openastroara-server 0.9.1 "$2" "Depends: fake-debian-lib"; }
update() {
    common "$1" && guider "$1" && server "$1"
    new_bridge "$1" "$2" && new_guider "$1" "$3" && new_server "$1" "$4"
}
update update "$BRIDGE" "$GUIDER" "$SERVER"
CHANGING_BRIDGE="$(changes /var/lib/alpacabridge)
$BRIDGE"
CHANGING_GUIDER="$(changes /var/lib/openastro-guider)
$GUIDER"
CHANGING_SERVER="$(changes /var/lib/openastroara)
$SERVER"
DEAD_SERVER="$(changes /var/lib/openastroara)
$DEAD"
update changing "$CHANGING_BRIDGE" "$CHANGING_GUIDER" "$CHANGING_SERVER"
update bridge-dead "$(changes /var/lib/alpacabridge)
$DEAD" "$CHANGING_GUIDER" "$CHANGING_SERVER"
update guider-dead "$CHANGING_BRIDGE" "$(changes /var/lib/openastro-guider)
$DEAD" "$CHANGING_SERVER"
update server-dead "$CHANGING_BRIDGE" "$CHANGING_GUIDER" "$DEAD_SERVER"
common guider-only && guider guider-only && server guider-only && new_guider guider-only "$GUIDER"
common guider-only-dead && guider guider-only-dead && server guider-only-dead &&
    new_guider guider-only-dead "$(changes /var/lib/openastro-guider)
$DEAD"
common server-only && guider server-only && server server-only && new_server server-only "$SERVER"
# The server keeps no old version of Ara Server.
common no-old && guider no-old && new_bridge no-old "$CHANGING_BRIDGE" && new_guider no-old "$CHANGING_GUIDER" &&
    new_server no-old "$DEAD_SERVER"
common script-fails && guider script-fails && server script-fails && new_bridge script-fails "$CHANGING_BRIDGE" &&
    FIRST_IN_POSTINST='false' new_guider script-fails "$CHANGING_GUIDER"
# The server keeps no old AlpacaBridge or no old Ara Guider, and something goes wrong.
guider no-old-bridge && server no-old-bridge && FIRST_IN_POSTINST='false' new_bridge no-old-bridge "$CHANGING_BRIDGE"
guider repaired-bridge && server repaired-bridge && package repaired-bridge alpacabridge 7.2.1 "$BRIDGE"
guider no-old-bridge-dead && server no-old-bridge-dead && new_bridge no-old-bridge-dead "$(changes /var/lib/alpacabridge)
$DEAD"
guider no-old-bridge-guider-dead && server no-old-bridge-guider-dead &&
    new_bridge no-old-bridge-guider-dead "$CHANGING_BRIDGE" && new_guider no-old-bridge-guider-dead "$DEAD"
common no-old-guider && server no-old-guider && FIRST_IN_POSTINST='false' new_guider no-old-guider "$CHANGING_GUIDER"
# An Ara Guider that cannot be set up at all.
common guider-script-fails && server guider-script-fails && FIRST_IN_POSTINST='false' guider guider-script-fails
# The new AlpacaBridge cannot live with the old Ara Server, so the parts cannot be updated one after the other.
common together && guider together && server together && new_server together "$SERVER" &&
    package together alpacabridge 7.2.0 "$BRIDGE" "Breaks: openastroara-server (<< 0.9.1)"
# The new Ara Guider brings Ara Server along, which this host does not have.
common brings-server && guider brings-server && server brings-server && new_bridge brings-server "$BRIDGE" &&
    package brings-server openastro-guider 3.1.1 "$GUIDER" "Depends: openastroara-server"
package cut-off other-package 1.0 'import time
time.sleep(100000)'
# Its script calls dpkg, which is locked out by the dpkg that runs the script.
FIRST_IN_POSTINST='dpkg --configure --pending' package local broken-package 1.0 "$GUIDER"

for repo in /t/repos/*/; do index "$(basename "$repo")"; done
# Older or newer than the one before it in a test, so the server does not answer "not modified".
touch -d 2026-01-01 /t/repos/debian/dists/trixie/InRelease
touch -d '+1 min' /t/repos/repaired-bridge/dists/trixie/InRelease
# Repositories published "tomorrow", as a host whose clock is behind sees them.
for repo in future debian-future; do
    dists="/t/repos/$repo/dists/trixie"
    sed -i "s/^Date: .*/Date: $(date -u -R -d '+300 days' | sed 's/+0000/UTC/')/" "$dists/Release"
    gpg --batch --quiet --yes --clearsign -o "$dists/InRelease" "$dists/Release"
done

# --- the host as a new image has it: AlpacaBridge installed, two sources, no package lists
keyring=/usr/share/keyrings/openastro-archive-keyring.gpg
echo "deb [arch=$arch signed-by=$keyring] https://apt.openastro.net trixie main" >/etc/apt/sources.list.d/openastro.list
printf '%s\n' "Types: deb" "URIs: http://deb.debian.org" "Suites: trixie" "Components: main" "Signed-By: $keyring" \
    >/etc/apt/sources.list.d/debian.sources
ln -s /t/repos/base /t/www/apt.openastro.net
ln -s /t/repos/debian /t/www/deb.debian.org
dpkg -i /t/repos/base/pool/alpacabridge_7.1.0_"$arch".deb
printf '%s\n' "[Service]" "ExecStart=/usr/bin/python3 /t/serve.py" "[Install]" "WantedBy=multi-user.target" \
    >/usr/lib/systemd/system/fake-download-server.service
systemctl enable fake-download-server.service
rm -f /t/events
