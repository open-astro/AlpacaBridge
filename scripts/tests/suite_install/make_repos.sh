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

# --- packages: package <repo> <name> <version> [<daemon code or ''> [<control line>...]]
package() {
    local repo="$1" name="$2" version="$3" code="${4:-}" dir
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
        printf '%s\n' "[Service]" "ExecStart=/usr/bin/python3 /usr/share/$name/daemon.py" "Restart=on-failure" \
            "RestartSec=3" "[Install]" "WantedBy=multi-user.target" >"$dir/usr/lib/systemd/system/$name.service"
        printf '%s\n' "#!/bin/sh" "set -e" "${FIRST_IN_POSTINST:-}" "systemctl enable $name.service" \
            "if [ -d /run/systemd/system ]; then systemctl daemon-reload; systemctl start $name.service || true; fi" \
            >"$dir/DEBIAN/postinst"
        chmod 755 "$dir/DEBIAN/postinst"
    fi
    if [ -n "${PREINST:-}" ]; then
        printf '%s\n' "#!/bin/sh" "$PREINST" >"$dir/DEBIAN/preinst"
        chmod 755 "$dir/DEBIAN/preinst"
    fi
    dpkg-deb --build --root-owner-group "$dir" "/t/repos/$repo/pool/${name}_${version//:/%3a}_${arch}.deb" >/dev/null
}

web() { # web <port> <path>: answers it with /t/<port>.json, or "ok", after the seconds in /t/<port>-delay
    cat <<PY
import http.server, os, time
class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        time.sleep(float(open("/t/$1-delay").read()) if os.path.exists("/t/$1-delay") else 0)
        body = open("/t/$1.json", "rb").read() if os.path.exists("/t/$1.json") else b"ok"
        self.send_response(200 if self.path.startswith("$2") else 404)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)
http.server.HTTPServer(("127.0.0.1", $1), Handler).serve_forever()
PY
}
BRIDGE="$(web 6800 /management/)"
SERVER="$(web 5555 /healthz)"
GUIDER='import socketserver
socketserver.TCPServer(("127.0.0.1", 4400), socketserver.BaseRequestHandler).serve_forever()'
DEAD='raise SystemExit(1)'
# What AlpacaBridge answers while the helper runs and the rig does nothing.
echo '{"Value":{"BlockedCode":"other_update_running"}}' >/t/6800.json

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

for repo in /t/repos/*/; do index "$(basename "$repo")"; done
# Older than debian-later, so the server does not answer "not modified".
touch -d 2026-01-01 /t/repos/debian/dists/trixie/InRelease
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
