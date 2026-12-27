#!/usr/bin/env python3
"""The fake download server of the suite install test (run.sh): apt.openastro.net and deb.debian.org.

It serves /t/www/<Host header>/, over HTTP on port 80 and HTTPS on port 443, and reads its knobs on every request:
  /t/date-offset   seconds added to the Date header (a server that knows better than this host's clock)
  /t/deb-delay     seconds to wait before a .deb is sent
"""

import http.server
import os
import ssl
import threading
import time


def knob(name):
    try:
        with open("/t/" + name, encoding="ascii") as f:
            return float(f.read())
    except OSError:
        return 0.0


class Handler(http.server.SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"  # a TLS connection that just ends is an error for apt

    def translate_path(self, path):
        host = os.path.basename(self.headers.get("Host", "").split(":")[0])
        return "/t/www/" + host + os.path.normpath("/" + path.split("?")[0])

    def date_time_string(self, timestamp=None):
        return super().date_time_string((timestamp or time.time()) + knob("date-offset"))

    def do_GET(self):
        if self.path.endswith(".deb"):
            time.sleep(knob("deb-delay"))
        super().do_GET()


def main():
    plain = http.server.ThreadingHTTPServer(("127.0.0.1", 80), Handler)
    secure = http.server.ThreadingHTTPServer(("127.0.0.1", 443), Handler)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain("/t/tls/server.pem", "/t/tls/server.key")
    # The handshake is left to the thread of the connection, so a slow one holds up nobody else.
    secure.socket = context.wrap_socket(secure.socket, server_side=True, do_handshake_on_connect=False)
    threading.Thread(target=plain.serve_forever, daemon=True).start()
    secure.serve_forever()


if __name__ == "__main__":
    main()
