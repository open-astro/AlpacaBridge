# AlpacaHTTP
# Copyright (c) 2025-2026 Joey Troy and contributors
#
# This file is part of AlpacaHTTP.
#
# AlpacaHTTP is licensed under the GNU Affero General Public License,
# version 3 or (at your option) any later version (AGPL-3.0-or-later),
# with an additional permission allowing combination with proprietary
# device-vendor SDKs. See the LICENSE file in this repository for the full
# license text and the vendor-SDK linking exception, or the license online at:
# https://www.gnu.org/licenses/agpl-3.0.html
"""The server exits 1 when it stops without a shutdown request (#2088, #713).

A first bind that fails is that case: the port is held by this script, the
server cannot listen, its loop ends with nobody having asked, and systemd's
Restart=on-failure needs a non-zero status to respawn it.

A SIGTERM ends the process with status 0 whatever a restart from the web UI is
doing at that moment (#3918): before its delay is over, while it stops and
starts the listener, and after it. A restart that is still pending then starts
no listener below the driver teardown.

Usage: server_exit_status.py <alpacahttp_server binary>
"""
import http.client
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time


def free_port():
    """A free TCP port below Linux's default ephemeral range (32768 and up).

    The server binds it later, and once more after the restart. The kernel can
    give a port from bind(0) to any other socket in between, such as the client
    end of another test's connection.
    """
    first, count = 20000, 12000
    for offset in range(count):
        port = first + (os.getpid() + offset) % count
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # as the server does
            try:
                probe.bind(("0.0.0.0", port))
                return port
            except OSError:
                continue
    raise OSError("no free TCP port below the ephemeral range")


def request(port, method, path):
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    try:
        connection.request(method, path, headers={"Content-Length": "0"} if method == "PUT" else {})
        return connection.getresponse().status
    finally:
        connection.close()


def restart_then_sigterm(server, delay):
    """The problem found, or "" when the process ended with status 0 in time."""
    port = free_port()
    env = dict(os.environ, ALPACAHTTP_PORT=str(port), ALPACAHTTP_DISCOVERY="false",
               ALPACAHTTP_FILE_LOGGING="false", ALPACAHTTP_LOG_LEVEL="info")
    with tempfile.TemporaryDirectory() as cwd, tempfile.TemporaryFile("w+") as log:
        proc = subprocess.Popen([server], cwd=cwd, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 20
            while True:
                try:
                    request(port, "GET", "/management/apiversions")
                    break
                except OSError:
                    if time.monotonic() > deadline:
                        return "the server never answered"
                    time.sleep(0.05)
            status = request(port, "PUT", "/management/restart")
            if status != 200:
                return "the restart request was answered %d" % status
            time.sleep(delay)
            proc.send_signal(signal.SIGTERM)
            try:
                code = proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                return "the process was still there 15 s after SIGTERM"
            log.seek(0)
            text = log.read()
            if code != 0:
                return "exit status %d\n%s" % (code, text)
            before, shutdown, after = text.partition("Shutting down...")
            if not shutdown or "Server listening on port" not in before:
                return "the log lacks the lines this check reads\n%s" % text
            # Only while the restart is pending: one that is under way may start its listener just after the line.
            if delay == 0 and "Server listening on port" in after:
                return "the restart started the server again after the shutdown began\n%s" % text
            return ""
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()


def main(server):
    # The restart begins 100 ms after its request and takes some 600 ms more.
    for delay in (0.0, 0.1, 0.3, 1.5):
        problem = restart_then_sigterm(server, delay)
        if problem:
            print("SIGTERM %.1f s after a restart request: %s" % (delay, problem))
            return 1
    print("server exited 0 on a SIGTERM around a restart")

    holder = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    holder.bind(("0.0.0.0", 0))
    holder.listen(1)
    port = holder.getsockname()[1]
    env = dict(os.environ, ALPACAHTTP_PORT=str(port), ALPACAHTTP_DISCOVERY="false",
               ALPACAHTTP_FILE_LOGGING="false")
    with tempfile.TemporaryDirectory() as cwd:
        try:
            proc = subprocess.run([server], cwd=cwd, env=env, capture_output=True, text=True, timeout=20)
        finally:
            holder.close()
    err = proc.stderr + proc.stdout
    if proc.returncode != 1:
        print("expected exit status 1, got %d\n%s" % (proc.returncode, err))
        return 1
    if "first bind failed" not in err:
        print("the ERROR line does not say that a failed first bind also exits 1:\n%s" % err)
        return 1
    print("server exited 1 on a port it could not bind")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
