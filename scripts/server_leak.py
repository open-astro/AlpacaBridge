#!/usr/bin/env python3
# Copyright (c) 2025-2026 Joey Troy and contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Run the fake HTTP server under several Alpaca clients and check resource growth."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import csv
from http.client import HTTPConnection
import json
from pathlib import Path
import socket
from statistics import median
import subprocess
import tempfile
import time

MIN_RISE = {"rss_kib": 1024, "threads": 1, "fds": 1}


def growing(metric, samples):
    width = len(samples) // 6
    levels = [median(samples[i:i + width]) for i in range(width, len(samples), width)]
    step = MIN_RISE[metric]
    rises = sum(b - a >= step for a, b in zip(levels, levels[1:]))
    return rises >= 3 and levels[-1] - levels[0] >= 3 * step


def request(client, method, path, body=None):
    content = "application/json" if method == "POST" else "application/x-www-form-urlencoded"
    client.request(method, path, body, {"Content-Type": content})
    response = client.getresponse()
    data = response.read()
    if response.status != 200:
        raise RuntimeError(f"{method} {path}: HTTP {response.status}: {data}")
    reply = json.loads(data)
    if reply["ErrorNumber"] != 0:
        raise RuntimeError(f"{method} {path}: {reply}")
    return reply.get("Value")


DEVICES = range(3)


def register(server, port):
    with closing(HTTPConnection("127.0.0.1", port, timeout=10)) as client:
        for _ in range(100):
            if server.poll() is not None:
                raise RuntimeError("Fake server exited during startup")
            try:
                client.connect()
                break
            except ConnectionRefusedError:
                time.sleep(0.1)
        else:
            raise TimeoutError("Fake server did not start")
        info = request(client, "GET", "/management/v1/description")
        if info["ServerName"] != "FakeConformU" or server.poll() is not None:
            raise RuntimeError("Expected the fake server")
        for number in DEVICES:
            config = {"vendor": "weewx-fake", "deviceType": "observingconditions", "deviceNumber": number}
            request(client, "POST", "/management/v1/configuredevice", json.dumps(config))


def client_cycle(port, number, deadline):
    path = f"/api/v1/observingconditions/{number}/"
    identity = f"ClientID={number + 1}"
    with closing(HTTPConnection("127.0.0.1", port, timeout=10)) as client:
        request(client, "PUT", path + "connected", identity + "&Connected=true")
        request(client, "PUT", path + "refresh", identity)
        for seconds_left in range(9, -1, -1):
            time.sleep(max(0, deadline - seconds_left - time.monotonic()))
            if request(client, "GET", path + "temperature?" + identity) is None:
                raise RuntimeError(f"No reading for device {number}")
        request(client, "PUT", path + "connected", identity + "&Connected=false")
        # No ClientID reads the driver state, independent of the client's registration.
        if request(client, "GET", path + "connected") is not False:
            raise RuntimeError(f"Device {number} stayed connected")


def sample(pid):
    proc = Path(f"/proc/{pid}")
    status = dict(line.split(":", 1) for line in (proc / "status").read_text().splitlines())
    return (int(status["VmRSS"].split()[0]), int(status["Threads"]), len(list((proc / "fd").iterdir())))


def run(server, port, width, output):
    register(server, port)
    rows = []
    with ThreadPoolExecutor(max_workers=len(DEVICES)) as pool, output.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["elapsed_s", *MIN_RISE])
        start = time.monotonic()
        for cycle in range(1, 6 * width + 1):
            deadline = start + 10 * cycle
            jobs = [pool.submit(client_cycle, port, n, deadline) for n in DEVICES]
            for job in jobs:
                job.result()
            # Compare the same point in each cycle, after all clients disconnect.
            row = sample(server.pid)
            rows.append(row)
            writer.writerow([round(time.monotonic() - start, 2), *row])
            file.flush()
    failed = []
    for metric, values in zip(MIN_RISE, zip(*rows)):
        if growing(metric, values):
            failed.append(metric)
    if failed:
        raise SystemExit("Sustained growth: " + ", ".join(failed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--samples-per-window", type=int, default=60, help="reduce for local trials")
    args = parser.parse_args()
    if args.samples_per_window < 1:
        parser.error("each window needs samples")
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    command = [args.server.resolve(), str(port), "weewx", "observingconditions", "fake_http_client.h"]
    with tempfile.TemporaryDirectory() as work, subprocess.Popen(command, cwd=work) as server:
        try:
            run(server, port, args.samples_per_window, args.output)
        finally:
            server.terminate()
            try:
                server.wait(timeout=15)
            except subprocess.TimeoutExpired:
                server.kill()
                raise
        if server.returncode != 0:
            raise SystemExit(f"Fake server exited with {server.returncode}")


if __name__ == "__main__":
    main()
