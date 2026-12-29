#!/usr/bin/env bash
# AlpacaBridge
# Copyright (c) 2025-2026 Joey Troy and contributors
#
# This file is part of AlpacaBridge.
#
# AlpacaBridge is licensed under the GNU Affero General Public License,
# version 3 or (at your option) any later version (AGPL-3.0-or-later),
# with an additional permission allowing combination with proprietary
# device-vendor SDKs. See the LICENSE file in this repository for the full
# license text and the vendor-SDK linking exception, or the license online at:
# https://www.gnu.org/licenses/agpl-3.0.html
#
# Self-test for scripts/run_fake_conformu.sh (issue #3992): what fails a row. It runs the script on a
# one-row run list with a stub server (answers every request) and a stub ConformU that prints the
# result lines of ConformU 4.6.0-rc.1, so it needs no build and no ConformU.
#
# Usage: scripts/test_run_fake_conformu.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"  # the script reads scripts/check_conformu_reports.py from the working directory
tmp="$(mktemp -d)"
trap 'rm -rf "${tmp}"' EXIT

cat > "${tmp}/server" <<'STUB'
#!/usr/bin/env python3
import http.server
import os
import signal
import sys

if sys.argv[1] == "--describe":
    print("a stub")
    sys.exit(0)


class Handler(http.server.BaseHTTPRequestHandler):
    def answer(self):
        self.rfile.read(int(self.headers.get("Content-Length") or 0))
        self.send_response(200)
        self.end_headers()
        self.wfile.write(b"{}")

    do_GET = do_POST = answer

    def log_message(self, *args):
        pass


# STUB_SERVER_EXIT: how the server ends on SIGTERM: "clean" exits 0, "crash" aborts, unset does not handle the signal.
ending = os.environ.get("STUB_SERVER_EXIT")
if ending:
    signal.signal(signal.SIGTERM, lambda *_: os.abort() if ending == "crash" else os._exit(0))
http.server.HTTPServer(("127.0.0.1", int(sys.argv[1])), Handler).serve_forever()
STUB

# Arguments: <command> <url or -s settings> ... -n <log>. STUB_FAIL names the command that finds a fault.
cat > "${tmp}/conformu" <<'STUB'
#!/usr/bin/env bash
command="$1"
while [ $# -gt 1 ]; do
  case "$1" in -n) log="$2" ;; -s) settings="$2" ;; esac
  shift
done
if [ "${command}" = conformance ]; then
  if [ "${STUB_FAIL}" = conformance ]; then echo "Your device had 1 issue" > "${log}"; exit 1; fi
  echo "Congratulations, no errors, warnings or issues found: your driver passes ASCOM validation!!" > "${log}"
  echo "min pool threads: ${DOTNET_ThreadPool_ForceMinWorkerThreads:-default}" >> "${log}"
elif [ "${STUB_FAIL}" = alpacaprotocol ]; then
  {
    echo "04:41:30.253 PUT AveragePeriod                   ISSUE    Parameter AveragePeriod (Bad casing) - Expected HTTP status: 400 (BadRequest) but received status: 200 (OK)."
    echo "04:41:30.359 Found 0 errors, 1 issue and 4 information messages."
  } > "${log}"
  exit 1
else
  : > "${log}"  # drops the log of an earlier run of the row
  if [ -n "${settings:-}" ]; then grep -o '"StandardResponseTimeout": [0-9]*' "${settings}" > "${log}"; fi
  echo "04:41:30.359 Found 0 errors, 0 issues and 4 information messages." >> "${log}"
fi
STUB
chmod +x "${tmp}/server" "${tmp}/conformu"
printf 'stub\t%s\tfake_stub.h\trun\t1\tAlpacaCore/conformu/Stub/Fake/%s.txt\t\n' \
  focuser Focuser covercalibrator Cover > "${tmp}/runs.tsv"
port="$(python3 -c 'import socket; s = socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')"

fail=0
# check <description> <command...>: runs the command; a non-zero status fails the test.
check() {
  local what="$1"
  shift
  if "$@"; then echo "ok: ${what}"; else echo "FAIL: ${what}" >&2; fail=1; fi
}

# run <command that finds a fault, or none> <device type>: runs that row and sets rc.
run() {
  rc=0
  STUB_FAIL="$1" FAKE_CONFORMU_PROFILE=full FAKE_CONFORMU_PORT="${port}" \
    scripts/run_fake_conformu.sh "${tmp}/server" "${tmp}/conformu" "${tmp}/out" "${tmp}/runs.tsv" "stub/$2/fake_stub.h" \
    > "${tmp}/run.log" 2>&1 || rc=$?
}
report="${tmp}/out/Stub/Fake/Focuser-protocol.txt"
cover_report="${tmp}/out/Stub/Fake/Cover-protocol.txt"
finding="ISSUE    Parameter AveragePeriod (Bad casing)"

run none focuser
check "a row with only information messages passes (got ${rc})" [ "${rc}" -eq 0 ]
check "ConformU starts with 64 pool threads (#4304)" \
  grep -qx "min pool threads: 40" "${tmp}/out/Stub/Fake/Focuser.txt"
check "the protocol report starts with the FAKE REPORT line" grep -q "^FAKE REPORT: " <(head -1 "${report}")
check "a row that is not a cover keeps ConformU's timeout" [ "$(grep -c "timeout\|Timeout" "${report}")" -eq 0 ]

run alpacaprotocol focuser
check "a protocol issue fails the row (got ${rc})" [ "${rc}" -eq 1 ]
check "the log names the issue" grep -qF "${finding}" "${tmp}/run.log"
check "a failed row keeps the protocol report" grep -qF "${finding}" "${report}"

STUB_SERVER_EXIT=clean run none focuser
check "a server that exits 0 passes (got ${rc})" [ "${rc}" -eq 0 ]

STUB_SERVER_EXIT=crash run none focuser
check "a server that crashes at exit fails the row (got ${rc})" [ "${rc}" -eq 1 ]
check "the log names the server's exit status" grep -qF "ended with status 134" "${tmp}/run.log"

run conformance focuser
check "a conformance failure fails the row (got ${rc})" [ "${rc}" -eq 1 ]

run none covercalibrator
check "a cover row passes (got ${rc})" [ "${rc}" -eq 0 ]
check "a cover row raises the response timeout" grep -qF '"StandardResponseTimeout": 30' "${cover_report}"
check "a cover report names the timeout on its first line" grep -qF "response timeout set to 30 s" <(head -1 "${cover_report}")

run alpacaprotocol covercalibrator
check "a protocol issue fails a cover row (got ${rc})" [ "${rc}" -eq 1 ]

if [ "${fail}" -ne 0 ]; then
  echo "run_fake_conformu.sh self-test FAILED" >&2
  exit 1
fi
echo "run_fake_conformu.sh self-test OK"
