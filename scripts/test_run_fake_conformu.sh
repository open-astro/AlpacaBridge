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


http.server.HTTPServer(("127.0.0.1", int(sys.argv[1])), Handler).serve_forever()
STUB

# Arguments: <command> <url> -n <log>. STUB_FAIL names the command that finds a fault.
cat > "${tmp}/conformu" <<'STUB'
#!/usr/bin/env bash
if [ "$1" = conformance ]; then
  if [ "${STUB_FAIL}" = conformance ]; then echo "Your device had 1 issue" > "$4"; exit 1; fi
  echo "Congratulations, no errors, warnings or issues found: your driver passes ASCOM validation!!" > "$4"
elif [ "${STUB_FAIL}" = alpacaprotocol ]; then
  {
    echo "04:41:30.253 PUT AveragePeriod                   ISSUE    Parameter AveragePeriod (Bad casing) - Expected HTTP status: 400 (BadRequest) but received status: 200 (OK)."
    echo "04:41:30.359 Found 0 errors, 1 issue and 4 information messages."
  } > "$4"
  exit 1
else
  echo "04:41:30.359 Found 0 errors, 0 issues and 4 information messages." > "$4"
fi
STUB
chmod +x "${tmp}/server" "${tmp}/conformu"
printf 'stub\tfocuser\tfake_stub.h\trun\t1\tAlpacaCore/conformu/Stub/Fake/Fake-Linux-arm64.txt\t\n' > "${tmp}/runs.tsv"
port="$(python3 -c 'import socket; s = socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')"

fail=0
# check <description> <command...>: runs the command; a non-zero status fails the test.
check() {
  local what="$1"
  shift
  if "$@"; then echo "ok: ${what}"; else echo "FAIL: ${what}" >&2; fail=1; fi
}

# run <command that finds a fault, or none> <FAKE_CONFORMU_PROTOCOL value, empty for the default>: sets rc.
run() {
  rc=0
  STUB_FAIL="$1" FAKE_CONFORMU_PROTOCOL="$2" FAKE_CONFORMU_PROFILE=full FAKE_CONFORMU_PORT="${port}" \
    scripts/run_fake_conformu.sh "${tmp}/server" "${tmp}/conformu" "${tmp}/out" "${tmp}/runs.tsv" \
    > "${tmp}/run.log" 2>&1 || rc=$?
}
report="${tmp}/out/Stub/Fake/Fake-Linux-arm64-protocol.txt"
finding="ISSUE    Parameter AveragePeriod (Bad casing)"

run none gate
check "a row with only information messages passes (got ${rc})" [ "${rc}" -eq 0 ]
check "a passing row prints no warning" [ "$(grep -c "^::warning" "${tmp}/run.log")" -eq 0 ]
check "the protocol report starts with the FAKE REPORT line" grep -q "^FAKE REPORT: " <(head -1 "${report}")

run alpacaprotocol ""
check "a protocol issue fails the row by default (got ${rc})" [ "${rc}" -eq 1 ]
check "gate mode names the issue" grep -qF "${finding}" "${tmp}/run.log"

run alpacaprotocol report
check "a protocol issue does not fail the row in report mode (got ${rc})" [ "${rc}" -eq 0 ]
check "report mode names the issue" grep -qF "${finding}" "${tmp}/run.log"
check "report mode prints a GitHub warning" grep -q "^::warning title=ConformU protocol check::stub focuser" "${tmp}/run.log"
check "report mode keeps the protocol report" grep -qF "${finding}" "${report}"

run conformance report
check "a conformance failure fails the row in report mode (got ${rc})" [ "${rc}" -eq 1 ]

run none off
check "an unknown FAKE_CONFORMU_PROTOCOL value is refused (got ${rc})" [ "${rc}" -eq 2 ]

if [ "${fail}" -ne 0 ]; then
  echo "run_fake_conformu.sh self-test FAILED" >&2
  exit 1
fi
echo "run_fake_conformu.sh self-test OK"
