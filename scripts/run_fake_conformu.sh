#!/usr/bin/env bash
# Hardware-free ConformU runs (workflow conformu-fake.yml: PRs that touch its
# paths, nightly on main, on demand, issue #2078). For every `run` row of the
# run list it starts the test-only fake_conformu_server on that row's fake,
# runs ConformU against it and writes a report that says it is fake evidence.
#
#   scripts/run_fake_conformu.sh <fake_conformu_server> <conformu-binary> <output-dir> [run-list] [row]
#
# The run list defaults to scripts/conformu_fake_runs.tsv (columns vendor,
# deviceType, fakeHeader, status, slice, reportPath, reason; check 30 of
# scripts/check_docs_drift.py keeps it in step with kFakeConnectableRoster).
# [row] is "<vendor>/<deviceType>/<fakeHeader>": only that `run` row runs, and
# the script fails when the list has no such run row (the workflow runs one row
# per matrix job). FAKE_CONFORMU_PORT overrides the server's port (11111), so
# two rows can run side by side on one host.
# FAKE_CONFORMU_PROFILE is `full` (the default: `conformu conformance`, every
# test) or `pr` (pull requests, issue #2568): a telescope row then runs
# `conformu conformance-settings` with the full-test settings minus the extended
# rate-offset and pulse-guide tests, its report's first line names the PR
# profile, and check_pr_profile_run() decides the pass. Other rows ignore it.
# The wandererastro/rotator row runs `conformance-settings` in both profiles: every full test, with ConformU's rotator
# timeout raised (see run_row). It passes by the full-run rule below, and its report's first line gives the timeout.
# After the conformance run every row runs ConformU's Alpaca protocol check
# (`conformu alpacaprotocol`: paths, PUT parameter names, ClientID and
# ClientTransactionID, issue #3992) against the same server, in both profiles.
# An error or an issue of that check fails the row; information messages do not.
# A covercalibrator row runs it through `alpacaprotocol-settings` with a longer
# response timeout, which its report's first line names (see run_row).
# The added time, measured per row on the arm64 runners on 2026-12-24 (ConformU
# 4.6.0-rc.1): most rows 0 to 31 s; the mounts 13 s (Celestron CGX) to 289 s
# (SynScan), because the check parks, homes and slews; the covers up to 124 s
# (Gemini rev2, on x86_64) and the dome 191 s, because it moves them. Each run
# prints it.
# Each row writes <output-dir>/<reportPath below AlpacaCore/conformu/>, whose
# first line is "FAKE REPORT: ..." (see scripts/check_conformu_reports.py),
# with its server.log, register.json and the raw ConformU logs beside it, and
# the protocol report, which has the same name with -protocol before .txt.
# Every row runs even after one fails; the script exits non-zero when any
# full-profile row's ConformU run exits non-zero or its log does not show a
# clean pass, or when a PR-profile telescope row fails check_pr_profile_run()
# (that run exits 2 on its two expected configuration alerts, so its exit
# status is logged, not used), or when a row's protocol check fails, or when a
# row's server crashes, also at exit (#4305). Run it on arm64 only: the pinned ConformU is
# the linux-arm64 build. Self-test: scripts/test_run_fake_conformu.sh.
set -euo pipefail

usage="usage: run_fake_conformu.sh <fake_conformu_server> <conformu> <output-dir> [run-list]"
server_bin="$(realpath "${1:?$usage}")"
conformu_bin="${2:?$usage}"
out_dir="${3:?$usage}"
run_list="${4:-scripts/conformu_fake_runs.tsv}"
only_row="${5:-}"
port="${FAKE_CONFORMU_PORT:-11111}"
profile="${FAKE_CONFORMU_PROFILE:-full}"
case "$profile" in full | pr) ;; *) echo "FAKE_CONFORMU_PROFILE must be full or pr, not $profile" >&2; exit 2 ;; esac
base="http://127.0.0.1:${port}"

# ConformU's camera test leaves a .NET pool thread asleep for up to 1 s after each StartExposure (UpdateUi() in its
# CameraTester.cs), and the fakes refuse about 17 in a row at once. A pool that starts with one thread per CPU runs out
# on the 4-CPU runner, so ConformU sends its next call up to 1 s late and counts that wait as the driver's response time
# (#4304). 64 threads at once are enough; the value is hexadecimal.
export DOTNET_ThreadPool_ForceMinWorkerThreads=40

mkdir -p "$out_dir"
work=""
server_pid=""
server_status=0  # the exit status of the last server that stop_server() stopped
stop_server() {
  if [ -n "$server_pid" ]; then
    kill "$server_pid" 2>/dev/null || true
    server_status=0
    wait "$server_pid" 2>/dev/null || server_status=$?
    server_pid=""
  fi
  if [ -n "$work" ]; then
    rm -rf "$work"
    work=""
  fi
}
trap stop_server EXIT

# write_settings <file> <DeviceType> [Property=<json value>]...
# The ConformU settings for device 0 of <DeviceType> at $port: every [MandatoryInFullTest] property of ConformU
# 4.6.0-rc.1 (Settings.cs, AlpacaConfiguration.cs) at the value its SetFullTest() would set, plus the Alpaca device
# that `conformance <url>` would set (SetAlpacaDevice), then the given properties. A settings version ConformU does not
# accept resets the file to defaults, and the row must fail then: check_pr_profile_run() finds no alerts, and a rotator
# move outlasts the default timeout.
write_settings() {
  python3 - "$port" "$@" <<'PY'
import json
import sys
port, path, device_type = int(sys.argv[1]), sys.argv[2], sys.argv[3]
settings = {
    "SettingsCompatibilityVersion": 1,
    "DeviceTechnology": "Alpaca",
    "DeviceType": device_type,
    "AlpacaDevice": {
        "ServiceType": "Http", "ServerName": "127.0.0.1", "IpAddress": "127.0.0.1", "IpPort": port,
        "InterfaceVersion": 1, "AscomDeviceType": device_type, "AlpacaDeviceNumber": 0,
    },
    "AllowConnectedTrueAfterDisconnect": False, "DisplayMethodCalls": False, "Debug": False,
    "TraceDiscovery": False, "TraceAlpacaCalls": False, "TestProperties": True, "TestMethods": True,
    "TelescopeFirstUseTests": True, "TestSideOfPierRead": True, "TestSideOfPierWrite": True,
    "TelescopeExtendedMoveAxisTests": True, "TelescopeExtendedSiteTests": True,
    "CameraFirstUseTests": True, "CameraTestImageArrayVariant": True, "DomeOpenShutter": True,
    "SwitchEnableSet": True, "SwitchTestOffsets": True,
    "TelescopeExtendedRateOffsetTests": True, "TelescopeExtendedPulseGuideTests": True,
    "AlpacaConfiguration": {"ProtocolShowSuccessResponses": False},
}
for override in sys.argv[4:]:
    name, value = override.split("=", 1)
    settings[name] = json.loads(value)
with open(path, "w", encoding="utf-8") as fh:
    json.dump(settings, fh, indent=2)
PY
}

# write_report <report> <first line> <raw ConformU log>
write_report() {
  {
    echo "$2"
    [ -f "$3" ] && cat "$3"
  } >"$1"
}

# check_report <checker function> <argument>...
# Runs that function of scripts/check_conformu_reports.py, prints its findings, fails when there is one.
check_report() {
  python3 - "$@" <<'PY'
import sys
sys.path.insert(0, "scripts")
import check_conformu_reports as c
failures = getattr(c, sys.argv[1])(*sys.argv[2:])
for f in failures:
    print(f, file=sys.stderr)
sys.exit(1 if failures else 0)
PY
}

# One run-list row: start the server on its fake, register device 0, run ConformU's conformance test and then its
# Alpaca protocol check, write and check both reports.
run_row() {
  local vendor="$1" device_type="$2" fake_header="$3" report_path="$4"
  local row_dir description raw report status=0 row_failed=0
  row_dir="$out_dir/$(dirname "${report_path#AlpacaCore/conformu/}")"
  report="$out_dir/${report_path#AlpacaCore/conformu/}"
  mkdir -p "$row_dir"
  if ! description="$("$server_bin" --describe "$vendor" "$device_type" "$fake_header")"; then
    echo "fake_conformu_server has no host for $vendor $device_type ($fake_header)" >&2
    return 1
  fi

  # Own working directory: the router reads and writes config/registered_devices.json.
  work="$(mktemp -d)"
  (cd "$work" && exec "$server_bin" "$port" "$vendor" "$device_type" "$fake_header") >"$row_dir/server.log" 2>&1 &
  server_pid=$!

  local ready=0
  for _ in $(seq 1 50); do
    if curl -fsS "$base/management/apiversions" >/dev/null 2>&1; then
      ready=1
      break
    fi
    sleep 0.2
  done
  if [ "$ready" -ne 1 ]; then
    echo "fake server for $vendor $device_type ($fake_header) did not start" >&2
    stop_server
    return 1
  fi

  # run_row runs under `if !`, where set -e does not apply: a failed registration stops the row here, not after a
  # ConformU run against a device that does not exist.
  if ! curl -fsS -X POST -H 'Content-Type: application/json' \
      -d "{\"vendor\":\"${vendor}-fake\",\"deviceType\":\"${device_type}\",\"deviceNumber\":0}" \
      "$base/management/v1/configuredevice" | tee "$row_dir/register.json"; then
    echo "registering ${vendor}-fake $device_type 0 failed" >&2
    stop_server
    return 1
  fi
  echo

  # Start the CGX fakes the way an operator commissions a bare mount. The motion guard requires a home reference.
  case "$vendor/$device_type/$fake_header" in
    celestron/telescope/fake_celestron_cgx_mount.h|celestron/telescope/fake_celestron_aux_tcp_adapter.h)
      local command data
      for command in connected findhome; do
        data=ClientID=1
        if [ "$command" = connected ]; then data=Connected=true; fi
        if ! curl -fsS --max-time 150 -X PUT -d "$data" "$base/api/v1/telescope/0/$command" \
          | tee "$row_dir/setup-$command.json" \
          | python3 -c 'import json,sys; sys.exit(json.load(sys.stdin)["ErrorNumber"] != 0)'; then
          echo "CGX fake commissioning failed at $command ($fake_header)" >&2
          stop_server
          return 1
        fi
      done
      ;;
  esac

  raw="$row_dir/conformu-raw.txt"
  local settings="$row_dir/conformu-settings.json" results="$row_dir/conformu-results.json"
  local pr_run=0 header="FAKE REPORT: ConformU against ${description}, not hardware. Not hardware validation."
  if [ "$profile" = pr ] && [ "$device_type" = telescope ]; then
    pr_run=1
    header="$header PR profile: the extended rate-offset and pulse-guide tests are off, so this is not a full ConformU test."
    # The two tests whose HA -9/-3/+3/+9 repeats take most of a telescope run.
    write_settings "$settings" Telescope TelescopeExtendedRateOffsetTests=false TelescopeExtendedPulseGuideTests=false
    "$conformu_bin" conformance-settings -s "$settings" -r "$results" -n "$raw" \
      >"$row_dir/conformu-stdout.log" 2>&1 || status=$?
  elif [ "$vendor/$device_type" = wandererastro/rotator ]; then
    # The driver keeps the cables within 185 degrees of the unit's zero, so one of ConformU's 90 degree steps goes the
    # other way round: 270 degrees, about 65 s at the unit's 240 ms per degree. ConformU waits 60 s by default. 120 s
    # covers a full turn (86 s).
    local timeout_s=120
    header="$header Full ConformU test with its rotator timeout set to ${timeout_s} s (the default is 60 s)."
    write_settings "$settings" Rotator "RotatorTimeout=${timeout_s}"
    "$conformu_bin" conformance-settings -s "$settings" -r "$results" -n "$raw" \
      >"$row_dir/conformu-stdout.log" 2>&1 || status=$?
  else
    "$conformu_bin" conformance "$base/api/v1/${device_type}/0" -n "$raw" >"$row_dir/conformu-stdout.log" 2>&1 || status=$?
  fi
  write_report "$report" "$header" "$raw"

  # The protocol check runs whatever the conformance result was, so one job shows both. It is the same in both profiles,
  # so its report never names the PR profile.
  local protocol_raw="$row_dir/conformu-protocol-raw.txt" protocol_report="${report%.txt}-protocol.txt"
  local protocol_header="FAKE REPORT: ConformU Alpaca protocol check against ${description}, not hardware. Not hardware validation."
  local protocol_status=0 started=$SECONDS
  if [ "$device_type" = covercalibrator ]; then
    # ConformU waits StandardResponseTimeout (10 s by default) for a cover to stop, and real covers take up to 21 s to
    # open (the hardware reports under AlpacaCore/conformu/), so a correct driver fails with the default.
    local response_timeout_s=30 protocol_settings="$row_dir/conformu-protocol-settings.json"
    protocol_header="$protocol_header ConformU response timeout set to ${response_timeout_s} s (the default is 10 s)."
    write_settings "$protocol_settings" CoverCalibrator \
      "AlpacaConfiguration={\"ProtocolShowSuccessResponses\": false, \"StandardResponseTimeout\": ${response_timeout_s}}"
    "$conformu_bin" alpacaprotocol-settings -s "$protocol_settings" -n "$protocol_raw" \
      >"$row_dir/conformu-protocol-stdout.log" 2>&1 || protocol_status=$?
  else
    "$conformu_bin" alpacaprotocol "$base/api/v1/${device_type}/0" -n "$protocol_raw" \
      >"$row_dir/conformu-protocol-stdout.log" 2>&1 || protocol_status=$?
  fi
  echo "ConformU protocol check: $((SECONDS - started)) s, exit status $protocol_status"
  stop_server
  # The server exits 0 on SIGTERM; 143 is a SIGTERM that it did not handle. Any other status is a crash, in the run or
  # at exit (#4305).
  if [ "$server_status" -ne 0 ] && [ "$server_status" -ne 143 ]; then
    echo "The fake server for $vendor $device_type ($fake_header) ended with status $server_status. Its last lines:" >&2
    tail -n 5 "$row_dir/server.log" >&2
    row_failed=1
  fi
  write_report "$protocol_report" "$protocol_header" "$protocol_raw"

  if [ "$pr_run" -eq 1 ]; then
    # ConformU exits with its error + issue + configuration-alert count, and the two omitted tests are two alerts:
    # the results file, not the exit status, decides this run.
    echo "ConformU exited with status $status (PR profile: the two omitted tests count as alerts)" >&2
    check_report check_pr_profile_run "$report" "$results" || row_failed=1
  elif [ "$status" -ne 0 ]; then
    echo "ConformU exited with status $status for $vendor $device_type ($fake_header)" >&2
    row_failed=1
  else
    check_report check_text "$report" || row_failed=1
  fi
  if [ "$protocol_status" -ne 0 ]; then
    echo "The ConformU protocol check exited with status $protocol_status for $vendor $device_type ($fake_header)" >&2
    row_failed=1
  fi
  check_report check_text "$protocol_report" || row_failed=1
  return "$row_failed"
}

rows=0
failed=0
# The list is read on fd 3, so nothing a row runs can read it from stdin.
while IFS=$'\t' read -r vendor device_type fake_header status _slice report_path _reason <&3; do
  [ "$vendor" = "vendor" ] && continue  # the header
  case "$vendor" in "" | "#"*) continue ;; esac  # blank and comment lines, as check 30 skips them
  [ "$status" = "run" ] || continue
  [ -z "$only_row" ] || [ "$only_row" = "$vendor/$device_type/$fake_header" ] || continue
  rows=$((rows + 1))
  echo "== ConformU: $vendor $device_type over $fake_header -> $report_path"
  if ! run_row "$vendor" "$device_type" "$fake_header" "$report_path"; then
    failed=$((failed + 1))
  fi
done 3<"$run_list"

if [ "$rows" -eq 0 ]; then
  echo "no run rows${only_row:+ matching $only_row} in $run_list" >&2
  exit 1
fi
if [ "$failed" -ne 0 ]; then
  echo "$failed of $rows fake ConformU runs failed" >&2
  exit 1
fi
echo "$rows fake ConformU run(s) passed"
