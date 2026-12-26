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
# Runs the suite install helper (debian/alpacabridge-suite-install) and its units
# as they ship, except that the helper waits for a shorter time, under a real
# systemd, apt and dpkg, against a fake download server (docs/suite-install.md).
# Each case is a fresh container without a network. Needs docker. In CI it is
# the job in .github/workflows/suite-install.yml.
#
# Usage: scripts/tests/suite_install/run.sh [CASE...]
#   SUITE_SHARD=<i>/<n>: only every n-th case, from the i-th one
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${HERE}/../../.." && pwd)"
IMAGE=alpacabridge-suite-install-test
LOG=/var/log/alpacabridge-update/suite.log
BOX=""
failures=0

# On a busy host docker sometimes sees the end of a container too late, and refuses.
remove_box() { [ -z "${BOX}" ] || docker rm -f "${BOX}" >/dev/null || { sleep 10 && docker rm -f "${BOX}" >/dev/null; }; }
EVENTS="$(mktemp)"
trap 'remove_box; rm -f "${EVENTS}"; [ "${at_the_end:-}" = yes ] || echo "the test stopped in the middle"' EXIT
docker build -q -t "${IMAGE}:new" --target new "${HERE}" >/dev/null
docker build -q -t "${IMAGE}:complete" --target complete "${HERE}" >/dev/null
docker run --rm -v "${ROOT}:/repo:ro" "${IMAGE}:new" bash -c \
  'cd /repo && shellcheck -x debian/alpacabridge-suite-install scripts/tests/suite_install/*.sh'

box() { docker exec -i "${BOX}" "$@"; }
sh_box() { docker exec -i "${BOX}" bash -c "$1"; }
repo() { box ln -sfn "/t/repos/$1" /t/www/apt.openastro.net; }
suite_start() { # suite_start [--no-block]
  box systemctl start "$@" alpacabridge-suite.service 2>/dev/null || true
  [ "$#" -gt 0 ] || suite_wait
}
suite_wait() {
  local i
  for i in $(seq 400); do
    case "$(box systemctl is-active alpacabridge-suite.service || true)" in activating | deactivating) sleep 0.5 ;; *) return 0 ;; esac
  done
  echo "the unit still runs after ${i} polls"
}

check() { # check <what> <command...>
  local what="$1"
  shift
  if ! "$@"; then
    echo "  FAILED: ${what}"
    case_failed=1
  fi
}
result_is() { # result_is <success|code>
  local line
  line="$(sh_box "grep '^=== RESULT: ' ${LOG} || true")"
  echo "  ${line:-no result line}"
  if [ "$1" = success ]; then [[ "${line}" == "=== RESULT: success "* ]]; else [[ "${line}" == *" code=$1 "* ]]; fi
}
step_is() { [ "$(sh_box "sed -n 's/^=== STEP: \([a-z]*\) .*/\1/p' ${LOG} | tail -n 1")" = "$1" ]; }
has() { [ "$(sh_box "dpkg-query -W -f='\${db:Status-Status} \${Version}' $1 2>/dev/null || true")" = "installed $2" ]; }
lacks() { [ -z "$(sh_box "dpkg-query -W -f='\${Version}' $1 2>/dev/null || true")" ]; }
nothing_changed() { lacks openastroara-server && lacks openastro-guider && has alpacabridge 7.1.0 && same_bridge; }
same_bridge() { [ "$(box systemctl show --value -p MainPID alpacabridge.service)" = "${bridge_pid}" ]; }
log_has() { sh_box "grep -q -- '$1' ${LOG}"; }
running() { [ "$(box systemctl is-active "$1" || true)" = active ]; }
all_installed() {
  has alpacabridge 7.1.0 && has openastroara-server 0.9.0 && has openastro-guider 3.1.0 && same_bridge &&
    running openastroara-server && running openastro-guider
}

# shellcheck source=scripts/tests/suite_install/update_cases.sh
source "${HERE}/update_cases.sh"

# --- the cases: the first install -----------------------------------------------
case_fresh_install() {
  suite_start
  check "result" result_is success
  check "all three parts run, AlpacaBridge untouched" all_installed
  check "the Debian lists were refreshed only when needed" log_has "refreshing every package list"
  check "no .deb is left behind" sh_box '! ls /var/cache/apt/archives/*.deb 2>/dev/null'
}
case_one_part_missing() {
  sh_box "apt-get update -qq && apt-get install -y -qq openastro-guider >/dev/null 2>&1"
  suite_start
  check "result" result_is success
  check "all three parts run" all_installed
  check "only one part was missing" log_has "=== missing: openastroara-server\$"
  check "the Debian lists were not fetched again" sh_box "! grep -q 'refreshing every' ${LOG}"
}
case_nothing_missing() {
  suite_start
  sh_box "systemctl stop openastroara-server.service"
  suite_start
  check "result" result_is success
  check "a stopped part runs again" all_installed
  check "nothing was missing" log_has "=== missing: nothing"
}
case_a_newer_bridge_is_installed_too() {
  repo newer
  suite_start
  check "result" result_is success
  check "AlpacaBridge has its new version" versions_are 7.2.0 3.1.0 0.9.0
  check "AlpacaBridge came first, Ara Server last" order_is "configure alpacabridge 7.2.0" "configure openastro-guider 3.1.0" \
    "configure openastroara-server 0.9.0"
}
case_not_on_server() {
  repo no-server
  suite_start
  check "result" result_is not_on_server
  check "nothing changed" nothing_changed
}
case_server_too_old() {
  repo old-server
  suite_start
  check "result" result_is not_on_server
  check "nothing changed" nothing_changed
}
case_no_internet() {
  sh_box "echo '127.0.0.1 localhost' >/etc/hosts"
  suite_start
  check "result" result_is no_internet
  check "nothing changed" nothing_changed
}
case_server_down() {
  sh_box "systemctl stop fake-download-server; python3 -m http.server --bind 127.0.0.1 80 >/dev/null 2>&1 & sleep 1"
  suite_start
  check "result" result_is server_unreachable
  check "nothing changed" nothing_changed
}
case_unsigned_repository() {
  sh_box "rm /t/repos/base/dists/trixie/InRelease"
  suite_start
  check "result" result_is server_unreachable
  check "nothing changed" nothing_changed
}
case_clock_wrong_certificate() {
  sh_box "cp /t/tls/future.pem /t/tls/server.pem; cp /t/tls/future.key /t/tls/server.key; echo 26000000 >/t/date-offset; systemctl restart fake-download-server; sleep 1"
  suite_start
  check "result" result_is clock_wrong
  check "nothing changed" nothing_changed
}
case_clock_wrong_release() {
  repo future
  suite_start
  check "result" result_is clock_wrong
  check "nothing changed" nothing_changed
}
case_debian_server_down() {
  # A new image has no Debian lists, so the parts cannot be installed without them.
  sh_box "printf '127.0.0.1 localhost apt.openastro.net\n127.0.0.2 deb.debian.org\n' >/etc/hosts"
  suite_start
  check "result" result_is server_unreachable
  check "nothing changed" nothing_changed
}
case_debian_clock_wrong() {
  box ln -sfn /t/repos/debian-future /t/www/deb.debian.org
  suite_start
  check "result" result_is clock_wrong
  check "nothing changed" nothing_changed
}
small_var() { # small_var <kB>: /var on a disk of its own that has so much left
  sh_box "cp -a /var /t/var && mount -t tmpfs -o size=300m tmpfs /var && cp -a /t/var/. /var/
    dd if=/dev/zero of=/var/fill bs=4k 2>/dev/null; truncate -s -$1K /var/fill"
}
case_disk_nearly_full() {
  small_var 1000
  suite_start
  check "result" result_is not_enough_space
  check "nothing changed" nothing_changed
  check "it stopped before the package lists" sh_box "! grep -q 'https://apt.openastro.net' ${LOG}"
}
case_disk_full() {
  # Not one line fits into the transcript: the daemon has only the unit's state and the free space to go by.
  small_var 0
  suite_start
  check "the unit failed" sh_box "[ \"\$(systemctl show --value -p ActiveState alpacabridge-suite.service)\" = failed ]"
  check "the transcript is empty" sh_box "[ -e ${LOG} ] && [ ! -s ${LOG} ]"
  check "nothing changed" nothing_changed
}
case_package_lists_do_not_fit() {
  # Stands for lists that need more than the room the helper asks for first.
  sh_box "mount -t tmpfs -o size=4k tmpfs /var/lib/apt/lists"
  suite_start
  check "result" result_is not_enough_space
  check "nothing changed" nothing_changed
}
case_low_disk() {
  repo too-big
  suite_start
  check "result" result_is not_enough_space
  check "nothing changed" nothing_changed
}
case_apt_removes_something() {
  sh_box "dpkg -i /t/repos/local/pool/old-guider_*.deb >/dev/null"
  repo removes
  suite_start
  check "result" result_is apt_refused
  check "nothing changed" nothing_changed
  check "the old package is still there" has old-guider 1.0
}
case_apt_touches_a_kernel() {
  repo kernel
  suite_start
  check "result" result_is apt_refused
  check "nothing changed" nothing_changed
}
case_a_new_part_needs_the_newer_bridge() {
  repo needs-newer
  suite_start
  check "result" result_is success
  check "AlpacaBridge has its new version" versions_are 7.2.0 3.1.0 0.9.0
}
case_service_does_not_start() {
  repo dead
  suite_start
  check "result" result_is start_failed
  check "it stopped at verify" step_is verify
  # The second tap: the packages are there, the service works now.
  sh_box "dpkg-deb -x /t/repos/base/pool/openastroara-server_*.deb /t/good
    cp /t/good/usr/share/openastroara-server/daemon.py /usr/share/openastroara-server/daemon.py"
  suite_start
  check "a second run repairs it" result_is success
}
case_second_start_while_one_runs() {
  sh_box "echo 4 >/t/deb-delay"
  suite_start --no-block
  sleep 2
  suite_start --no-block
  suite_wait
  check "result" result_is success
  check "all three parts run" all_installed
  check "one run only" sh_box "[ \"\$(journalctl -u alpacabridge-suite.service | grep -c 'Starting ')\" = 1 ]"
}
case_other_update_running() {
  sh_box "printf '[Service]\nType=oneshot\nExecStart=/bin/sleep 60\n' >/etc/systemd/system/openastroara-update@.service; systemctl daemon-reload; systemctl start --no-block openastroara-update@1.service; sleep 1"
  suite_start
  check "result" result_is other_update_running
  check "nothing changed" nothing_changed
}
case_rig_starts_to_work_during_the_download() {
  sh_box "echo '{\"Value\":{\"BlockedCode\":\"busy\"}}' >/t/6800.json"
  suite_start
  check "result" result_is busy
  check "it stopped at prepare" step_is prepare
  check "nothing changed" nothing_changed
}
case_bridge_does_not_say_what_the_rig_does() {
  sh_box "echo 12 >/t/6800-delay"
  suite_start
  check "result of an answer that takes too long" result_is busy
  check "it stopped at prepare" step_is prepare
  check "nothing changed" nothing_changed
  sh_box "echo 0 >/t/6800-delay; echo '{\"ErrorNumber\":1280,\"ErrorMessage\":\"internal\"}' >/t/6800.json"
  suite_start
  check "result of an error" result_is busy
  check "nothing changed" nothing_changed
}
case_bridge_is_stopped() {
  # Then no rig works through it, and nothing would ever answer.
  sh_box "systemctl stop alpacabridge.service"
  suite_start
  check "result" result_is success
  check "all three services run" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastroara-server && systemctl is-active -q openastro-guider"
}
case_stale_debian_lists() {
  sh_box "apt-get update -qq"
  box ln -sfn /t/repos/debian-later /t/www/deb.debian.org
  suite_start
  check "result" result_is success
  check "all three parts run" all_installed
}
case_stopped_during_the_download() {
  sh_box "echo 30 >/t/deb-delay"
  suite_start --no-block
  sleep 4
  check "a stop ends it at once" sh_box "timeout 8 systemctl stop alpacabridge-suite.service"
  check "result" result_is interrupted
  check "nothing changed" nothing_changed
}
case_other_sources_and_the_beta_source() {
  # What the channel switch writes, a turned-off entry and a source that never answers.
  sh_box "printf '%s\n' 'Types: deb' 'URIs: https://apt.openastro.net' 'Suites: trixie' 'Components: beta' 'Architectures: arm64' \
      'Signed-By: /usr/share/keyrings/openastro-archive-keyring.gpg' >/etc/apt/sources.list.d/alpacabridge-beta.sources
    printf '%s\n' 'Enabled: no' 'Types: deb' 'URIs: https://apt.openastro.net/old' 'Suites: bookworm' 'Components: main' >/etc/apt/sources.list.d/off.sources
    echo 'deb http://broken.invalid/debian trixie main' >/etc/apt/sources.list.d/broken.list"
  suite_start
  check "result" result_is success
  check "all three parts run" all_installed
  check "the beta source was refreshed" log_has "https://apt.openastro.net trixie/beta"
}
case_no_openastro_source() {
  sh_box "rm /etc/apt/sources.list.d/openastro.list"
  suite_start
  check "result" result_is internal
  check "nothing changed" nothing_changed
}
another_package_tool_works() { sh_box "package-tool $1 >/dev/null 2>&1 & sleep 0.5"; } # for so many seconds
case_another_apt_is_working() {
  another_package_tool_works 8
  suite_start
  check "result" result_is success
  check "it waited" log_has "another package tool is working, waiting (1)"
  check "all three parts run" all_installed
}
# A foreign package that was cut off while dpkg configured it. Its script tells when dpkg goes on with it.
cut_off_package() { sh_box "SYSTEMD_OFFLINE=1 dpkg --unpack /t/repos/cut-off/pool/other-package_*.deb >/dev/null && rm -f /t/events"; }
still_cut_off() { sh_box "dpkg --audit | grep -q other-package && ! grep -q 'configure other-package' /t/events 2>/dev/null"; }
case_a_cut_off_package_is_finished_when_the_rig_is_free() {
  cut_off_package
  suite_start
  check "result" result_is success
  check "all three parts run" all_installed
  check "the rig was asked before dpkg went on" order_is "asked 6800" "configure other-package 1.0"
  check "in the step check" log_order_is "=== STEP: check" "=== AlpacaBridge says" "=== an earlier installation was cut off" "=== STEP: download"
  check "the package is whole" sh_box "[ -z \"\$(dpkg --audit)\" ]"
}
case_a_cut_off_package_waits_while_the_rig_works() {
  cut_off_package
  local code
  for code in busy tracking; do
    sh_box "echo '{\"Value\":{\"BlockedCode\":\"${code}\"}}' >/t/6800.json"
    suite_start
    check "result" result_is "${code}"
    check "it stopped at check" step_is check
    check "dpkg did not go on" still_cut_off
    check "nothing changed" nothing_changed
  done
}
case_a_cut_off_package_waits_for_free_space() {
  cut_off_package
  small_var 1000
  suite_start
  check "result" result_is not_enough_space
  check "dpkg did not go on" still_cut_off
  check "nothing changed" nothing_changed
}
case_a_cut_off_package_waits_for_another_package_tool() {
  cut_off_package
  another_package_tool_works 8
  suite_start
  check "result" result_is success
  check "it waited, and asked the rig again before dpkg went on" log_order_is "=== AlpacaBridge says" "dpkg: error: dpkg frontend lock was locked by" \
    "=== AlpacaBridge says" "Setting up other-package" "=== STEP: download"
  check "all three parts run" all_installed
}
case_a_cut_off_package_and_a_package_tool_that_does_not_end() {
  cut_off_package
  another_package_tool_works 100
  suite_start
  check "result" result_is other_update_running
  check "it stopped at check" step_is check
  check "dpkg did not go on" still_cut_off
  check "nothing changed" nothing_changed
}
case_dpkg_was_cut_off_when_every_package_was_done() {
  # dpkg had written its last note and not yet taken it into its list: no package is unfinished, and apt does nothing.
  sh_box "awk -v RS= '\$2 == \"alpacabridge\"' /var/lib/dpkg/status >/var/lib/dpkg/updates/0000"
  check "no package is unfinished" sh_box "[ -z \"\$(dpkg --audit)\" ]"
  suite_start
  check "result" result_is success
  check "all three parts run" all_installed
}
wait_for_slow_script() { sh_box "for i in \$(seq 600); do [ -e /t/once ] && break; sleep 0.1; done"; }
case_stopped_during_the_install() {
  repo slow
  suite_start --no-block
  wait_for_slow_script
  box systemctl stop alpacabridge-suite.service
  check "result" result_is interrupted
  check "dpkg was allowed to finish" all_installed
}
case_killed_during_the_install() {
  # Stands for a power cut: SIGKILL while dpkg configures a package.
  repo slow
  suite_start --no-block
  wait_for_slow_script
  box systemctl kill -s KILL --kill-whom=all alpacabridge-suite.service
  sleep 1
  check "no result line" sh_box "! grep -q RESULT ${LOG}"
  check "dpkg was cut off" sh_box "dpkg --audit | grep -q ."
  suite_start
  check "a second run finishes it" result_is success
  check "all three parts run" all_installed
}
case_killed_during_the_unpack() {
  repo slow-unpack
  suite_start --no-block
  wait_for_slow_script
  box systemctl kill -s KILL --kill-whom=all alpacabridge-suite.service
  sleep 1
  check "no result line" sh_box "! grep -q RESULT ${LOG}"
  suite_start
  check "a second run finishes it" result_is success
  check "all three parts run" all_installed
}

cases=("$@")
if [ "${#cases[@]}" -eq 0 ]; then
  shard="${SUITE_SHARD:-1/1}"
  mapfile -t cases < <(declare -F | sed -n 's/^declare -f case_//p' | awk -v i="${shard%/*}" -v n="${shard#*/}" 'NR % n == i % n')
fi
for name in "${cases[@]}"; do
  echo "== ${name}"
  case_failed=0
  host=new
  [[ "${name}" != update_* ]] || host=complete
  options=()
  [[ "${name}" != *_with_the_log_in_memory ]] || options=(--tmpfs /var/log)
  BOX="$(docker run -d --privileged --cgroupns=private --network none --tmpfs /run --tmpfs /tmp "${options[@]}" \
    --add-host apt.openastro.net:127.0.0.1 --add-host deb.debian.org:127.0.0.1 -v "${ROOT}:/repo:ro" "${IMAGE}:${host}")"
  # As debian/rules installs them; test_suite_install compares the two.
  sh_box "for i in \$(seq 600); do systemctl is-active -q fake-download-server 2>/dev/null && systemctl is-active -q alpacabridge && exit 0; sleep 0.1; done
    echo '  the services of this container did not start'; exit 1"
  sh_box "install -D -m 755 /repo/debian/alpacabridge-suite-install /usr/libexec/alpacabridge/suite-install
    sed -i 's/^HEALTH_WAIT=90$/HEALTH_WAIT=8/; s/^SERVER_WAIT=30$/SERVER_WAIT=10/; s/^DPKG_LOCK_WAIT=300$/DPKG_LOCK_WAIT=12/' /usr/libexec/alpacabridge/suite-install
    install -m 644 /repo/debian/alpacabridge-suite.service /repo/debian/alpacabridge-suite-repair.service /usr/lib/systemd/system/
    mkdir -p /usr/lib/systemd/system/multi-user.target.wants
    ln -s ../alpacabridge-suite-repair.service /usr/lib/systemd/system/multi-user.target.wants/ && systemctl daemon-reload"
  bridge_pid="$(box systemctl show --value -p MainPID alpacabridge.service)"
  [ "${host}" = new ] || remember_the_host
  "case_${name}"
  if [ "${case_failed}" -ne 0 ]; then
    failures=$((failures + 1))
    echo "AlpacaBridge had process ${bridge_pid}, now $(box systemctl show --value -p MainPID alpacabridge.service || true)"
    sh_box "dpkg-query -W -f='\${Package} \${db:Status-Status} \${Version}\\n' alpacabridge openastroara-server openastro-guider 2>&1" || true
    sh_box "cat ${LOG}; cat /t/events; journalctl --no-pager -u alpacabridge-suite.service -u alpacabridge-suite-repair.service | tail -n 12" || true
  fi
  remove_box
  BOX=""
done
at_the_end=yes
echo "${#cases[@]} cases, ${failures} failed"
[ "${failures}" -eq 0 ]
