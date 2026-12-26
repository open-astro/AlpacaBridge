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
# shellcheck shell=bash
# The cases of run.sh, which sources this file, for a computer that has all three parts and the settings of a user
# (make_settings.sh): the update, the way back and the repair after a power cut.

versions_are() { has alpacabridge "$1" && has openastro-guider "$2" && has openastroara-server "$3"; }
all_run() { running alpacabridge && running openastro-guider && running openastroara-server; }
main_pids() { box systemctl show --value -p MainPID alpacabridge.service openastro-guider.service openastroara-server.service; }

# Every file that is a setting: owner, mode, time, content; and every directory and link with its owner and mode.
# Not what is on another disk that is mounted in there.
settings() {
  sh_box "cd / && find var/lib/alpacabridge etc/openastroara var/lib/openastroara var/lib/openastro-guider -xdev \
      \( -path var/lib/openastroara/frames -o -path var/lib/openastroara/logs -o -path var/lib/openastro-guider/PHD2 \) -prune -o \
      \( -type f -printf '%p %M %U:%G %T@ ' -exec sha256sum {} \; -o ! -type f -printf '%p %M %U:%G %l\n' \) | sort"
}
settings_before=""
pids_before=""
remember_the_host() {
  sh_box "for i in \$(seq 100); do systemctl is-active -q openastro-guider && systemctl is-active -q openastroara-server && break; sleep 0.1; done; sleep 1; rm -f /t/events"
  settings_before="$(settings)"
  pids_before="$(main_pids)"
}
same_settings() { diff <(echo "${settings_before}") <(settings); }
# What is no setting stays as the new version left it.
other_files_stay() { sh_box "grep -q 'of the user' /var/lib/openastroara/frames/night.fits && grep -q 'new version' /var/lib/openastroara/frames/night.fits"; }
untouched() { versions_are 7.1.0 3.1.0 0.9.0 && same_settings && [ "$(main_pids)" = "${pids_before}" ]; }
old_set_is_back() { versions_are 7.1.0 3.1.0 0.9.0 && same_settings && all_run; }
put_back_is() { # put_back_is <done|failed|none>
  local last
  last="$(sh_box "sed -n 's/^=== PUT BACK: \([a-z]*\) .*/\1/p' ${LOG} | tail -n 1")"
  [ "${last:-none}" = "$1" ]
}
# Nothing of the run is left but the last copy of the settings, for root alone.
state_is_tidy() {
  sh_box "[ \"\$(ls -A /var/lib/alpacabridge-suite | grep -v -x settings)\" = '' ] &&
    { [ ! -e /var/lib/alpacabridge-suite/settings ] || [ \"\$(stat -c '%U %a' /var/lib/alpacabridge-suite/settings)\" = 'root 700' ]; }"
}

# in_order <text> <line...>: the text has lines that begin so, in this order; others may be between them.
in_order() {
  awk 'BEGIN {n = ARGC - 1; for (i = 1; i <= n; ++i) {want[i] = ARGV[i]; ARGV[i] = ""}; at = 1}
    at <= n && index($0, want[at]) == 1 {++at}
    END {if (at <= n) {print "    not found in this order: " want[at]; exit 1}}' "$@"
}
events() { sh_box "cat /t/events 2>/dev/null || true"; }
order_is() { events | in_order "$@"; }
never() { ! events | grep -q -x -F -e "$1"; }
log_order_is() { sh_box "cat ${LOG}" | in_order "$@"; }

# --- a power cut ---
power_cut() {
  docker kill -s KILL "${BOX}" >/dev/null
  # Written while nothing runs: until the kill, a service that fails is started again and again.
  { docker cp -q "${BOX}:/t/events" - 2>/dev/null | tar -xO 2>/dev/null || true; echo "power cut"; } >"${EVENTS}"
  docker cp -q "${EVENTS}" "${BOX}:/t/events"
  docker start "${BOX}" >/dev/null
  wait_for_the_start
}
# The start of the computer is over, the repair included.
wait_for_the_start() {
  sh_box "for i in \$(seq 900); do case \"\$(systemctl is-system-running 2>/dev/null)\" in running | degraded) exit 0 ;; esac; sleep 0.1; done; systemctl list-jobs"
}
wait_for_the_hold() { sh_box "for i in \$(seq 1200); do [ -e /t/held ] && exit 0; sleep 0.1; done; echo '    never came to: ' \$(cat /t/hold 2>/dev/null); exit 1"; }
# cut_at <point>: an update that loses its power where a package script (make_repos.sh) or a tool holds.
cut_at() {
  sh_box "echo $1 >/t/hold"
  suite_start --no-block
  check "it came to $1" wait_for_the_hold
  power_cut
}
# hold_tool <name> <pattern> [after]: this tool, called by the helper with such arguments, holds, before or after its work.
hold_tool() {
  sh_box "cat >/usr/local/bin/$1; chmod 755 /usr/local/bin/$1" <<TOOL
#!/bin/bash
pattern='$2'
if [ ! -e /t/held ] && [[ "$1 \$*" == \$pattern ]]; then
  [ -z "${3:-}" ] || /usr/bin/$1 "\$@"
  touch /t/held
  exec sleep infinity
fi
exec /usr/bin/$1 "\$@"
TOOL
}
# before_tool <name> <pattern> <command>: the command runs once, right before the helper's first such call of this tool.
before_tool() {
  sh_box "cat >/usr/local/bin/$1; chmod 755 /usr/local/bin/$1; rm -f /t/before-$1" <<TOOL
#!/bin/bash
pattern='$2'
if [ ! -e /t/before-$1 ] && [[ "$1 \$*" == \$pattern ]]; then
  touch /t/before-$1
  { $3; } </dev/null >/dev/null 2>&1
fi
exec /usr/bin/$1 "\$@"
TOOL
}
# lock_before <tool> <pattern> <seconds>: another package tool works from then on, for so long.
lock_before() { before_tool "$1" "$2" "systemd-run --quiet --collect package-tool $3; sleep 0.5"; }
cut_when() { # cut_when <tool> <pattern> [after]
  hold_tool "$@"
  suite_start --no-block
  check "it came to $1 $2" wait_for_the_hold
  power_cut
}
went_back() { # went_back [code]
  check "result" result_is "${1:-interrupted}"
  check "the way back is told" put_back_is "done"
  check "the old set is back and runs" old_set_is_back
  check "nothing is left" state_is_tidy
}
# Nobody can use the rig before the repair is over: the first of the two that starts is the old Ara Guider.
the_guider_came_first() {
  events | awk '/^power cut/ {seen = 1; first = ""} seen && first == "" && /^start openastro/ {first = $0} END {exit first != "start openastro-guider 3.1.0"}'
}
went_back_after_the_cut() {
  went_back
  check "Ara Server started last" the_guider_came_first
}
nothing_to_go_back() {
  check "no result line" sh_box "! grep -q RESULT ${LOG}"
  check "nothing went back" put_back_is none
  check "the old set runs, and nobody touched it" old_set_is_back
}

# --- the update -----------------------------------------------------------------
case_update_all_three() {
  repo update
  suite_start
  check "result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "they run" all_run
  check "the settings are as they were" same_settings
  check "the result names them" log_has "RESULT: success .* Installed: AlpacaBridge 7.2.0, Ara Server 0.9.1, Ara Guider 3.1.1$"
  check "nothing went back" put_back_is none
  check "nothing is left" state_is_tidy
  # The rig is asked right before the first stop, and each part answers before the next one is touched.
  check "the order" order_is "asked 6800" "asked 5555" "stop openastroara-server 0.9.0" "stop openastro-guider 3.1.0" \
    "unpack alpacabridge 7.2.0" "configure alpacabridge 7.2.0" "start alpacabridge 7.2.0" \
    "unpack openastro-guider 3.1.1" "configure openastro-guider 3.1.1" "start openastro-guider 3.1.1" \
    "unpack openastroara-server 0.9.1" "configure openastroara-server 0.9.1" "start openastroara-server 0.9.1"
  check "each answered before the next one" log_order_is "=== STEP: install" "Setting up alpacabridge" "=== alpacabridge answers" \
    "Unpacking openastro-guider" "=== openastro-guider answers" "Unpacking openastroara-server" "=== STEP: start"
  check "the old Ara Server never came between" never "start openastroara-server 0.9.0"
}
case_update_one_part() {
  repo guider-only
  suite_start
  check "result" result_is success
  check "one new version" versions_are 7.1.0 3.1.1 0.9.0
  check "AlpacaBridge did not restart" same_bridge
  check "all three run" all_run
  check "the settings are as they were" same_settings
  check "Ara Server waited for Ara Guider" log_order_is "=== openastro-guider answers" "=== STEP: start"
  check "nothing is left" state_is_tidy
}
case_update_finds_nothing_newer() {
  suite_start
  check "result" result_is success
  check "nothing changed" untouched
}
case_update_keeps_a_part_that_is_newer() {
  sh_box "dpkg-deb -R /t/repos/update/pool/alpacabridge_7.2.0_*.deb /t/own && sed -i 's/^Version: .*/Version: 7.3.0~~own/' /t/own/DEBIAN/control &&
    dpkg-deb --build /t/own /t/own.deb >/dev/null && dpkg -i /t/own.deb >/dev/null 2>&1"
  repo update
  suite_start
  check "result" result_is success
  check "the other two are new" versions_are "7.3.0~~own" 3.1.1 0.9.1
}
case_update_and_a_missing_part() {
  sh_box "systemctl stop openastro-guider.service; dpkg --remove openastro-guider >/dev/null 2>&1"
  repo update
  suite_start
  check "result" result_is success
  check "all three are new" versions_are 7.2.0 3.1.1 0.9.1
}
case_update_second_start_while_one_runs() {
  repo update
  sh_box "echo 2 >/t/deb-delay"
  suite_start --no-block
  sleep 2
  suite_start --no-block
  suite_wait
  check "result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "one run only" sh_box "[ \"\$(journalctl -u alpacabridge-suite.service | grep -c 'Starting ')\" = 1 ]"
}
case_update_again_after_one_that_went_back() {
  repo server-dead
  suite_start
  check "the first result" result_is start_failed
  check "the old set is back" old_set_is_back
  repo update
  # Newer than the one before, so the server does not answer "not modified".
  sh_box "touch /t/repos/update/dists/trixie/*"
  suite_start
  check "the second result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "nothing is left" state_is_tidy
}

# --- why it does not start --------------------------------------------------------
says() { sh_box "echo '$2' >/t/$1.json"; }
refused() { # refused <code>
  suite_start
  check "result" result_is "$1"
  check "it stopped at prepare" step_is prepare
  check "nothing changed, nothing was stopped" untouched
}
case_update_waits_for_the_rig() {
  repo update
  says 6800 '{"Value":{"BlockedCode":"busy"}}'
  refused busy
  says 6800 '{"Value":{"BlockedCode":"tracking"}}'
  refused tracking
  # Something works and the mount tracks: that is busy.
  says 5555 '{"busy":true,"reason":"plan"}'
  refused busy
}
case_update_waits_for_ara_server() {
  repo update
  says 5555 '{"busy":true,"reason":"plan"}'
  refused busy
  says 5555 '{"busy":true,"reason":"tracking"}'
  refused tracking
  # One from before the question existed answers 404, and one that hangs says nothing.
  says 5555 'not found'
  refused busy
  says 5555 '{"busy":false,"reason":null}'
  sh_box "echo 12 >/t/5555-delay"
  refused busy
}
case_update_asks_on_the_port_of_ara_server() {
  repo update
  sh_box "echo 'OPENASTROARA_PORT=\"5600\"' >/etc/openastroara/server.env
    sed 's/5555), Handler/5600), Handler/' -i /usr/share/openastroara-server/daemon.py && systemctl restart openastroara-server && sleep 1"
  remember_the_host
  says 5555 '{"busy":true,"reason":"exposure"}'
  refused busy
}
case_update_the_rig_starts_to_work_during_the_download() {
  repo update
  sh_box "echo 2 >/t/deb-delay"
  suite_start --no-block
  sleep 3
  says 5555 '{"busy":true,"reason":"plan"}'
  suite_wait
  check "result" result_is busy
  check "it stopped at prepare" step_is prepare
  check "nothing changed, nothing was stopped" untouched
}
case_update_when_ara_server_is_stopped() {
  repo update
  sh_box "systemctl stop openastroara-server.service"
  suite_start
  check "result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "it was asked again for a while" sh_box "[ \"\$(grep -c 'Ara Server says refused' ${LOG})\" -ge 3 ]"
}
case_update_another_updater_starts_during_the_download() {
  repo update
  sh_box "printf '[Service]\nType=oneshot\nExecStart=/bin/sleep 60\n' >/etc/systemd/system/openastroara-update@.service; systemctl daemon-reload; echo 2 >/t/deb-delay"
  suite_start --no-block
  sleep 3
  sh_box "systemctl start --no-block openastroara-update@1.service"
  suite_wait
  check "result" result_is other_update_running
  check "nothing changed" untouched
}
case_update_no_internet() {
  sh_box "echo '127.0.0.1 localhost' >/etc/hosts"
  suite_start
  check "result, so that nobody takes it for an update" result_is no_internet
  check "nothing changed" untouched
  # A part that does not run is started all the same.
  sh_box "systemctl stop openastro-guider.service"
  suite_start
  check "result of the repair" result_is success
  check "all three run" all_run
}
case_update_not_enough_space_for_the_settings() {
  repo update
  # 60 MB of settings need twice that, and 200 MB must stay free.
  small_var 270000
  sh_box "head -c 20M /dev/zero >/var/lib/openastroara/big; head -c 40M /dev/zero >/var/lib/openastro-guider/big"
  remember_the_host
  suite_start
  check "result" result_is not_enough_space
  check "nothing changed" untouched
  check "the settings were counted" log_has "=== the settings need 12[0-9]* kB"
}
case_update_the_disk_fills_up_while_the_settings_are_saved() {
  repo update
  # shellcheck disable=SC2016 # for the shell in the box
  sh_box 'mkdir -p /var/lib/alpacabridge-suite && mount -t tmpfs -o size=1m tmpfs /var/lib/alpacabridge-suite
    head -c 2M /dev/zero >/var/lib/openastroara/big'
  remember_the_host
  suite_start
  check "result" result_is not_enough_space
  check "it stopped at prepare" step_is prepare
  check "the old set runs, with its settings" old_set_is_back
  check "nothing went back" put_back_is none
}
case_update_not_one_after_the_other() {
  repo together
  suite_start
  check "result" result_is apt_refused
  check "nothing changed" untouched
}
case_update_a_missing_part_is_not_brought_in_early() {
  sh_box "systemctl stop openastroara-server.service; dpkg --remove openastroara-server >/dev/null 2>&1"
  repo brings-server
  remember_the_host
  suite_start
  check "result" result_is apt_refused
  check "nothing changed" sh_box "[ ! -e /t/events ] || ! grep -q -E 'stop|unpack' /t/events"
  check "the others still run" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastro-guider"
}
case_update_settings_in_another_place() {
  repo update
  sh_box "echo OPENASTROARA_PROFILE_DIR=/srv/ara >>/etc/openastroara/server.env"
  remember_the_host
  suite_start
  check "result" result_is internal
  check "nothing changed" untouched
  # The other way to set it: somebody edited the service.
  sh_box "sed -i /PROFILE_DIR/d /etc/openastroara/server.env; mkdir -p /etc/systemd/system/openastroara-server.service.d
    printf '[Service]\nEnvironment=\"OPENASTROARA_PROFILE_DIR=/srv/my ara\" X=1\n' >/etc/systemd/system/openastroara-server.service.d/x.conf
    systemctl daemon-reload; systemctl restart openastroara-server"
  remember_the_host
  suite_start
  check "result with a drop-in" result_is internal
  check "nothing changed with a drop-in" untouched
}
case_update_a_foreign_package_cannot_be_set_up() {
  sh_box "dpkg -i /t/repos/local/pool/broken-package_*.deb >/dev/null 2>&1 || true"
  # It is not in the way of a start that needs no apt.
  sh_box "systemctl stop openastro-guider.service"
  suite_start
  check "result with nothing to install" result_is success
  check "all three run" all_run
  repo update
  sh_box "touch /t/repos/update/dists/trixie/*"
  remember_the_host
  suite_start
  check "result" result_is apt_refused
  check "it stopped at check, nothing was stopped" step_is check
  check "it names the package" log_has "RESULT: .* broken-package "
  check "nothing changed" untouched
}
case_update_a_half_installed_part_cannot_be_removed() {
  sh_box "systemctl stop openastro-guider.service; dpkg --remove openastro-guider >/dev/null 2>&1"
  repo guider-script-fails
  suite_start
  sh_box "printf '#!/bin/sh\nexit 1\n' >/var/lib/dpkg/info/openastro-guider.prerm && chmod 755 /var/lib/dpkg/info/openastro-guider.prerm"
  repo update
  sh_box "touch /t/repos/update/dists/trixie/*"
  remember_the_host
  suite_start
  check "result" result_is apt_refused
  check "it says why" log_has "RESULT: .*What an earlier installation left of Ara Guider"
  check "the two others did not change" sh_box "[ \"\$(dpkg-query -W -f='\${Version} ' alpacabridge openastroara-server)\" = '7.1.0 0.9.0 ' ]"
  check "and run" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastroara-server"
}

case_update_a_half_installed_part_that_runs() {
  # A library that it needs is not there, so dpkg cannot finish it. The old program runs on all the same.
  sh_box "dpkg --remove --force-depends fake-debian-lib; dpkg --unpack /t/repos/base/pool/openastroara-server_*.deb; systemctl start openastroara-server; sleep 1; rm -f /t/events" >/dev/null 2>&1
  check "dpkg does not call it installed" sh_box "[ \"\$(dpkg-query -W -f='\${db:Status-Status}' openastroara-server)\" = unpacked ]"
  repo server-only
  suite_start
  check "result" result_is success
  check "the new version" versions_are 7.1.0 3.1.0 0.9.1
  check "it is what runs" order_is "stop openastroara-server 0.9.0" "start openastroara-server 0.9.1"
}
half_configured_guider() { # half_configured_guider [version]: its script fails, and it runs all the same
  sh_box "dpkg-deb -R /t/repos/base/pool/openastro-guider_*.deb /t/half && sed -i 's/^Version: .*/Version: ${1:-3.1.0}/' /t/half/DEBIAN/control &&
    printf '#!/bin/sh\nexit 1\n' >/t/half/DEBIAN/postinst && dpkg-deb --build /t/half /t/half.deb; dpkg -i /t/half.deb; systemctl start openastro-guider" >/dev/null 2>&1
  check "dpkg does not call it installed" sh_box "[ \"\$(dpkg-query -W -f='\${db:Status-Status}' openastro-guider)\" = half-configured ]"
  remember_the_host
}
case_update_a_half_configured_part_goes_back_too() {
  half_configured_guider
  goes_back bridge-dead start_failed
}
case_update_a_half_configured_part_without_an_old_package() {
  half_configured_guider '3.1.0~~own'
  repo bridge-dead
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is failed
  check "it names the part" log_has "RESULT: .* could not be put back completely: Ara Guider.$"
  check "the two others are back" sh_box "[ \"\$(dpkg-query -W -f='\${Version} ' alpacabridge openastroara-server)\" = '7.1.0 0.9.0 ' ] &&
    systemctl is-active -q alpacabridge && systemctl is-active -q openastroara-server"
}

# --- the way back -----------------------------------------------------------------
goes_back() { # goes_back <repo> <code>
  repo "$1"
  suite_start
  check "result" result_is "$2"
  check "the result says so" log_has "The old version is back.$"
  check "the way back is told" log_order_is "=== STEP:" "=== PUT BACK: running" "=== PUT BACK: done" "=== RESULT: failure"
  check "the old set is back and runs" old_set_is_back
  check "nothing is left" state_is_tidy
}
case_update_the_new_bridge_does_not_start() {
  goes_back bridge-dead start_failed
  check "it stopped at install" step_is install
  check "nothing else was touched" never "unpack openastro-guider 3.1.1"
  check "Ara Server started last" order_is "configure alpacabridge 7.1.0" "start alpacabridge 7.1.0" "start openastro-guider 3.1.0" "start openastroara-server 0.9.0"
}
case_update_the_new_guider_does_not_start() {
  goes_back guider-dead start_failed
  check "Ara Server was not touched" never "unpack openastroara-server 0.9.1"
  check "AlpacaBridge went back too" order_is "start alpacabridge 7.2.0" "configure alpacabridge 7.1.0" "start alpacabridge 7.1.0"
}
case_update_the_new_server_does_not_start() {
  goes_back server-dead start_failed
  check "it stopped at verify" step_is verify
  check "logs and frames were left alone" other_files_stay
  check "all three went back, Ara Server last" order_is "start openastroara-server 0.9.1" "configure alpacabridge 7.1.0" \
    "start alpacabridge 7.1.0" "start openastro-guider 3.1.0" "start openastroara-server 0.9.0"
}
case_update_one_part_that_does_not_start() {
  # Ara Guider alone was new; the settings of Ara Server go back with it.
  goes_back guider-only-dead start_failed
  check "AlpacaBridge ran all the time" same_bridge
}
case_update_a_package_script_fails() {
  # apt had to wait for the lock before, which is not the reason.
  lock_before apt-get '*openastro-guider=3.1.1*--no-download*' 4
  goes_back script-fails apt_refused
}
case_update_no_old_package() {
  repo no-old
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is failed
  check "the others are back" versions_are 7.1.0 3.1.0 0.9.1
  check "the settings of AlpacaBridge are back" sh_box "[ \"\$(cat /var/lib/alpacabridge/config/registered_devices.json)\" = '/var/lib/alpacabridge/config/registered_devices.json of the user' ]"
  check "it was said before the update" log_order_is "=== there is no old package of openastroara-server" "=== STEP: prepare"
}
case_update_old_package_from_the_cache_of_apt() {
  sh_box "cp /t/repos/base/pool/openastroara-server_0.9.0_*.deb /var/cache/apt/archives/"
  goes_back no-old start_failed
}
case_update_damaged_old_package_in_the_cache_of_apt() {
  sh_box "cd /t/repos/base/pool && for f in openastroara-server_*.deb; do head -c -100 \$f >/var/cache/apt/archives/\$f; done"
  check "its beginning still tells its version" sh_box "[ \"\$(dpkg-deb -f /var/cache/apt/archives/openastroara-server_*.deb Version)\" = 0.9.0 ]"
  repo no-old
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is failed
  check "it was not taken for a good one" log_order_is "=== there is no old package of openastroara-server" "=== STEP: prepare"
  check "the others are back" versions_are 7.1.0 3.1.0 0.9.1
}
case_update_no_old_bridge_and_its_script_fails() {
  # The old one still runs, and it is the way in.
  repo no-old-bridge
  suite_start
  check "result" result_is apt_refused
  check "the way back is told" put_back_is failed
  check "AlpacaBridge ran all the time" same_bridge
  check "all three run" all_run
  check "the settings are as they were" same_settings
  # dpkg does not call it installed now. A version that works comes over it.
  repo repaired-bridge
  suite_start
  check "the second result" result_is success
  check "the version that works" versions_are 7.2.1 3.1.0 0.9.0
  check "all three run it" all_run
  check "AlpacaBridge was never removed" sh_box "! grep -q '^Removing alpacabridge' ${LOG}"
}
case_update_no_old_bridge_and_the_new_guider_does_not_start() {
  repo no-old-bridge-guider-dead
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is failed
  check "Ara Guider is back" versions_are 7.2.0 3.1.0 0.9.0
  check "all three run" all_run
  check "the new AlpacaBridge ran on" sh_box "[ \"\$(grep -c '^start alpacabridge 7.2.0' /t/events)\" = 1 ]"
  check "with the settings that it has" sh_box "[ -e /var/lib/alpacabridge/added ]"
}
case_update_no_old_bridge_and_the_new_one_does_not_start() {
  repo no-old-bridge-dead
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is failed
  # The new version changes them again when it starts, so only the transcript tells it.
  check "its settings were put back" log_order_is "=== PUT BACK: running" "=== putting back /var/lib/alpacabridge"
  check "the two others run" sh_box "systemctl is-active -q openastro-guider && systemctl is-active -q openastroara-server"
}
case_update_no_old_guider_and_its_script_fails() {
  repo no-old-guider
  suite_start
  check "result" result_is apt_refused
  check "the way back is told" put_back_is failed
  check "all three run, whatever dpkg says" all_run
}
case_update_a_new_part_stays() {
  sh_box "systemctl stop openastro-guider.service; dpkg --remove openastro-guider >/dev/null 2>&1"
  repo server-dead
  suite_start
  check "result" result_is start_failed
  check "the way back is told" put_back_is "done"
  check "the part that was missing stays" versions_are 7.1.0 3.1.1 0.9.0
  check "all three run" all_run
}
case_update_settings_on_another_disk() {
  # Somebody moved the settings of Ara Server and left a link.
  sh_box "systemctl stop openastroara-server; mkdir -p /srv/disk && mount -t tmpfs tmpfs /srv/disk &&
    mv /var/lib/openastroara /srv/disk/ara && ln -s /srv/disk/ara /var/lib/openastroara && systemctl start openastroara-server"
  sh_box "cd /srv/disk/ara && find . -path ./frames -prune -o -path ./logs -prune -o -type f -printf '%p %M %U ' -exec sha256sum {} \; | sort >/t/before"
  remember_the_host
  goes_back server-dead start_failed
  check "the settings on the other disk are back" sh_box "cd /srv/disk/ara && [ -s /t/before ] &&
    find . -path ./frames -prune -o -path ./logs -prune -o -type f -printf '%p %M %U ' -exec sha256sum {} \; | sort | diff /t/before -"
}
case_update_disks_in_the_settings() {
  # One in the directory itself, with another one in it, and one deeper, beside files that go back.
  sh_box "cd /var/lib/openastroara && mkdir -p disk store/usb 'a memória' && echo old >store/notes.txt && chown -R openastroara: store && chmod 750 store &&
    mount -t tmpfs tmpfs disk && mkdir disk/inner && mount -t tmpfs tmpfs disk/inner && mount -t tmpfs tmpfs store/usb && mount -t tmpfs tmpfs 'a memória' &&
    echo mine | tee disk/frame disk/inner/frame store/usb/frame >'a memória/frame'"
  remember_the_host
  goes_back server-dead start_failed
  check "nobody emptied the disks" sh_box "cd /var/lib/openastroara && for d in disk disk/inner store/usb 'a memória'; do mountpoint -q \"\$d\" && grep -q mine \"\$d/frame\" || exit 1; done"
}
case_update_a_disk_that_is_mounted_during_the_way_back() {
  # As on a real computer, a service sees what is mounted after its start.
  sh_box "mount --make-rshared /; mkdir /var/lib/openastroara/late"
  remember_the_host
  repo server-dead
  # After the helper has read which disks there are.
  before_tool tar '*--extract*_var_lib_openastroara*' \
    "systemd-run --quiet --wait mount -t tmpfs tmpfs /var/lib/openastroara/late; systemd-run --quiet --wait cp /etc/hostname /var/lib/openastroara/late/frame"
  suite_start
  check "result" result_is start_failed
  check "nobody emptied the disk" sh_box "mountpoint -q /var/lib/openastroara/late && [ -s /var/lib/openastroara/late/frame ]"
  check "it is told that not everything went back" put_back_is failed
}
case_update_settings_of_a_bridge_that_did_not_change() {
  repo guider-only-dead
  sh_box "echo openastro-guider-3.1.1-postinst >/t/hold"
  suite_start --no-block
  check "it came to the script" wait_for_the_hold
  # AlpacaBridge runs, so somebody can use it.
  sh_box "echo changed meanwhile >/var/lib/alpacabridge/config/registered_devices.json; pkill -x sleep"
  suite_wait
  check "result" result_is start_failed
  check "the way back is told" put_back_is "done"
  check "the change is still there" sh_box "grep -q meanwhile /var/lib/alpacabridge/config/registered_devices.json"
  check "AlpacaBridge ran all the time" same_bridge
}
broken_guider() {
  sh_box "echo 'raise SystemExit(1)' >/usr/share/openastro-guider/daemon.py; systemctl restart openastro-guider.service; sleep 1"
}
case_update_goes_on_without_a_part_that_was_silent_before() {
  broken_guider
  repo server-only
  suite_start
  check "result" result_is start_failed
  # The app reads the part from the first words.
  check "it names the part first" log_has "RESULT: failure .* code=start_failed Ara Guider "
  check "nothing went back" put_back_is none
  check "the other one has its new version" versions_are 7.1.0 3.1.0 0.9.1
  check "Ara Server runs" running openastroara-server
  check "nothing is left" state_is_tidy
}
case_update_repairs_a_part_that_was_silent_before() {
  broken_guider
  repo update
  suite_start
  check "result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
}
case_update_restarts_a_part_that_hangs() {
  sh_box "touch /t/hang-5555; systemctl restart openastroara-server.service; sleep 1"
  suite_start
  check "result" result_is success
  check "it was asked whether the rig works" order_is "start openastroara-server 0.9.0" "asked 6800" "start openastroara-server 0.9.0"
  check "all three run" all_run
}
case_update_settings_cannot_go_back() {
  local try
  # The archive is damaged after it was written: tar says so on the way back.
  for try in 1 2; do
    repo server-dead
    sh_box "echo ${try} >/var/lib/openastro-guider/try; touch -d '+${try} min' /t/repos/server-dead/dists/trixie/*"
    before_tool systemctl 'systemctl stop alpacabridge.service' "truncate -s 700 /var/lib/alpacabridge-suite/settings/_var_lib_openastroara.tar"
    suite_start
    check "result" result_is start_failed
    check "the way back is told" put_back_is failed
    check "the old versions run" versions_are 7.1.0 3.1.0 0.9.0
    check "the settings that are there were left alone" sh_box "[ -s /var/lib/openastroara/openastroara.db ]"
  done
  # The next update does not replace them.
  sh_box "touch -d '+3 min' /t/repos/update/dists/trixie/*"
  repo update
  suite_start
  check "the next update" result_is success
  check "the archives of both are kept" sh_box "cd /var/lib/alpacabridge-suite && for try in 1 2; do
    for d in settings-not-restored-*; do tar -xOf \$d/_var_lib_openastro-guider.tar ./try; done | grep -q \$try || exit 1; done"
}

# --- another package tool holds dpkg's lock on the way back ---------------------------
wait_for_the_lock_out() { sh_box "for i in \$(seq 900); do grep -q 'was locked by' ${LOG} && exit 0; sleep 0.1; done; echo '    dpkg was never locked'; exit 1"; }
goes_back_while_another_package_tool_works() { # for so many seconds
  repo server-dead
  lock_before dpkg '*--force-downgrade*' "$1"
  suite_start --no-block
  check "dpkg was locked" wait_for_the_lock_out
  # The way in for every device, which asks how the update goes.
  check "AlpacaBridge answers while it waits" sh_box "python3 -c 'import urllib.request; urllib.request.urlopen(\"http://127.0.0.1:6800/management/apiversions\", timeout=5)'"
  suite_wait
}
# The way back failed for now, and what the next start needs is there. What can run does.
the_way_back_waits() { # the_way_back_waits <code>
  check "result" result_is "$1"
  check "the way back is told" put_back_is failed
  check "the next start can go on" sh_box "cd /var/lib/alpacabridge-suite && [ -e put-back ] && [ \"\$(ls old | wc -l)\" -ge 2 ]"
  check "one try, not one after the other" sh_box "sleep 2; ! systemctl is-active -q alpacabridge-suite-repair && [ \"\$(grep -c 'PUT BACK: running' ${LOG})\" = 1 ]"
}
# What somebody does with a rig that runs after that.
work_with_the_rig() { sh_box "cd /var/lib/openastroara && echo tonight | tee sequences/tonight.json profile.json >>openastroara.db"; }
the_work_is_there() { sh_box "cd /var/lib/openastroara && grep -q tonight sequences/tonight.json && grep -q tonight profile.json && grep -q tonight openastroara.db"; }
case_update_another_package_tool_works_on_the_way_back() {
  goes_back_while_another_package_tool_works 8
  check "result" result_is start_failed
  check "the way back is told" put_back_is "done"
  check "the old set is back and runs" old_set_is_back
  check "nothing is left" state_is_tidy
}
case_update_a_package_tool_that_does_not_end_on_the_way_back() {
  goes_back_while_another_package_tool_works 100
  the_way_back_waits start_failed
  check "what can run does" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastro-guider"
  sh_box "pkill -f package-tool"
  suite_start
  went_back start_failed
}
case_update_a_package_tool_that_does_not_end_and_every_part_runs() {
  repo update
  # From Ara Guider's turn on, so neither the update nor the way back gets the lock.
  lock_before apt-get '*openastro-guider=3.1.1*--no-download*' 100
  suite_start
  check "result" result_is other_update_running
  check "the way back is told" put_back_is failed
  check "it names the part" log_has "RESULT: .* could not be put back completely: AlpacaBridge.$"
  mixed_set_stays() {
    check "the versions" versions_are 7.2.0 3.1.0 0.9.0
    check "all three run" all_run
    check "the run is over" state_is_tidy
  }
  mixed_set_stays
  work_with_the_rig
  power_cut
  mixed_set_stays
  check "the work since is there" the_work_is_there
  suite_start
  check "the second press" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "the work is still there" the_work_is_there
}
case_update_a_silent_part_and_a_package_tool_that_does_not_end() {
  local first
  repo guider-dead
  lock_before dpkg '*--force-downgrade*' 100
  suite_start
  the_way_back_waits start_failed
  check "the two others run" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastroara-server"
  work_with_the_rig
  first="$(sh_box "head -n 1 ${LOG}")"
  power_cut
  check "the next start goes back" result_is start_failed
  # The first one has given its result.
  check "that is a run of its own" sh_box "! grep -q -F '${first}' ${LOG}"
  check "the way back is told" put_back_is "done"
  check "the old versions" versions_are 7.1.0 3.1.0 0.9.0
  check "all three run" all_run
  check "the settings of AlpacaBridge are back" sh_box "[ ! -e /var/lib/alpacabridge/added ]"
  check "Ara Server did not change, so the work since is there" the_work_is_there
  check "nothing is left" state_is_tidy
}
case_update_repaired_by_hand_after_the_way_back_was_locked_out() {
  repo server-dead
  lock_before dpkg '*--force-downgrade*' 100
  suite_start
  the_way_back_waits start_failed
  sh_box "pkill -f '[p]ackage-tool'; sleep 0.5; dpkg -i /t/repos/update/pool/openastroara-server_0.9.1_*.deb >/dev/null 2>&1"
  work_with_the_rig
  power_cut
  check "the versions stay" versions_are 7.2.0 3.1.1 0.9.1
  check "all three run" all_run
  check "the work since is there" the_work_is_there
  check "nothing is left" state_is_tidy
}

# --- a power cut at each step -------------------------------------------------------
case_update_cut_at_check() {
  repo changing
  cut_when apt-get '*--simulate*'
  nothing_to_go_back
}
case_update_cut_at_download() {
  repo changing
  cut_when apt-get '*download openastro*'
  nothing_to_go_back
}
case_update_cut_at_prepare() {
  # In the middle of the backup: the part of an archive that is there is never used.
  repo changing
  cut_when tar '*--create*_etc_openastroara*'
  nothing_to_go_back
  suite_start
  check "a second run updates" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "nothing is left" state_is_tidy
}
case_update_cut_before_the_first_change() {
  repo changing
  cut_when mv '*put-back.part*' after
  check "result" result_is interrupted
  check "nothing went back" put_back_is none
  check "the old set runs, and nobody touched it" old_set_is_back
  check "nothing is left" state_is_tidy
}
case_update_cut_while_the_bridge_is_unpacked() {
  repo changing
  cut_at alpacabridge-7.2.0-preinst
  went_back_after_the_cut
}
case_update_cut_while_the_bridge_is_configured() {
  repo changing
  cut_at alpacabridge-7.2.0-postinst
  went_back_after_the_cut
  check "AlpacaBridge ran before the two others" order_is "start alpacabridge 7.1.0" "start openastro-guider 3.1.0"
}
case_update_cut_while_the_guider_is_unpacked() {
  repo changing
  cut_at openastro-guider-3.1.1-preinst
  went_back_after_the_cut
}
case_update_cut_while_the_server_is_configured() {
  repo changing
  cut_at openastroara-server-0.9.1-postinst
  went_back_after_the_cut
  check "the new Ara Server never started" never "start openastroara-server 0.9.1"
}
case_update_cut_at_start_with_the_log_in_memory() {
  repo changing
  cut_when systemctl '*reset-failed openastroara-server.service'
  went_back_after_the_cut
  check "the run has its name again" log_order_is "=== AlpacaBridge suite install started" "=== STEP: install" "=== PUT BACK: running"
}
case_update_cut_at_verify() {
  repo server-dead
  suite_start --no-block
  sh_box "for i in \$(seq 600); do grep -q 'STEP: verify' ${LOG} && break; sleep 0.1; done"
  power_cut
  went_back_after_the_cut
}
case_update_cut_after_the_result() {
  repo changing
  cut_when rm '*suite/put-back'
  check "the result stays" result_is success
  check "nothing went back" put_back_is none
  check "the new versions stay" versions_are 7.2.0 3.1.1 0.9.1
  check "they run" all_run
  check "nothing is left" state_is_tidy
}
case_update_cut_on_the_way_back_at_the_packages() {
  repo server-dead
  cut_at alpacabridge-7.1.0-postinst
  went_back_after_the_cut
}
case_update_cut_on_the_way_back_at_the_settings() {
  # In the middle: Ara Server's old settings are gone, not all are back.
  repo server-dead
  cut_when mv '*/openastroara.db'
  went_back_after_the_cut
}
case_update_cut_on_the_way_back_at_the_start() {
  repo server-dead
  cut_when sync '*-f /var/lib/openastro-guider' after
  went_back_after_the_cut
}
case_update_cut_again_during_the_repair() {
  repo changing
  cut_at openastro-guider-3.1.1-postinst
  # Nothing was held during the repair, so it is over. Do it once more, with a second cut in it.
  went_back_after_the_cut
  sh_box "rm -f /t/held /t/hold /t/events"
  hold_tool mv '*/profile.json'
  sh_box "echo openastro-guider-3.1.1-postinst >/t/hold"
  suite_start --no-block
  check "it came to the script" wait_for_the_hold
  # The next hold is mv's: in the repair, while the computer starts.
  sh_box "rm -f /t/held /t/hold"
  docker kill -s KILL "${BOX}" >/dev/null
  docker start "${BOX}" >/dev/null
  check "it came to the settings" wait_for_the_hold
  check "nobody can use the rig yet" sh_box "! systemctl is-active -q openastroara-server openastro-guider"
  power_cut
  went_back_after_the_cut
}
package_tool_at_the_next_start() {
  sh_box "printf '[Unit]\nDefaultDependencies=no\nBefore=alpacabridge-suite-repair.service\nConditionPathExists=/t/package-tool\n[Service]\nExecStart=/usr/bin/package-tool 100\n[Install]\nWantedBy=sysinit.target\n' \
    >/etc/systemd/system/package-tool.service; systemctl enable package-tool.service 2>/dev/null; touch /t/package-tool"
}
case_update_cut_and_a_package_tool_at_the_next_start() {
  repo changing
  package_tool_at_the_next_start
  cut_at alpacabridge-7.2.0-postinst
  check "result" result_is interrupted
  check "the way back is told" put_back_is failed
  check "all three run" all_run
  check "the run is over" state_is_tidy
  sh_box "rm /t/package-tool"
  work_with_the_rig
  power_cut
  check "nothing goes back later" the_work_is_there
  check "all three run after the next start" all_run
}
case_update_cut_with_a_silent_part_and_a_package_tool_at_the_next_start() {
  repo guider-dead
  package_tool_at_the_next_start
  cut_when systemctl 'systemctl status*openastro-guider.service'
  the_way_back_waits interrupted
  # A second one would be a run of its own.
  check "the start of the computer tried once" sh_box "[ \"\$(head -n 1 ${LOG})\" = \"=== AlpacaBridge suite install started \$(sed -n 's/^started //p' /var/lib/alpacabridge-suite/put-back)\" ]"
  check "the two others run" sh_box "systemctl is-active -q alpacabridge && systemctl is-active -q openastroara-server"
  sh_box "rm /t/package-tool"
  power_cut
  went_back
}
case_update_cut_at_the_settings_and_a_package_tool_at_the_next_start() {
  # The old packages are in already, so nobody has to wait for dpkg.
  repo server-dead
  package_tool_at_the_next_start
  cut_when mv '*/openastroara.db'
  went_back_after_the_cut
}
case_update_a_new_server_cut_while_it_is_unpacked() {
  # Two parts are new, and AlpacaBridge gets a new version: a half-unpacked Ara Server must not come before its turn.
  sh_box "systemctl stop openastroara-server openastro-guider; dpkg --purge openastroara-server openastro-guider >/dev/null 2>&1; rm -f /t/events"
  repo changing
  cut_at openastroara-server-0.9.1-preinst
  check "result" result_is interrupted
  check "the way back is told" put_back_is "done"
  check "the old AlpacaBridge is back" has alpacabridge 7.1.0
  check "Ara Server is there by half" sh_box "[ \"\$(dpkg-query -W -f='\${db:Status-Status}' openastroara-server)\" = half-installed ]"
  check "the way back did not wait for it" sh_box "! grep -q 'Failed to start openastroara-server' ${LOG}"
  suite_start
  check "the second press" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "all three run" all_run
  check "Ara Server came last again" order_is "power cut" "start alpacabridge 7.1.0" "start alpacabridge 7.2.0" "unpack openastroara-server 0.9.1"
}
case_update_a_new_server_cut_while_it_is_configured() {
  sh_box "systemctl stop openastroara-server; dpkg --purge openastroara-server >/dev/null 2>&1"
  repo changing
  cut_at openastroara-server-0.9.1-postinst
  check "result" result_is interrupted
  check "the way back is told" put_back_is "done"
  check "the old ones are back, and the new one is set up" versions_are 7.1.0 3.1.0 0.9.1
  check "all three run" all_run
}
case_update_after_a_part_that_could_not_be_set_up() {
  sh_box "systemctl stop openastro-guider; dpkg --purge openastro-guider >/dev/null 2>&1"
  repo guider-script-fails
  suite_start
  check "the first result" result_is apt_refused
  check "Ara Guider is there by half" sh_box "[ \"\$(dpkg-query -W -f='\${db:Status-Status}' openastro-guider)\" = half-configured ]"
  repo update
  sh_box "touch /t/repos/update/dists/trixie/*"
  suite_start
  check "the second result" result_is success
  check "the new versions" versions_are 7.2.0 3.1.1 0.9.1
  check "all three run" all_run
}
case_update_cut_and_no_network_after_it() {
  repo changing
  sh_box "systemctl disable fake-download-server.service 2>/dev/null"
  cut_at openastroara-server-0.9.1-preinst
  went_back_after_the_cut
}

# --- a run that is stopped --------------------------------------------------------------
case_update_shutdown_during_the_install() {
  repo changing
  sh_box "echo openastro-guider-3.1.1-postinst >/t/hold"
  suite_start --no-block
  check "it came to the script" wait_for_the_hold
  # The script ends in time, so dpkg finishes this package before the computer is off.
  sh_box "(sleep 3; pkill -x sleep) >/dev/null 2>&1 &"
  docker stop -t 60 "${BOX}" >/dev/null
  docker cp -q "${BOX}:${LOG}" - | tar -xO | grep -q '=== RESULT' && check "a shutdown leaves no result" false
  docker start "${BOX}" >/dev/null
  wait_for_the_start
  went_back
}
wait_for_the_repair() { sh_box "for i in \$(seq 600); do grep -q '=== RESULT' ${LOG} && break; sleep 0.1; done"; suite_wait; }
case_update_stopped_during_the_install() {
  repo server-dead
  suite_start --no-block
  sh_box "for i in \$(seq 600); do grep -q 'STEP: verify' ${LOG} && break; sleep 0.1; done; systemctl stop alpacabridge-suite.service"
  wait_for_the_repair
  went_back
}
case_update_killed_during_the_install() {
  repo changing
  sh_box "echo openastro-guider-3.1.1-postinst >/t/hold"
  suite_start --no-block
  check "it came to the script" wait_for_the_hold
  box systemctl kill -s KILL --kill-whom=all alpacabridge-suite.service
  wait_for_the_repair
  went_back
}
case_update_stopped_during_the_download() {
  repo changing
  sh_box "echo 30 >/t/deb-delay"
  suite_start --no-block
  sleep 4
  check "a stop ends it at once" sh_box "timeout 8 systemctl stop alpacabridge-suite.service"
  check "result" result_is interrupted
  check "nothing changed" untouched
}
