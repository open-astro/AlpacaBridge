"""debian/alpacabridge-tailscale, the root helper of remote access, over stand-ins for apt, systemd and Tailscale."""

import json
import os
import re
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HELPER = ROOT / "debian" / "alpacabridge-tailscale"
LINK = "https://login.tailscale.com/a/0123456789abcdef"

# Every stand-in writes down how it was called. $BOX/node is what Tailscale says of the board.
RECORD = 'echo "$(basename "$0") $*" >>"$BOX/calls"\n'
# As the real one behaves (1.94.2 and 1.106.6, seen with a Headscale server). `up` refuses a board that was set up
# before unless it names every setting, or is bare on a board that is off, or resets them. It makes a link, or connects,
# and waits. Neither `down` nor `logout` takes an unused link away. $BOX/prefs: the settings, one option a line.
# A board that started with an expired login ($BOX/cold) says "NeedsLogin" after `down` too, until it starts again. A
# `logout` that does not reach the server (no $BOX/after_logout) keeps the key and remembers only that it is logged out.
TAILSCALE = (
    "#!/bin/bash\n"
    + RECORD
    + """
state() { sed -i -E "s/(\\"BackendState\\": \\")[A-Za-z]*/\\1$1/" "$BOX/node"; }
case "$1" in
    status) [ -e "$BOX/dead" ] && exit 1; cat "$BOX/node" ;;
    set) shift; [ "$1" != --ssh=false ] || sed -i /--ssh/d "$BOX/prefs" ;;
    up)
        shift
        if ! { [ $# = 0 ] && grep -q Stopped "$BOX/node"; } && [[ " $* " != *" --reset "* ]]; then
            while read -r setting; do
                [[ " $* " == *" $setting "* ]] && continue
                echo "Error: changing settings via 'tailscale up' requires mentioning all"
                echo "To log in, visit: https://login.tailscale.com/a/never"
                exit 1
            done <"$BOX/prefs"
        fi
        rm -f "$BOX/down" "$BOX/logged_out"
        [ ! -e "$BOX/after_up" ] || cp "$BOX/after_up" "$BOX/node"
        exec sleep 30 ;;
    down)
        : >"$BOX/down"
        if grep -q HaveNodeKey "$BOX/node" && [ ! -e "$BOX/cold" ]; then state Stopped; fi ;;
    logout)
        if [ -e "$BOX/after_logout" ]; then cp "$BOX/after_logout" "$BOX/node"; exit 0; fi
        : >"$BOX/logged_out"; state Stopped; exit 1 ;;
    debug) if [ -e "$BOX/logged_out" ]; then echo '	"LoggedOut": true,'; else echo '	"LoggedOut": false,'; fi ;;
esac
"""
)
SYSTEMCTL = (
    "#!/bin/bash\n"
    + RECORD
    + """
[ "$1" = restart ] || exit 0
[ ! -e "$BOX/wakes" ] || rm -f "$BOX/dead"
if ! grep -q HaveNodeKey "$BOX/node"; then cp "$BOX/fresh" "$BOX/node"
elif [ -e "$BOX/logged_out" ]; then sed -i 's/"Stopped"/"NeedsLogin"/' "$BOX/node"
elif [ -e "$BOX/down" ]; then rm -f "$BOX/cold"; sed -i 's/"NeedsLogin"/"Stopped"/' "$BOX/node"
fi
"""
)
APT = (
    "#!/bin/bash\n"
    + RECORD
    + """
case " $* " in
    *" update "*) [ ! -e "$BOX/no_update" ] || { echo "E: Failed to fetch"; exit 100; } ;;
    *" --simulate "*) [ ! -e "$BOX/plan" ] || cat "$BOX/plan" ;;
    *" install "*)
        [ ! -e "$BOX/old_list" ] || { rm "$BOX/old_list"; echo "E: Failed to fetch http://deb.debian.org/x.deb 404"; exit 100; }
        [ ! -e "$BOX/locked" ] || { rm "$BOX/locked"; echo "E: Could not get lock /var/lib/dpkg/lock"; exit 100; }
        cp "$BOX/tailscale" "$BOX/bin/tailscale" ;;
esac
"""
)


def node(state, key=False, link=""):
    value = {"Version": "1.94.2", "BackendState": state}
    if key:
        value["HaveNodeKey"] = True
    value.update({"AuthURL": link, "Self": {"DNSName": "openastro.tail1234.ts.net." if key else ""}})
    return json.dumps(value, indent=2)


class TailscaleHelper(unittest.TestCase):
    def setUp(self):
        self.box = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.box)
        for directory in ("bin", "log", "sources", "keyrings", "updates"):
            (self.box / directory).mkdir()
        self.write("os-release", 'NAME="Debian"\nVERSION_CODENAME=trixie\n')
        self.write("calls", "")
        self.write("prefs", "")
        self.write("packages", "installed bash\n")
        self.write("lock", "")
        self.write("locks", "1: POSIX  ADVISORY  WRITE 1 00:5a:1 0 EOF\n")
        self.write("node", node("NeedsLogin"))
        self.write("fresh", node("NeedsLogin"))
        self.command("tailscale", TAILSCALE)
        self.command("bin/apt-get", APT)
        self.command("bin/systemctl", SYSTEMCTL)
        self.command(
            "bin/dpkg-query",
            '#!/bin/sh\ncase "$*" in *" tailscale") sed -n "s/ tailscale$//p" "$BOX/packages" ;; *) cat "$BOX/packages" ;; esac\n',
        )
        self.command("bin/dpkg", "#!/bin/bash\n" + RECORD + 'echo "installed bash" >"$BOX/packages"; rm -f "$BOX"/updates/*\n')
        self.command("bin/modprobe", "#!/bin/sh\nexit 1\n")
        self.command("bin/df", '#!/bin/sh\necho Avail; cat "$BOX/free"\n')
        self.command("bin/getent", '#!/bin/sh\n[ ! -e "$BOX/offline" ]\n')
        self.write("free", "9000000\n")
        # Only the waits for somebody else; `up` waits by itself. With $BOX/ends, the other installation ends meanwhile.
        self.command(
            "bin/sleep",
            '#!/bin/sh\n[ "$1" = 30 ] && exec /bin/sleep 5\n'
            'if [ "$1" = 10 ] && [ -e "$BOX/ends" ]; then\n'
            '    : >"$BOX/locks"; echo "installed bash" >"$BOX/packages"; rm -f "$BOX"/updates/*\nfi\n'
            "exec /bin/sleep 0.02\n",
        )

    def write(self, name, text):
        (self.box / name).write_text(text)

    def command(self, name, text):
        self.write(name, text)
        path = self.box / name
        path.chmod(path.stat().st_mode | stat.S_IXUSR)

    def installed(self):
        shutil.copy(self.box / "tailscale", self.box / "bin/tailscale")

    def run_helper(self, action):
        script = HELPER.read_text()
        for name, value in (
            ("LOG", self.box / "log/tailscale.log"),
            ("DPKG_UPDATES", self.box / "updates"),
            ("DPKG_LOCK", self.box / "lock"),
            ("LOCKS", self.box / "locks"),
            ("MAIN_SOURCES", self.box / "sources.list"),
            ("SHIPPED_KEY", ROOT / "debian/tailscale-archive-keyring.asc"),
            ("KEYRING", self.box / "keyrings/tailscale.gpg"),
            ("SOURCES", self.box / "sources"),
            ("OS_RELEASE", self.box / "os-release"),
            ("TUN", "/dev/null" if not (self.box / "no_tun").exists() else self.box / "none"),
            ("SOCKET_WAIT", 3),
            ("LOGIN_WAIT", 5),
        ):
            script, count = re.subn(rf"^{name}=.*$", f"{name}={value}", script, flags=re.M)
            self.assertEqual(count, 1, name)
        # The host's own Tailscale, when it has one, must not be found.
        tools = self.box / "tools"
        if not tools.exists():
            tools.mkdir()
            for tool in (
                "awk bash basename base64 cat chmod cp cut date find grep head mktemp mv rm sed sort stat tail timeout tr"
            ).split():
                (tools / tool).symlink_to(shutil.which(tool))
        env = {"PATH": f"{self.box / 'bin'}:{tools}", "BOX": str(self.box)}
        result = subprocess.run(
            [shutil.which("bash"), "-c", script, "tailscale", action], env=env, capture_output=True, text=True, timeout=60
        )
        log = self.box / "log/tailscale.log"
        self.log = log.read_text() if log.exists() else ""
        self.calls = (self.box / "calls").read_text().splitlines()
        return result

    def called(self, start):
        return [call for call in self.calls if call.startswith(start)]

    def assert_success(self):
        self.assertRegex(self.log.splitlines()[-1], r"^=== RESULT: success \S+Z$", self.log)

    def assert_failure(self, code):
        self.assertRegex(self.log.splitlines()[-1], rf"^=== RESULT: failure \S+Z code={code} \S", self.log)

    def test_another_argument_is_refused_before_anything_happens(self):
        for argument in ("", "evil", "on; reboot"):
            self.assertEqual(self.run_helper(argument).returncode, 2)
        self.assertEqual((self.calls, self.log), ([], ""))

    def test_on_installs_from_the_signed_source_and_ends_at_the_login_link(self):
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertLess(self.log.index("=== STEP: install"), self.log.index("=== STEP: connect"))
        keyring = self.box / "keyrings/tailscale.gpg"
        self.assertEqual(
            (self.box / "sources/tailscale.list").read_text(),
            f"deb [signed-by={keyring}] https://pkgs.tailscale.com/stable/debian trixie main\n",
        )
        self.assertEqual(keyring.read_bytes()[0] & 0x80, 0x80)  # a binary OpenPGP packet, not the armour
        self.assertEqual(stat.S_IMODE(keyring.stat().st_mode), 0o644)
        up = self.called("tailscale up")
        self.assertEqual(len(up), 1)
        for option in ("--reset", "--accept-dns=false", "--accept-routes=false", "--ssh=false"):
            self.assertIn(option, up[0])
        self.assertNotIn("login.tailscale.com", self.log)

    def test_a_linked_board_that_is_off_connects_with_its_own_settings(self):
        self.installed()
        self.write("prefs", "--accept-dns=false\n--hostname=roof\n--ssh\n")
        self.write("node", node("Stopped", key=True))
        self.write("after_up", node("Running", key=True))
        self.run_helper("on")
        self.assert_success()
        self.assertEqual(self.called("apt-get"), [])
        self.assertEqual(self.called("tailscale up"), ["tailscale up"])
        self.assertEqual(self.called("tailscale set"), [])

    def test_an_expired_login_gets_a_new_link_without_a_shell_for_whoever_uses_it(self):
        self.installed()
        for state, cold in (("NeedsLogin", False), ("NeedsLogin", True), ("Stopped", False)):
            with self.subTest(state=state, cold=cold):
                if cold:
                    self.write("cold", "")
                self.write("calls", "")
                self.write("prefs", "--accept-dns=false\n--hostname=roof\n--ssh\n")
                # After a restart an expired board has a link already.
                self.write("node", node(state, key=True, link=LINK))
                self.write("after_up", node("NeedsLogin", key=True, link=LINK))
                self.run_helper("on")
                self.assert_success()
                self.assertEqual((self.box / "prefs").read_text(), "--accept-dns=false\n--hostname=roof\n")
                self.assertEqual(self.called("tailscale up"), ["tailscale up"])

    def test_on_after_an_unlink_that_did_not_reach_the_server(self):
        self.installed()
        self.write("prefs", "--hostname=roof\n")
        for state in ("NeedsLogin", "Stopped"):
            with self.subTest(state=state):
                self.write("calls", "")
                self.write("logged_out", "")
                self.write("cold", "")
                self.write("node", node(state, key=True))
                self.write("after_up", node("Running", key=True))
                self.run_helper("on")
                self.assert_success()
                self.assertIn(" --reset ", self.called("tailscale up")[0])

    def test_a_refusal_of_tailscale_is_in_the_log_without_a_link(self):
        self.installed()
        self.write("prefs", "--hostname=roof\n")
        # It says that it is off and refuses all the same.
        self.command("bin/tailscale", TAILSCALE.replace("grep -q Stopped", "false"))
        self.write("node", node("Stopped", key=True))
        self.run_helper("on")
        self.assert_failure("start_failed")
        self.assertIn("requires mentioning all", self.log)
        self.assertNotIn("login.tailscale.com", self.log)

    def test_a_source_made_by_hand_stays(self):
        mine = "Types: deb\nURIs: https://pkgs.tailscale.com/unstable/debian\n"
        self.write("sources/mine.sources", mine)
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertEqual([path.name for path in (self.box / "sources").iterdir()], ["mine.sources"])

    def test_a_source_that_is_not_in_use_does_not_count(self):
        self.write("sources/tailscale.list.save", "deb https://pkgs.tailscale.com/stable/debian bookworm main\n")
        self.write("sources/off.sources", "Enabled: no\nURIs: https://pkgs.tailscale.com/stable/debian\n")
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertTrue((self.box / "sources/tailscale.list").exists())

    def test_on_finishes_an_installation_that_was_cut_off(self):
        self.write("after_up", node("NeedsLogin", link=LINK))
        for name, text in (("packages", "half-configured tailscale\n"), ("updates/0001", "")):
            with self.subTest(name=name):
                self.write("calls", "")
                self.write(name, text)
                (self.box / "bin/tailscale").unlink(missing_ok=True)
                self.run_helper("on")
                self.assert_success()
                self.assertEqual(self.called("dpkg "), ["dpkg --force-confold --configure -a"])

    def test_on_finishes_tailscale_itself_when_its_program_is_there_already(self):
        self.installed()
        self.write("packages", "unpacked tailscale\n")
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertEqual(self.called("dpkg "), ["dpkg --force-confold --configure -a"])

    def test_on_leaves_a_cut_off_update_of_ara_alone(self):
        self.write("packages", "unpacked openastroara-server\n")
        self.run_helper("on")
        self.assert_failure("apt_failed")
        self.assertEqual(self.calls, [])

    def other_installation(self):
        self.write("locks", f"1: POSIX  ADVISORY  WRITE 7 00:5a:{(self.box / 'lock').stat().st_ino} 0 EOF\n")
        self.write("updates/0001", "")

    def test_on_waits_for_an_installation_that_is_still_running(self):
        self.write("ends", "")
        self.write("after_up", node("NeedsLogin", link=LINK))
        for package in ("openastroara-server", "tailscale"):
            with self.subTest(package=package):
                self.write("calls", "")
                self.write("packages", f"unpacked {package}\n")
                self.other_installation()
                self.run_helper("on")
                self.assert_success()
                self.assertEqual(self.called("dpkg "), [])

    def test_on_gives_up_when_the_other_installation_does_not_end(self):
        self.write("packages", "unpacked openastroara-server\n")
        self.other_installation()
        self.run_helper("on")
        self.assert_failure("other_update_running")
        self.assertEqual(self.calls, [])

    def test_on_tries_again_when_dpkg_was_locked_out(self):
        self.write("packages", "unpacked bash\n")
        self.write("ends", "")
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.command("bin/dpkg", "#!/bin/sh\necho 'dpkg: error: dpkg frontend lock was locked by apt-get process'; exit 2\n")
        self.run_helper("on")
        self.assert_success()

    def test_on_refreshes_old_lists_of_debian(self):
        self.write("old_list", "")
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()

    def test_on_waits_for_another_package_tool(self):
        self.write("locked", "")
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertIn("another package tool is working", self.log)

    def test_on_says_why_it_cannot_install(self):
        for file, text, code in (
            ("free", "1000\n", "not_enough_space"),
            ("os-release", "VERSION_CODENAME=noble\n", "not_supported"),
            ("plan", "Remv alpacabridge [7.0.0]\n", "apt_failed"),
            ("no_tun", "", "not_supported"),
        ):
            with self.subTest(code=code, file=file):
                before = (self.box / file).read_text() if (self.box / file).exists() else None
                self.write(file, text)
                self.run_helper("on")
                self.assert_failure(code)
                self.assertFalse((self.box / "bin/tailscale").exists())
                if before is None:
                    (self.box / file).unlink()
                else:
                    self.write(file, before)

    def test_on_without_internet_says_so(self):
        self.write("offline", "")
        self.write("no_update", "")
        self.run_helper("on")
        self.assert_failure("no_internet")

    def test_on_without_a_link_in_time_turns_it_off_again(self):
        self.installed()
        self.write("offline", "")
        self.run_helper("on")
        self.assert_failure("no_internet")
        self.assertEqual(len(self.called("tailscale down")), 1)

    def test_a_linked_board_without_network_connects_later(self):
        self.installed()
        self.write("offline", "")
        self.write("node", node("Stopped", key=True))
        for state in ("Starting", "NoState"):
            with self.subTest(state=state):
                self.write("node", node("Stopped", key=True))
                self.write("after_up", node(state, key=True))
                self.run_helper("on")
                self.assert_success()

    def test_a_service_that_does_not_start_is_reported(self):
        self.installed()
        self.write("dead", "")
        self.run_helper("on")
        self.assert_failure("start_failed")

    def test_off_keeps_the_account(self):
        self.installed()
        self.write("node", node("Running", key=True))
        self.run_helper("off")
        self.assert_success()
        self.assertEqual(self.called("tailscale logout"), [])
        self.assertEqual(self.called("systemctl restart"), [])
        self.assertIn('"Stopped"', (self.box / "node").read_text())

    def test_off_and_unlink_wake_a_tailscale_that_does_not_answer(self):
        self.installed()
        self.write("wakes", "")
        self.write("after_logout", node("NeedsLogin"))
        for action, command in (("off", "tailscale down"), ("unlink", "tailscale logout")):
            with self.subTest(action=action):
                self.write("calls", "")
                self.write("dead", "")
                self.write("node", node("Running", key=True))
                self.run_helper(action)
                self.assert_success()
                self.assertEqual(len(self.called(command)), 1)

    def test_off_and_unlink_are_no_success_when_tailscale_never_answers(self):
        self.installed()
        self.write("dead", "")
        for action in ("off", "unlink"):
            self.run_helper(action)
            self.assert_failure("start_failed")

    def test_off_makes_an_unused_link_useless(self):
        self.installed()
        self.write("node", node("NeedsLogin", link=LINK))
        self.run_helper("off")
        self.assert_success()
        self.assertEqual(self.called("systemctl restart"), ["systemctl restart tailscaled.service"])
        self.assertNotIn(LINK, (self.box / "node").read_text())

    def test_unlink_logs_out(self):
        self.installed()
        self.write("node", node("Running", key=True))
        self.write("after_logout", node("NeedsLogin"))
        self.run_helper("unlink")
        self.assert_success()
        self.assertEqual(len(self.called("tailscale logout")), 1)
        self.assertEqual(self.called("systemctl restart"), ["systemctl restart tailscaled.service"])

    def test_unlink_that_did_not_work_is_no_success(self):
        self.installed()
        self.write("offline", "")
        self.write("node", node("Running", key=True))
        self.run_helper("unlink")
        self.assert_failure("no_internet")
        # Also when Tailscale does not answer right after the logout, but only once it is restarted.
        self.write("node", node("Running", key=True))
        self.write("wakes", "")
        self.command("bin/tailscale", TAILSCALE.replace("state Stopped; exit 1", 'state Stopped; : >"$BOX/dead"; exit 1'))
        self.run_helper("unlink")
        self.assert_failure("no_internet")

    def test_off_and_unlink_without_tailscale_have_nothing_to_do(self):
        for action in ("off", "unlink"):
            self.run_helper(action)
            self.assert_success()
        self.assertEqual(self.calls, [])


if __name__ == "__main__":
    unittest.main()
