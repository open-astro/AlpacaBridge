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
# As the real one behaves (1.94.2): `up` makes a link, or connects a linked board, and waits. Neither `down` nor
# `logout` takes an unused link away.
TAILSCALE = (
    "#!/bin/bash\n"
    + RECORD
    + """
case "$1" in
    status) [ -e "$BOX/dead" ] && exit 1; cat "$BOX/node" ;;
    up) [ ! -e "$BOX/after_up" ] || cp "$BOX/after_up" "$BOX/node"; exec sleep 30 ;;
    down) [ ! -e "$BOX/after_down" ] || cp "$BOX/after_down" "$BOX/node" ;;
    logout) [ ! -e "$BOX/after_logout" ] || cp "$BOX/after_logout" "$BOX/node" ;;
esac
"""
)
SYSTEMCTL = "#!/bin/bash\n" + RECORD + '[ "$1" != restart ] || [ ! -e "$BOX/fresh" ] || cp "$BOX/fresh" "$BOX/node"\n'
APT = (
    "#!/bin/bash\n"
    + RECORD
    + """
case " $* " in
    *" update "*) [ ! -e "$BOX/no_update" ] || { echo "E: Failed to fetch"; exit 100; } ;;
    *" --simulate "*) [ ! -e "$BOX/plan" ] || cat "$BOX/plan" ;;
    *" install "*)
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
        for directory in ("bin", "log", "state", "sources", "keyrings"):
            (self.box / directory).mkdir()
        self.write("os-release", 'NAME="Debian"\nVERSION_CODENAME=trixie\n')
        self.write("calls", "")
        self.write("node", node("NeedsLogin"))
        self.write("fresh", node("NeedsLogin"))
        self.command("tailscale", TAILSCALE)
        self.command("bin/apt-get", APT)
        self.command("bin/systemctl", SYSTEMCTL)
        self.command("bin/modprobe", "#!/bin/sh\nexit 1\n")
        self.command("bin/df", '#!/bin/sh\necho Avail; cat "$BOX/free"\n')
        self.command("bin/getent", '#!/bin/sh\n[ ! -e "$BOX/offline" ]\n')
        self.write("free", "9000000\n")
        # Only the waits for somebody else; `up` waits by itself.
        self.command("bin/sleep", '#!/bin/sh\n[ "$1" = 30 ] && exec /bin/sleep 5\nexec /bin/sleep 0.02\n')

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
            ("SAVED", self.box / "state/status.json"),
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
                "bash basename base64 cat chmod cp cut date grep head mktemp mv rm sed sort tail timeout tr"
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
        for option in ("--accept-dns=false", "--accept-routes=false", "--ssh=false"):
            self.assertIn(option, up[0])
        self.assertNotIn("login.tailscale.com", self.log)

    def test_on_keeps_the_settings_of_a_linked_board(self):
        self.installed()
        self.write("node", node("Stopped", key=True))
        self.write("after_up", node("Running", key=True))
        self.run_helper("on")
        self.assert_success()
        self.assertEqual(self.called("apt-get"), [])
        self.assertNotIn("--ssh", self.called("tailscale up")[0])
        self.assertEqual(json.loads((self.box / "state/status.json").read_text())["BackendState"], "Running")

    def test_a_source_made_by_hand_stays(self):
        mine = "Types: deb\nURIs: https://pkgs.tailscale.com/unstable/debian\n"
        self.write("sources/mine.sources", mine)
        self.write("after_up", node("NeedsLogin", link=LINK))
        self.run_helper("on")
        self.assert_success()
        self.assertEqual([path.name for path in (self.box / "sources").iterdir()], ["mine.sources"])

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
        self.write("after_up", node("Starting", key=True))
        self.run_helper("on")
        self.assert_success()

    def test_a_service_that_does_not_start_is_reported(self):
        self.installed()
        self.write("dead", "")
        self.run_helper("on")
        self.assert_failure("start_failed")

    def test_off_keeps_the_account_and_what_it_was(self):
        self.installed()
        self.write("node", node("Running", key=True))
        self.write("after_down", node("Stopped", key=True))
        self.run_helper("off")
        self.assert_success()
        self.assertEqual(self.called("tailscale logout"), [])
        self.assertEqual(self.called("systemctl restart"), [])
        self.assertTrue(json.loads((self.box / "state/status.json").read_text())["HaveNodeKey"])

    def test_off_makes_an_unused_link_useless(self):
        self.installed()
        self.write("node", node("NeedsLogin", link=LINK))
        self.run_helper("off")
        self.assert_success()
        self.assertEqual(self.called("systemctl restart"), ["systemctl restart tailscaled.service"])
        self.assertNotIn(LINK, (self.box / "node").read_text())

    def test_unlink_logs_out_and_forgets_the_account(self):
        self.installed()
        self.write("state/status.json", node("Running", key=True))
        self.write("node", node("Running", key=True))
        self.write("after_logout", node("NeedsLogin"))
        self.run_helper("unlink")
        self.assert_success()
        self.assertEqual(len(self.called("tailscale logout")), 1)
        self.assertFalse((self.box / "state/status.json").exists())

    def test_unlink_that_did_not_work_is_no_success(self):
        self.installed()
        self.write("offline", "")
        self.write("node", node("Running", key=True))
        self.run_helper("unlink")
        self.assert_failure("no_internet")

    def test_off_and_unlink_without_tailscale_have_nothing_to_do(self):
        for action in ("off", "unlink"):
            self.run_helper(action)
            self.assert_success()
        self.assertEqual(self.calls, [])


if __name__ == "__main__":
    unittest.main()
