"""debian/alpacabridge.postinst writes the state file as the service user, never as root."""

import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

POSTINST = Path(__file__).resolve().parents[2] / "debian" / "alpacabridge.postinst"

# Every command the script runs with an effect on the host. runuser runs the command while the directory only root
# may write is read-only, as it is for the service user.
STUB = "#!/bin/sh\nexit 0\n"
RUNUSER = """#!/bin/sh
[ "$1 $2 $3" = "-u alpacabridge --" ] || exit 9
shift 3
chmod 0555 "$ROOT_ONLY"
"$@"
status=$?
chmod 0755 "$ROOT_ONLY"
exit $status
"""


class PostinstState(unittest.TestCase):
    def setUp(self):
        if os.geteuid() == 0:
            self.skipTest("root ignores the directory mode that stands in for the service user's rights")
        self.root = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.root)
        self.config = self.root / "var/lib/alpacabridge/config"
        self.root_only = self.root / "root_only"
        self.root_only.mkdir()
        (self.root / "var/log").mkdir(parents=True)
        (self.root / "etc/alpacabridge/config").mkdir(parents=True)
        bin_dir = self.root / "bin"
        bin_dir.mkdir()
        for name in ("adduser", "addgroup", "usermod", "groupadd", "getent", "chown", "ldconfig", "udevadm"):
            self.write_command(bin_dir / name, STUB)
        self.write_command(bin_dir / "runuser", RUNUSER)

    @staticmethod
    def write_command(path, text):
        path.write_text(text)
        path.chmod(path.stat().st_mode | stat.S_IXUSR)

    def configure(self):
        script = POSTINST.read_text()
        for prefix in ("/var/lib/alpacabridge", "/etc/alpacabridge", "/var/log/AlpacaBridge"):
            script = script.replace(prefix, str(self.root) + prefix)
        env = {"PATH": f"{self.root / 'bin'}:{os.environ['PATH']}", "ROOT_ONLY": str(self.root_only)}
        return subprocess.run(["bash", "-c", script, "postinst", "configure"], env=env, capture_output=True, text=True)

    def test_first_install_creates_an_empty_state_file(self):
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stderr)
        state = self.config / "registered_devices.json"
        self.assertEqual(state.read_text(), "[]\n")
        self.assertEqual(stat.S_IMODE(state.stat().st_mode), 0o644)

    def test_a_planted_symlink_gives_no_write_outside_the_service_users_rights(self):
        self.config.mkdir(parents=True)
        target = self.root_only / "planted"
        (self.config / "registered_devices.json").symlink_to(target)
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(target.exists())
        self.assertIn("could not create", result.stderr)

    def test_old_state_moves_and_never_replaces_new_state(self):
        old = self.root / "etc/alpacabridge/config/registered_devices.json"
        old.write_text('["old"]')
        self.assertEqual(self.configure().returncode, 0)
        state = self.config / "registered_devices.json"
        self.assertEqual(state.read_text(), '["old"]')
        self.assertFalse(old.exists())
        older = self.root / "etc/alpacabridge/registered_devices.json"
        (self.root / "etc/alpacabridge").mkdir(exist_ok=True)
        older.write_text('["older"]')
        self.assertEqual(self.configure().returncode, 0)
        self.assertEqual(state.read_text(), '["old"]')
        self.assertTrue(older.exists())


if __name__ == "__main__":
    unittest.main()
