"""The two installers rebuild the bundled libgphoto2 when its version or its camlib set is not the pinned one."""

import os
import re
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
BUILD = REPO / "scripts" / "build_bundled_gphoto.sh"
INSTALLERS = ("build_and_run.sh", "install_alpaca_service.sh")


def pins():
    out = subprocess.run([BUILD, "--print-pins"], capture_output=True, text=True, check=True).stdout
    return dict(line.split("=", 1) for line in out.splitlines())


def ensure_function(name):
    text = (REPO / name).read_text()
    return re.search(r"^ensure_bundled_gphoto\(\) \{\n.*?^\}\n", text, re.M | re.S).group(0)


class BundledGphoto(unittest.TestCase):
    def setUp(self):
        self.root = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.root)
        self.pins = pins()
        self.prefix = self.root / "prefix"
        (self.root / "scripts").mkdir()
        (self.root / "bin").mkdir()
        printed = "\n".join(f"{k}={v}" for k, v in {**self.pins, "GPHOTO_PREFIX": self.prefix}.items())
        self.write_command(self.root / "scripts" / BUILD.name,
                           f'#!/bin/sh\n[ "$1" = --print-pins ] || {{ echo BUILD; exit 0; }}\ncat <<E\n{printed}\nE\n')
        self.write_command(self.root / "bin" / "sudo", '#!/bin/sh\n[ "$1" = udevadm ] || exec "$@"\n')

    @staticmethod
    def write_command(path, text):
        path.write_text(text)
        path.chmod(path.stat().st_mode | stat.S_IXUSR)

    def install(self, version, camlibs):
        shutil.rmtree(self.prefix, ignore_errors=True)
        camlib_dir = self.prefix / "lib/libgphoto2" / version
        camlib_dir.mkdir(parents=True)
        for camlib in camlibs:
            (camlib_dir / f"{camlib}.so").touch()
        (self.prefix / "lib/pkgconfig").mkdir()
        (self.prefix / "lib/pkgconfig/libgphoto2.pc").write_text(f"Name: x\nVersion: {version}\n")

    def builds(self, name):
        script = f"set -euo pipefail\nROOT_DIR={self.root}\nCORE_VENDORS=ON\n{ensure_function(name)}ensure_bundled_gphoto\n"
        env = {**os.environ, "PATH": f"{self.root / 'bin'}:{os.environ['PATH']}"}
        result = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        return "BUILD" in result.stdout.splitlines()

    def test_installers_share_one_function(self):
        self.assertEqual(*map(ensure_function, INSTALLERS))

    def test_only_the_pinned_version_and_camlibs_skip_the_build(self):
        version, camlibs = self.pins["LIBGPHOTO2_VER"], self.pins["GPHOTO_CAMLIBS"].split(",")
        for name in INSTALLERS:
            with self.subTest(installer=name):
                self.assertTrue(self.builds(name), "nothing installed")
                self.install(version, camlibs)
                self.assertFalse(self.builds(name), "the pinned build is installed")
                self.install(version, [*camlibs, "jl2005c", "sierra"])
                self.assertTrue(self.builds(name), "an earlier build with more camlibs is installed")
                self.install("2.5.31", camlibs)
                self.assertTrue(self.builds(name), "another version is installed")

    def test_no_camlib_with_a_known_defect_is_built(self):
        self.assertFalse({"jl2005c", "sierra"} & set(self.pins["GPHOTO_CAMLIBS"].split(",")))


if __name__ == "__main__":
    unittest.main()
