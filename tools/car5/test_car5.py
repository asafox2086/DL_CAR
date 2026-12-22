"""Offline regression checks. No login, GPIO, serial or motor commands."""
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import tempfile
import unittest
import ast

import compare_demo as demo
import prepare


class Car5Tests(unittest.TestCase):
    def test_workstation(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            root = Path(folder)
            original = root / ".local"
            original.mkdir()
            (original / "team.json").write_bytes(b"preserve")
            default = prepare.prepare(None, root)
            self.assertEqual(default, prepare.prepare(None, root))
            kit = default / "turtlebot"
            robot = kit / "robot"
            for name, digest in json.loads((robot / "SHA256.json").read_bytes()).items():
                self.assertEqual(sha256((robot / name).read_bytes()).hexdigest(), digest, name)
            self.assertIn(b"arm-status)", (robot / "run.sh").read_bytes())
            self.assertIn(b"rgb.i_preview_size", (robot / "rgbd_enable.py").read_bytes())
            self.assertNotIn(b"GROUP003", (robot / "car_arm_status.py").read_bytes())
            self.assertNotIn(b"192.0.2.109", (kit / "run_modules.ps1").read_bytes())
            self.assertFalse((robot / "bottle_pick_profile.json").exists())
            self.assertFalse((robot / "arm_config.json").exists())
            other = prepare.prepare("10.10.10.44", root)
            self.assertNotEqual(default, other)
            self.assertIn(b"10.10.10.44", (other / "turtlebot/run_modules.ps1").read_bytes())
            self.assertEqual((original / "team.json").read_bytes(), b"preserve")
            (robot / "arm_control.py").write_bytes(b"test changes")
            with self.assertRaises(ValueError):
                prepare.prepare(None, root)
            self.assertEqual((robot / "arm_control.py").read_bytes(), b"test changes")

    def test_address_restrictions(self):
        with tempfile.TemporaryDirectory() as folder:
            for address in ("../backup", "8.8.8.8", "10.254.30.107"):
                with self.assertRaises(ValueError):
                    prepare.prepare(address, Path(folder))

    def test_compare_limits(self):
        self.assertEqual(list(demo.compare([20]*5, [32]*5, [10.8]*5)), [])
        issues = list(demo.compare([4084,797,1983,1203,3064],
                                   [4072,687,1989,1204,3057], [10.4]*5))
        self.assertEqual(len(issues), 6)
        self.assertIn("12 号偏离原高位 -110", " ".join(issues))
        with self.assertRaises(ValueError):
            list(demo.compare([1]*4, [1]*5, [12]*5))

    def test_mismatched_plan(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for name in ("plan.json", "reference.jpg", "dry_run.json"):
                (root / name).write_bytes(b"{}")
            with self.assertRaises(ValueError):
                demo.load_demo(root)

    def test_diagnostic_no_command_api(self):
        module = ast.parse(Path(demo.__file__).read_bytes())
        methods = {n.attr for n in ast.walk(module) if isinstance(n, ast.Attribute)}
        self.assertFalse(methods & {"write", "create_publisher", "publish", "move", "write_bytes"})


if __name__ == "__main__":
    unittest.main()
