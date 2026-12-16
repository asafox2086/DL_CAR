"""Offline tests. Use synthetic group settings and never connect to hardware."""
from __future__ import annotations

import base64
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
import zipfile

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

import open_team
import prepare_team


def demo_public():
    header = b"\x00\x00\x00\x0bssh-ed25519\x00\x00\x00\x20"
    return "ssh-ed25519 " + base64.b64encode(header + os.urandom(32)).decode("ascii")


def settings():
    return dict(robot_address="10.10.10.2", atlas_address="10.10.10.4",
                wlan_mac="02:00:00:00:00:09", atlas_user="demo_group",
                arm_serial="usb-FTDI_FT232R_USB_UART_EXAMPLE09-if00-port0",
                robot_ed25519=demo_public(), atlas_ed25519=demo_public())


def envelope(items, part=None):
    with io.BytesIO() as buf:
        with zipfile.ZipFile(buf, "w") as source:
            for name, data in items.items():
                source.writestr(name, data)
        plain = buf.getvalue()
    key = AESGCM.generate_key(bit_length=256)
    nonce = os.urandom(12)
    header = open_team.HEADER + (part.encode() + b"\n" if part else b"")
    return header + nonce + AESGCM(key).encrypt(nonce, plain, header), base64.b64encode(key)


class MemberKitTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.items = {"team.json": json.dumps(self.cfg).encode(), "组内原件/说明.txt": b"sample"}

    def test_extract_and_repeat_with_session_data(self):
        files = open_team.decrypt(*envelope(self.items))
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            local = Path(tmp)
            open_team.install(files, local)
            session = local / "turtlebot" / "AtlasTrial" / "sample.txt"
            session.parent.mkdir()
            session.write_bytes(b"recording")
            open_team.install(files, local)
            self.assertEqual(session.read_bytes(), b"recording")
            self.assertEqual(files, self.items)

    def test_new_settings_do_not_overwrite_existing(self):
        with tempfile.TemporaryDirectory() as tmp:
            local = Path(tmp)
            saved = local / "team.json"
            saved.write_bytes(b"existing")
            with self.assertRaises(ValueError):
                open_team.install(self.items, local)
            self.assertEqual(saved.read_bytes(), b"existing")
            self.assertEqual(list(local.iterdir()), [saved])

    def test_invalid_unlock_or_content(self):
        blob, unlock = envelope(self.items)
        with self.assertRaises(InvalidTag):
            open_team.decrypt(blob, base64.b64encode(os.urandom(32)))
        with self.assertRaises(InvalidTag):
            open_team.decrypt(blob[:-1] + bytes([blob[-1] ^ 1]), unlock)

    def test_unexpected_archive_paths(self):
        for path in ("组内原件/../tools/file", "组内原件/a\\..\\b", "tools/one.py", "/tmp/abc"):
            with self.subTest(path=path), self.assertRaises(ValueError):
                open_team.decrypt(*envelope({**self.items, path: b"invalid"}))

    def test_record_volume_is_not_a_settings_file(self):
        name = "records-01.bin"
        with self.assertRaises(ValueError):
            open_team.decrypt(*envelope(self.items, name), part=name)
        sample = {"组内原件/实测与源码/样本.jpg": b"sample"}
        self.assertEqual(open_team.decrypt(*envelope(sample, name), part=name), sample)

    def test_settings_validation(self):
        for update in ({"robot_address": "not-an-address"}, {"robot_address": self.cfg["atlas_address"]},
                       {"robot_ed25519": self.cfg["atlas_ed25519"]}, {"extra": "invalid"},
                       {"atlas_user": "bad user"}, {"arm_serial": "unverified"}):
            with self.subTest(fields=list(update)), self.assertRaises(ValueError):
                prepare_team.validate({**self.cfg, **update})

    def test_updated_recorder_and_recovery(self):
        built = prepare_team.build_files(self.cfg)
        manifest = json.loads(built["robot/SHA256.json"])
        for name, sha in manifest.items():
            self.assertEqual(sha, prepare_team.digest(built["robot/" + name]))
        self.assertIn(manifest["atlas_trial_record.py"].encode(), built["robot/atlas_trial_ready.sh"])
        self.assertIn(manifest["atlas_trial_ready.sh"].encode(), built["run_modules.ps1"])
        self.assertIn(self.cfg["atlas_ed25519"].encode(), built["robot/atlas_group3.sh"])
        self.assertIn(b"'robot/bottle_pick.py'", built["ResumeOpen.ps1"])
        self.assertIn(self.cfg["robot_address"].encode(), built["ResumeOpen.ps1"])
        self.assertNotIn("PlaceHeld.ps1", built)


if __name__ == "__main__":
    unittest.main()
