#!/usr/bin/env python3
"""Private input packs must be complete, verified and owner-readable only."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tarfile
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location(
    "package_link_firmware", Path(__file__).resolve().parents[1] / "tools/package_link_firmware.py")
pack = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pack)


class FirmwarePackTests(unittest.TestCase):
    def test_complete_reproducible_private_archive(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            contents = {"firmware/phone/MCU with spaces.fls": b"mcu",
                        "firmware/dsp/program.be16": b"program",
                        "firmware/dsp/drom.txt": b"drom"}
            for name, data in contents.items():
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
            pins = {name: hashlib.sha256(data).hexdigest() for name, data in contents.items()}
            with patch.object(pack, "IMAGES", pins):
                first, second = root / "first.tar.gz", root / "second.tar.gz"
                self.assertEqual(pack.package(root, first), pack.package(root, second))
                self.assertEqual(first.stat().st_mode & 0o777, 0o600)
                with tarfile.open(first) as archive:
                    self.assertEqual(set(archive.getnames()),
                                     {*contents, pack.MANIFEST_PATH, pack.SUMS_PATH})
                    for name, data in contents.items():
                        self.assertEqual(archive.extractfile(name).read(), data)
                    manifest = json.load(archive.extractfile(pack.MANIFEST_PATH))
                    self.assertEqual(len(manifest["images"]), len(contents))
                saved = first.read_bytes()
                with self.assertRaises(FileExistsError):
                    pack.package(root, first)
                self.assertEqual(first.read_bytes(), saved)

    def test_missing_or_corrupt_image_publishes_nothing(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            output = root / "out/pack.tar.gz"
            with patch.object(pack, "IMAGES", {"drom.txt": hashlib.sha256(b"right").hexdigest()}):
                with self.assertRaises(FileNotFoundError):
                    pack.package(root, output)
                (root / "drom.txt").write_bytes(b"wrong")
                with self.assertRaises(ValueError):
                    pack.package(root, output)
                self.assertFalse(output.exists())
                self.assertFalse(output.parent.exists())


if __name__ == "__main__":
    unittest.main()
