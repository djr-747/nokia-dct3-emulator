#!/usr/bin/env python3
"""Factory pair validation without any proprietary firmware inputs."""
import hashlib
import re
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import factory_eeprom as factory
import gen_ext_eeprom_blobs as chips


def digest(data):
    return hashlib.sha256(data).hexdigest()


class FactoryEEPROM(unittest.TestCase):
    def test_pinned_model_set_and_decoded_arrays(self):
        pins = factory.catalog()
        self.assertEqual(len(pins), 30)
        for model, product, size in (("3390", "NPB-1", 0x30000), ("3395", "NPB-1BB", 0xB0000)):
            pin = pins[model]
            self.assertEqual((pin["product"], pin["storage"], pin["bytes"]),
                             (product, "flash", size))
        self.assertNotEqual(pins["3395"]["sha256"], pins["3330"]["sha256"])
        self.assertEqual({m for m, p in pins.items() if p["storage"] == "i2c"}, set(chips.CHIPS))
        self.assertEqual(pins["3310"]["flash_sha256"], pins["3315"]["flash_sha256"])
        self.assertNotEqual(pins["3310"]["sha256"], pins["3315"]["sha256"])
        text = (chips.OUT / "eeprom_blobs.c").read_text()
        arrays = re.findall(r"const uint8_t (EE_\w+)\[(\d+)\] = \{([^}]+)\};", text)
        self.assertEqual(len(arrays), 10)
        images = {}
        for (model, (product, length)), (name, size, body) in zip(chips.CHIPS.items(), arrays):
            data = bytes(int(x, 16) for x in re.findall(r"0x([0-9A-F]{2})", body))
            pin = pins[model]
            self.assertEqual((name, int(size)), ("EE_" + product.replace("-", ""), length))
            self.assertEqual((pin["product"], pin["bytes"]), (product, len(data)))
            self.assertEqual(pin["sha256"], digest(data))
            profile = (chips.OUT / model / "profile.c").read_text()
            self.assertRegex(profile, rf"(?m)^\s*\.i2c_eeprom_default\s*=\s*{name}\s*,")
            field = "i2c_eeprom_seed_size" if ".i2c_eeprom_seed_size" in profile else "i2c_eeprom_size"
            self.assertRegex(profile, rf"(?m)^\s*\.{field}\s*=\s*{name}_LEN\s*,")
            images[model] = data
        for name, expected in chips.render(images).items():
            self.assertEqual((chips.OUT / name).read_text(), expected)
        self.assertEqual(len({digest(data) for data in images.values()}), 10)

    def test_install_and_select(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            fw = root / "phone.fls"
            fw.write_bytes(b"test firmware")
            pin = dict(product="TEST-1", version="0.01", storage="flash", bytes=4,
                       flash_sha256=digest(fw.read_bytes()), sha256=digest(b"test"))
            models = {"1111": pin, "2222": pin}
            first = factory.destination(root, "1111", pin)
            self.assertIsNone(factory.select(root, "1111", pin, fw))
            (root / "1111.eeprom.bin").write_bytes(b"test")
            with self.assertRaises(ValueError):
                factory.install(root, models, root)
            self.assertFalse(first.exists())
            (root / "2222.bin").write_bytes(b"test")
            self.assertEqual(factory.install(root, models, root), 2)
            self.assertEqual(factory.install(root, models, root), 0)
            self.assertEqual(factory.select(root, "1111", pin, fw), first)
            self.assertIsNone(factory.select(root, "1111", dict(pin, storage="i2c"), fw))
            fw.write_bytes(b"different")
            with self.assertRaises(ValueError):
                factory.select(root, "1111", pin, fw)
            for bad in (b"data", b"x"):
                first.write_bytes(bad)
                with self.assertRaises(ValueError):
                    factory.install(root, models, root)
                self.assertEqual(first.read_bytes(), bad)
            first.unlink()
            first.symlink_to(root / "2222.bin")
            with self.assertRaises(ValueError):
                factory.checked(first, pin)


if __name__ == "__main__":
    unittest.main()
