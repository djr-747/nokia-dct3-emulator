"""Local fixture tests. Optionally set NME3_SERVICE to the offline dct3 CLI."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import prepare_6090 as prep


class TestPrepare(unittest.TestCase):
    def test_protect_save(self):
        with tempfile.TemporaryDirectory() as tmp:
            dst = Path(tmp) / "chip.bin"
            seed = b"\xff" * 8192
            prep.install(dst, seed)
            prep.install(dst, seed)
            with self.assertRaises(ValueError):
                prep.install(dst, bytes(8192))
            self.assertEqual(dst.read_bytes(), seed)
            with self.assertRaises(ValueError):
                prep.factory_chip(dst)

    def test_reader_order(self):
        seed = b"\xff" * 8192
        for slot, order in (("radio", b"\0\1"), ("handset", b"\1\0")):
            result = prep.reader_chip(seed, slot)
            self.assertEqual(result, seed[:0x347] + order + seed[0x349:])
        with self.assertRaises(ValueError):
            prep.reader_chip(seed[:-1], "radio")

    def test_canonical_supplements(self):
        seed = b"\xff" * 8192
        # Deliberately distinct source and padding values catch overreads.
        image = bytes(range(256)) * 8192
        for slot in prep.READERS:
            expected = bytearray(prep.reader_chip(seed, slot))
            expected[0x240:0x24E] = bytes.fromhex("2c2d2e2f303132333435f4f5f8f9")
            expected[0x250:0x25C] = bytes.fromhex("fcfdfeff0001020304050607")
            expected[0x2D9] = 0x41
            expected[0x36C:0x370] = bytes(4)
            expected[0x374:0x378] = bytes(4)
            expected[0x37C:0x380] = bytes(4)
            expected[0x384:0x388] = bytes(4)
            expected[0x418] = 0
            expected[0x440:0x465] = bytes(37)
            expected[0x4C4:0x4C8] = bytes(4)
            expected[0x6C8:0x1988] = bytes(150 * 32)
            expected[0x1988:0x1CC3] = (bytes(32) + b"\xff") * 25 + bytes(2)
            expected[0x1D08:0x1D69] = b"\0" + 2 * bytes.fromhex(
                "00002b0d0a08003c0200640032000a00"
                "00000000007010000000000011130901"
                "000002070000000000013d3d30060000")
            self.assertEqual(prep.canonical_chip(seed, slot, image), expected)
            self.assertEqual(seed, b"\xff" * 8192)

        with self.assertRaises(ValueError):
            prep.canonical_chip(seed, "handset", image[:-1])

    def test_reset_fields_preserved(self):
        # The radio supplies these values in menu 4-4. Keep them verbatim.
        reset = bytes(range(256)) * 32
        result = prep.canonical_chip(reset, "handset", bytes(2 << 20))
        self.assertEqual(result[0x330:0x347], reset[0x330:0x347])
        self.assertEqual(result[0x349:0x36C], reset[0x349:0x36C])
        self.assertEqual(result[0x3B8:0x3C0], b"\xff" * 8)
        self.assertEqual(result[0x3C0:0x418], reset[0x3C0:0x418])
        self.assertEqual(result[0x1CE4:0x1D08], reset[0x1CE4:0x1D08])

    def test_bad_reset_chip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "invalid.bin"
            for data in (bytes(8192), bytes(8191), bytes(8193)):
                path.write_bytes(data)
                with self.assertRaises(ValueError):
                    prep.reset_chip(path)
                self.assertEqual(path.read_bytes(), data)

    def test_broadcast_topics_keep_used_slots_and_spare_bytes(self):
        seed = bytearray(b"\xff" * 8192)
        seed[0x3C4:0x3C8] = b"ADG\0"
        seed[0x3CE:0x3D1] = b"50\0"
        seed[0x3F2] = 0
        seed[0x40E:0x411] = b"100"
        result = prep.canonical_chip(bytes(seed), "handset", bytes(2 << 20))
        self.assertEqual(result[0x3C0:0x418], seed[0x3C0:0x418])

    def test_saved_mailbox_note_rate_and_alarm(self):
        seed = bytearray(b"\xff" * 8192)
        seed[0x418:0x41E] = b"12345\0"
        seed[0x440:0x444] = b"ADG\0"
        seed[0x4B8:0x4BC] = b"2.5\0"
        seed[0x4C4:0x4C8] = bytes((12, 35, 0, 0))
        before = bytes(seed[0x418:0x4C8])
        result = prep.canonical_chip(bytes(seed), "radio", bytes(2 << 20))
        self.assertEqual(result[0x418:0x4C8], before)

    def test_phone_book_keeps_used_slots(self):
        seed = bytearray(b"\xff" * 8192)
        seed[0x6C8] = 7
        seed[0x1978:0x197C] = b"LAST"
        ready = prep.canonical_chip(seed, "handset", bytes(2 << 20))
        self.assertEqual(ready[0x6C7:0x6E8], seed[0x6C7:0x6E8])
        self.assertEqual(ready[0x6E8:0x1968], bytes(148 * 32))
        self.assertEqual(ready[0x1968:0x1988], seed[0x1968:0x1988])

    def test_profile_reserved_bytes(self):
        seed = bytes(range(256)) * 32
        result = prep.canonical_chip(seed, "handset", bytes(2 << 20))
        for start in (0x36C, 0x374, 0x37C, 0x384):
            self.assertEqual(result[start:start + 4], bytes(4))
            self.assertEqual(result[start + 4:start + 8], seed[start + 4:start + 8])
        for start in (0x1CE4, 0x1CF0, 0x1CFC):
            self.assertEqual(result[start + 9:start + 12], seed[start + 9:start + 12])
            if start != 0x1CE4:
                self.assertEqual(result[start + 6], seed[start + 6])
        self.assertEqual(result[0x1D69:], seed[0x1D69:])

    @unittest.skipUnless(prep.IMAGE.is_file(), "needs stock 5.13 A")
    def test_stock_gain_tables(self):
        image = prep.IMAGE.read_bytes()
        prep.check_image(image)
        result = prep.canonical_chip(b"\xff" * 8192, "handset", image)
        self.assertEqual(result[0x240:0x25C], bytes.fromhex(
            "030c020202020a02060a00e0df29ffff050505050505050504040000"))

    @unittest.skipUnless(prep.IMAGE.is_file() and prep.RESET.is_file(), "needs a menu 4-4 capture")
    def test_install_from_reset_alone(self):
        source = prep.RESET
        argv = ["prepare_6090", "--firmware", str(prep.IMAGE), "--reset-chip", str(source)]
        with tempfile.TemporaryDirectory() as tmp:
            store = Path(tmp)
            with patch.multiple(prep, IMAGE=store / "radio.fls", FACTORY=store / "stock.bin",
                                RESET=store / "reset.bin", CANONICAL=store / "canonical.bin"), \
                    patch.object(sys, "argv", argv), patch.object(prep, "capture_reset") as capture:
                prep.main()
                prep.main()  # The same input is safe to install again.
                capture.assert_not_called()
                self.assertFalse(prep.FACTORY.exists())
                self.assertEqual(prep.RESET.read_bytes(), source.read_bytes())
                board = prep.CANONICAL.read_bytes()
                self.assertEqual(board[0x347:0x349], b"\1\0")
                radio = prep.canonical_path("radio").read_bytes()
                self.assertEqual(radio, board[:0x347] + b"\0\1" + board[0x349:])

    def test_service_input_is_reproducible(self):
        with patch.object(prep.subprocess, "check_output", side_effect=AssertionError):
            data = prep.service_seed()
        self.assertEqual(len(data), 8192)
        self.assertEqual(prep.hashlib.sha256(data).hexdigest(),
                         "4bf6a5e93103a5cc5fb21ac540f6823620554400e227fe9289c3d1ac35f8c9c8")
        for start, end in ((0, 0x40), (0x5C, 0x68), (0x110, 0x25C),
                           (0x3B8, 0x3C0), (0x400, len(data))):
            self.assertEqual(data[start:end], b"\xff" * (end - start))

    def test_no_hidden_archive_dependency(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(prep, "CHIP", Path(tmp) / "missing"):
            with self.assertRaisesRegex(ValueError, "--service-tool"):
                prep.test_chip()

    @unittest.skipUnless(os.environ.get("NME3_SERVICE"), "needs the offline service CLI")
    def test_factory_preset(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(prep, "STORE", Path(tmp)):
            chip = prep.new_board(Path(os.environ["NME3_SERVICE"]))
            self.assertEqual(len(chip), 8192)
            self.assertFalse(list(Path(tmp).iterdir()))


if __name__ == "__main__":
    unittest.main()
