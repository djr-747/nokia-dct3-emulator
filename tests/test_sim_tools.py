#!/usr/bin/env python3
"""Portable card CLI and physical reader framing, no handset or device required."""
import functools
import operator
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
CARD = ROOT / "build/sim_card"
PROBE = ROOT / "build/simprobe"
FIXTURES = ROOT / "tests/fixtures/sim"


class Store(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)

    def card(self, *args, ok=True):
        result = subprocess.run([CARD, *args], cwd=self.directory, capture_output=True,
                                text=True, timeout=5,
                                env={"SIM_DIR": str(self.directory), "PATH": os.defpath})
        self.assertEqual(ok, result.returncode == 0, result.stderr + result.stdout)
        return result.stdout.strip()

    def test_create_copy_and_provision(self):
        a = self.directory / "A.d3sim"
        self.card("new", "telstra", a)
        original = a.read_bytes()
        magic, version, kind, length, checksum = struct.unpack_from("<6sBBII", original)
        self.assertEqual((magic, version, kind), (b"D3SIM\0", 1, 0))
        self.assertEqual(length, len(original))
        self.assertEqual(checksum, zlib.adler32(original[16:]))
        self.assertEqual(a.stat().st_mode & 0o077, 0)
        self.assertIn("toolkit=Telstra", self.card("info", a))
        self.card("new", "optus", a, ok=False)
        self.card("new", "unknown", "other.d3sim", ok=False)
        self.card("new", "optus", "B.d3sim")
        self.assertIn("toolkit=Optus", self.card("info", "B.d3sim"))
        self.card("copy", a, "C.d3sim")
        self.assertEqual((self.directory / "C.d3sim").read_bytes(), original)
        self.card("set-binary", a, "7F20/6F7E", "FFFFFFFF05F51000020000", "D.d3sim")
        self.assertNotEqual((self.directory / "D.d3sim").read_bytes(), original)
        self.card("set-binary", a, "7F20/6F7E", "FF", "short.d3sim", ok=False)
        self.card("set-binary", a, "7F10/6F3C", "FF", "record.d3sim", ok=False)
        self.assertEqual(a.read_bytes(), original)
        self.assertEqual(self.card("list").splitlines(), [c + ".d3sim" for c in "ABCD"])
        self.assertFalse(list(self.directory.glob("*.tmp.*")))

    def file_offsets(self, image):
        files = {}
        at = 73
        for _ in range(struct.unpack_from("<H", image, 71)[0]):
            df, ef, length = struct.unpack_from("<HHH", image, at)
            files[df, ef] = at
            at += 9 + length
        self.assertEqual(at, len(image))
        self.assertEqual(len(files), 95)
        return files

    def test_fdn_service_is_opt_in(self):
        for profile in ("default", "telstra", "optus"):
            with self.subTest(profile=profile):
                base = self.directory / f"{profile}.d3sim"
                offered = self.directory / f"{profile}-fdn.d3sim"
                self.card("new", profile, base)
                self.card("new", profile, "--fdn", offered)
                expected = bytearray(base.read_bytes())
                offsets = self.file_offsets(expected)
                for df in (0x7F20, 0x7F21):
                    first = offsets[df, 0x6F38] + 9
                    self.assertEqual(expected[first] & 0x30, 0)
                    expected[first] |= 0x30
                struct.pack_into("<I", expected, 12, zlib.adler32(expected[16:]))
                self.assertEqual(offered.read_bytes(), expected)
                self.card("info", offered)
                self.card("new", profile, "--fdn", base, ok=False)
        self.card("new", "telstra", "--fdn", "--sms-records", "2", "first.d3sim")
        self.card("new", "telstra", "--sms-records", "2", "--fdn", "last.d3sim")
        self.assertEqual((self.directory / "first.d3sim").read_bytes(),
                         (self.directory / "last.d3sim").read_bytes())
        self.assertIn("sms_records=2", self.card("info", "first.d3sim"))
        for args in [("--fdn",), ("--fdn", "--fdn", "x"), ("--sms-records", "2", "--fdn"),
                     ("--sms-records", "1", "--sms-records", "2", "x"),
                     ("--fdn", "--sms-records", "0", "x"), ("--unknown", "x")]:
            self.card("new", "optus", *args, ok=False)
            self.assertFalse((self.directory / args[-1]).exists())

    def test_rechecksummed_invalid_media(self):
        # Exercise semantic validation independently of the integrity check.
        src = self.directory / "card.d3sim"
        self.card("new", "optus", src)
        image = src.read_bytes()
        files = self.file_offsets(image)
        imsi = files[0x7F20, 0x6F07]
        phonebook = files[0x7F10, 0x6F3A]
        for index, value in [
            (6, 2), (7, 1), (8, 0),                 # wrong format, kind or size
            (32, 0xFF), (48, 4), (49, 11), (50, 2), # bad CHV1 and counters
            (70, 5), (71, 129),                     # profile and file limits
            (73, 1), (73 + 2, 0xE3),                # bad parent or missing ICCID
            (imsi + 9, 9), (imsi + 11, 0xAD),      # damaged IMSI coding
            (phonebook + 6, 7), (phonebook + 7, 0), (phonebook + 8, 2),
        ]:
            with self.subTest(index=index):
                self.assertNotEqual(image[index], value)
                bad = bytearray(image)
                bad[index] = value
                struct.pack_into("<I", bad, 12, zlib.adler32(bad[16:]))
                src.write_bytes(bad)
                self.card("info", src, ok=False)

    def test_migration_protects_original(self):
        for i, filename in enumerate(["legacy-raw.fixture", "legacy-boot.fixture"]):
            original = (FIXTURES / filename).read_bytes()
            src = self.directory / (str(i) + ".swiccfs")
            dst = src.with_suffix(".d3sim")
            src.write_bytes(original)
            self.assertIn("format=legacy", self.card("info", src))
            self.card("migrate", src, src, ok=False)
            self.card("migrate", src, dst)
            self.assertIn("format=d3sim", self.card("info", dst))
            self.assertEqual(src.read_bytes(), original)

    def test_bad_inputs_and_symlinks(self):
        a = self.directory / "A.d3sim"
        self.card("new", "default", a)
        b = self.directory / "B.d3sim"
        b.symlink_to(a)
        self.assertEqual(self.card("list"), a.name)
        self.card("copy", b, "bad.d3sim", ok=False)
        self.card("new", "optus", b, ok=False)
        self.card("info", self.directory, ok=False)
        b.unlink()
        for invalid in [b"", a.read_bytes()[:-1], b"x" * 65537, b"{}"]:
            b.write_bytes(invalid)
            self.card("migrate", b, "bad.d3sim", ok=False)
        self.assertFalse((self.directory / "bad.d3sim").exists())


class Bridge(unittest.TestCase):
    def test_cold_reset_select_and_read(self):
        # Exercise the actual termios adapter. An INS ACK, a NULL and a
        # response split across USB frames exercise both T=0 directions.
        master, slave = pty.openpty()
        self.addCleanup(os.close, slave)
        self.addCleanup(os.close, master)

        def read_exact(n):
            data = b""
            while len(data) < n:
                self.assertTrue(select.select([master], [], [], 4)[0], "reader timeout")
                chunk = os.read(master, n - len(data))
                self.assertTrue(chunk, "unexpected end of reader data")
                data += chunk
            return data

        def exchange(expected, response):
            sync, cmd, length = struct.unpack("<BBH", read_exact(4))
            self.assertEqual(sync, 0xA5)
            body = read_exact(length + 1)
            self.assertEqual(functools.reduce(operator.xor, body), cmd ^ (length & 255) ^ (length >> 8))
            self.assertEqual(bytes([cmd]) + body[:-1], bytes.fromhex(expected))
            answer = bytes.fromhex(response)
            frame = struct.pack("<BH", 0, len(answer)) + answer
            os.write(master, b"\x5a" + frame + bytes([functools.reduce(operator.xor, frame)]))

        with subprocess.Popen([PROBE, os.ttyname(slave), "iccid"], env={"PATH": os.defpath},
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as proc:
            try:
                exchange("01", "64 33 73 69 6d")
                exchange("02", "3b 60 00 00")
                exchange("04 a0 a4 00 00 02", "60 a4")
                exchange("04 3f 00", "9f 17")
                exchange("04 a0 a4 00 00 02", "a4")
                exchange("04 2f e2", "9f 0f")
                exchange("04 a0 b0 00 00 0a", "b0 98 16 10 00")
                exchange("04", "00 00 00 00 10 f1 90 00")
                exchange("03", "")
                out, err = proc.communicate(timeout=3)
                self.assertEqual(proc.returncode, 0, err)
                self.assertIn("ICCID", out)
                self.assertIn("98 16 10 00 00 00 00 00 10 F1", out.upper())
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=3)


if __name__ == "__main__":
    unittest.main()
