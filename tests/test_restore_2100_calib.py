import subprocess
import sys
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools" / "restore_2100_calib.py"
FLASH_BASE = 0x200000
EE_LO = 0x3F0000
CALIB_LO = 0x3FC000
CALIB_HI = 0x400000
CALIB_REC = 0x3FC026
CALIB_LEN = 0x11C


def make_image(size, base, fill):
    data = bytearray([fill]) * size
    rec = CALIB_REC - base
    data[rec:rec + CALIB_LEN] = bytes([fill & 0x7F]) * CALIB_LEN
    checksum = sum(data[rec:rec + CALIB_LEN]) & 0xFFFF
    data[rec + CALIB_LEN:rec + CALIB_LEN + 4] = checksum.to_bytes(4, "big")
    return data


class Restore2100CalibTests(unittest.TestCase):
    def test_repairs_full_and_raw_inputs_preserving_lower_bytes(self):
        formats = [
            (CALIB_HI - FLASH_BASE, FLASH_BASE, CALIB_HI - EE_LO, EE_LO),
            (CALIB_HI - EE_LO, EE_LO, CALIB_HI - FLASH_BASE, FLASH_BASE),
        ]
        for input_size, input_base, ref_size, ref_base in formats:
            with self.subTest(input_base=hex(input_base)), tempfile.TemporaryDirectory() as td:
                tmp_path = Path(td)
                broken = make_image(input_size, input_base, 0x22)
                # Erase calibration while leaving lower NVRAM recognizable.
                calib_start = CALIB_LO - input_base
                broken[calib_start:calib_start + CALIB_HI - CALIB_LO] = (
                    bytes([0xFF]) * (CALIB_HI - CALIB_LO)
                )
                reference = make_image(ref_size, ref_base, 0x35)
                src = tmp_path / ("broken.fls" if input_base == FLASH_BASE else "broken.bin")
                ref = tmp_path / "reference.bin"
                out = tmp_path / "fixed.out"
                src.write_bytes(broken)
                ref.write_bytes(reference)

                result = subprocess.run(
                    [sys.executable, str(TOOL), str(src), "--ref", str(ref), "-o", str(out)],
                    text=True,
                    capture_output=True,
                    check=False,
                )

                self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                restored = out.read_bytes()
                self.assertEqual(len(restored), input_size)
                self.assertEqual(restored[:calib_start], broken[:calib_start])
                self.assertEqual(
                    restored[calib_start:],
                    reference[CALIB_LO - ref_base:CALIB_HI - ref_base],
                )
                self.assertIn("MISMATCH", result.stdout)
                self.assertIn("now:", result.stdout)
                self.assertIn("OK", result.stdout)

    def test_refuses_unsupported_input_size(self):
        with tempfile.TemporaryDirectory() as td:
            src = Path(td) / "wrong-size.fls"
            src.write_bytes(b"not a supported image size")
            result = subprocess.run(
                [sys.executable, str(TOOL), str(src), "--check"],
                text=True,
                capture_output=True,
                check=False,
            )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(
            "expected a 2 MiB 2100 image or 64 KiB raw EEPROM partition",
            result.stderr,
        )


if __name__ == "__main__":
    unittest.main()
