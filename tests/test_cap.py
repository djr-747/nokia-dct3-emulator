#!/usr/bin/env python3
"""Check the actual OS file-size limit, including Bash's POSIX unit change."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
MIB = 1024 * 1024


class CaptureLimitTest(unittest.TestCase):
    def test_limit_and_oversized_writer_in_both_shell_modes(self):
        for posix in (False, True):
            with self.subTest(posix=posix), tempfile.TemporaryDirectory() as tmp:
                env = dict(os.environ)
                env.pop("POSIXLY_CORRECT", None)
                if posix:
                    env["POSIXLY_CORRECT"] = "1"
                log = Path(tmp) / "capture.log"
                capture = [str(ROOT / "tools/cap.sh"), "-m", "1", str(log), "--"]
                subprocess.run(capture + [
                    "python3", "-c",
                    "import resource; print(resource.getrlimit(resource.RLIMIT_FSIZE))",
                ], env=env, check=True)
                self.assertEqual(log.read_text().strip(), f"({MIB}, {MIB})")

                written = subprocess.run(capture + [
                    "dd", "if=/dev/zero", "bs=1048576", "count=2", "status=none",
                ], env=env)
                self.assertEqual(written.returncode, -signal.SIGXFSZ)
                self.assertEqual(log.stat().st_size, MIB)


if __name__ == "__main__":
    unittest.main()
