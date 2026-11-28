"""Gated-frontier contract: parallel windowed execution must still boot.

The async window scheduler (DSP54_THREAD_SCHED=parallel) overlaps the
DSP worker with MCU execution. Causality is preserved by syncing at
the MCU<->DSP transaction funnels, so a windowed run must reach the
same guest outcome as the exact reference: full boot and network
registration, with no reset. If this fails, the window class is not
guest-equivalent and parallel must stay in full-sync form.
"""

from __future__ import annotations

import os
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "dct3_boot_trace"
FW = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
STEPS = "60000000"


def run_boot(
    extra_env: dict[str, str], steps: str = STEPS, mdilog: bool = True
) -> str:
    env = dict(os.environ)
    env.update({"DSP54_COSIM": "1", **extra_env})
    if mdilog:
        env["MDILOG"] = "1"
    else:
        env.pop("MDILOG", None)
    proc = subprocess.run(
        [str(BIN), str(FW), steps],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=900,
    )
    if proc.returncode != 0:
        raise AssertionError(
            f"boot_trace rc={proc.returncode}\n{proc.stdout[-2000:]}\n{proc.stderr[-2000:]}"
        )
    return proc.stdout + proc.stderr


def lcd_nonzero_pixels() -> int:
    """Nonzero pixels in the LCD dump the boot just wrote.

    The standby screen (clock, bars, Menu) has thousands; a handset
    that never booted leaves the framebuffer all zero. This is the
    boot-behaviour oracle, independent of log verbosity.
    """
    pgm = (ROOT / "build" / "lcd.pgm").read_bytes()
    # P5 header: "P5\n84 48\n255\n" then one byte per pixel.
    header_end = pgm.rindex(b"255\n") + 4
    return sum(1 for b in pgm[header_end:] if b)


class ThreadedFrontierTests(unittest.TestCase):
    def test_exact_threaded_registers(self) -> None:
        out = run_boot({"DSP54_EXEC": "threaded"})
        self.assertIn("REG-RESULT final verdict=REGISTERED", out)

    def test_parallel_window_boots(self) -> None:
        # No MDILOG: logging would slow the main thread enough to mask
        # the race this test exists to catch. Two runs: the failure is
        # nondeterministic, so one green run proves nothing.
        lcd = ROOT / "build" / "lcd.pgm"
        for attempt in (1, 2):
            if lcd.exists():
                lcd.unlink()
            run_boot(
                {
                    "DSP54_EXEC": "threaded",
                    "DSP54_THREAD_SCHED": "parallel",
                    "DSP54_THREAD_WINDOW": "64",
                },
                steps="100000000",
                mdilog=False,
            )
            pixels = lcd_nonzero_pixels()
            self.assertGreater(
                pixels, 500, f"attempt {attempt}: LCD has {pixels} nonzero pixels"
            )


if __name__ == "__main__":
    unittest.main()
