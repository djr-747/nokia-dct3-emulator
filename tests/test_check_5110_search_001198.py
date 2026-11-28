#!/usr/bin/env python3
"""Focused synthetic tests for the native SEARCH_LIST proof parser."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

# Keep the focused test directly runnable (`python3 tests/...`) as well as
# importable by a repository-level test runner.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.check_5110_search_001198 import EXPECTED_WINDOWS, check_lines


REQUEST_STEP = 100
FIRST_GEN = 3


def fixture(
    *,
    windows: int = EXPECTED_WINDOWS,
    bad_mode: int | None = None,
    bad_drop: int | None = None,
    omit_end: bool = False,
    bad_window_id: int | None = None,
    bad_pc: bool = False,
    wrong_report_len: int | None = None,
    include_pcs: bool = True,
    include_mode9: bool = True,
) -> tuple[list[str], list[str]]:
    payload = "001198" + ("00" * 65)
    stdout = [
        f"[mdi] cosim m2d snd op=1A len=68 word=28 step={REQUEST_STEP} data={payload}",
        # The MCU observer is a duplicate view of the same ring transaction.
        f"[mdi] mcu   m2d snd op=1A len=68 word=28 step={REQUEST_STEP} data={payload}",
    ]
    stderr: list[str] = []

    # These preamble windows are deliberately different modes/shapes and must
    # not be counted as part of the mode-0C measurement sweep.
    stderr.extend(
        [
            "[dsp54] RF-BLOCK-ARM gen=1 host=10 rtc=10 deadline=20 period_qs=32 mode=0001 desc=0000",
            "[rf] WINDOW-START id=1 fifo=0 under=0 drop=0",
            "[rf] WINDOW-END id=1 blocks=632 events=632 words=20224 reads=20224 fifo_reads=20224 empty_enabled=0 disabled_reads=0 fifo=0->0 under=0->0 drop=0->0",
            "[dsp54] RF-BLOCK-ARM gen=2 host=30 rtc=30 deadline=40 period_qs=32 mode=0002 desc=0000",
            "[rf] WINDOW-START id=2 fifo=0 under=0 drop=0",
            "[rf] WINDOW-END id=2 blocks=22 events=22 words=704 reads=704 fifo_reads=704 empty_enabled=0 disabled_reads=0 fifo=0->0 under=0->0 drop=0->0",
        ]
    )

    for offset in range(windows):
        gen = FIRST_GEN + offset
        mode = 0x0D if bad_mode == gen else 0x0C
        window_id = gen + 100000 if bad_window_id == gen else gen
        drop_start = "1" if bad_drop == gen else "0"
        drop_end = "1->1" if bad_drop == gen else "0->0"
        arm_step = 1000 + offset * 10
        stderr.append(
            f"[dsp54] RF-BLOCK-ARM gen={gen} host={arm_step} rtc={arm_step} "
            f"deadline={arm_step + 384} period_qs=32 mode={mode:04x} desc=0000"
        )
        stderr.append(
            f"[rf] WINDOW-START id={window_id} fifo=0 under=0 drop={drop_start}"
        )
        if not (omit_end and offset == windows - 1):
            stderr.append(
                f"[rf] WINDOW-END id={gen} blocks=11 events=11 words=352 reads=352 "
                f"fifo_reads=352 empty_enabled=0 disabled_reads=0 fifo=0->0 "
                f"under=0->0 drop={drop_end}"
            )

    if include_pcs:
        report_insn = 156195416 if bad_pc else 156195415
        stderr.extend(
            [
                "[corepcwhen] pc=0a17 hit=1 insn=156195414 fn=0000 t2=0000 t3=0000 t1=0000 active=0000 flags=0000 desc=0000 next=0000",
                f"[corepcwhen] pc=47f6 hit=1 insn={report_insn} fn=0000 t2=0000 t3=0000 t1=0000 active=0000 flags=0000 desc=0000 next=0000",
            ]
        )

    # The post-sweep mode-09 arm is optional and intentionally has no END in
    # this fixture, matching the truncated tail of the native r2 artifact.
    if include_mode9:
        mode9_gen = FIRST_GEN + windows
        stderr.extend(
            [
                f"[dsp54] RF-BLOCK-ARM gen={mode9_gen} host=999999 rtc=999999 deadline=1000000 period_qs=32 mode=0009 desc=0000",
                f"[rf] WINDOW-START id={mode9_gen} fifo=0 under=0 drop=0",
            ]
        )

    report_len = wrong_report_len if wrong_report_len is not None else 162
    stdout.append(
        f"[mdi] cosim d2m rcv op=8B len={report_len} word=169 step=200000000 "
        f"data={'00' * report_len}"
    )
    return stdout, stderr


class Search001198CheckerTests(unittest.TestCase):
    def test_real_shape_passes_and_deduplicates_mdi_views(self) -> None:
        stdout, stderr = fixture()
        result = check_lines(stdout, stderr)
        self.assertTrue(result.ok, result.errors)
        self.assertEqual(result.arm_count, EXPECTED_WINDOWS)
        self.assertEqual(result.complete_count, EXPECTED_WINDOWS)
        self.assertEqual(result.report_count, 1)
        self.assertEqual(result.pc_count, 2)

    def test_missing_window_end_fails_closed(self) -> None:
        stdout, stderr = fixture(omit_end=True)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("WINDOW-END count" in error for error in result.errors))

    def test_mode0c_count_rejects_a_non_mode0c_generation(self) -> None:
        stdout, stderr = fixture(bad_mode=17)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("RF-BLOCK-ARM count" in error for error in result.errors))

    def test_nonzero_drop_is_not_inferred_or_ignored(self) -> None:
        stdout, stderr = fixture(bad_drop=19)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("id=19 has nonzero drop" in error for error in result.errors))

    def test_window_id_must_match_generation(self) -> None:
        stdout, stderr = fixture(bad_window_id=17)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("gen=17 lacks matching WINDOW-START" in error for error in result.errors))

    def test_corepcwhen_report_pair_must_be_consecutive(self) -> None:
        stdout, stderr = fixture(bad_pc=True)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("not consecutive" in error for error in result.errors))

    def test_report_requires_native_cosim_162_byte_wire_record(self) -> None:
        stdout, stderr = fixture(wrong_report_len=161)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("D2M8B" in error for error in result.errors))

    def test_missing_window_observer_does_not_pass(self) -> None:
        stdout, stderr = fixture(windows=0, include_pcs=False)
        result = check_lines(stdout, stderr)
        self.assertFalse(result.ok)
        self.assertTrue(any("RF-BLOCK-ARM count" in error for error in result.errors))

    def test_mdisnd_pc_is_a_stderr_request_fallback(self) -> None:
        stdout, stderr = fixture()
        stdout = [line for line in stdout if "m2d snd op=1A" not in line]
        stderr.insert(
            0,
            "[dsp54] MDISND-PC #1 op=1A len=68 old=28 new=63 "
            f"data={'001198' + ('00' * 65)} mcu_pc=0x27183E host=100 dsp=100 mcu=100",
        )
        result = check_lines(stdout, stderr)
        self.assertTrue(result.ok, result.errors)


if __name__ == "__main__":
    unittest.main()
