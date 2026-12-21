"""Focused checks for the 3310 ROM6 registration trace contract."""

from __future__ import annotations

import contextlib
import importlib.util
import io
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "tools/guards/check_registration_setup.py"
SPEC = importlib.util.spec_from_file_location("check_registration_setup", SCRIPT)
assert SPEC is not None and SPEC.loader is not None
GUARD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GUARD)


class Registration3310Tests(unittest.TestCase):
    def setUp(self) -> None:
        self.power = ("[mdi] cosim d2m rcv op=8B len=162 word=147 step=31000000 "
                      "data=00300001FFDC" + "".join(f"{n:04X}FF8D" for n in range(2, 41)))
        self.ranked = ("[mdi] cosim m2d snd op=56 len=160 word=42 step=31002000 "
                       "data=0001" + "FFFF" * 79)
        self.lines = [
            "  budget : 100000000 insns",
            self.power,
            self.ranked,
            "[mdi] cosim d2m rcv op=80 len=14  word=205 step=37566458 mcu=37566457 data=400000000015000100001400B95E",
            "[mdi] cosim m2d snd op=02 len=20  word=41  step=37571917 mcu=37571916 data=0405050000000050500000010000000000000693",
            "[mdi] cosim d2m rcv op=80 len=33  word=213 step=46761719 mcu=46761718 data=5005000006CB0001000023FEFEC5E6C4A74D0B465466E727C8EEC02BCD62C1C3D8",
            "[dsp54] DSPRST: DSP RELEASED (0x20002 bit0=1) -> reset vec 0xFF80 @dsp_steps=569k",
            "[dsp54] DSP HELD in reset (0x20002 bit0=0) @dsp_steps=1270k",
            "[dsp54] DSPRST: WARM BOOT (release #2) -> 0xFF80, CPU reset + DARAM PRESERVED @dsp_steps=1343k",
            "[dsp54] PRIVATE-OBS-AUDIT count=20 allowed=20",
            "[dsp54] PRIVATE-MUTATION-AUDIT count=0 allowed=0",
            "[dsp54] HOST-OBS-AUDIT count=0 allowed=0",
            "=== stopped: budget reached ===",
        ]

    def check_lines(self, lines: list[str], extra_env: list[str] | None = None) -> tuple[int, str]:
        with tempfile.TemporaryDirectory() as temp_dir:
            temp_path = Path(temp_dir)
            trace = temp_path / "trace.log"
            manifest = temp_path / "env.txt"
            trace.write_text("\n".join(lines), encoding="utf-8")
            env = [
                "PATH=/usr/bin:/bin", "LC_ALL=C", "TZ=UTC",
                f"TMPDIR={temp_path}",
                "DSP54_COSIM=1", "DSP54_LOG=1", f"DSP54_IMAGE={temp_path / 'rom6.bin'}",
                "DSP54_PRIVATE_OBS=1", "DSP54_PRIVATE_OBS_AUDIT=1",
                "DSP54_PRIVATE_MUTATION_AUDIT=1", "DSP54_HOST_OBS=1",
                "DSP54_HOST_OBS_AUDIT=1", "RAMWATCH=0x11FD09", "RAMWATCHLEN=1",
                "MDILOG=1",
            ]
            manifest.write_text("\n".join([*env, *(extra_env or [])]), encoding="utf-8")
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                result = GUARD.check_3310_trace(trace, manifest, 100_000_000)
            return result, output.getvalue()

    def test_ordered_registration_reaches_budget(self) -> None:
        result, output = self.check_lines(self.lines)
        self.assertEqual(result, 0, output)

    def test_stored_carrier_before_scan_is_independent(self) -> None:
        stored = self.ranked.replace("31002000", "12000000").replace("data=0001", "data=024A")
        result, output = self.check_lines([self.lines[0], stored, *self.lines[1:]])
        self.assertEqual(result, 0, output)

    def test_good_first_sch_cannot_hide_a_vacant_candidate(self) -> None:
        extra = self.ranked.replace("data=0001FFFF", "data=00010373")
        result, output = self.check_lines([*self.lines[:2], extra, *self.lines[2:]])
        self.assertEqual(result, 1)
        self.assertIn("only ARFCN 1", output)

    def test_missing_or_truncated_ranked_list_fails(self) -> None:
        for bad in ("", self.ranked[:-4], self.ranked.replace("len=160", "len=158")):
            with self.subTest(bad=bad):
                result, output = self.check_lines([*self.lines[:2], bad, *self.lines[3:]])
                self.assertEqual(result, 1)
                self.assertIn("ranked op=56", output)

    def test_power_report_must_precede_ranked_list(self) -> None:
        result, output = self.check_lines([self.lines[0], self.ranked, self.power, *self.lines[3:]])
        self.assertEqual(result, 1)
        self.assertIn("missing op=8B", output)

    def test_late_ranked_list_cannot_justify_earlier_sch(self) -> None:
        lines = self.lines.copy()
        lines[2], lines[3] = lines[3], lines[2]
        result, output = self.check_lines(lines)
        self.assertEqual(result, 1)
        self.assertIn("ranked op=56, then op=80/14", output)

    def test_missing_op02_fails(self) -> None:
        result, output = self.check_lines([line for line in self.lines if "op=02 " not in line])
        self.assertEqual(result, 1)
        self.assertIn("missing MCU-to-DSP op=02", output)

    def test_missing_full_response_fails(self) -> None:
        result, output = self.check_lines([line for line in self.lines if "op=80 len=33 " not in line])
        self.assertEqual(result, 1)
        self.assertIn("missing D2M op=80 len=33", output)

    def test_wrong_order_fails(self) -> None:
        lines = self.lines.copy()
        lines[3], lines[4] = lines[4], lines[3]
        result, output = self.check_lines(lines)
        self.assertEqual(result, 1)
        self.assertIn("registration order/steps", output)

    def test_reset_fails(self) -> None:
        result, output = self.check_lines([*self.lines[:-1], "[reset] CATCH reason=1", self.lines[-1]])
        self.assertEqual(result, 1)
        self.assertIn("caught firmware reset", output)

    def test_normal_dsp_reset_lifecycle_text_passes(self) -> None:
        result, output = self.check_lines(self.lines)
        self.assertEqual(result, 0, output)

    def test_reset_recovery_override_fails(self) -> None:
        result, output = self.check_lines(self.lines, ["RESET_RECOVER=1"])
        self.assertEqual(result, 1)
        self.assertIn("clean environment has unexpected variables: RESET_RECOVER", output)

    def test_fixed_clock_override_fails(self) -> None:
        result, output = self.check_lines(self.lines, ["DSP54_RATIO_NUM=7", "DSP54_RATIO_DEN=2"])
        self.assertEqual(result, 1)
        self.assertIn("unexpected variables: DSP54_RATIO_DEN,DSP54_RATIO_NUM", output)

    def test_nonzero_mutation_audit_fails(self) -> None:
        lines = [
            line.replace("PRIVATE-MUTATION-AUDIT count=0 allowed=0",
                         "PRIVATE-MUTATION-AUDIT count=1 allowed=1")
            for line in self.lines
        ]
        result, output = self.check_lines(lines)
        self.assertEqual(result, 1)
        self.assertIn("PRIVATE-MUTATION-AUDIT", output)

    def test_halt_fails(self) -> None:
        result, output = self.check_lines([*self.lines[:-1], "DSP halted", self.lines[-1]])
        self.assertEqual(result, 1)
        self.assertIn("halt/fault/assert", output)

    def test_mutation_environment_override_fails(self) -> None:
        result, output = self.check_lines(self.lines, ["DSP54_MUTATE=1"])
        self.assertEqual(result, 1)
        self.assertIn("clean environment has unexpected variables: DSP54_MUTATE", output)


if __name__ == "__main__":
    unittest.main()
