#!/usr/bin/env python3
"""Focused tests for the MDISND trace/replay helper."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.mdi_replay import (  # noqa: E402
    TraceError,
    build_spec,
    iter_records,
    read_range,
    target_hosts,
)


def line(
    seq: int,
    op: str = "02",
    length: int = 2,
    data: str = "0000",
    host: int = 100,
    mcu_pc: str = "0x000000",
) -> str:
    return (
        f"[dsp54] MDISND-PC #{seq} op={op} len={length} old=0 new=1 "
        f"data={data} mcu_pc={mcu_pc} host={host} dsp={host} mcu={host} "
        "dsp_pc=0000 st1=0000 imr=0000 ifr=0000 idle=0 op02_timing=0000\n"
    )


class MdiReplayTests(unittest.TestCase):
    def test_stream_parser_accepts_zero_owner_and_retains_empty_payload(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.err"
            path.write_text(
                line(0, mcu_pc="0")
                + line(1, op="3C", length=154, data="", host=200),
                encoding="utf-8",
            )
            records = list(iter_records(path))
        self.assertEqual(records[0].mcu_pc, 0)
        self.assertTrue(records[0].complete)
        self.assertFalse(records[1].complete)
        self.assertEqual(records[1].length, 154)

    def test_range_requires_every_selected_record_in_order(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.err"
            path.write_text(line(0) + line(2), encoding="utf-8")
            with self.assertRaisesRegex(TraceError, "missing selected sequence #1"):
                read_range(path, 0, 2)

    def test_fixed_spacing_and_source_deltas(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.err"
            path.write_text(line(0, host=100) + line(1, host=240), encoding="utf-8")
            records = read_range(path, 0, 1)
        self.assertEqual(target_hosts(records, first_host=1000, spacing=50), [1000, 1050])
        self.assertEqual(
            target_hosts(records, first_host=1000, preserve_source_deltas=True),
            [1000, 1140],
        )

    def test_explicit_times_and_incomplete_export_fail_closed(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.err"
            path.write_text(line(0) + line(1, op="3C", length=154, data="", host=240), encoding="utf-8")
            records = read_range(path, 0, 1)
        with self.assertRaisesRegex(TraceError, "incomplete payload"):
            build_spec(records, [1000, 1200])
        with self.assertRaisesRegex(TraceError, "count 1 does not match"):
            target_hosts(records, explicit_times=[1000])

    def test_cli_emits_machine_only_spec_and_ledger(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "trace.err"
            ledger = root / "ledger.json"
            trace.write_text(line(23, host=10) + line(24, host=20), encoding="utf-8")
            result = subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "tools/mdi_replay.py"),
                    "emit",
                    str(trace),
                    "23:24",
                    "--times",
                    "500,750",
                    "--ledger",
                    str(ledger),
                ],
                check=False,
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stderr, "")
            self.assertEqual(result.stdout.strip(), "500:02:2:0000;750:02:2:0000")
            payload = json.loads(ledger.read_text(encoding="utf-8"))
            self.assertEqual([row["target_host"] for row in payload["records"]], [500, 750])
            self.assertEqual(payload["records"][0]["mcu_pc"], 0)


if __name__ == "__main__":
    unittest.main()
