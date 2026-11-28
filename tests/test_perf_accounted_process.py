#!/usr/bin/env python3
"""Real subprocess accounting includes the relay's waited storage topology."""
import json
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/perf"))
import accounted_process


class AccountingTest(unittest.TestCase):
    def test_real_child_and_waited_grandchild_cpu_are_reported_privately(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = Path(tmp) / "cpu.json"
            # Same process topology as relay -> storage worker, without sockets,
            # compiler, firmware or a native emulator. The parent waits its child.
            grandchild = ("import json,resource; sum(range(100000)); "
                          "r=resource.getrusage(resource.RUSAGE_SELF); print(r.ru_utime+r.ru_stime)")
            code = ("import json,resource,subprocess,sys; "
                    f"r=subprocess.run([sys.executable,'-c',{grandchild!r}],check=True,capture_output=True,text=True); "
                    "p=resource.getrusage(resource.RUSAGE_SELF); "
                    "print(json.dumps(dict(parent_cpu_s=p.ru_utime+p.ru_stime,grandchild_cpu_s=float(r.stdout))))")
            result = subprocess.run([sys.executable, ROOT / "tools/perf/accounted_process.py",
                                     "--report", report, "--", sys.executable, "-c", code],
                                    timeout=5, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0)
            measured = json.loads(report.read_text())
            self.assertEqual(measured["scope"], "wrapper-and-waited-descendants")
            self.assertEqual(measured["returncode"], 0)
            self.assertGreater(measured["waited_cpu_s"], 0)
            self.assertGreater(measured["self_cpu_s"], 0)
            topology = json.loads(result.stdout)
            self.assertGreater(topology["grandchild_cpu_s"], 0)
            self.assertGreaterEqual(measured["waited_cpu_s"] + 0.000002,
                                    topology["parent_cpu_s"] + topology["grandchild_cpu_s"])
            self.assertAlmostEqual(measured["cpu_s"], measured["self_cpu_s"] + measured["waited_cpu_s"])
            self.assertEqual(stat.S_IMODE(report.stat().st_mode), 0o600)

    def test_existing_report_never_launches_or_overwrites(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = Path(tmp) / "cpu.json"
            report.write_text("preserved")
            with patch.object(accounted_process.subprocess, "Popen") as spawn:
                with self.assertRaises(FileExistsError):
                    accounted_process.run(report, ["unused"])
                spawn.assert_not_called()
            self.assertEqual(report.read_text(), "preserved")

    def test_failed_command_keeps_its_real_exit_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = Path(tmp) / "cpu.json"
            status = accounted_process.run(report, [sys.executable, "-c", "raise SystemExit(7)"])
            self.assertEqual(status, 7)
            self.assertEqual(json.loads(report.read_text())["returncode"], 7)


if __name__ == "__main__":
    unittest.main()
