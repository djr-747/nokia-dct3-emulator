#!/usr/bin/env python3
"""Run one owned qualifier process and report CPU including waited descendants.

The relay waits for its durable storage child during shutdown, so its child's
CPU is included in RUSAGE_CHILDREN. This wrapper's own startup/forwarding CPU
is also charged. It does not sample or inspect emulator/handset state. Launch
it inside the runner's owned process group; the runner still owns final cleanup.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import resource
import signal
import subprocess
import time


def cpu_seconds(usage):
    return usage.ru_utime + usage.ru_stime


def run(report: Path, command: list[str]) -> int:
    if not command:
        raise ValueError("missing accounted command")
    if report.exists():
        raise FileExistsError(report)
    if not report.parent.is_dir():
        raise FileNotFoundError(report.parent)
    child = None
    pending_signal = None

    def forward(signum, _frame):
        nonlocal pending_signal
        pending_signal = signum
        if child is not None:
            try:
                child.send_signal(signum)
            except ProcessLookupError:
                pass

    previous = {sig: signal.signal(sig, forward) for sig in (signal.SIGTERM, signal.SIGINT)}
    before = cpu_seconds(resource.getrusage(resource.RUSAGE_CHILDREN))
    started = time.monotonic()
    try:
        child = subprocess.Popen(command)
        if pending_signal is not None:
            child.send_signal(pending_signal)
        status = child.wait()
        waited = cpu_seconds(resource.getrusage(resource.RUSAGE_CHILDREN)) - before
        own = cpu_seconds(resource.getrusage(resource.RUSAGE_SELF))
        result = dict(schema=1, scope="wrapper-and-waited-descendants", returncode=status,
                      wall_s=time.monotonic()-started, self_cpu_s=own,
                      waited_cpu_s=waited, cpu_s=own+waited)
        fd = os.open(report, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
        with os.fdopen(fd, "w") as stream:
            json.dump(result, stream, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        return status if status >= 0 else 128-status
    finally:
        # The outer runner owns timeout/group cleanup. Restore handlers so
        # importing this helper into a focused test has no lasting side effect.
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("missing command after --")
    return run(args.report, command)


if __name__ == "__main__":
    raise SystemExit(main())
