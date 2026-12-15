#!/usr/bin/env python3
"""Architecture checker self-tests (Units 1-3).

Materializes each fixture in tests/architecture/fixtures/<name>/ into a
throwaway git repo, runs tools/check_architecture.py --root against it, and
asserts the expected exit code plus the expected ARCH FAIL / ARCH PASS token.
Unit 2 fixtures additionally assert per-rule rejection: expect.json may carry
a "rules" list, and every listed rule ID must appear in the checker output
(proving WHICH rule rejected the violation, not just that something failed).

Invocation:
  python3 tests/architecture/run.py            # all fixtures
  python3 tests/architecture/run.py --fixture unclassified-file

Standard library only. Needs git on PATH (fixtures must be inventoried via
`git ls-files -z`, exactly like the real tree).
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
CHECKER = ROOT / "tools" / "check_architecture.py"
FIXTURES = HERE / "fixtures"


def _scratch_parent() -> str | None:
    """TMPDIR-aware scratch parent: $TMPDIR -> worktree tmp/ -> system default.

    Hardcoding /tmp (tempfile's default when TMPDIR is unset, e.g. direct
    script runs outside `make`) turns a quota-capped /tmp into harness
    errors: fixture copies fail with EDQUOT even though the fixtures and
    the checker are fine. Worktree tmp/ is the established repo default
    for staging (roomy, gitignored); $TMPDIR wins when exported (make
    already exports TMPDIR=repo tmp/). Fixture content is unchanged; only
    where the throwaway repos land.
    """
    tmpdir = os.environ.get("TMPDIR")
    if tmpdir:
        return tmpdir
    repo_tmp = ROOT / "tmp"
    try:
        repo_tmp.mkdir(parents=True, exist_ok=True)
    except OSError:
        return None
    return str(repo_tmp)


def run_fixture(name: str, env: dict[str, str]) -> tuple[bool, str]:
    src = FIXTURES / name
    try:
        expect = json.loads((src / "expect.json").read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        return False, f"{name}: cannot read expect.json: {e}"
    tmp = Path(tempfile.mkdtemp(prefix="archfix-", dir=_scratch_parent()))
    try:
        for child in sorted(src.iterdir()):
            if child.name == "expect.json":
                continue
            dest = tmp / child.name
            if child.is_dir():
                shutil.copytree(child, dest)
            else:
                shutil.copy2(child, dest)
        subprocess.run(["git", "init", "-q"], cwd=tmp, check=True,
                       capture_output=True, env=env)
        subprocess.run(["git", "add", "-A"], cwd=tmp, check=True,
                       capture_output=True, env=env)
        extra_args = expect.get("args", [])
        assert isinstance(extra_args, list)
        proc = subprocess.run([sys.executable, str(CHECKER),
                               "--root", str(tmp)] + extra_args,
                              capture_output=True, text=True, env=env)
    except (subprocess.CalledProcessError, OSError) as e:
        return False, f"{name}: harness error: {e}"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    output = proc.stdout + proc.stderr
    want_exit = expect.get("exit", 1)
    want_match = expect.get("match", "")
    want_rules = expect.get("rules", [])
    missing = [r for r in want_rules if r not in output]
    ok = (proc.returncode == want_exit and want_match in output
          and not missing)
    detail = output.strip().splitlines()[0] if output.strip() else "<no output>"
    status = "ok" if ok else "MISMATCH"
    extra = f" missing-rules={missing}" if missing else ""
    return ok, (f"[{status}] {name}: exit={proc.returncode} "
                f"(want {want_exit}) match={want_match!r}{extra} -> {detail}")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--fixture", default=None,
                        help="run one fixture only")
    args = parser.parse_args(argv)
    names = sorted(p.name for p in FIXTURES.iterdir() if p.is_dir())
    if args.fixture is not None:
        if args.fixture not in names:
            print(f"unknown fixture: {args.fixture} (have: {names})")
            return 2
        names = [args.fixture]
    if not names:
        print("no fixtures found")
        return 2
    # Each fixture owns its Git metadata even when this suite is run
    # against a release candidate assembled in an alternate index.
    try:
        local_git_vars = subprocess.check_output(
            ["git", "rev-parse", "--local-env-vars"], text=True
        ).splitlines()
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f"Cannot read the Git fixture environment: {exc}", file=sys.stderr)
        return 2
    env = {key: value for key, value in os.environ.items() if key not in local_git_vars}
    results = [run_fixture(n, env) for n in names]
    for ok, line in results:
        print(line)
    failed = sum(1 for ok, _ in results if not ok)
    print(f"{len(results) - failed}/{len(results)} fixtures behaved as expected")
    print("invocation: python3 tests/architecture/run.py [--fixture NAME]")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
