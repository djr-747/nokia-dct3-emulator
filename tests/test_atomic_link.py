#!/usr/bin/env python3
"""An in-progress or failed link must not replace the runnable executable."""
from pathlib import Path
import subprocess
import sys
import tempfile
import time


def wait_for(path, process):
    deadline = time.monotonic() + 5
    while not path.exists():
        if process.poll() is not None:
            raise AssertionError(f"link exited before ready: {process.returncode}")
        if time.monotonic() >= deadline:
            raise AssertionError("link did not become ready")
        time.sleep(0.01)


def main():
    script = Path(sys.argv[1]) if len(sys.argv) > 1 else (
        Path(__file__).resolve().parents[1] / "tools/atomic_link.sh"
    )
    with tempfile.TemporaryDirectory(prefix="atomic link test ") as directory:
        root = Path(directory)
        output = root / "running program"
        output.write_text("#!/bin/sh\nexit 0\n")
        output.chmod(0o755)
        fake = root / "fake linker.py"
        fake.write_text("""import os,sys,time
from pathlib import Path
mode,ready,release,flag,output = sys.argv[1:]
assert flag == '-o'
with open(output,'w') as stream:
    stream.write('#!/bin/sh\\nexit 3\\n')
    stream.flush()
    os.chmod(output,0o755)
    Path(ready).touch()
    deadline=time.monotonic()+5
    while not Path(release).exists():
        if time.monotonic() >= deadline: raise SystemExit(9)
        time.sleep(0.01)
raise SystemExit(7 if mode == 'fail' else 0)
""")
        for mode in ["success", "fail"]:
            before = output.read_bytes()
            old_inode = output.stat().st_ino
            ready, release = root / (mode + " ready"), root / (mode + " release")
            process = subprocess.Popen([
                "bash", str(script), str(output), "--", sys.executable,
                str(fake), mode, str(ready), str(release)
            ], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                wait_for(ready, process)
                expected = 0 if mode == "success" else 3
                for _ in range(12):
                    result = subprocess.run(["env", str(output)], capture_output=True)
                    assert result.returncode == expected, result.stderr
                    assert output.stat().st_ino == old_inode
                release.touch()
                stdout, stderr = process.communicate(timeout=5)
                assert process.returncode == (0 if mode == "success" else 7), (stdout, stderr)
                if mode == "success":
                    assert output.stat().st_ino != old_inode
                    assert subprocess.run([str(output)]).returncode == 3
                else:
                    assert output.read_bytes() == before
                    assert output.stat().st_ino == old_inode
                assert not list(root.glob(".*.link.*"))
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()
    print("atomic link: concurrent launch and failed-link preservation PASS")


if __name__ == "__main__":
    main()
