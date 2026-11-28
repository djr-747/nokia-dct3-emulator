"""Process, capture and evidence support for native SMS acceptance only."""
from __future__ import annotations

from contextlib import closing
import hashlib
import json
import os
from pathlib import Path
import resource
import re
import signal
import sqlite3
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
MIB = 1024 * 1024


def relay_worker_inputs(relay, worker=None):
    """Bind storage to the separately built relay's source checkout."""
    path = Path(worker).absolute() if worker is not None else (
        Path(relay).resolve().parent.parent / 'tools/gsm_link_storage_worker.py')
    return [path, *(path.with_name(name) for name in (
        'gsm_link_sms_store.py', 'gsm_link_sms_reports.py', 'gsm_link_sms_journal.py'))]


class Failure(Exception):
    """A controlled assertion failure, safe to include in the public report."""


def clean_environment():
    # In particular, never inherit diagnostic/mutation knobs from systemd's
    # user manager. Credentials are supplied only through fresh test files.
    return {"HOME": str(Path.home()), "PATH": "/usr/local/bin:/usr/bin:/bin",
            "LC_ALL": "C"}


def validate_sms_tail(path):
    census = []
    with path.open() as stream:
        for line in stream:
            if line.startswith("[gsm-link-sms] BTS census "):
                census.append(dict(item.split("=", 1) for item in line.split()[3:]))
    expected = dict(peer="0", active="0", abort="0/0", protocol="1",
                    physical="1", pending="0/0")
    if len(census) != 1 or any(census[0].get(k) != v for k, v in expected.items()):
        raise Failure("final BTS SMS procedure did not complete its physical release")
    return expected


def capture_megabytes(limits=None):
    limits = resource.getrlimit(resource.RLIMIT_FSIZE) if limits is None else limits
    finite = [limit for limit in limits if limit != resource.RLIM_INFINITY]
    megabytes = min([96] + [limit // MIB for limit in finite])
    if megabytes < 1:
        raise Failure("capture limit is below one MiB")
    return megabytes


def private_text(path, content):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
    with os.fdopen(fd, "w") as stream:
        stream.write(content)


def write_json(path, value):
    # Each destination belongs to a newly created private case directory.
    temporary = path.with_name(path.name + ".new")
    private_text(temporary, json.dumps(value, indent=2, sort_keys=True) + "\n")
    temporary.replace(path)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(MIB), b""):
            digest.update(chunk)
    return digest.hexdigest()


def provenance(paths, executables=()):
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT,
                                       env=clean_environment(), timeout=20)
    source = hashlib.sha256()
    count = 0
    names = git("ls-files", "-z", "--", "Makefile", "mk", "src", "tools",
                "third_party").split(b"\0")
    for name in sorted(filter(None, names)):
        path = ROOT / os.fsdecode(name)
        if path.name != "Makefile" and path.suffix not in {
                ".c", ".h", ".cc", ".cpp", ".inc", ".py", ".sh", ".mk", ".json"}:
            continue
        source.update(name + b"\0")
        source.update((sha256(path) if path.is_file() else "deleted").encode() + b"\0")
        count += 1
    def version(argv):
        return subprocess.check_output(argv, cwd=ROOT, env=clean_environment(),
                                       timeout=10, stderr=subprocess.DEVNULL).decode().splitlines()[0]
    dependencies = {}
    for executable in executables:
        result = subprocess.run(["ldd", str(executable)], cwd=ROOT, env=clean_environment(),
                                timeout=10, capture_output=True, text=True)
        if result.returncode:
            raise Failure("cannot identify native runtime dependencies")
        libraries = re.findall(r"(?:=>\s+|^\s*)(/[^\n]+?)\s+\(", result.stdout, re.MULTILINE)
        dependencies[str(executable)] = {str(Path(p).resolve()): sha256(Path(p)) for p in libraries}
    head = subprocess.run(['git', 'rev-parse', '--verify', 'HEAD'], cwd=ROOT,
                          env=clean_environment(), capture_output=True, text=True, timeout=20)
    revision = head.stdout.strip() if head.returncode == 0 else None
    return {"head": revision,
            "source_state": "committed-base" if revision else "uncommitted-preview",
            "dirty_paths": git("status", "--short").decode().splitlines(),
            "source_sha256": source.hexdigest(), "source_files": count,
            "source_scope": "tracked Makefile/mk/src/tools/third_party source inputs",
            "inputs": {str(path): sha256(path) for path in paths},
            "python": os.sys.version.split()[0], "sqlite": sqlite3.sqlite_version,
            "compiler_available": version(["cc", "--version"]),
            "openssl_cli": version(["openssl", "version"]),
            "runtime_dependencies_sha256": dependencies,
            "note": "Hashes identify the actual artifacts; this runner does not build them."}


class Child:
    """Own exactly one process group, including any storage subprocesses."""

    def __init__(self, argv, log, env, *, cwd=ROOT):
        self.command = [str(ROOT / "tools/cap.sh"), "-m", str(capture_megabytes()),
                        str(log), "--", *map(str, argv)]
        self.process = subprocess.Popen(self.command, cwd=cwd, env=env,
                                        start_new_session=True)
        self.closed = False

    def wait(self, timeout):
        try:
            return self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired as error:
            raise Failure("child exceeded its wall-clock budget") from error

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pass
        finally:
            # The group may outlive its leader. Never skip cleanup merely
            # because wait()/poll() already returned for the top-level child.
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(self.process.pid, sig)
                except ProcessLookupError:
                    pass
            self.process.wait(timeout=10)


def wait_listening(child, log, timeout=15):
    deadline = time.monotonic() + timeout
    while True:
        if child.process.poll() is not None:
            raise Failure("relay exited before listening")
        if log.exists():
            with log.open("rb") as stream:
                # Startup is short; never repeatedly parse a growing full log.
                if b"listening" in stream.read(65536):
                    return
        if time.monotonic() >= deadline:
            raise Failure("relay did not listen within its startup budget")
        time.sleep(0.05)


def rows(path, query):
    # sqlite3's own context manager ends transactions but does not close the
    # connection. Sampling must release its descriptors on every iteration.
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=2)) as db:
        return [list(row) for row in db.execute(query)]


def require(actual, expected, reason):
    if actual != expected:
        raise Failure(reason)


def validate_handset(log):
    ready = False
    c54x = False
    sms = False
    reset = None
    with log.open(errors="replace") as stream:
        for line in stream:
            if "[gsm-link] registration ready (BTS-observed)" in line:
                ready = True
            if "[dspb] DSP backend = C54x;" in line:
                c54x = True
            if "[gsm-link] enabled to 127.0.0.1:" in line and " sms=1" in line:
                sms = True
            if "reset_count=" in line:
                reset = bool(re.search(r"\breset_count=0 reset_reason=0\b", line))
    if not ready:
        raise Failure("handset has no BTS-observed registration proof")
    if reset is not True:
        raise Failure("handset final reset evidence is missing or unclean")
    if not c54x or not sms:
        raise Failure("real C54x or native Internet SMS was not enabled")
