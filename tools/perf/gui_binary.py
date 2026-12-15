#!/usr/bin/env python3
"""Publish a validated PGO GUI and select it while its inputs remain current."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sysconfig
import tempfile

from pgo_qualification import require_qualified, require_shared_build
NORMAL = Path("build/dct3_boot_trace_gui")
OPTIMIZED = Path("build/pgo/gui/lean/dct3_boot_trace_gui_pgo_use")
MANIFEST = OPTIMIZED.parent / "validated.json"
SCHEMA = 4
CALL_SPEECH_FIXTURE = "tests/fixtures/gsm-fr-audio/fish.fr"
QUALIFICATION_FILES = (
    "tools/perf/train_threaded_gui.py", "tools/perf/qualify_threaded_gui.py",
    "tools/perf/threaded_call.py", "tools/perf/threaded_call.gdb", "tools/perf/network_call.gdb",
    "tools/perf/call_phase.py",
    "tools/perf/pgo_qualification.py", "tools/perf/accounted_process.py",
    "tools/perf/networked_gui.py", "tools/perf/profile_bundle.py",
    "tools/perf/profile_corpus.py",
    "tools/perf/shared_gui_profiles.py", "tools/link_sms_acceptance_support.py",
    "tests/fixtures/gui_network_input.c", "tools/guards/check_registration_setup.py",
    "tools/perf/gui_binary.py", CALL_SPEECH_FIXTURE,
)


def qualification_inputs(root: Path) -> dict[str, str]:
    return {name: digest(root / name) for name in QUALIFICATION_FILES}


def digest(path: Path) -> str:
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def crypto_info(root: Path) -> dict[str, str]:
    # Small test fixtures and legacy SDK checkouts have no platform manifest.
    if not (root/'mk/native_platform.mk').is_file():
        return {'mode': 'sdk'}
    raw = subprocess.check_output(['make', '-s', '--no-print-directory', 'native-crypto-info'],
                                  cwd=root, text=True, timeout=10)
    values = dict(line.split('=', 1) for line in raw.splitlines() if '=' in line)
    if values.get('mode') not in ('sdk', 'system'):
        raise ValueError('native OpenSSL mode unavailable')
    return values


def system_crypto_inputs(info: dict[str, str]) -> dict[str, str]:
    include, library = Path(info['include']), Path(info['library'])
    if not include.is_absolute() or not library.is_absolute():
        raise ValueError('system OpenSSL development paths unavailable')
    headers = {str(path.relative_to(include)): path
               for path in (include/'openssl').rglob('*.h') if path.is_file()}
    # Linux configuration headers can live in the compiler's multiarch path
    # even when pkg-config emits no additional -I flag.
    multiarch = sysconfig.get_config_var('MULTIARCH')
    if multiarch:
        headers.update({'multiarch/'+str(path.relative_to(include/multiarch)): path
                        for path in (include/multiarch/'openssl').rglob('*.h') if path.is_file()})
    shared = next((library/name for name in ('libcrypto.so', 'libcrypto.dylib')
                   if (library/name).is_file()), None)
    if not headers or shared is None:
        raise ValueError('system OpenSSL headers/shared library unavailable')
    result = {'@native-openssl/include/'+name: digest(path) for name, path in sorted(headers.items())}
    result['@native-openssl/libcrypto'] = digest(shared)
    return result


def sdk_binding_valid(root: Path, binary: Path) -> bool:
    if crypto_info(root)['mode'] == 'system':
        return True  # Actual system headers/library are bound by inputs().
    link = binary.parent/'sysroot-openssl'
    return link.is_symlink() and link.resolve() == (root/'build/sysroot-openssl').resolve()


def inputs(root: Path) -> dict[str, str]:
    """Include headers and build rules, and detect added/deleted source files."""
    paths = {root / "Makefile"}
    # These Python modules are executable native SMS runtime inputs even though
    # they are not compiled into the GUI. Changes/deletion invalidate its proof.
    for name in ("gsm_link_storage_worker.py", "gsm_link_sms_store.py", "gsm_link_sms_journal.py",
                 "gsm_link_sms_reports.py"):
        path = root / "tools" / name
        if path.is_file():
            paths.add(path)
    for directory in ("src", "tools", "third_party", "mk"):
        for base, dirs, files in os.walk(root / directory):
            dirs[:] = [d for d in dirs if not d.startswith(".") and
                       d not in ("build", "node_modules", "__pycache__")]
            for name in files:
                path = Path(base) / name
                if path.suffix in (".c", ".h", ".inc", ".mk"):
                    paths.add(path)
    # The native link SDK is extracted into build/, outside the source walk.
    # Bind both its verified package inputs and the actual headers/shared
    # libraries used by this executable. Ignore stamps and unrelated build
    # output; identical extraction under another checkout retains these keys.
    info = crypto_info(root)
    if info['mode'] == 'sdk':
        extractor = root / "third_party/openssl/extract.sh"
        if extractor.is_file():
            paths.add(extractor)
        packages = root / "third_party/openssl/debs"
        if packages.is_dir():
            paths.update(path for path in packages.glob("*.deb") if path.is_file())
        sdk = root / "build/sysroot-openssl"
        for directory in (sdk / "usr/include", sdk / "usr/lib/x86_64-linux-gnu"):
            for base, dirs, files in os.walk(directory):
                dirs[:] = [name for name in dirs if not name.startswith(".")]
                for name in files:
                    path = Path(base) / name
                    if path.is_file() and (path.suffix == ".h" or ".so" in path.suffixes):
                        paths.add(path)
    result = {str(p.relative_to(root)): digest(p) for p in sorted(paths)}
    if info['mode'] == 'system':
        result.update(system_crypto_inputs(info))
    return result


def select(root: Path) -> Path:
    try:
        manifest = json.loads((root / MANIFEST).read_text())
        binary = root / OPTIMIZED
        if (manifest["schema"] == SCHEMA and
                manifest["binary"] == str(OPTIMIZED) and
                sdk_binding_valid(root, binary) and
                os.access(binary, os.X_OK) and
                manifest["binary_sha256"] == digest(binary) and
                manifest["normal_binary_sha256"] == digest(root / NORMAL) and
                manifest["inputs"] == inputs(root)):
            proof=manifest["validation"]
            if not isinstance(proof,dict):
                return NORMAL
            if (proof.get("inputs")!=manifest["inputs"] or
                    proof.get("binary_sha256")!=manifest["binary_sha256"] or
                    proof.get("normal_binary_sha256")!=manifest["normal_binary_sha256"] or
                    proof.get("qualification_inputs")!=qualification_inputs(root)):
                return NORMAL
            if manifest.get("validation_kind")=="native-qualified":
                require_qualified(proof)
            elif manifest.get("validation_kind")=="shared-profile-build":
                require_shared_build(proof)
            else:
                return NORMAL
            return OPTIMIZED
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):
        pass
    return NORMAL


def bind_sdk(root: Path, directory: Path) -> None:
    """Satisfy the executable's ORIGIN-relative SDK path after relocation."""
    if crypto_info(root)['mode'] == 'system':
        directory.mkdir(parents=True, exist_ok=True)
        return
    sdk = root / "build/sysroot-openssl"
    if not sdk.is_dir():
        raise ValueError("native OpenSSL SDK is missing")
    directory.mkdir(parents=True, exist_ok=True)
    link = directory / "sysroot-openssl"
    if link.is_symlink():
        if link.resolve() != sdk.resolve():
            raise ValueError("native OpenSSL SDK link points elsewhere")
    elif link.exists():
        raise ValueError("native OpenSSL SDK link path is occupied")
    else:
        link.symlink_to(os.path.relpath(sdk, directory), target_is_directory=True)


def atomic_write(path: Path, data: bytes, executable: bool = False) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    name = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent,
                                         prefix="." + path.name + ".",
                                         delete=False) as stream:
            name = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        name.chmod(0o755 if executable else 0o644)
        os.replace(name, path)
    finally:
        if name is not None:
            name.unlink(missing_ok=True)


def publish(root: Path, binary: Path, validation: Path) -> None:
    proof = json.loads(validation.read_text())
    current = inputs(root)
    binary_data = binary.read_bytes()
    binary_hash = hashlib.sha256(binary_data).hexdigest()
    normal_hash = digest(root / NORMAL)
    if (proof.get("inputs") != current or
            proof.get("binary_sha256") != binary_hash or
            proof.get("normal_binary_sha256") != normal_hash):
        raise ValueError("validated source or binary has changed")
    require_qualified(proof)
    if proof.get("qualification_inputs")!=qualification_inputs(root):
        raise ValueError("qualification tools changed")
    manifest = {
        "schema": SCHEMA, "binary": str(OPTIMIZED), "validation_kind": "native-qualified",
        "binary_sha256": binary_hash, "inputs": current,
        "normal_binary_sha256": normal_hash,
        "validation_sha256": digest(validation),
        "validation": proof,
    }
    # Publish the manifest last: an interrupted replacement cannot validate a
    # new executable using the old executable's hash.
    serialized=(json.dumps(manifest, indent=2,allow_nan=False) + "\n").encode()
    bind_sdk(root, (root / OPTIMIZED).parent)
    atomic_write(root / OPTIMIZED, binary_data, executable=True)
    atomic_write(root / MANIFEST,serialized)


def publish_shared(root: Path,binary: Path,receipt_path: Path,archive: Path) -> None:
    from profile_bundle import read_bundle
    receipt=json.loads(receipt_path.read_text())
    require_shared_build(receipt)
    if digest(archive)!=receipt['bundle_sha256']:
        raise ValueError('shared archive differs from the consumed build')
    upstream,_=read_bundle(archive)
    if (upstream.get('qualification')!=receipt['producer_qualification'] or
            {name:record['sha256'] for name,record in upstream['profiles'].items()}!=receipt['profile_sha256']):
        raise ValueError('shared archive differs from the consumed build')
    data=binary.read_bytes()
    if (receipt['inputs']!=inputs(root) or
            receipt['binary_sha256']!=hashlib.sha256(data).hexdigest() or
            receipt['normal_binary_sha256']!=digest(root/NORMAL) or
            receipt['qualification_inputs']!=qualification_inputs(root)):
        raise ValueError('shared source, binary or qualification tools changed')
    manifest=dict(schema=SCHEMA,binary=str(OPTIMIZED),validation_kind='shared-profile-build',
                  binary_sha256=receipt['binary_sha256'],normal_binary_sha256=receipt['normal_binary_sha256'],
                  inputs=receipt['inputs'],validation_sha256=digest(receipt_path),validation=receipt)
    serialized=(json.dumps(manifest,indent=2,allow_nan=False)+'\n').encode()
    bind_sdk(root, (root / OPTIMIZED).parent)
    atomic_write(root/OPTIMIZED,data,executable=True)
    atomic_write(root/MANIFEST,serialized)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("select")
    install = sub.add_parser("publish")
    install.add_argument("--binary", type=Path, required=True)
    install.add_argument("--validation", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    if args.action == "select":
        print(select(root))
    else:
        publish(root, args.binary, args.validation)
        print(OPTIMIZED)


if __name__ == "__main__":
    main()
