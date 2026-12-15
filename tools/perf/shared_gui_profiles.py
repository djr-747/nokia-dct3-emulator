#!/usr/bin/env python3
"""Build and select the native GUI from qualified shared GCC counts."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

import gui_binary
import profile_bundle
from pgo_qualification import require_qualified

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BUNDLE = Path("profiles/native/threaded-gui.tar.gz")
SETTINGS = ("C54X_BUILD=lean", "THREADED_PGO=1")


def make_config() -> dict:
    """Called by make with the actual expanded flags and source composition."""
    value = lambda name: os.environ["PGO_CONFIG_" + name]
    config = dict(compiler_command=value("CC"), variant=value("VARIANT"),
                  cflags=shlex.split(value("CFLAGS")),
                  libs=shlex.split(value("LIBS")),
                  sources=shlex.split(value("SOURCES")),
                  dsp_flags=shlex.split(value("DSP_FLAGS")),
                  bridge_tick_flags=shlex.split(value("TICK_FLAGS")),
                  profile_identity=value("IDENTITY"))
    profdata = os.environ.get("PGO_CONFIG_LLVM_PROFDATA")
    if profdata:
        config.update(profile_identity="llvm-ir-indexed-v1",
                      llvm_profdata=shlex.split(profdata),
                      target_flags=shlex.split(value("TARGET_FLAGS")))
    return config


def configured_build(root: Path) -> dict:
    return json.loads(subprocess.check_output(
        ["make", "--no-print-directory", "-s", *SETTINGS, "pgo-gui-config"],
        cwd=root, text=True, timeout=30))


def build_identity(root: Path) -> tuple[dict, dict]:
    config = configured_build(root)
    compiler = profile_bundle.compiler_info(config.pop("compiler_command"))
    return config, compiler


def validate_origin(manifest: dict, *, inputs: dict, compiler: dict, build: dict,
                    sdk_ready: bool = True) -> None:
    """Reject stale producer proof before restoring or compiling its counts."""
    saved = manifest.get("inputs")
    if not sdk_ready and isinstance(saved, dict):
        saved = {name: value for name, value in saved.items()
                 if not name.startswith("build/sysroot-openssl/")}
        inputs = {name: value for name, value in inputs.items()
                  if not name.startswith("build/sysroot-openssl/")}
    if saved != inputs:
        raise ValueError("source/build inputs differ from shared profile")
    if not profile_bundle.compatible(manifest.get("compiler", {}), compiler):
        raise ValueError("profile compiler/target mismatch")
    if manifest.get("build") != build:
        raise ValueError("profile build settings differ")
    sources=build.get("sources")
    if not isinstance(sources,list) or not all(isinstance(name,str) and name.endswith('.c') for name in sources):
        raise ValueError("profile build source inventory is missing")
    expected={str(profile_bundle.relative_object(name[:-2]+'.o')) for name in sources}
    profiles=manifest.get("profiles")
    if (not isinstance(profiles,dict) or any(not isinstance(value,dict) for value in profiles.values()) or
            any(name not in expected for name in profiles) or
            any(name not in profiles for name in profile_bundle.HOT_OBJECTS)):
        raise ValueError("profile objects do not match the build inventory")
    proof = manifest.get("qualification")
    require_qualified(proof)
    if proof.get("inputs") != manifest.get("inputs"):
        raise ValueError("producer qualification does not bind these source inputs")
    if (proof.get("profile_build") != manifest.get("build") or
            proof.get("profile_compiler") != manifest.get("compiler") or
            proof.get("profile_sha256") != {name: value.get("sha256")
                                            for name,value in profiles.items()}):
        raise ValueError("producer qualification does not bind these exact counts/build/compiler")


def export_qualified(work: Path, record: dict, proof: dict) -> dict:
    """Preserve qualified counts before the temporary training graph is removed."""
    require_qualified(proof)
    build, compiler = build_identity(ROOT)
    if build != record["profile_build"] or compiler != record["profile_compiler"]:
        raise ValueError("compiler/build changed since training")
    if proof.get("inputs") != gui_binary.inputs(ROOT):
        raise ValueError("source changed before exporting shared counts")
    if proof.get("profile_sha256") != record.get("profile_sha256"):
        raise ValueError("qualified count identity differs from the use-build")
    graph = work / "graph"
    return profile_bundle.write_bundle(
        ROOT / DEFAULT_BUNDLE, graph / "obj", graph / "profiles/gui/lean",
        inputs=proof["inputs"], compiler=compiler, build=build, qualification=proof,
        expected_profiles=record["profile_sha256"])


def build_shared(archive: Path, *, build_only: bool = False, qualify: bool = False) -> Path:
    # Imports are deferred: make's configuration-only entry point never builds
    # a fixture or needs firmware. A shared-count compile also needs no MCU ROMs.
    from threaded_call import logged, require
    from train_threaded_gui import prepare_call_input, qualify_build

    archive = archive.resolve()
    manifest, _ = profile_bundle.read_bundle(archive)
    build, compiler = build_identity(ROOT)
    validate_origin(manifest, inputs=gui_binary.inputs(ROOT), compiler=compiler,
                    build=build, sdk_ready=False)
    if manifest['qualification'].get('qualification_inputs')!=gui_binary.qualification_inputs(ROOT):
        raise ValueError('shared profile qualification tools differ from this checkout')
    parent = ROOT / "build/pgo/shared"
    parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="consumer-", dir=parent))
    print(f"Shared-profile evidence: {work}", flush=True)
    frozen=work / "shared-counts.tar.gz"
    pinned=profile_bundle.freeze_bundle(archive,frozen)
    if pinned!=manifest:
        raise ValueError("shared archive changed while preparing the build")
    archive=frozen
    before = {name: value for name, value in gui_binary.inputs(ROOT).items()
              if not name.startswith("build/sysroot-openssl/")}
    logged(work / "normal-build.log", ["make", "-j2", "C54X_BUILD=lean", "gui"])
    inputs = gui_binary.inputs(ROOT)
    require(before == {name: value for name, value in inputs.items()
                       if not name.startswith("build/sysroot-openssl/")},
            "Source changed while building the normal GUI")
    validate_origin(manifest, inputs=inputs, compiler=compiler, build=build)
    normal = ROOT / gui_binary.NORMAL
    normal_hash = gui_binary.digest(normal)
    graph = work / "graph"
    gui_binary.bind_sdk(ROOT, graph)
    profiles = graph / "profiles/gui/lean"
    profile_bundle.restore_bundle(archive, graph / "obj", profiles,
                                  inputs=inputs, compiler=compiler, build=build)
    required = " ".join(sorted(manifest["profiles"]))
    # These are independent make goals: without serial execution the read-only
    # layout check can run before a fresh consumer has compiled any objects.
    command = ["make", "-j1", *SETTINGS, f"PGO_GUI_ROOT={graph}",
               f"PGO_PROFILE_DIR={graph}/profiles", f"PGO_REQUIRE_PROFILES={required}",
               "pgo-gui-use", "pgo-gui-check"]
    logged(work / "use.log", command)
    candidate = graph / "dct3_boot_trace_gui_pgo_use"
    require(gui_binary.inputs(ROOT) == inputs and gui_binary.digest(normal) == normal_hash,
            "Source or normal GUI changed while consuming shared counts")
    require(build_identity(ROOT) == (build, compiler), "Compiler/build changed during compilation")
    hashes={name:gui_binary.digest(profile_bundle.consumed_profile(graph/'obj',profiles,name))
            for name in manifest['profiles']}
    require(hashes=={name:value['sha256'] for name,value in manifest['profiles'].items()},
            'imported counts changed during compilation')
    receipt = dict(kind="shared-gcc-profile-build", inputs=inputs,
                   profile_compiler=compiler, profile_build=build,
                   bundle_sha256=gui_binary.digest(archive),
                   profile_files=len(manifest["profiles"]),
                   profile_sha256=hashes,
                   binary_sha256=gui_binary.digest(candidate),
                   normal_binary_sha256=normal_hash, use_command=command,
                   use_log_sha256=gui_binary.digest(work / "use.log"),
                   missing_imported_profiles_fatal=True, cfg_mismatch_fatal=True,
                   use_exit_code=0,
                   producer_qualification=manifest["qualification"],
                   qualification_inputs=manifest['qualification']['qualification_inputs'],
                   local_runtime_qualified=False)
    (work / "consumed.json").write_text(json.dumps(receipt, indent=2) + "\n")
    if qualify:
        input_so, pcm = prepare_call_input(work)
        source = manifest["qualification"]
        # Retain producer workload provenance, but bind local qualification to
        # this consumer's executable, normal build, and freshly built inputs.
        record = dict(source, inputs=inputs,
                      binary_sha256=receipt["binary_sha256"],
                      normal_binary_sha256=normal_hash,
                      pcm_sha256=gui_binary.digest(pcm),
                      input_so_sha256=gui_binary.digest(input_so),
                      shared_profile_receipt=gui_binary.digest(work / "consumed.json"),
                      profile_compiler=compiler, profile_build=build,
                      profile_sha256={name: value["sha256"]
                                      for name, value in manifest["profiles"].items()},
                      shared_profile_bundle_sha256=receipt["bundle_sha256"])
        (work / "trained.json").write_text(json.dumps(record, indent=2) + "\n")
        qualify_build(work, export_profiles=False)
        return ROOT / gui_binary.OPTIMIZED
    if not build_only:
        gui_binary.publish_shared(ROOT,candidate,work/'consumed.json',archive)
        require(gui_binary.select(ROOT)==gui_binary.OPTIMIZED,'shared build failed selection')
        print('Published shared PGO build; publisher performance provenance retained, local speed unmeasured.')
        return ROOT/gui_binary.OPTIMIZED
    print(f"Built {candidate}; local runtime qualification and publication were not requested.")
    return candidate


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("config")
    build = sub.add_parser("build")
    build.add_argument("--bundle", type=Path, default=ROOT / DEFAULT_BUNDLE)
    mode=build.add_mutually_exclusive_group()
    mode.add_argument("--build-only", action="store_true",
                       help="compile/verify count consumption; do not qualify or auto-select")
    mode.add_argument('--qualify',action='store_true',help='also run full local runtime/performance qualification')
    args = parser.parse_args()
    if args.action == "config":
        print(json.dumps(make_config(), sort_keys=True))
    else:
        build_shared(args.bundle, build_only=args.build_only,qualify=args.qualify)


if __name__ == "__main__":
    main()
