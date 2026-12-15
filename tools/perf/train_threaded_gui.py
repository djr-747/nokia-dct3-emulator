#!/usr/bin/env python3
"""Train a private native GUI graph and install it after call qualification."""
import argparse
import json
import os
import platform
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import tempfile

import gui_binary
from profile_corpus import PROFILE_WEIGHTS, blend_llvm_profiles, blend_profiles, verify_corpora
from qualify_threaded_gui import qualify, steady_rows, rate
from threaded_call import FW, FW_HASH, ROM4, ROOT, call, logged, require

TRAINING_WORKLOADS = ("rom6-ordinary", "rom6-file", "rom4-four-leg",
                      "rom6-network-mo-early-answer", "rom6-network-mt")
LLVM_NETWORK_FUNCTIONS = ("gsm_link_worker_main", "gsm_link_agent_step",
                          "gsm_link_sms_client_poll", "gsm_link_endpoint_set_enabled")
TRAINING_FILES = (
    FW.relative_to(ROOT), ROM4.relative_to(ROOT),
    Path("tests/fixtures/gui_threaded_mt_call.c"),
    Path("tests/fixtures/mixed-chain-4leg-replay-relative.json"),
    Path("tools/guards/check_5110_four_leg.py"),
    Path("tools/perf/threaded_call.py"),
    Path("tools/perf/networked_gui.py"),
    Path("tests/fixtures/gui_network_input.c"),
    Path("tests/fixtures/gsm-fr-audio/accept_dl.fr"),
)


def training_inputs():
    # Capture inputs only. The post-capture merger is independently bound by
    # gui_binary.qualification_inputs and the retained profile_blend record.
    return {str(path): gui_binary.digest(ROOT / path) for path in TRAINING_FILES}


def training_inputs_match(record):
    # Earlier records also contain validator hashes. Preserve that history;
    # eligibility depends on the files used by the executed workloads.
    saved = record.get("training_inputs", {})
    return all(saved.get(path) == digest for path, digest in training_inputs().items())


def qualification_inputs():
    return gui_binary.qualification_inputs(ROOT)


def train_rom4(work, generator):
    # Replay both calls and both SMS transactions on the instrumented native
    # ROM4 core. A completed four-leg verdict and speech pin are required.
    # The handset and handsfree passes can take over an hour together with
    # Clang's atomic profile counters, even on the realtime qualification host.
    logged(work / "train-rom4-four-leg.log",
           ["python3", ROOT / "tools/guards/check_5110_four_leg.py",
            "--out", work / "train-rom4-four-leg", "--binary", generator],
           timeout=5400)


def prepare_call_input(work):
    # A periodic signed triangle supplies deterministic, non-silent 48 kHz PCM.
    # Neither producer nor consumer qualification needs a microphone recording.
    pcm = work / "input.s16"
    period = b"".join(((min(i, 240-i)-60)*400).to_bytes(2, "little", signed=True)
                      for i in range(240))
    pcm.write_bytes(period * 24000)
    input_so = work / "call-input.so"
    flags = shlex.split(subprocess.check_output(["sdl2-config", "--cflags"], text=True))
    logged(work / "input-build.log", ["cc", "-O2", "-fPIC", "-shared", *flags,
           ROOT / "tests/fixtures/gui_threaded_mt_call.c", "-ldl", "-o", input_so])
    return input_so, pcm


def training_build_identity(root):
    from profile_bundle import compiler_info
    from shared_gui_profiles import configured_build

    build = configured_build(root)
    command = build.pop("compiler_command")
    merger = build.get("llvm_profdata")
    if not merger:
        return build, compiler_info(command)

    compiler = shlex.split(command)

    def output(argv):
        return subprocess.check_output(argv, text=True, timeout=10).strip()

    description = output([*compiler, "--version"]).splitlines()[0]
    version = output([*compiler, "-dumpversion"])
    merger_version = output([*merger, "--version"])
    require("clang version" in description.lower() and
            re.search(r"\bversion " + re.escape(version.split(".")[0]) + r"\.", merger_version),
            "llvm-profdata/Clang version mismatch")
    return build, dict(version=version, target=output([*compiler, "-dumpmachine"]),
                       description=description, merger_version=merger_version)


def profile_inputs(graph, build):
    profiles = graph / "profiles/gui/lean"
    if build.get("llvm_profdata"):
        return {"gui.profdata": gui_binary.digest(profiles / "gui.profdata")}

    from profile_bundle import consumed_profile
    objects = graph / "obj"
    result = {}
    for obj in sorted(objects.rglob("*.o")):
        relative = str(obj.relative_to(objects))
        count = consumed_profile(objects, profiles, relative)
        if count.is_file():
            result[relative] = gui_binary.digest(count)
    return result


def merge_training_profiles(work, graph, build, compiler):
    def run(command):
        logged(work / "blend.log", command, timeout=120)

    local = work / "local-profiles"
    network = work / "network-profiles"
    profiles = graph / "profiles"
    merger = build.get("llvm_profdata")
    if merger:
        version = compiler["merger_version"]
        blend = blend_llvm_profiles(local, network, profiles, merger, version, run)
        network_counts = {}
        for name in LLVM_NETWORK_FUNCTIONS:
            result = subprocess.check_output([*merger, "show", "--counts", "--function=" + name,
                                               str(network / "network.profdata")], text=True, timeout=30)
            function = rf"^  (?:[^\n]+;)?{re.escape(name)}:\n"
            blocks = re.findall(function + r"(?:    [^\n]+\n)*?    Block counts: \[([0-9, ]+)\]",
                                result, re.MULTILINE)
            count = sum(int(value) for row in blocks for value in row.split(","))
            require(count > 0, "Internet training did not execute " + name)
            network_counts[name] = count
        return blend, network_counts, version

    blend = blend_profiles(local, network, profiles, compiler["version"], run)
    from profile_bundle import NETWORK_OBJECTS, consumed_profile, has_executed_arcs
    dump_name = 'gcov-dump-' + compiler['version'].split('.')[0]
    dump_tool = shutil.which(dump_name) or 'gcov-dump'
    version = subprocess.check_output([dump_tool, '-v'], text=True, timeout=10).strip()
    require(compiler['version'] in version, 'gcov-dump/compiler version mismatch')
    dsp_path = consumed_profile(graph / 'obj', profiles / 'gui/lean', 'src/lib/c54/run.o')
    require(dsp_path.is_file() and has_executed_arcs(dsp_path, dump_tool),
            'Training did not execute the C54x interpreter')
    network_counts = {}
    for name in NETWORK_OBJECTS:
        path = consumed_profile(graph / 'obj', profiles / 'gui/lean', name)
        require(path.is_file() and has_executed_arcs(path, dump_tool),
                'Internet training did not execute ' + name)
        network_counts[name] = gui_binary.digest(path)
    return blend, network_counts, version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--retrain", action="store_true", help="replace even a current qualified build")
    parser.add_argument('--train-only', action='store_true',
                        help='retain the trained candidate for separate qualification; do not install or export counts')
    parser.add_argument('--no-export', action='store_true',
                        help='install the local GUI without exporting a shared profile bundle')
    parser.add_argument("--qualify-built", type=Path, metavar="EVIDENCE_DIR",
                        help="retry checks for an intact trained candidate")
    parser.add_argument('--accept-current-speed',action='store_true',
                        help='use the explicitly approved current-build throughput policy; no realtime claim')
    args = parser.parse_args()
    if args.train_only and (args.qualify_built or args.accept_current_speed):
        parser.error('--train-only cannot be combined with qualification options')
    if os.environ.get('DCT3_PGO_RELAY_BIN') or not (ROOT/'src/relay').is_dir():
        from networked_gui import relay_inputs
        relay_inputs(ROOT)  # Fail before expensive training when an export needs its relay.
    if args.qualify_built:
        qualify_build(args.qualify_built.resolve(), export_profiles=not args.no_export,
                      accept_current_speed=args.accept_current_speed)
        return
    require(not args.accept_current_speed,'current-speed acceptance requires --qualify-built')
    if not args.retrain and not args.train_only and gui_binary.select(ROOT) == gui_binary.OPTIMIZED:
        record = json.loads((ROOT / gui_binary.MANIFEST).read_text())
        validation = record.get("validation", {})
        measured = validation.get("measurements", {})
        pacing = validation.get("pacing", {})
        current_build, current_compiler = training_build_identity(ROOT)
        if (set(measured) == {"ordinary", "file", "idle"} and
                set(pacing) == {"file", "idle"} and
                validation.get("profile_build") == current_build and
                validation.get("profile_compiler") == current_compiler and
                validation.get("training_workloads") == list(TRAINING_WORKLOADS) and
                training_inputs_match(validation) and
                validation.get("qualification_inputs") == qualification_inputs()):
            print(f"Already qualified: {gui_binary.OPTIMIZED}")
            return
    require(gui_binary.digest(FW) == FW_HASH and ROM4.is_file(), "ROM6 and ROM4 fixtures required")
    initial_training = training_inputs()
    initial_driver = gui_binary.digest(Path(__file__))
    parent = ROOT / "build/pgo/threaded"
    parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="qualification-", dir=parent))
    print(f"Qualification evidence: {work}", flush=True)
    input_so, pcm = prepare_call_input(work)
    normal = ROOT / gui_binary.NORMAL
    # The normal build materializes the pinned native SDK. Fingerprinting
    # before extraction would bind an incomplete input inventory and then
    # reject the first generator even when no source changed.
    source_before_build = {name: value for name, value in gui_binary.inputs(ROOT).items()
                           if not name.startswith("build/sysroot-openssl/")}
    logged(work / "normal-build.log", ["make", "-j2", "C54X_BUILD=lean", "gui"])
    initial = gui_binary.inputs(ROOT)
    source_after_build = {name: value for name, value in initial.items()
                          if not name.startswith("build/sysroot-openssl/")}
    require(source_after_build == source_before_build,
            "Build inputs changed while compiling the normal GUI")
    normal_hash = gui_binary.digest(normal)
    profile_build, profile_compiler = training_build_identity(ROOT)
    graph = work / "graph"
    gui_binary.bind_sdk(ROOT, graph)
    make = ["make", "-j2", "C54X_BUILD=lean", "THREADED_PGO=1",
            f"PGO_GUI_ROOT={graph}", f"PGO_PROFILE_DIR={graph}/profiles"]
    logged(work / "generate.log", [*make, "pgo-gui-gen"])
    generator = graph / "dct3_boot_trace_gui_pgo_gen"
    require(gui_binary.inputs(ROOT) == initial, "Build inputs changed while compiling the generator")
    for mode in ("ordinary", "file"):
        call(work / f"train-{mode}", generator, mode, 200_000_000, input_so, pcm,
             observe=False, realtime=(mode == "file"))
    train_rom4(work, generator)
    network_targets = ['build/dct3_link_peer']
    if not os.environ.get('DCT3_PGO_RELAY_BIN'):
        require((ROOT/'src/relay').is_dir(),
                'Public PGO training requires a separately built relay; set DCT3_PGO_RELAY_BIN')
        network_targets.append('build/dct3_link_relayd')
    logged(work / "network-build.log", ['make', '-j2', *network_targets])
    # Retain the raw corpora. Internet calls receive fourfold count weight
    # without discarding the local speech or ROM4 hardware contracts.
    local_profiles = work / "local-profiles"
    network_profiles = work / "network-profiles"
    (graph / "profiles").rename(local_profiles)
    (graph / "profiles/gui/lean").mkdir(parents=True)
    import networked_gui
    network_work = work / "train-network"
    network_work.mkdir(mode=0o700)
    network_training = networked_gui.train(network_work, generator, pcm,
                                          steady_rows, rate, root=ROOT)
    (graph / "profiles").rename(network_profiles)
    profile_blend, network_profile_counts, dump_version = merge_training_profiles(
        work, graph, profile_build, profile_compiler)
    profile_hashes = profile_inputs(graph, profile_build)
    required = "" if profile_build.get("llvm_profdata") else " ".join(sorted(profile_hashes))
    logged(work / "use.log", [*make, "PGO_REQUIRE_PROFILES=" + required, "pgo-gui-use"])
    logged(work / "layout.log", [*make, "pgo-gui-check"])
    candidate = graph / "dct3_boot_trace_gui_pgo_use"
    require(gui_binary.inputs(ROOT) == initial and gui_binary.digest(normal) == normal_hash,
            "Source or normal GUI changed during training")
    require(training_inputs() == initial_training, "Training workloads changed during training")
    require(gui_binary.digest(Path(__file__)) == initial_driver, "Training driver changed during training")
    record = dict(inputs=initial, binary_sha256=gui_binary.digest(candidate),
                  normal_binary_sha256=normal_hash, firmware_sha256=FW_HASH,
                  pcm_sha256=gui_binary.digest(pcm), input_so_sha256=gui_binary.digest(input_so),
                  generator_binary_sha256=gui_binary.digest(generator),
                  training_workloads=list(TRAINING_WORKLOADS), training_inputs=initial_training,
                  network_training=network_training,
                  profile_blend=profile_blend,
                  network_profile_counts=network_profile_counts, profile_dump_version=dump_version,
                  training_driver_sha256=initial_driver,
                  profile_sha256=profile_hashes,
                  profile_build=profile_build, profile_compiler=profile_compiler,
                  profile_files=len(profile_hashes), machine=platform.machine(),
                  cc_version=profile_compiler["description"])
    (work / "trained.json").write_text(json.dumps(record, indent=2) + "\n")
    if args.train_only:
        print(f"Trained candidate retained: {candidate} sha256={record['binary_sha256']}; not qualified or installed",
              flush=True)
        return
    qualify_build(work, export_profiles=not args.no_export)


def qualify_build(work, *, export_profiles=True, accept_current_speed=False):
    from shared_gui_profiles import export_qualified
    record = json.loads((work / "trained.json").read_text())
    graph = work / "graph"
    candidate = graph / "dct3_boot_trace_gui_pgo_use"
    normal = ROOT / gui_binary.NORMAL
    input_so, pcm = work / "call-input.so", work / "input.s16"
    initial_qualification = qualification_inputs()
    def verify_inputs():
        require(gui_binary.inputs(ROOT) == record["inputs"], "Source changed since training")
        require(record.get("training_workloads") == list(TRAINING_WORKLOADS),
                "ROM6 local/network and ROM4 four-leg training required")
        require(training_inputs_match(record),
                "Training workloads changed since training")
        require(record.get("profile_blend", {}).get("weights") == PROFILE_WEIGHTS,
                "Required local/Internet profile blend is missing")
        require(qualification_inputs() == initial_qualification,
                "Qualification tools changed during validation")
        require(training_build_identity(ROOT) == (record["profile_build"], record["profile_compiler"]),
                "Compiler/build changed since training")
        require(profile_inputs(graph, record["profile_build"]) == record["profile_sha256"],
                "Counts changed since the profile-use build")
        if record.get("shared_profile_receipt"):
            require(gui_binary.digest(work / "consumed.json") == record["shared_profile_receipt"],
                    "Shared-profile build receipt changed before qualification")
            producer = json.loads((work / "consumed.json").read_text())["producer_qualification"]
            require(record["profile_blend"] == producer["profile_blend"],
                    "Shared profile blend differs from its qualified producer")
        else:
            verify_corpora(record["profile_blend"], work / "local-profiles",
                           work / "network-profiles", graph / "profiles")
        for path, key in ((candidate, "binary_sha256"), (normal, "normal_binary_sha256"),
                          (input_so, "input_so_sha256"), (pcm, "pcm_sha256"), (FW, "firmware_sha256")):
            require(gui_binary.digest(path) == record[key], f"Training input changed: {path}")

    verify_inputs()
    evidence = Path(tempfile.mkdtemp(prefix="check-", dir=work))
    proof = qualify(evidence, normal, candidate, input_so, pcm,accept_current_speed=accept_current_speed)
    verify_inputs()
    report = evidence / "validation.json"
    report.write_text(json.dumps(dict(record, qualification_inputs=initial_qualification,
                                     **proof), indent=2) + "\n")
    if export_profiles and not record["profile_build"].get("llvm_profdata"):
        export_qualified(work, record, json.loads(report.read_text()))
    gui_binary.publish(ROOT, candidate, report)
    require(gui_binary.select(ROOT) == gui_binary.OPTIMIZED, "Installed GUI failed selection")
    print(f"Published {gui_binary.OPTIMIZED}", flush=True)
    shutil.rmtree(graph)


if __name__ == "__main__":
    main()
