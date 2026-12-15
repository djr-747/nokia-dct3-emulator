"""Deterministic native profile blending, with both raw inputs retained."""
import hashlib
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

PROFILE_WEIGHTS = {"local": 1, "network": 4}
MERGE_METHOD = "repeated-unit-weight"
LLVM_MERGE_METHOD = "llvm-weighted-input"


def profile_inventory(directory, pattern="*.gcda"):
    directory = Path(directory)
    counts = sorted(directory.rglob(pattern))
    if not counts or any(path.is_symlink() or not path.is_file() for path in counts):
        raise ValueError("missing or invalid raw profile corpus")
    result = {}
    for path in counts:
        with path.open("rb") as stream:
            result[str(path.relative_to(directory))] = hashlib.file_digest(stream, "sha256").hexdigest()
    return result


def verify_corpora(record, local, network, merged):
    if record.get("weights") != PROFILE_WEIGHTS:
        raise ValueError("unexpected profile corpus weights")
    method = record.get("merge_method")
    if method not in (MERGE_METHOD, LLVM_MERGE_METHOD):
        raise ValueError("unexpected profile merge method")
    for name, directory in (("local", local), ("network", network), ("merged", merged)):
        pattern = "*.gcda" if method == MERGE_METHOD else (
            "*.profdata" if name == "merged" else "*.profraw")
        if profile_inventory(directory, pattern) != record.get(name + "_sha256"):
            raise ValueError(name + " profile corpus changed")
    if method == LLVM_MERGE_METHOD:
        if profile_inventory(network, "network.profdata") != record.get("network_index_sha256"):
            raise ValueError("network profile index changed")


def blend_llvm_profiles(local, network, output, merger, version, run):
    local, network, output = map(Path, (local, network, output))
    if output.exists() or local.resolve() == network.resolve():
        raise ValueError("profile corpora must be separate and output must be new")
    local_counts = profile_inventory(local, "*.profraw")
    network_counts = profile_inventory(network, "*.profraw")
    network_index = network / "network.profdata"
    if network_index.exists():
        raise ValueError("the network profile index already exists")
    run([*merger, "merge", "-o", str(network_index),
         *(str(network / name) for name in network_counts)])
    merged = output / "gui/lean/gui.profdata"
    merged.parent.mkdir(parents=True)
    weighted = [f"--weighted-input={PROFILE_WEIGHTS[scope]},{directory / name}"
                for scope, directory, counts in (("local", local, local_counts),
                                                 ("network", network, network_counts))
                for name in counts]
    run([*merger, "merge", "-o", str(merged), *weighted])
    record = dict(weights=dict(PROFILE_WEIGHTS), merge_method=LLVM_MERGE_METHOD,
                  merger_version=version, local_sha256=local_counts,
                  network_sha256=network_counts, merged_sha256=profile_inventory(output, "*.profdata"),
                  network_index_sha256=profile_inventory(network, "network.profdata"))
    verify_corpora(record, local, network, output)
    return record


def blend_profiles(local, network, output, compiler_version, run):
    """Use the matching compiler's merger; never overwrite a count tree."""
    local, network, output = map(Path, (local, network, output))
    if output.exists() or local.resolve() == network.resolve():
        raise ValueError("profile corpora must be separate and output must be new")
    before = {name + "_sha256": profile_inventory(directory)
              for name, directory in (("local", local), ("network", network))}
    major = compiler_version.split(".")[0]
    tool = shutil.which("gcov-tool-" + major) or shutil.which("gcov-tool")
    if not tool:
        raise ValueError("matching GCC profile merger is unavailable")
    version = subprocess.check_output([tool, "--version"], text=True, timeout=10).splitlines()[0]
    if not re.search(r"\b" + re.escape(compiler_version) + r"\b", version):
        raise ValueError("GCC profile merger/compiler version mismatch")
    # GCC 15's weighted TOPN merge scales the target-list cardinality as well
    # as counts, then reads beyond its input. Repeated unit-weight merges keep
    # GCC responsible for every counter kind without scaling target identities.
    # Each process reloads the on-disk representation from the previous step.
    with tempfile.TemporaryDirectory(prefix="profile-blend-", dir=output.parent) as scratch:
        current = local
        for index in range(PROFILE_WEIGHTS["network"]):
            destination = output if index == PROFILE_WEIGHTS["network"] - 1 else Path(scratch) / str(index)
            run([tool, "merge", "--weight", "1,1", "--output", str(destination),
                 str(current), str(network)])
            current = destination
    merged = profile_inventory(output)
    if set(merged) != set(before["local_sha256"]) | set(before["network_sha256"]):
        raise ValueError("GCC profile merge lost or added count files")
    record = dict(weights=dict(PROFILE_WEIGHTS), merge_method=MERGE_METHOD, merger_version=version,
                  merged_sha256=merged, **before)
    verify_corpora(record, local, network, output)
    return record
