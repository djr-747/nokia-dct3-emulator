#!/usr/bin/env python3
"""Architecture guard checker core (Unit 1).

Classifies every tracked .c/.h into exactly one component and enforces
direct-include rules (declared exports + private headers). Standard library
only, no firmware or build tree needed.

Usage:
  python3 tools/check_architecture.py                 # check, exit 1 on violation
  python3 tools/check_architecture.py --root DIR      # check a different tree
  python3 tools/check_architecture.py --explain RULE_OR_DEBT_ID
  python3 tools/check_architecture.py --list-debt

Inventory is always `git ls-files -z` under --root. Units 2-3 add new rules
by registering entries in RULES (keyed by rule ID) without restructuring.
"""

from __future__ import annotations

import argparse
import json
import posixpath
import re
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

import rf_block_deadline_owner as rf_deadline

DEFAULT_ROOT = Path(__file__).resolve().parent.parent
ARCH_MANIFEST = Path("mk/architecture.json")
DEBT_MANIFEST = Path("mk/architecture-debt.json")

ARCH_COMPONENT_KEYS = frozenset({
    "id", "paths", "exports", "may_depend_on",
    "forbidden_identifiers", "forbidden_calls",
})
DEBT_KEYS = frozenset({
    "id", "name", "class", "status", "owner", "scope", "rule",
    "baseline", "risk", "containment", "exit", "target_milestone",
})
DEBT_STATUSES = frozenset({"active", "quarantined", "transferred"})

SOURCE_SUFFIXES = (".c", ".h", ".inc")

INCLUDE_RE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*"([^"\n]+)"')

# Plan rule 7: full-line comments never count as identifier/call violations.
# A comment line is a line whose first non-blank characters start a comment:
# `//...` or a `*`-continuation of a block comment.
COMMENT_LINE_RE = re.compile(r'^\s*(//|\*)')

DSP_OPS_DEF_RE = re.compile(r'typedef\s+struct\s+DspOps\s*\{')

# Raw radio-field access: the executable HLE quarantine semantic behind
# DEBT-DSP-001-HLE (baseline 41 = match count on the Unit 0 tree).
HLE_RAW_RF_PATTERNS = (r'\brf\s*->', r'radio\.rf')

# Owner reachability: the executable C54x ratchet behind DEBT-DSP-002
# (baseline 75 = count of non-comment lines matching on the Unit 0 tree).
C54X_OWNER_PATTERNS = (r'\bMad2\b', r'\bDct3Machine\b', r'\bmachine_from_mad2\w*')

# DspOps vtable prohibitions (checked on the comment/string-stripped body):
# whole-machine type, old host type (\b keeps DspHostServices legal), and
# parallel host hooks (bare `host` or `*_host` identifiers).
DSP_OPS_FORBIDDEN = (r'\bMad2\b', r'\bDspHost\b', r'\b\w*host\b')

# GSM protocol purity (gsm-protocol-purity): manifest forbidden_identifiers /
# forbidden_calls for gsm-l1/l2/l3, plus the check_gsm_purity.py intent that
# does not contradict the manifest: stderr/stdout logging policy,
# exact GCC `flatten` only; no linker attributes or mutable state.
# Case handling follows check_gsm_purity.py (NOT the manifest's mixed-case
# spellings): cobba/ccont/hpi/c54x match case-insensitively.
GSM_IDENTIFIER_PATTERNS = (
    (r'\bMad2\b', 0, 'whole-machine type'),
    (r'\bDCT3Core\b', 0, 'whole-machine type'),
    (r'\bARMCore\b', 0, 'whole-machine type'),
    (r'\bcobba\b', re.IGNORECASE, 'hardware device'),
    (r'\bccont\b', re.IGNORECASE, 'hardware device'),
    (r'\bhpi\b', re.IGNORECASE, 'DSP transport detail'),
    (r'\bc54x\b', re.IGNORECASE, 'DSP implementation detail'),
    (r'\bDspOps\b', 0, 'DSP backend type'),
    (r'\bDSP_BRIDGE\b', 0, 'DSP bridge policy'),
)
# Manifest forbidden_calls as call expressions, plus gsmpurity's logging
# policy (printf/fprintf/stderr/stdout). `exit` is manifest-only;
# check_gsm_purity.py does not scan it.
GSM_CALL_PATTERNS = (
    (r'\bgetenv\s*\(', 0, 'environment dependency'),
    (r'\bexit\s*\(', 0, 'process exit'),
    (r'\bfopen\s*\(', 0, 'host I/O'),
    (r'\bfread\s*\(', 0, 'host I/O'),
    (r'\bfwrite\s*\(', 0, 'host I/O'),
    (r'\bpopen\s*\(', 0, 'host I/O'),
    (r'\bsystem\s*\(', 0, 'host I/O'),
    (r'\bprintf\s*\(', 0, 'logging policy'),
    (r'\bfprintf\b', 0, 'logging policy'),
    (r'\bstderr\b', 0, 'logging policy'),
    (r'\bstdout\b', 0, 'logging policy'),
)
# Permit exact local `flatten`; reject linker/mixed attributes.
GSM_WEAK_SEAM_RE = re.compile(r'__attribute__\s*\(\(\s*(?!flatten\s*\)\))')
# File-scope mutable state (check_gsm_purity.py STATIC_MUTABLE, verbatim):
# a `static` line that is neither const nor a function header.
GSM_STATIC_MUTABLE_RE = re.compile(r"^static\s+(?!const\b)(?!.*\w+\s*\()")

WEB_MK = Path("mk/components/web.mk")
ANDROID_CMAKE = Path("android/app/src/main/cpp/CMakeLists.txt")
MAKEFILE = Path("Makefile")
NATIVE_ONLY_VAR = "NATIVE_ONLY_SRCS"
NATIVE_C54X_PREFIX = "src/dsp/c54x/"


@dataclass
class Fail:
    component: str
    rule: str
    path: str
    line: int
    detail: str
    fix: str
    debt: str | None = None


@dataclass
class Rule:
    about: str
    fix: str


# Rule metadata lives here; debt manifests may also name unregistered IDs.
RULES: dict[str, Rule] = {
    "classification-unowned": Rule(
        about="Every tracked .c/.h must match exactly one component's paths.",
        fix="Add a paths entry for the file to exactly one component "
            "in mk/architecture.json.",
    ),
    "classification-overlap": Rule(
        about="No tracked .c/.h may match more than one component's paths.",
        fix="Narrow the paths of all but one listed component in "
            "mk/architecture.json so the file has a single owner.",
    ),
    "include-exports": Rule(
        about="A cross-component include may name only a header declared in "
              "the target component's exports.",
        fix="Include a declared export of the target component instead, or "
            "add the header to that component's exports in "
            "mk/architecture.json (dedicated decision work piece).",
    ),
    "include-private": Rule(
        about="A *_internal.h header (or otherwise private header) may be "
              "included only by files of its owner component.",
        fix="Do not include the private header across components; consume "
            "the owner's exported API instead.",
    ),
    "include-ambiguous": Rule(
        about="A quoted include must resolve to exactly one tracked header "
              "(same-dir first, then -I-style suffix, then basename).",
        fix="Spell the include as a more specific path that names exactly "
            "one tracked header.",
    ),
    "include-unresolved": Rule(
        about="A quoted include must resolve to a tracked header.",
        fix="Fix the include spelling or add the header to git.",
    ),
    "manifest-arch-invalid": Rule(
        about="mk/architecture.json must parse and match its schema "
              "(known keys only, known component refs, tracked exports).",
        fix="Repair the manifest entry named in the detail line.",
    ),
    "manifest-debt-invalid": Rule(
        about="mk/architecture-debt.json must parse and match its schema "
              "(known keys only, valid status/baseline, narrow scope).",
        fix="Repair the debt entry named in the detail line.",
    ),
    "inventory-empty": Rule(
        about="The scan must see at least one tracked .c/.h file.",
        fix="Run inside a git checkout with tracked C sources.",
    ),
    "inventory-error": Rule(
        about="The scan must be able to inventory and read tracked files.",
        fix="Repair the git inventory or the unreadable file named in the "
            "detail line.",
    ),
    "dsp-ops-no-mad2": Rule(
        about="The DspOps vtable declaration contains no Mad2, no old "
              "DspHost type, and no parallel _host hooks: every hook takes "
              "an opaque ctx plus the narrow host-services aggregate.",
        fix="Narrow the hook to (void *ctx, const DspHostServices *svc, ...); "
            "project machine state at the composition edge instead of "
            "passing owners through the vtable.",
    ),
    "hle-raw-rf-quarantine": Rule(
        about="dsp-hle files contain only DEBT-DSP-001-HLE worth of raw "
              "radio-field access (rf-> dereferences + radio.rf "
              "projections). New consumers must use normalized radio events.",
        fix="Consume a normalized DspRadioEvent or add an operation to "
            "DspRadioPort instead of touching raw radio fields.",
    ),
    "c54x-owner-backreference": Rule(
        about="dsp-c54x owner/Mad2 reachability cannot grow past the "
              "DEBT-DSP-002 baseline. A clean TU must not reintroduce it.",
        fix="Receive narrow ports plus opaque context; never recover Mad2 "
            "or Dct3Machine by parameter, cast, or helper.",
    ),
    "rf-block-deadline-owner": Rule(*rf_deadline.RULE_SPEC),
    "gsm-protocol-purity": Rule(
        about="gsm-l1/l2/l3 are protocol-only: no hardware/DSP/host/env/"
              "logging-policy reachability and no file-scope mutable state "
              "(manifest lists + check_gsm_purity.py intent).",
        fix="Move the hardware/DSP/env/policy need to an adapter or "
            "scenario file outside src/gsm/l1,l2,l3.",
    ),
    "build-composition-native-c54x": Rule(
        about="Native-only C54x sources (Makefile NATIVE_ONLY_SRCS under "
              "src/dsp/c54x/) must not enter the web or Android HLE "
              "compositions.",
        fix="Remove the C54x TU from mk/components/web.mk / android "
            "CMakeLists; native-only C54x links into native targets only.",
    ),
    "debt-count": Rule(
        about="Every named debt's violation count must equal its recorded "
              "baseline (higher is a regression, lower must tighten the "
              "baseline in the same work piece).",
        fix="Remove the new violation, or tighten the debt baseline to the "
            "new count in mk/architecture-debt.json in the same work piece.",
    ),
    "debt-zero-baseline": Rule(
        about="A zero baseline is invalid: the exception is gone, so the "
              "debt must be removed and closed, not kept at zero.",
        fix="Remove the debt record from mk/architecture-debt.json and "
            "record its closing commit and evidence in the ledger.",
    ),
    "debt-dangling-scope": Rule(
        about="Every debt scope entry must match at least one tracked file; "
              "a dangling entry hides the violation it was written for.",
        fix="Repair the scope entry in mk/architecture-debt.json so it "
            "names an existing file or a glob matching tracked files.",
    ),
    "debt-rule-unimplemented": Rule(
        about="Every debt rule ID must have an executable check; a rule "
              "with no implementation cannot ratchet.",
        fix="Implement the rule in tools/check_architecture.py (Unit 3 "
            "engine) or remove the debt record.",
    ),
    "block-scope-extern": Rule(
        about="No block-scope extern declarations: cross-unit references "
              "are declared at file scope in headers, never inside bodies.",
        fix="Move the extern declaration to file scope (a header both "
            "sides include) instead of declaring it inside a function.",
    ),
    "weak-symbol-seam": Rule(
        about="No new weak-symbol seams: link-time replacement points are "
              "exactly the baselined harness/test seams.",
        fix="Do not add __attribute__((weak)) / #pragma weak / __weak; "
            "inject the variant through an explicit context or port.",
    ),
    "library-call-prohibition": Rule(
        about="Manifest forbidden_calls are prohibited in components whose "
              "current count is zero (protocol packages); other components "
              "ratchet through DEBT-DIAG-001.",
        fix="Move the environment/process/file/logging need out of the "
            "protocol package into an adapter or the application edge.",
    ),
    "raw-cobba-rf-reference": Rule(
        about="The whole-CobbaRfState radio port exists only in "
              "dsp_services.h (DEBT-DSP-001); HLE consumers are quarantined "
              "separately.",
        fix="Do not reference CobbaRfState outside dsp_services.h; HLE "
            "must consume normalized radio events.",
    ),
    "split-brain-pcm-callback": Rule(
        about="pcm_source/pcm_sink callbacks live only at the listed audio "
              "seam files (DEBT-DSP-003) until one backend-neutral PCM port "
              "serves all DSPs.",
        fix="Route the PCM need through the existing seam files; do not "
            "add new pcm_source/pcm_sink consumers.",
    ),
    "backend-lifecycle-mechanic": Rule(
        about="Backend-specific lifecycle mechanics (self-test, upload, "
              "reset/init/destroy) stay inside the DSP packages "
              "(DEBT-DSP-004).",
        fix="Do not add backend-specific lifecycle entry points outside "
            "the DSP packages; extend the lifecycle contract instead.",
    ),
    "rf-aggregate-reachability": Rule(
        about="CobbaRfState reachability cannot grow past DEBT-RADIO-001; "
              "sealed owners communicating through ports/events is the exit.",
        fix="Reach radio state through an owning port or event, not a new "
            "CobbaRfState reference.",
    ),
    "confetti-call": Rule(
        about="Whole-aggregate radio bundle calls cannot grow past "
              "DEBT-RADIO-002; owner operations or typed values is the exit.",
        fix="Pass an owner operation or typed request/action value, not a "
            "new positional owner bundle.",
    ),
    "bridge-interior-coupling": Rule(
        about="No new translation units may include the shared C54x bridge "
              "interior header (DEBT-C54X-001).",
        fix="Consume the bridge owner's exported API instead of the "
            "interior header.",
    ),
    "rom6-policy-reference": Rule(
        about="No new BTS/service/session/logging references in the ROM6 "
              "engine (DEBT-HLE-001); DSP-local engine separates from "
              "shared services at the exit.",
        fix="Move the policy need to shared services outside "
            "src/dsp/hle/rom6.c.",
    ),
    "sim-implementation-coupling": Rule(
        about="No new whole-machine, environment, or logging coupling in "
              "the SIM package (DEBT-SIM-001).",
        fix="Split the need into hardware, protocol, card, identity, or "
            "host-adapter layers instead.",
    ),
    "whole-machine-reachability": Rule(
        about="No new Mad2 references in hardware, model, or machine "
              "packages (DEBT-MACHINE-001); hardware-only Mad2 is the exit.",
        fix="Access hardware state through machine/package APIs, not new "
            "Mad2 references.",
    ),
    "model-implementation-coupling": Rule(
        about="No new implementation symbols (vtables, ops, function-"
              "pointer plumbing) in profiles or the model header "
              "(DEBT-MODEL-001).",
        fix="Keep profiles to facts/capability IDs; composition selects "
            "implementations.",
    ),
    "frontend-env-parsing": Rule(
        about="No new environment parsing in frontend entry points "
              "(DEBT-FRONTEND-001); a shared runtime with thin shells is "
              "the exit.",
        fix="Move the configuration need into the shared runtime instead "
            "of the frontend entry point.",
    ),
    "diagnostic-policy-in-production": Rule(
        about="No new env-parsing, host-I/O, or logging-policy calls in "
              "production packages (DEBT-DIAG-001); immutable config and "
              "observer ports at the edge is the exit.",
        fix="Supply the config/observation through an application-edge "
            "port instead of in-package policy calls.",
    ),
    "transitional-api-reference": Rule(
        about="No new consumers of owner-recovery or transitional engine "
              "names (DEBT-COMPAT-001); final public package APIs is "
              "the exit.",
        fix="Consume the final public API instead of the transitional "
            "helper or compatibility name.",
    ),
    "local-path-in-release-inputs": Rule(
        about="No local absolute paths in release inputs (DEBT-RELEASE-001); "
              "clean portable inputs is the exit.",
        fix="Replace the absolute path with a repository-relative one or "
            "an environment-provided location.",
    ),
}


@dataclass
class Checker:
    root: Path
    fails: list[Fail] = field(default_factory=list)
    debts: list[dict] = field(default_factory=list)

    def add(self, component: str, rule: str, path: str, line: int,
            detail: str, debt: str | None = None) -> None:
        self.fails.append(Fail(component, rule, path, line, detail,
                               RULES[rule].fix, debt))


def glob_to_regex(pattern: str) -> re.Pattern[str]:
    """Translate manifest glob: `*` stays within a segment, `**` crosses."""
    i = 0
    out = ""
    while i < len(pattern):
        if pattern.startswith("**/", i):
            out += "(?:.*/)?"
            i += 3
        elif pattern.startswith("**", i):
            out += ".*"
            i += 2
        elif pattern[i] == "*":
            out += "[^/]*"
            i += 1
        elif pattern[i] == "?":
            out += "[^/]"
            i += 1
        else:
            out += re.escape(pattern[i])
            i += 1
    return re.compile(out + "$")


def is_over_broad_scope(entry: str) -> bool:
    """Repository-wide wildcards are not valid debt scope (Unit 1 schema)."""
    if not entry or entry in ("*", "**", "**/*", "**/*.c", "**/*.h"):
        return True
    if "/" not in entry and "*" in entry:
        return True  # e.g. *.c with no anchoring directory
    if entry.startswith("**/") and "/" not in entry[3:] and "*" in entry[3:]:
        return True
    return False


def load_json(root: Path, rel: Path) -> tuple[dict | list | None, str | None]:
    try:
        with (root / rel).open(encoding="utf-8") as f:
            return json.load(f), None
    except FileNotFoundError:
        return None, f"missing manifest: {rel}"
    except json.JSONDecodeError as e:
        return None, f"{rel}: invalid JSON: {e}"
    except OSError as e:
        return None, f"{rel}: unreadable: {e}"


def validate_arch_manifest(data: object, chk: Checker) -> list[dict] | None:
    if not isinstance(data, dict) or set(data.keys()) != {"components"}:
        chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                "top-level keys must be exactly {\"components\"}")
        return None
    raw = data["components"]
    if not isinstance(raw, list) or not raw:
        chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                "\"components\" must be a non-empty list")
        return None
    seen: set[str] = set()
    ok = True
    for i, comp in enumerate(raw):
        where = f"{ARCH_MANIFEST} components[{i}]"
        if not isinstance(comp, dict) or set(comp.keys()) != set(ARCH_COMPONENT_KEYS):
            chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                    f"{where}: keys must be exactly {sorted(ARCH_COMPONENT_KEYS)}")
            ok = False
            continue
        cid = comp["id"]
        if not isinstance(cid, str) or not cid:
            chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                    f"{where}: \"id\" must be a non-empty string")
            ok = False
            continue
        if cid in seen:
            chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                    f"{where}: duplicate component id {cid!r}")
            ok = False
        seen.add(cid)
        for key in ("paths", "exports", "may_depend_on",
                    "forbidden_identifiers", "forbidden_calls"):
            val = comp[key]
            if not isinstance(val, list) or not all(isinstance(v, str) for v in val):
                chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                        f"{where}: {key!r} must be a list of strings")
                ok = False
            elif key == "paths" and (not val or any(not v for v in val)):
                chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                        f"{where}: \"paths\" must list at least one non-empty pattern")
                ok = False
            elif key != "paths" and any(not v for v in val):
                chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                        f"{where}: {key!r} must not contain empty strings")
                ok = False
    if not ok:
        return None
    ids = set(seen)
    for comp in raw:
        assert isinstance(comp, dict)
        for dep in comp["may_depend_on"]:
            if dep not in ids:
                chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                        f"component {comp['id']!r} depends on unknown "
                        f"component {dep!r}")
                ok = False
    return raw if ok else None


def validate_debt_manifest(data: object, chk: Checker) -> list[dict] | None:
    # Structural validation only (Unit 1). Debt `rule` values name Unit 2-3
    # rules and are NOT cross-checked against RULES; debt `owner` is a
    # team/area name, not a component id. Count/tightening semantics are
    # Unit 3.
    if not isinstance(data, dict) or set(data.keys()) != {"debts"}:
        chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                "top-level keys must be exactly {\"debts\"}")
        return None
    raw = data["debts"]
    if not isinstance(raw, list):
        chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                "\"debts\" must be a list")
        return None
    seen: set[str] = set()
    ok = True
    for i, debt in enumerate(raw):
        where = f"{DEBT_MANIFEST} debts[{i}]"
        if not isinstance(debt, dict) or set(debt.keys()) != set(DEBT_KEYS):
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where}: keys must be exactly {sorted(DEBT_KEYS)}")
            ok = False
            continue
        did = debt.get("id")
        if not isinstance(did, str) or not did:
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where}: \"id\" must be a non-empty string")
            ok = False
            continue
        if did in seen:
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where}: duplicate debt id {did!r}")
            ok = False
        seen.add(did)
        for key in ("name", "class", "owner", "rule", "risk",
                    "containment", "exit", "target_milestone"):
            if not isinstance(debt.get(key), str) or not debt[key]:
                chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                        f"{where} ({did}): {key!r} must be a non-empty string")
                ok = False
        if debt.get("status") not in DEBT_STATUSES:
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where} ({did}): \"status\" must be one of "
                    f"{sorted(DEBT_STATUSES)}")
            ok = False
        base = debt.get("baseline")
        if not isinstance(base, int) or isinstance(base, bool) or base < 0:
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where} ({did}): \"baseline\" must be an int >= 0")
            ok = False
        scope = debt.get("scope")
        if (not isinstance(scope, list) or not scope
                or not all(isinstance(s, str) and s for s in scope)):
            chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                    f"{where} ({did}): \"scope\" must be a non-empty list of "
                    f"non-empty strings")
            ok = False
            continue
        for entry in scope:
            assert isinstance(entry, str)
            if is_over_broad_scope(entry):
                chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                        f"{where} ({did}): over-broad exception scope "
                        f"{entry!r}; scope must be an explicit file or narrow glob")
                ok = False
    return raw if ok else None


def tracked_sources(root: Path, chk: Checker) -> list[str] | None:
    try:
        out = subprocess.check_output(
            ["git", "ls-files", "-z"], cwd=root, text=True)
    except (subprocess.CalledProcessError, FileNotFoundError, OSError) as e:
        chk.add("manifest", "inventory-error", "-", 0,
                f"git ls-files -z failed: {e}")
        return None
    # Test vectors are self-contained mini-trees (each with its own manifests),
    # verified in isolation by tests/architecture/run.py via --root into a
    # throwaway repo. Scanning them as project sources would turn every
    # deliberately-invalid fixture into a real-tree failure.
    files = sorted(p for p in out.split("\0")
                   if p.endswith(SOURCE_SUFFIXES)
                   and not p.startswith("tests/architecture/fixtures/"))
    if not files:
        chk.add("manifest", "inventory-empty", "-", 0,
                "scan saw zero tracked .c/.h/.inc files")
        return None
    return files


def build_ownership(components: list[dict]) -> dict[str, object]:
    patterns = {c["id"]: [glob_to_regex(p) for p in c["paths"]]
                for c in components}
    export_owner: dict[str, str] = {}
    for c in components:
        for header in c["exports"]:
            export_owner.setdefault(header, c["id"])
    return {"patterns": patterns, "exports": export_owner}


def owners_of(path: str, patterns: dict[str, list[re.Pattern[str]]]) -> list[str]:
    return sorted(cid for cid, rxs in patterns.items()
                  if any(rx.match(path) for rx in rxs))


def is_private(header: str, owner_exports: dict[str, list[str]],
               owner: str) -> bool:
    # A *_internal.h header is private unless the manifest explicitly exports
    # it (exports list is authoritative; e.g. a transitional interior header
    # blessed during the Unit 0 census). "Otherwise private" headers are a
    # Unit 2-3 manifest extension; until then every non-exported header is
    # already covered by include-exports.
    return (posixpath.basename(header).endswith("_internal.h")
            and header not in owner_exports.get(owner, []))


def resolve_include(includer: str, inc: str, tracked: set[str],
                    by_basename: dict[str, list[str]]) -> tuple[str | None,
                                                              list[str]]:
    """Resolve a quoted include to one tracked .c/.h path.

    Order: same-dir join, repo-relative path, -I-style trailing suffix,
    bare basename. Returns (resolved, candidates) with resolved None when
    there is nothing to choose or the choice is genuinely ambiguous.
    """
    parent = posixpath.dirname(includer)
    same_dir = posixpath.normpath(posixpath.join(parent, inc))
    if same_dir in tracked:
        return same_dir, [same_dir]
    if inc in tracked:
        return inc, [inc]
    suffixed = sorted(t for t in tracked
                      if t == inc or t.endswith("/" + inc))
    if len(suffixed) == 1:
        return suffixed[0], suffixed
    if suffixed:
        return None, suffixed
    base = sorted(by_basename.get(posixpath.basename(inc), []))
    if len(base) == 1:
        return base[0], base
    return None, base


# ---------------------------------------------------------------------------
# Unit 2 reusable line-counting primitives (Unit 3's debt engine reuses
# these: comment-line exclusion, pattern-hit scanning, and braced-body
# extraction all live here, not in the individual rules).
# ---------------------------------------------------------------------------

def is_comment_line(line: str) -> bool:
    """Plan rule 7: `^\\s*(//|\\*)` lines never count as violations."""
    return COMMENT_LINE_RE.match(line) is not None


def iter_code_lines(text: str) -> list[tuple[int, str]]:
    """(lineno, line) for every non-comment line (1-based, order-stable)."""
    return [(i, line) for i, line in enumerate(text.splitlines(), 1)
            if not is_comment_line(line)]


def read_source(root: Path, path: str) -> str | None:
    """Read a tracked source file; None when unreadable (caller fails)."""
    try:
        with (root / path).open(encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return None


def scan_match_hits(code_lines: list[tuple[int, str]],
                    patterns: list[re.Pattern[str]]) -> list[tuple[int, str]]:
    """One (lineno, matched_text) per regex match, in file order.

    Match-unit counting (HLE quarantine): every occurrence counts.
    """
    hits: list[tuple[int, str]] = []
    for lineno, line in code_lines:
        for rx in patterns:
            for m in rx.finditer(line):
                hits.append((lineno, m.group(0)))
    return sorted(hits)


def scan_line_hits(code_lines: list[tuple[int, str]],
                   patterns: list[re.Pattern[str]]) -> list[int]:
    """Sorted linenos of lines matching any pattern (one hit per line).

    Line-unit counting (C54x ratchet): a crowded line still counts once.
    """
    return sorted({lineno for lineno, line in code_lines
                   if any(rx.search(line) for rx in patterns)})


def strip_c_comments_and_strings(text: str) -> str:
    """Blank comments/strings to spaces, preserving newlines and offsets."""
    out: list[str] = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            if j == -1:
                out.append(" " * (n - i))
                break
            out.append(" " * (j - i))
            i = j
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            j = n if j == -1 else j + 2
            out.append("".join(" " if ch not in "\n" else "\n"
                               for ch in text[i:j]))
            i = j
        elif c in ("\"", "'"):
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" and j + 1 < n else 1
            j = min(j + 1, n)
            out.append("".join(" " if ch not in "\n" else "\n"
                               for ch in text[i:j]))
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def extract_braced_body(text: str, brace_at: int) -> tuple[str, int] | None:
    """Inner text of the `{...}` opening at brace_at, plus its 1-based
    first-line number. None when braces never balance (fail closed)."""
    depth = 0
    for j in range(brace_at, len(text)):
        if text[j] == "{":
            depth += 1
        elif text[j] == "}":
            depth -= 1
            if depth == 0:
                first = text.count("\n", 0, brace_at) + 1
                return text[brace_at + 1:j], first
    return None


def debt_for_rule(chk: Checker, rule: str) -> dict | None:
    """The single debt record implementing `rule`; None unless unique."""
    users = [d for d in chk.debts if d.get("rule") == rule]
    return users[0] if len(users) == 1 else None


def check_dsp_ops(root: Path, chk: Checker, files: list[str],
                  owner_of: dict[str, str]) -> None:
    """Rule dsp-ops-no-mad2: every `typedef struct DspOps {...}` body
    (located by content, not by path) is free of Mad2, old DspHost, and
    parallel _host hooks once comments/strings are blanked. Absent in
    DSP-less trees (vacuous pass); multiple definitions fail closed."""
    found: list[tuple[str, str, int]] = []
    for path in files:
        if not path.endswith(SOURCE_SUFFIXES):
            continue
        text = read_source(root, path)
        if text is None:
            chk.add(owner_of.get(path, "-"), "inventory-error", path, 0,
                    "tracked file unreadable during DspOps scan")
            continue
        for m in DSP_OPS_DEF_RE.finditer(text):
            body = extract_braced_body(text, m.end() - 1)
            if body is None:
                chk.add(owner_of.get(path, "-"), "dsp-ops-no-mad2", path,
                        text.count("\n", 0, m.start()) + 1,
                        "DspOps declaration braces never balance")
                continue
            found.append((path, body[0], body[1]))
    if not found:
        return
    if len(found) > 1:
        sites = ", ".join(f"{p} (line {ln})" for p, _, ln in found)
        chk.add(owner_of.get(found[0][0], "-"), "dsp-ops-no-mad2",
                found[0][0], found[0][2],
                f"competing DspOps declarations: {sites}")
    bad = [re.compile(p) for p in DSP_OPS_FORBIDDEN]
    for path, body, first in found:
        for i, line in enumerate(strip_c_comments_and_strings(body)
                                 .splitlines()):
            for rx in bad:
                m = rx.search(line)
                if m:
                    chk.add(owner_of.get(path, "-"), "dsp-ops-no-mad2",
                            path, first + i,
                            f"DspOps declaration contains {m.group(0)!r}")


def check_count_ratchet(chk: Checker, component: str, rule: str,
                        hits: list[tuple[str, int, str]], count: int,
                        unit: str, debt: dict | None = None) -> None:
    """Equal-to-baseline passes silently (named debt covers it); higher is a
    regression (every hit line fails, debt cited); lower fails once with a
    tighten-the-baseline instruction. Unit 3 owns the generic engine; this
    is the Unit 2 fixed two-debt ratchet."""
    if debt is None:
        debt = debt_for_rule(chk, rule)
    if debt is None:
        scope_paths = sorted({p for p, _, _ in hits}) or [str(DEBT_MANIFEST)]
        chk.add(component, rule, scope_paths[0],
                hits[0][1] if hits else 0,
                f"no unique debt record with rule {rule!r}; cannot ratchet")
        return
    did = str(debt["id"])
    base = debt["baseline"]
    assert isinstance(base, int)
    if count == base:
        return
    if count < base:
        chk.add(component, rule, str(DEBT_MANIFEST), 0,
                f"count {count} {unit} below baseline {base}; "
                f"tighten {did} baseline to {count} in "
                f"{DEBT_MANIFEST} in the same work piece",
                debt=did)
        return
    seen: set[tuple[str, int]] = set()
    for path, lineno, token in sorted(hits):
        if (path, lineno) in seen:
            continue
        seen.add((path, lineno))
        chk.add(component, rule, path, lineno,
                f"raw reference {token!r}: {count} {unit} exceed "
                f"baseline {base}",
                debt=did)


def check_hle_quarantine(root: Path, chk: Checker, files: list[str],
                         owner_of: dict[str, str]) -> None:
    """Rule hle-raw-rf-quarantine (DEBT-DSP-001-HLE): match-unit count of
    raw radio-field access in dsp-hle files."""
    pats = [re.compile(p) for p in HLE_RAW_RF_PATTERNS]
    hits: list[tuple[str, int, str]] = []
    scoped = False
    for path in sorted(p for p in files if owner_of.get(p) == "dsp-hle"):
        scoped = True
        text = read_source(root, path)
        if text is None:
            chk.add("dsp-hle", "inventory-error", path, 0,
                    "tracked file unreadable during HLE scan")
            continue
        for lineno, token in scan_match_hits(iter_code_lines(text), pats):
            hits.append((path, lineno, token))
    if not scoped:
        return
    check_count_ratchet(chk, "dsp-hle", "hle-raw-rf-quarantine", hits,
                        len(hits), "matches")


def check_c54x_ratchet(root: Path, chk: Checker, files: list[str],
                       owner_of: dict[str, str]) -> None:
    """Rule c54x-owner-backreference (DEBT-DSP-002): line-unit count of
    owner/Mad2 identifier lines in dsp-c54x files."""
    pats = [re.compile(p) for p in C54X_OWNER_PATTERNS]
    lines: list[tuple[str, int, str]] = []
    scoped = False
    for path in sorted(p for p in files if owner_of.get(p) == "dsp-c54x"):
        scoped = True
        text = read_source(root, path)
        if text is None:
            chk.add("dsp-c54x", "inventory-error", path, 0,
                    "tracked file unreadable during C54x scan")
            continue
        for lineno in scan_line_hits(iter_code_lines(text), pats):
            lines.append((path, lineno, "owner reference"))
    if not scoped:
        return
    check_count_ratchet(chk, "dsp-c54x", "c54x-owner-backreference", lines,
                        len(lines), "lines")


def check_gsm_purity(root: Path, chk: Checker, files: list[str],
                     owner_of: dict[str, str]) -> None:
    """Rule gsm-protocol-purity: hard-zero textual scan of gsm-l1/l2/l3.

    Explicit textual rule (plan-rule-7 exception), mirroring
    check_gsm_purity.py: token patterns match in comments/strings too, so a
    remark naming hardware fails exactly as the behaviour gate fails it.
    No debt covers GSM; any hit is a violation."""
    toks = [(re.compile(p, f), kind)
            for p, f, kind in GSM_IDENTIFIER_PATTERNS + GSM_CALL_PATTERNS]
    gsm = sorted(p for p in files
                 if owner_of.get(p) in ("gsm-l1", "gsm-l2", "gsm-l3"))
    for path in gsm:
        comp = owner_of.get(path, "-")
        text = read_source(root, path)
        if text is None:
            chk.add(comp, "inventory-error", path, 0,
                    "tracked file unreadable during GSM scan")
            continue
        bad: dict[int, str] = {}
        for rx, kind in toks:
            for m in rx.finditer(text):
                lineno = text.count("\n", 0, m.start()) + 1
                bad.setdefault(lineno,
                               f"forbidden {kind}: {m.group(0)!r}")
        for m in GSM_WEAK_SEAM_RE.finditer(text):
            lineno = text.count("\n", 0, m.start()) + 1
            bad.setdefault(lineno, "forbidden compiler/linker attribute")
        for i, line in enumerate(text.splitlines(), 1):
            if (GSM_STATIC_MUTABLE_RE.match(line)
                    and i not in bad):
                bad[i] = ("file-scope mutable state: "
                          f"{line.strip()[:60]!r}")
        for lineno in sorted(bad):
            chk.add(comp, "gsm-protocol-purity", path, lineno, bad[lineno])


def parse_make_list(text: str, var: str) -> list[str] | None:
    """Value tokens of a backslash-continued `VAR := ...` assignment."""
    lines = text.splitlines()
    start = next((i for i, l in enumerate(lines)
                  if re.match(rf"^{var}\s*[:+]?=\s*(.*)$", l)), None)
    if start is None:
        return None
    toks: list[str] = []
    i = start
    while True:
        line = re.sub(r"#.*$", "", lines[i]).replace("\\", " ")
        m = re.match(rf"^{var}\s*[:+]?=\s*(.*)$", line) if i == start else None
        toks.extend((m.group(1) if m else line).split())
        if not lines[i].rstrip().endswith("\\") or i + 1 >= len(lines):
            break
        i += 1
    return toks


def composition_sources(root: Path, rel: Path) -> set[str] | None:
    """Every `src/...c` TU named by a composition file (comments blanked)."""
    try:
        with (root / rel).open(encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return None
    clean = "\n".join(re.sub(r"#.*$", "", l) for l in text.splitlines())
    found = set(re.findall(r"src/[^\s\"'\\]+\.c", clean))
    found |= {m.group(1) for m in
              re.finditer(r"\$\{EMU_ROOT\}/(src/[^\s\"'\\]+)", clean)}
    return found


def composition_line(rel_text: str, member: str) -> int:
    for i, line in enumerate(rel_text.splitlines(), 1):
        if member in line:
            return i
    return 0


def check_build_composition(root: Path, chk: Checker) -> None:
    """Rule build-composition-native-c54x: Makefile NATIVE_ONLY_SRCS entries
    under src/dsp/c54x/ must appear in neither the web nor the Android HLE
    composition. Skipped only when the tree has no composition inputs at
    all (minimal fixture trees); half-present composition fails closed."""
    have_make = (root / MAKEFILE).is_file()
    have_web = (root / WEB_MK).is_file()
    if not have_make and not have_web:
        return
    if not have_make or not have_web:
        chk.add("dsp-c54x", "build-composition-native-c54x",
                str(MAKEFILE if have_web else WEB_MK), 0,
                "half-present build composition: Makefile and "
                "mk/components/web.mk must exist together")
        return
    try:
        make_text = (root / MAKEFILE).read_text(encoding="utf-8",
                                                errors="replace")
    except OSError as e:
        chk.add("dsp-c54x", "build-composition-native-c54x",
                str(MAKEFILE), 0, f"Makefile unreadable: {e}")
        return
    native = parse_make_list(make_text, NATIVE_ONLY_VAR)
    if native is None:
        chk.add("dsp-c54x", "build-composition-native-c54x",
                str(MAKEFILE), 0,
                f"Makefile has no {NATIVE_ONLY_VAR} assignment")
        return
    c54x_only = sorted(t for t in native
                       if t.startswith(NATIVE_C54X_PREFIX))
    web = composition_sources(root, WEB_MK)
    if web is None:
        chk.add("dsp-c54x", "build-composition-native-c54x",
                str(WEB_MK), 0, f"{WEB_MK} unreadable")
        return
    droid = composition_sources(root, ANDROID_CMAKE)
    if droid is None:
        chk.add("dsp-c54x", "build-composition-native-c54x",
                str(ANDROID_CMAKE), 0, f"{ANDROID_CMAKE} unreadable; "
                "Android HLE composition cannot be verified")
        return
    try:
        web_text = (root / WEB_MK).read_text(encoding="utf-8",
                                             errors="replace")
        droid_text = (root / ANDROID_CMAKE).read_text(encoding="utf-8",
                                                      errors="replace")
    except OSError as e:
        chk.add("dsp-c54x", "build-composition-native-c54x", "-", 0,
                f"composition file unreadable: {e}")
        return
    for member in c54x_only:
        if member in web:
            chk.add("dsp-c54x", "build-composition-native-c54x",
                    str(WEB_MK), composition_line(web_text, member),
                    f"native-only C54x TU {member!r} enters the web "
                    "HLE composition")
        if member in droid:
            chk.add("dsp-c54x", "build-composition-native-c54x",
                    str(ANDROID_CMAKE),
                    composition_line(droid_text, member),
                    f"native-only C54x TU {member!r} enters the Android "
                    "HLE composition")


# ---------------------------------------------------------------------------
# Unit 3: generic debt-count engine + API/policy hygiene.
#
# Per-debt counting patterns, transcribed from the Unit 0 census method
# (line-unit regex search; `^\s*(//|\*)` lines never count per plan rule 7).
# Entries marked raw match every line including comment lines (include
# directives, absolute paths). hle-raw-rf-quarantine and
# c54x-owner-backreference keep their dedicated Unit 2 checks and are NOT
# driven by this table.
_PF = r"(?:^|[^a-zA-Z_])printf\s*\("
_XF = r"(?:^|[^a-zA-Z_])exit\s*\("
DEBT_COUNT_SPECS: dict[str, dict[str, object]] = {
    "raw-cobba-rf-reference": {
        "patterns": (r"CobbaRfState",), "raw": False},
    "split-brain-pcm-callback": {
        "patterns": (r"pcm_source", r"pcm_sink"), "raw": False},
    "backend-lifecycle-mechanic": {
        "patterns": (r"selftest", r"self_test", r"codeblock", r"code_block",
                     r"dsp_upload", r"backend_reset", r"backend_init",
                     r"backend_destroy"), "raw": False},
    "rf-aggregate-reachability": {
        "patterns": (r"CobbaRfState",), "raw": False},
    "confetti-call": {
        "patterns": (r"cobba_rf_bts_rx_assignment_install_ia",), "raw": False},
    "bridge-interior-coupling": {
        "patterns": (r'#include\s*"dsp54_bridge_internal\.h"',), "raw": True},
    "rom6-policy-reference": {
        "patterns": (r"bts_", r"Bts", r"_sms", r"_call", r"LAPDm", r"lapdm",
                     r"getenv\s*\(", _PF, r"fprintf\s*\(", r"stderr"),
        "raw": False},
    "sim-implementation-coupling": {
        "patterns": (r"Mad2", r"getenv\s*\(", _PF, r"fprintf\s*\("),
        "raw": False},
    "whole-machine-reachability": {
        "patterns": (r"Mad2",), "raw": False},
    "model-implementation-coupling": {
        "patterns": (r"DspOps", r"BusOps", r"dsp_override", r"\(\*",
                     r"\.dsp\s*="), "raw": False},
    "frontend-env-parsing": {
        "patterns": (r"getenv\s*\(",), "raw": False},
    "diagnostic-policy-in-production": {
        "patterns": (r"getenv\s*\(", _PF, r"fprintf\s*\(", r"fopen\s*\(",
                     r"stderr", r"stdout", _XF), "raw": False},
    "transitional-api-reference": {
        "patterns": (r"machine_from_mad2", r"mad2_active_dsp",
                     r"mad2_dsp_rom4", r"mad2_dsp_rom6", r"hle_compat",
                     r"dsp_rom_version", r"mad2_sim_select_plmn",
                     r"mad2_timers_tick", r"mad2_next_event_cycle",
                     r"mad2_dsp_backend"), "raw": False},
    "local-path-in-release-inputs": {
        "patterns": (r"/home/", r"/Users/"), "raw": True},
    "block-scope-extern": {
        "patterns": (), "raw": False},
    "weak-symbol-seam": {
        "patterns": (r"__attribute__\s*\(\(\s*weak", r"#\s*pragma\s+weak",
                     r"\b__weak\b"), "raw": False},
}
UNIT2_RULES = frozenset(
    {"hle-raw-rf-quarantine", "c54x-owner-backreference"})
BLOCK_EXTERN_RE = re.compile(r"^\s*extern\b")
# Manifest forbidden_calls enforced as pure prohibition exactly here (zero
# current hits); every other listed component ratchets through the
# (Unit 3-widened) DEBT-DIAG-001 scope instead.
ZERO_CALL_COMPONENTS = frozenset(
    {"gsm-bts", "gsm-l1", "gsm-l2", "gsm-l3", "gsm-radio", "gsm-sim"})


def all_tracked_files(root: Path, chk: Checker) -> list[str] | None:
    """Every tracked path (any suffix): scope expansion + release inputs."""
    try:
        out = subprocess.check_output(
            ["git", "ls-files", "-z"], cwd=root, text=True)
    except (subprocess.CalledProcessError, FileNotFoundError, OSError) as e:
        chk.add("manifest", "inventory-error", "-", 0,
                f"git ls-files -z failed: {e}")
        return None
    return sorted(p for p in out.split("\0") if p)


def expand_debt_scope(scope: list[str], all_files: list[str],
                      chk: Checker, did: str) -> set[str] | None:
    """Manifest scope entries to tracked files. Dangling entries fail."""
    matched: set[str] = set()
    ok = True
    for entry in scope:
        if not isinstance(entry, str) or not entry:
            continue  # structural validation already failed it
        if "*" in entry or "?" in entry:
            rx = glob_to_regex(entry)
            hits = {f for f in all_files if rx.match(f)}
        else:
            hits = {entry} if entry in all_files else set()
        if not hits:
            chk.add("-", "debt-dangling-scope", str(DEBT_MANIFEST), 0,
                    f"{did}: scope entry {entry!r} matches no tracked file",
                    debt=did)
            ok = False
        matched |= hits
    return matched if ok else None


def count_spec_hits(text: str, patterns: list[re.Pattern[str]],
                    raw: bool) -> list[int]:
    """Sorted hit linenos (line unit): one per matching line."""
    lines = text.splitlines()
    if not raw:
        lines = [ln for ln in lines if not is_comment_line(ln)]
    return sorted(i for i, ln in enumerate(lines, 1)
                  if any(rx.search(ln) for rx in patterns))


def count_block_extern_hits(text: str) -> list[int]:
    """Linenos of `extern` declarations inside brace depth > 0, measured on
    comment/string-blanked code (Unit 3 decision: comments never count)."""
    blank = strip_c_comments_and_strings(text)
    hits: list[int] = []
    depth = 0
    for i, line in enumerate(blank.splitlines(), 1):
        if BLOCK_EXTERN_RE.match(line) and depth > 0:
            hits.append(i)
        depth += line.count("{") - line.count("}")
    return hits


def check_debt_counts(root: Path, chk: Checker, components: list[dict],
                      all_files: list[str]) -> None:
    """Unit 3 generic engine: every debt with a table spec ratchets its
    baseline over its scope; zero baselines and dangling scopes fail; a debt
    rule with no executable check fails closed."""
    for debt in chk.debts:
        did = str(debt.get("id"))
        rule = str(debt.get("rule", ""))
        base = debt.get("baseline")
        if not isinstance(base, int) or isinstance(base, bool) or base < 0:
            continue  # structural validation already failed it
        if base == 0:
            chk.add("-", "debt-zero-baseline", str(DEBT_MANIFEST), 0,
                    f"{did}: zero baseline is invalid; remove the record "
                    "and close the debt", debt=did)
            continue
        scope = debt.get("scope")
        if not isinstance(scope, list):
            continue  # structural validation already failed it
        matched = expand_debt_scope(scope, all_files, chk, did)
        if matched is None:
            continue
        if rule in UNIT2_RULES:
            continue  # dedicated Unit 2 check owns this debt
        spec = DEBT_COUNT_SPECS.get(rule)
        if spec is None:
            chk.add("-", "debt-rule-unimplemented", str(DEBT_MANIFEST), 0,
                    f"{did}: rule {rule!r} has no executable check",
                    debt=did)
            continue
        pats = [re.compile(p) for p in spec["patterns"]]
        assert isinstance(spec["raw"], bool)
        raw = spec["raw"]
        if rule == "block-scope-extern":
            per_file = {p: count_block_extern_hits(
                read_source(root, p) or "") for p in sorted(matched)}
            hits = [(p, ln, "extern") for p, ls in per_file.items()
                    for ln in ls]
            count = len(hits)
        else:
            hits = []
            for p in sorted(matched):
                text = read_source(root, p)
                if text is None:
                    chk.add("-", "inventory-error", p, 0,
                            "tracked file unreadable during debt scan")
                    continue
                if not raw:
                    text = "\n".join(
                        ln for ln in text.splitlines()
                        if not is_comment_line(ln))
                for i, ln in enumerate(text.splitlines(), 1):
                    if any(rx.search(ln) for rx in pats):
                        hits.append((p, i, ln.strip()[:64]))
            count = len(hits)
        owner = str(debt.get("owner") or "-")
        check_count_ratchet(chk, owner, rule, hits, count, "matches",
                            debt=debt)


def check_library_calls(root: Path, chk: Checker, components: list[dict],
                        files: list[str], owner_of: dict[str, str]) -> None:
    """Manifest forbidden_calls as pure prohibition at the zero-count
    components. Anything listed elsewhere ratchets via DEBT-DIAG-001."""
    wanted = {c["id"]: list(c.get("forbidden_calls", []))
              for c in components}
    for path in files:
        comp = owner_of.get(path)
        if comp not in ZERO_CALL_COMPONENTS:
            continue
        names = wanted.get(comp, [])
        if not names:
            continue
        text = read_source(root, path)
        if text is None:
            continue  # inventory-error already recorded
        for i, line in enumerate(
                strip_c_comments_and_strings(text).splitlines(), 1):
            for name in names:
                if re.search(r"\b" + re.escape(name) + r"\s*\(", line):
                    chk.add(comp, "library-call-prohibition", path, i,
                            f"forbidden call {name}() in {comp}")


def run_tree_checks(root: Path, chk: Checker, components: list[dict],
                    files: list[str], public_tree: bool = False) -> int:
    own = build_ownership(components)
    patterns = own["patterns"]
    assert isinstance(patterns, dict)
    export_owner = own["exports"]
    assert isinstance(export_owner, dict)
    owner_exports: dict[str, list[str]] = {c["id"]: list(c["exports"])
                                           for c in components}
    tracked = set(files)

    # Stale or misplaced exports fail closed here (need the inventory).
    for c in components:
        for header in c["exports"]:
            if header not in tracked:
                chk.add(c["id"], "manifest-arch-invalid",
                        str(ARCH_MANIFEST), 0,
                        f"component {c['id']!r} exports untracked file {header!r}")
    seen_exports: set[str] = set()
    for c in components:
        for header in c["exports"]:
            if header in seen_exports:
                continue
            seen_exports.add(header)
            claimants = sorted(x["id"] for x in components
                               if header in x["exports"])
            if len(claimants) > 1:
                chk.add(claimants[0], "manifest-arch-invalid",
                        str(ARCH_MANIFEST), 0,
                        f"header {header!r} exported by {claimants}")
            actual = owners_of(header, patterns)
            if len(actual) == 1 and actual[0] != claimants[0]:
                chk.add(claimants[0], "manifest-arch-invalid",
                        str(ARCH_MANIFEST), 0,
                        f"header {header!r} exported by {claimants[0]!r} but "
                        f"owned by {actual[0]!r}")

    # Classification: exactly one owner per file.
    owner_of: dict[str, str] = {}
    for path in files:
        owners = owners_of(path, patterns)
        if not owners:
            chk.add("-", "classification-unowned", path, 0,
                    "file matches no component paths")
        elif len(owners) > 1:
            chk.add(",".join(owners), "classification-overlap", path, 0,
                    f"file matches components {owners}")
        else:
            owner_of[path] = owners[0]

    by_basename: dict[str, list[str]] = {}
    for path in files:
        by_basename.setdefault(posixpath.basename(path), []).append(path)

    # Direct quoted includes. Directives are parsed on raw lines BEFORE any
    # comment/string stripping, so the spelling on the line is authoritative.
    include_count = 0
    for path in files:
        try:
            with (root / path).open(encoding="utf-8",
                                    errors="replace") as f:
                lines = f.read().splitlines()
        except OSError as e:
            chk.add(owner_of.get(path, "-"), "inventory-error", path, 0,
                    f"tracked file unreadable: {e}")
            continue
        me = owner_of.get(path)
        for lineno, line in enumerate(lines, 1):
            m = INCLUDE_RE.match(line)
            if not m:
                continue
            include_count += 1
            target, candidates = resolve_include(path, m.group(1), tracked,
                                                 by_basename)
            if target is None:
                if not candidates:
                    chk.add(me or "-", "include-unresolved", path, lineno,
                            f"#include {m.group(1)!r} resolves to no tracked file")
                else:
                    in_house = [c for c in candidates
                                if owners_of(c, patterns) == ([me] if me else [])]
                    if me and len(in_house) == len(candidates):
                        continue  # same-component ambiguity is harmless
                    chk.add(me or "-", "include-ambiguous", path, lineno,
                            f"#include {m.group(1)!r} matches {sorted(candidates)}")
                continue
            if not target.endswith(".h"):
                continue  # .c/unit includes are not header API surface
            other = owner_of.get(target)
            if other is None or other == me or me is None:
                continue
            if is_private(target, owner_exports, other):
                chk.add(me, "include-private", path, lineno,
                        f"#include {m.group(1)!r} names private header {target!r} "
                        f"owned by {other!r}")
            elif target not in owner_exports.get(other, []):
                chk.add(me, "include-exports", path, lineno,
                        f"#include {m.group(1)!r} names non-export header "
                        f"{target!r} of component {other!r}")

    # Unit 2 critical DSP/GSM invariants (registry extension only; the Unit 1
    # classification/include machinery above is untouched).
    check_dsp_ops(root, chk, files, owner_of)
    check_hle_quarantine(root, chk, files, owner_of)
    check_c54x_ratchet(root, chk, files, owner_of)
    rf_deadline.check(root, chk, files, read_source, strip_c_comments_and_strings)
    check_gsm_purity(root, chk, files, owner_of)
    check_build_composition(root, chk)
    # Unit 3 generic debt engine + library-call prohibition. Debt baselines
    # are mono-tree measurements: the published tree carries a subset of the
    # scope files, so --public-tree skips the count engine while every
    # structural rule (classification, includes, exports, DspOps, GSM purity,
    # composition, library calls) still applies.
    all_files = all_tracked_files(root, chk)
    if all_files is not None and not public_tree:
        check_debt_counts(root, chk, components, all_files)
    check_library_calls(root, chk, components, files, owner_of)
    return include_count


def report(chk: Checker) -> None:
    ordered = sorted(chk.fails,
                     key=lambda f: (f.component, f.rule, f.path, f.line))
    for f in ordered:
        print(f"ARCH FAIL {f.component}/{f.rule}")
        print(f"{f.path}:{f.line}: {f.detail}")
        if f.debt:
            print(f"debt: {f.debt}")
        print(f"fix: {f.fix}")


def explain(target: str, chk: Checker) -> int:
    if target in RULES:
        print(f"rule: {target}")
        print(f"about: {RULES[target].about}")
        print(f"fix: {RULES[target].fix}")
        users = sorted(d["id"] for d in chk.debts if d.get("rule") == target)
        if users:
            print(f"debts using this rule: {', '.join(users)}")
        return 0
    for debt in chk.debts:
        if debt.get("id") == target:
            for key in ("id", "name", "class", "status", "owner", "scope",
                        "rule", "baseline", "risk", "containment", "exit",
                        "target_milestone"):
                print(f"{key}: {debt.get(key)}")
            return 0
    print(f"no such rule or debt: {target}")
    return 1


def list_debt(chk: Checker) -> int:
    for debt in sorted(chk.debts, key=lambda d: str(d.get("id"))):
        print(f"{debt.get('id')} [{debt.get('status')}] "
              f"baseline={debt.get('baseline')} rule={debt.get('rule')} "
              f"{debt.get('name')}")
    print(f"{len(chk.debts)} debt records")
    return 0


def load_manifests(root: Path, chk: Checker) -> tuple | None:
    arch_data, arch_err = load_json(root, ARCH_MANIFEST)
    if arch_err is not None:
        chk.add("manifest", "manifest-arch-invalid", str(ARCH_MANIFEST), 0,
                arch_err)
        arch_data = None
    debt_data, debt_err = load_json(root, DEBT_MANIFEST)
    if debt_err is not None:
        chk.add("manifest", "manifest-debt-invalid", str(DEBT_MANIFEST), 0,
                debt_err)
        debt_data = None
    arch = (validate_arch_manifest(arch_data, chk)
            if arch_data is not None else None)
    debt = (validate_debt_manifest(debt_data, chk)
            if debt_data is not None else None)
    if arch is None or debt is None:
        return None
    chk.debts = debt
    return arch


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Architecture guard checker core (Unit 1).")
    parser.add_argument("--root", default=str(DEFAULT_ROOT),
                        help="tree to check (default: repo root)")
    parser.add_argument("--explain", default=None,
                        help="describe a rule ID or debt ID and exit")
    parser.add_argument("--list-debt", action="store_true",
                        help="list debt records and exit")
    parser.add_argument("--public-tree", action="store_true",
                        help="check a published tree: skip the debt-count "
                        "engine (baselines are mono-tree measurements over "
                        "files the transform may not ship); structural rules "
                        "still apply")
    args = parser.parse_args(argv)
    root = Path(args.root)
    chk = Checker(root=root)

    arch = load_manifests(root, chk)
    if args.explain is not None:
        # --explain needs the debt table when explaining a debt ID; a broken
        # manifest is still a hard failure for any other mode.
        if arch is None and args.explain not in RULES:
            report(chk)
            return 1
        return explain(args.explain, chk)
    if args.list_debt:
        if arch is None:
            report(chk)
            return 1
        return list_debt(chk)
    if arch is None:
        report(chk)
        return 1
    files = tracked_sources(root, chk)
    if files is None:
        report(chk)
        return 1
    include_count = run_tree_checks(root, chk, arch, files,
                                    public_tree=args.public_tree)
    if chk.fails:
        report(chk)
        print(f"checked {len(files)} files, "
              f"{len(chk.fails)} failures")
        return 1
    ncomp = len(arch)
    mode = ", public-tree mode (debt counts skipped)" if args.public_tree else ""
    print(f"ARCH PASS: {len(files)} files, {ncomp} components, "
          f"{include_count} includes checked{mode}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
