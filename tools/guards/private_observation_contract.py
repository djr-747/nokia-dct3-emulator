#!/usr/bin/env python3
"""Static checks for private observations at the CPU and handset boundary."""

from __future__ import annotations

import re
from pathlib import Path


def function_body(source: str, marker: str) -> str:
    """Return one C block using a small brace-aware scanner."""
    start = source.find(marker)
    if start < 0:
        raise RuntimeError(f"missing function marker {marker!r}")
    brace = source.find("{", start)
    if brace < 0:
        raise RuntimeError(f"missing opening brace for {marker!r}")
    depth = 0
    in_string = escaped = False
    for index in range(brace, len(source)):
        char = source[index]
        if in_string:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                in_string = False
            continue
        if char == '"':
            in_string = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[start : index + 1]
    raise RuntimeError(f"unterminated function {marker!r}")


def cpu_boundary_errors(source: str, path: Path, root: Path) -> list[str]:
    """The interpreter may include its own files and portable C headers."""
    errors = []
    for include in re.finditer(r'^\s*#\s*include\s*([^\n]+)', source, re.M):
        name = include.group(1).strip()
        if name in ("<stdbool.h>", "<stddef.h>", "<stdint.h>", "<limits.h>"):
            continue
        if name.startswith('"') and name.endswith('"'):
            local = (path.parent / name[1:-1]).resolve()
            if local.is_relative_to(root.resolve()) and local.is_file():
                continue
        errors.append(f"{path.name}: nonlocal or host header {name}")
    forbidden = (r"\b(?:cobba_\w+|dsp54_\w+|mad2_\w+|getenv|f?printf|f?puts|"
                 r"clock_gettime|fopen|fwrite|malloc|calloc|realloc|free)\s*\("
                 r"|\b\w*(?:DIAGNOSTIC_BUILD|TEST_HOOKS)\b")
    for match in re.finditer(forbidden, source):
        errors.append(f"{path.name}: host dependency {match.group()}")
    return errors


def bridge_state_errors(source: str, name: str) -> list[str]:
    """Board logic must go through device operations even when state is visible."""
    errors = []
    for match in re.finditer(r"(?:->|\.)\s*chip\b|\b(?:Mad2Dsp|C54|C54Bus)\b", source):
        line = source.count("\n", 0, match.start()) + 1
        errors.append(f"{name}:{line}: raw CPU or device access")
    return errors


def observation_errors(diag: str) -> list[str]:
    """Require redaction and a rejecting path before the first live access."""
    errors = []
    # The P39 trace has a separate, bounded opt-in at the sole board caller.
    gates = (
        ("void dsp54_diag_status", r"dsp54_status\s*\(", (
            "if (!g_private_obs_policy.unlocked) {",
            "memset(out, 0, sizeof *out);", "return;", "}")),
        ("uint16_t dsp54_diag_data_peek", r"dsp54_data_peek\s*\(", (
            "if (!g_private_obs_policy.unlocked)", "return 0u;")),
        ("int dsp54_diag_rom6_request_observe", r"dsp54_data_peek\s*\(", (
            "memset(row, 0, sizeof *row);",
            "if (!dsp || !image_bound || !g_private_obs_policy.unlocked)", "return 0;")),
        ("uint32_t dsp54_diag_mcu_pc", r"->\s*cur_io_pc\b", (
            "if (!g_private_obs_policy.unlocked || !m)", "return 0u;")),
        ("int dsp54_diag_data_poke", r"->\s*chip\b", (
            "if (!private_mutation_admit())", "return 0;",
            "if (!dsp || addr < 0x80u)", "return 0;")),
        ("static int private_mutation_admit", r"return\s+1\s*;", (
            "if (!g_private_mutation_unlocked)", "return 0;")),
    )
    allowed = []
    for marker, access, required in gates:
        try:
            body = function_body(diag, marker)
        except RuntimeError as exc:
            errors.append(str(exc))
            continue
        start = diag.find(body)
        allowed.append((start, start + len(body), access))
        first = re.search(access, body)
        if not first:
            errors.append(f"{marker}: missing live operation")
            continue
        prefix = body[:first.start()]
        for token in required:
            if token not in prefix:
                errors.append(f"{marker}: missing {token} before live access")
                break
            prefix = prefix.split(token, 1)[1]
    try:
        p39 = function_body(diag, "int dsp54_diag_p39_local_observe")
    except RuntimeError as exc:
        errors.append(str(exc))
    else:
        start = diag.find(p39)
        allowed.append((start, start + len(p39), r"dsp54_(?:status|data_peek)\s*\("))
    for match in re.finditer(r"\bdsp54_(?:data_peek|status)\s*\(|->\s*(?:chip|cur_io_pc)\b", diag):
        if not any(start <= match.start() < end and re.fullmatch(pattern, match.group())
                   for start, end, pattern in allowed):
            errors.append(f"raw access outside diagnostic gate: {match.group()}")
    return errors
