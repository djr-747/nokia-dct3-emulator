"""Resolve direct quoted includes against the tracked project inventory."""
from __future__ import annotations

import posixpath
import re
from pathlib import Path

INCLUDE_RE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*"([^"\n]+)"')


def resolve_include(includer: str, inc: str, tracked: set[str],
                    by_basename: dict[str, list[str]]) -> tuple[str | None, list[str]]:
    """Try the including directory, repository path, include suffix and basename."""
    local = posixpath.normpath(posixpath.join(posixpath.dirname(includer), inc))
    if local in tracked:
        return local, [local]
    if inc in tracked:
        return inc, [inc]
    # A path suffix can only match a file with the same basename.
    names = by_basename.get(posixpath.basename(inc), [])
    candidates = [path for path in names if path.endswith("/" + inc)] or names
    return (candidates[0] if len(candidates) == 1 else None), candidates


def valid_scope(scope: object, baseline: object) -> bool:
    """One explicit source/header pair per exception, with no path patterns."""
    if not isinstance(scope, list) or not scope or len(scope) != baseline:
        return False
    for pair in scope:
        if not isinstance(pair, list) or len(pair) != 2:
            return False
        for path in pair:
            if (not isinstance(path, str) or any(ch in path for ch in "*?[]")
                    or any(part in ("", ".", "..") for part in path.split("/"))):
                return False
        if not pair[1].endswith(".h"):
            return False
    return len(set(map(tuple, scope))) == len(scope)


def check(root: Path, chk, components: list[dict], files: list[str],
          owner_of: dict[str, str]) -> int:
    exports = {c["id"]: set(c["exports"]) for c in components}
    allowed = {c["id"]: set(c["may_depend_on"]) for c in components}
    # Keep the debt keyed by consumer and *resolved* header. A new include
    # cannot replace another by keeping the overall count unchanged.
    exceptions = {(d["owner"], path, target): d["id"]
                  for d in chk.debts if d["rule"] == "include-direction"
                  for path, target in d["scope"]}
    used = set()
    tracked = set(files)
    by_basename: dict[str, list[str]] = {}
    for path in files:
        by_basename.setdefault(posixpath.basename(path), []).append(path)

    # Read directives as written, including conditional build paths.
    count = 0
    for path in files:
        me = owner_of.get(path)
        try:
            lines = (root / path).read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError as error:
            chk.add(me or "-", "inventory-error", path, 0,
                    f"tracked file unreadable: {error}")
            continue
        for lineno, line in enumerate(lines, 1):
            m = INCLUDE_RE.match(line)
            if not m:
                continue
            count += 1
            inc = m.group(1)
            target, candidates = resolve_include(path, inc, tracked, by_basename)
            if target is None:
                if not candidates:
                    chk.add(me or "-", "include-unresolved", path, lineno,
                            f"#include {inc!r} resolves to no tracked file")
                elif not me or any(owner_of.get(c) != me for c in candidates):
                    chk.add(me or "-", "include-ambiguous", path, lineno,
                            f"#include {inc!r} matches {sorted(candidates)}")
                continue
            other = owner_of.get(target)
            if not target.endswith(".h") or not other or not me or other == me:
                continue
            if target not in exports[other]:
                if target.endswith("_internal.h"):
                    chk.add(me, "include-private", path, lineno,
                            f"#include {inc!r} names private header {target!r} "
                            f"owned by {other!r}")
                else:
                    chk.add(me, "include-exports", path, lineno,
                            f"#include {inc!r} names non-export header "
                            f"{target!r} of component {other!r}")
            elif other not in allowed[me]:
                key = (me, path, target)
                if key in exceptions:
                    used.add(key)
                else:
                    chk.add(me, "include-direction", path, lineno,
                            f"{me!r} cannot depend directly on {other!r} "
                            f"through {target!r}")
    for key in sorted(exceptions.keys() - used):
        me, path, target = key
        chk.add(me, "include-direction-stale", "mk/architecture-debt.json", 0,
                f"unused include exception {path!r} -> {target!r}",
                debt=exceptions[key])
    return count
