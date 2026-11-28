"""Architecture rule for sole ownership of the C54x RF block deadline."""

from __future__ import annotations

import re
from pathlib import Path
from typing import Callable

RULE_SPEC = (
    "Production C54x sources may mutate rf_block_next only in the "
    "RF-edge deadline scheduler.",
    "Route the deadline write through "
    "dsp54_bridge_rf_block_deadline_set/advance_due.",
)

FIELD_RE = (
    r"(?:\bg_rf_block_next\b|"
    r"\b(?:[A-Za-z_]\w*\s*(?:->|\.)\s*)*rf_block_next\b)"
)
WRITE_RE = re.compile(
    r"(?:\+\+|--)\s*" + FIELD_RE + r"|"
    + FIELD_RE
    + r"\s*(?:\+\+|--|\+=|-=|\*=|/=|%=|&=|\|=|\^=|<<=|>>=|=(?!=))")
OWNER = "src/dsp/c54x/dsp54_bridge_rf_edge.c"


def check(root: Path, chk, files: list[str], read_source: Callable,
          strip_c_comments_and_strings: Callable) -> None:
    """Reject production C54x deadline mutations outside the RF-edge owner."""
    owner_writes = 0
    for path in sorted(p for p in files
                       if p.startswith("src/dsp/c54x/")
                       and p.endswith((".c", ".h"))):
        text = read_source(root, path)
        if text is None:
            chk.add("dsp-c54x", "inventory-error", path, 0,
                    "tracked file unreadable during RF deadline ownership scan")
            continue
        code = strip_c_comments_and_strings(text)
        for match in WRITE_RE.finditer(code):
            lineno = code.count("\n", 0, match.start()) + 1
            if path == OWNER:
                owner_writes += 1
            else:
                chk.add("dsp-c54x", "rf-block-deadline-owner", path,
                        lineno,
                        "rf_block_next is assigned outside the RF-edge "
                        "deadline scheduler")
    if OWNER in files and owner_writes != 1:
        chk.add("dsp-c54x", "rf-block-deadline-owner", OWNER, 0,
                "the RF-edge scheduler must contain exactly one direct "
                f"rf_block_next assignment; found {owner_writes}")
