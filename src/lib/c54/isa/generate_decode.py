#!/usr/bin/env python3
"""Expand the encoding catalog into direct branches for each first word."""

import argparse
from pathlib import Path

# Optional fourth column selects the extra words, in fetch order.
MEM, IMM = 1, 2
ENCODINGS = (
    ("NOP",  0xFFFF, 0xF495),
    ("LD_K", 0xFE00, 0xE800),
    ("LD_LK", 0xFEF0, 0xF020, IMM),
    ("LD_LK16", 0xFEFF, 0xF062, IMM),
    ("LD_DP_K", 0xFE00, 0xEA00),
    ("LD_ASM_K", 0xFFE0, 0xED00),
    ("LD_ARP_K", 0xFFF8, 0xF4A0),
    ("LD", 0xFE00, 0x1000, MEM),
    ("LDU", 0xFE00, 0x1200, MEM),
    ("LD_TS", 0xFE00, 0x1400, MEM),
    ("LDR", 0xFE00, 0x1600, MEM),
    ("LD_T", 0xFF00, 0x3000, MEM),
    ("LD_ASM", 0xFF00, 0x3200, MEM),
    ("LD_16", 0xFE00, 0x4400, MEM),
    ("LD_DP", 0xFF00, 0x4600, MEM),
    ("DLD", 0xFE00, 0x5600, MEM),
    ("DST", 0xFE00, 0x4E00, MEM),
    ("STL", 0xFE00, 0x8000, MEM),
    ("STH", 0xFE00, 0x8200, MEM),
    ("ST_T", 0xFF00, 0x8C00, MEM),
    ("ST_TRN", 0xFF00, 0x8D00, MEM),
    ("ST_LK", 0xFF00, 0x7600, MEM | IMM),
    ("MPY", 0xFC00, 0x2000, MEM),
    ("MPYU", 0xFE00, 0x2400, MEM),
    ("MAC", 0xFC00, 0x2800, MEM),
    ("MAS", 0xFC00, 0x2C00, MEM),
    ("MPY_XY", 0xFE00, 0xA400),
    ("MACSU", 0xFE00, 0xA600),
    ("MAC_XY", 0xF800, 0xB000),
    ("MAS_XY", 0xF800, 0xB800),
    ("MPY_K", 0xFEFF, 0xF066, IMM),
    ("MAC_K", 0xFCFF, 0xF067, IMM),
    ("MPY_MK", 0xFE00, 0x6200, MEM | IMM),
    ("MAC_MK", 0xFC00, 0x6400, MEM | IMM),
    ("RPT", 0xFF00, 0x4700, MEM),
    ("RPT_K", 0xFF00, 0xEC00),
    ("RPT_LK", 0xFFFF, 0xF070, IMM),
    ("RPTZ", 0xFEFF, 0xF071, IMM),
    ("RPTB", 0xFDFF, 0xF072, IMM),
    ("B", 0xFDFF, 0xF073, IMM),
    ("BC", 0xFD80, 0xF800, IMM),
    ("FB", 0xFD80, 0xF880, IMM),
    ("BACC", 0xFCFF, 0xF4E2),
    ("FBACC", 0xFCFF, 0xF4E6),
    ("BANZ", 0xFD80, 0x6C80, MEM | IMM),
    # XC and RC carry eight condition bits. BC and CC share their
    # bit-7 encodings with FB and FCALL instead (SPRU172C ch. 4).
    ("XC", 0xFD00, 0xFD00),
    ("CMPS", 0xFE00, 0x8E00, MEM),
    ("ADD", 0xFE00, 0x0000, MEM),
    ("ADDS", 0xFE00, 0x0200, MEM),
    ("ADD_TS", 0xFE00, 0x0400, MEM),
    ("ADDC", 0xFE00, 0x0600, MEM),
    ("SUB", 0xFE00, 0x0800, MEM),
    ("SUBS", 0xFE00, 0x0A00, MEM),
    ("SUB_TS", 0xFE00, 0x0C00, MEM),
    ("SUBB", 0xFE00, 0x0E00, MEM),
    ("SUBC", 0xFE00, 0x1E00, MEM),
    ("ADD_16", 0xFC00, 0x3C00, MEM),
    ("SUB_16", 0xFC00, 0x4000, MEM),
    ("ADDM", 0xFF00, 0x6B00, MEM | IMM),
    ("ADD_X", 0xFE00, 0x9000),
    ("SUB_X", 0xFE00, 0x9200),
    ("ADD_XY", 0xFE00, 0xA000),
    ("SUB_XY", 0xFE00, 0xA200),
    ("ADD_K", 0xFCF0, 0xF000, IMM),
    ("SUB_K", 0xFCF0, 0xF010, IMM),
    ("ADD_K16", 0xFCFF, 0xF060, IMM),
    ("SUB_K16", 0xFCFF, 0xF061, IMM),
    ("ADD_A", 0xFCE0, 0xF400),
    ("SUB_A", 0xFCE0, 0xF420),
    ("ADD_ASM", 0xFCFF, 0xF480),
    ("SUB_ASM", 0xFCFF, 0xF481),
    ("RSBX", 0xFDF0, 0xF4B0),
    ("SSBX", 0xFDF0, 0xF5B0),
    ("LDM", 0xFE00, 0x4800),
    ("STLM", 0xFE00, 0x8800),
    ("STM", 0xFF00, 0x7700, IMM),
    ("MAR", 0xFF00, 0x6D00, MEM),
    ("FRAME", 0xFF00, 0xEE00),
    ("PSHD", 0xFF00, 0x4B00, MEM),
    ("PSHM", 0xFF00, 0x4A00),
    ("POPD", 0xFF00, 0x8B00, MEM),
    ("POPM", 0xFF00, 0x8A00),
    ("MVDD", 0xFF00, 0xE500),
    ("MVMM", 0xFF00, 0xE700),
    ("MVKD", 0xFF00, 0x7000, MEM | IMM),
    ("MVDK", 0xFF00, 0x7100, MEM | IMM),
    ("MVDM", 0xFF00, 0x7200, IMM),
    ("MVMD", 0xFF00, 0x7300, IMM),
    ("CALL", 0xFDFF, 0xF074, IMM),
    ("CC", 0xFD80, 0xF900, IMM),
    ("FCALL", 0xFD80, 0xF980, IMM),
    ("CALA", 0xFCFF, 0xF4E3),
    ("FCALA", 0xFCFF, 0xF4E7),
    ("RC", 0xFD00, 0xFC00),
    ("RETE", 0xFDFF, 0xF4EB),
    ("RETF", 0xFDFF, 0xF49B),
    ("FRET", 0xFDFF, 0xF4E4),
    ("FRETE", 0xFDFF, 0xF4E5),
    ("PORTR", 0xFF00, 0x7400, MEM | IMM),
    ("PORTW", 0xFF00, 0x7500, MEM | IMM),
    ("IDLE", 0xFFFF, 0xF4E1),
    ("IDLE", 0xFFFF, 0xF6E1),
    ("IDLE", 0xFFFF, 0xF5E1),
    ("INTR", 0xFFE0, 0xF7C0),
    ("TRAP", 0xFFE0, 0xF4C0),
    ("RESET", 0xFFFF, 0xF7E0),
    ("DELAY", 0xFF00, 0x4D00, MEM),
    ("LTD", 0xFF00, 0x4C00, MEM),
    ("MACD", 0xFE00, 0x7A00, MEM | IMM),
    ("MACP", 0xFE00, 0x7800, MEM | IMM),
    ("MVDP", 0xFF00, 0x7D00, MEM | IMM),
    ("MVPD", 0xFF00, 0x7C00, MEM | IMM),
    ("READA", 0xFF00, 0x7E00, MEM),
    ("WRITA", 0xFF00, 0x7F00, MEM),
    ("AND", 0xFE00, 0x1800, MEM),
    ("OR", 0xFE00, 0x1A00, MEM),
    ("XOR", 0xFE00, 0x1C00, MEM),
    ("AND_K", 0xFCF0, 0xF030, IMM),
    ("OR_K", 0xFCF0, 0xF040, IMM),
    ("XOR_K", 0xFCF0, 0xF050, IMM),
    ("AND_K16", 0xFCFF, 0xF063, IMM),
    ("OR_K16", 0xFCFF, 0xF064, IMM),
    ("XOR_K16", 0xFCFF, 0xF065, IMM),
    ("AND_A", 0xFCE0, 0xF080),
    ("OR_A", 0xFCE0, 0xF0A0),
    ("XOR_A", 0xFCE0, 0xF0C0),
    ("ANDM", 0xFF00, 0x6800, MEM | IMM),
    ("ORM", 0xFF00, 0x6900, MEM | IMM),
    ("XORM", 0xFF00, 0x6A00, MEM | IMM),
    ("CMPL", 0xFCFF, 0xF493),
    ("BIT", 0xFF00, 0x9600),
    ("BITF", 0xFF00, 0x6100, MEM | IMM),
    ("BITT", 0xFF00, 0x3400, MEM),
    ("CMPM", 0xFF00, 0x6000, MEM | IMM),
    ("CMPR", 0xFCF8, 0xF4A8),
    ("LD_X", 0xFE00, 0x9400),
    ("LD_ASM_A", 0xFCFF, 0xF482),
    ("LD_A", 0xFCE0, 0xF440),
    ("STL_ASM", 0xFE00, 0x8400, MEM),
    ("STH_ASM", 0xFE00, 0x8600, MEM),
    ("STL_X", 0xFE00, 0x9800),
    ("STH_X", 0xFE00, 0x9A00),
    ("SHIFT_MEM", 0xFF00, 0x6F00, MEM | IMM),
    ("ABS", 0xFCFF, 0xF485),
    ("NEG", 0xFCFF, 0xF484),
    ("MAX", 0xFEFF, 0xF486),
    ("MIN", 0xFEFF, 0xF487),
    ("EXP", 0xFEFF, 0xF48E),
    ("NORM", 0xFCFF, 0xF48F),
    ("RND", 0xFCFF, 0xF49F),
    ("SAT", 0xFEFF, 0xF483),
    ("ROL", 0xFEFF, 0xF491),
    ("ROLTC", 0xFEFF, 0xF492),
    ("ROR", 0xFEFF, 0xF490),
    ("SFTA", 0xFCE0, 0xF460),
    ("SFTC", 0xFEFF, 0xF494),
    ("SFTL", 0xFCE0, 0xF0E0),
    ("MPYA", 0xFF00, 0x3100, MEM),
    ("MPYA_T", 0xFEFF, 0xF48C),
    ("MACA", 0xFD00, 0x3500, MEM),
    ("MASA", 0xFF00, 0x3300, MEM),
    ("MACA_T", 0xFCFE, 0xF488),
    ("MASA_T", 0xFCFE, 0xF48A),
    ("SQUR", 0xFE00, 0x2600, MEM),
    ("SQUR_A", 0xFEFF, 0xF48D),
    ("SQURA", 0xFE00, 0x3800, MEM),
    ("SQURS", 0xFE00, 0x3A00, MEM),
    ("DADD", 0xFC00, 0x5000, MEM),
    ("DSUB", 0xFE00, 0x5400, MEM),
    ("DRSUB", 0xFE00, 0x5800, MEM),
    ("DADST", 0xFE00, 0x5A00, MEM),
    ("DSUBT", 0xFE00, 0x5C00, MEM),
    ("DSADT", 0xFE00, 0x5E00, MEM),
    ("ABDST", 0xFF00, 0xE300),
    ("FIRS", 0xFF00, 0xE000, IMM),
    ("LMS", 0xFF00, 0xE100),
    ("SQDST", 0xFF00, 0xE200),
    ("POLY", 0xFF00, 0x3600, MEM),
    ("LD_MAC", 0xFC00, 0xA800),
    ("LD_MAS", 0xFC00, 0xAC00),
    ("ST_ADD", 0xFC00, 0xC000),
    ("ST_SUB", 0xFC00, 0xC400),
    ("ST_LD", 0xFC00, 0xC800),
    ("ST_MPY", 0xFC00, 0xCC00),
    ("ST_MAC", 0xF800, 0xD000),
    ("ST_MAS", 0xF800, 0xD800),
    ("ST_LD_T", 0xFD00, 0xE400),
    ("STRCD", 0xFF06, 0x9C02),
    ("STRCD", 0xFF04, 0x9C04),
    ("SRCCD", 0xFF06, 0x9D02),
    ("SRCCD", 0xFF04, 0x9D04),
    ("SACCD", 0xFE06, 0x9E02),
    ("SACCD", 0xFE04, 0x9E04),
)

# SPRU131G table 6-18. RPT/RPTZ replace the current repeat in their handlers.
# A long addressing extension also ends a repeat (section 6.7).
ONCE = frozenset("""
    ADDM ANDM B BACC BANZ BC CALA CALL CC CMPR DST FB FBACC FCALA FCALL
    FRET FRETE IDLE INTR LD_ARP_K LD_DP LD_DP_K MVMM ORM RC RESET RETE RETF
    RND RPTB RSBX SSBX TRAP XC XORM
""".split())

OUTPUT = Path(__file__).resolve().parents[1] / "generated" / "decode.inc"


def expand(rows):
    slots = [None] * 65536
    for name, mask, value, *tail in rows:
        extras = tail[0] if tail else 0
        if len(tail) > 1 or extras & ~(MEM | IMM):
            raise ValueError(f"invalid extension rule for {name}")
        if not 0 <= mask <= 0xffff or value & ~mask:
            raise ValueError(f"invalid mask/value for {name}")
        # Visit each combination of the unconstrained bits exactly once.
        free = 0xffff ^ mask
        bits = free
        while True:
            word = value | bits
            if slots[word] is not None:
                raise ValueError(f"collision at {word:04x}: {slots[word]} and {name}")
            entry = name
            if extras & MEM and word & 0xe0 == 0xe0:
                entry += " | D_ADDRESS"
            if extras & IMM:
                entry += " | D_LITERAL"
            if name in ONCE:
                entry += " | D_ONCE"
            slots[word] = entry
            if not bits:
                break
            bits = (bits - 1) & free
    return slots


DISPATCH = OUTPUT.with_name("dispatch.inc")
BANNER = "/* Generated by isa/generate_decode.py. */"


def render():
    ids = list(dict.fromkeys(row[0] for row in ENCODINGS))
    lines = [BANNER, "enum {", "    D_UNSUPPORTED,"]
    lines.extend(f"    D_{name}," for name in ids)
    lines.extend(["};", "enum { D_ADDRESS = 1, D_LITERAL = 2, D_ONCE = 4 };"])
    return "\n".join(lines) + "\n"


def issue(entry):
    op, _, flags = entry.partition(" | ")
    return f"ISSUE({op}, {flags or '0'});"


def low_byte(row):
    # Most high bytes select one operation. A long address adds one word.
    if row.count(row[0]) == 256:
        return [issue(row[0])]
    if (row[0] and row[224] and row[:224].count(row[0]) == 224
            and row[224:].count(row[224]) == 32):
        return ["if ((word & 0xe0u) == 0xe0u)", "    " + issue(row[224]), issue(row[0])]

    # Ignore low bits that never change either the operation or its fetch.
    mask = 0
    for bit in range(8):
        if any(value != row[i ^ (1 << bit)] for i, value in enumerate(row)):
            mask |= 1 << bit
    cases = {}
    for i, entry in enumerate(row):
        if entry and (i & mask) == i:
            cases.setdefault(entry, []).append(f"case 0x{i:02x}:")
    lines = [f"switch (word & 0x{mask:02x}u) {{"]
    for entry, labels in cases.items():
        for i in range(0, len(labels), 6):
            lines.append(" ".join(labels[i:i + 6]))
        lines.append("    " + issue(entry))
    return lines + ["default: goto unsupported;", "}"]


def dispatch():
    slots = expand(ENCODINGS)
    groups = {}
    for high in range(256):
        row = tuple(slots[high * 256:(high + 1) * 256])
        if any(row):
            groups.setdefault(row, []).append(high)
    lines = [BANNER]
    for row, highs in groups.items():
        lines.extend(f"case 0x{high:02x}:" for high in highs)
        lines.extend("    " + line for line in low_byte(row))
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    check = parser.parse_args().check
    for output, text in ((OUTPUT, render()), (DISPATCH, dispatch())):
        if check:
            if not output.is_file() or output.read_text(encoding="ascii") != text:
                parser.error(f"regenerate {output}")
        else:
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(text, encoding="ascii")
