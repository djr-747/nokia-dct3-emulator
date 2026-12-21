#!/usr/bin/env python3
"""Bridge header hygiene (dsp54 refactor): project headers under src/dsp/c54x
must not define functions -- types, externs and declarations only.
Catches the greedy-capture incident class where scripted moves silently
embed monolith function bodies into a header."""
import sys, pathlib

FAIL = 0
for p in sorted(pathlib.Path('src/dsp/c54x').glob('*.h')):
    lines = p.read_text(errors='replace').split('\n')
    i = 0
    while i < len(lines):
        line = lines[i]
        m = __import__('re').match(
            r'^(static\s+)?(void|int|long|unsigned|char|double|'
            r'uint8_t|uint16_t|uint32_t|uint64_t|int64_t|size_t)\s+'
            r'[A-Za-z_]\w*\s*\(', line)
        if m:
            # scan to terminator: ';' = declaration, '{' = definition
            j = i
            verdict = None
            while j < min(i + 12, len(lines)):
                seg = lines[j]
                if '{' in seg: verdict = 'definition'; break
                if seg.rstrip().endswith(';'): verdict = 'declaration'; break
                j += 1
            if verdict == 'definition':
                print(f"BRIDGE-HYGIENE FAIL: {p}:{i+1}: "
                      f"function defined in header: {line[:70]}")
                FAIL = 1
            i = max(j, i + 1)
        else:
            i += 1

sys.exit(1 if FAIL else 0)
