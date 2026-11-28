// L3 plant removal pins (ROM6 parity-L5 / repop-L4-second-victim).
//
// WHY: c54x_reset unconditionally planted RET@prog[0..1] + FRET@prog[2..0x7F]
// over the image's TRUE mask-ROM bytes (silicon 7C2A MVPD @0, 826E STH @0x60).
// Under ROM6/c542 both plants are POP-ARTIFACTS: the fetch@0 RET pops FB63
// (vs silicon MVPD fallthrough) and the 0x60 FRET pops stale 0x0872 (the
// phantom 0x0060->0x0872 dispatch @insn452552). ROM4 keeps the stub
// bit-identically (near-CALA->0 stack-balance rationale in c54x_reset).
//
// Sections: (A) c542 reset leaves prog[0..0x80] intact (production combo +
// c542-alone); (B) gate-off reset still plants exactly (ROM4 + legacy);
// (C) lifecycle restore (reset-then-set_c542(1) recovers the TRUE bytes;
// repeat set never clobbers).

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

// Distinct-nonzero marker per low word (never RET/FRET-shaped).
static uint16_t mark(unsigned i) { return (uint16_t)(0x4000u + i); }

static C54xState *marked_core(int no_xpc, int c542)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, no_xpc);
    c54x_set_c542(s, c542);
    for (unsigned i = 0; i < 0x80; i++)
        s->prog[i] = mark(i);
    c54x_reset(s);
    return s;
}

static unsigned sweep_markers(C54xState *s)
{
    unsigned bad = 0;
    for (unsigned i = 0; i < 0x80; i++)
        if (s->prog[i] != mark(i))
            bad++;
    return bad;
}

static unsigned sweep_plant(C54xState *s)
{
    // Exact legacy stub: RET@0..1, FRET@2..0x7F.
    unsigned bad = 0;
    if (s->prog[0] != 0xFC00u) bad++;
    if (s->prog[1] != 0xFC00u) bad++;
    for (unsigned i = 2; i < 0x80; i++)
        if (s->prog[i] != 0xF4E4u)
            bad++;
    return bad;
}

static void test_reset_gate(void)
{
    // A1: ROM6 production combo (no_xpc + c542): TRUE bytes survive reset.
    {
        C54xState *s = marked_core(1, 1);
        CHECK("A1 c542 reset keeps prog[0..0x80] (full sweep)",
              sweep_markers(s) == 0);
        CHECK("A1 victim#1 site prog[0] is TRUE byte, not RET",
              s->prog[0] == mark(0));
        CHECK("A1 victim#2 site prog[0x60] is TRUE byte, not FRET",
              s->prog[0x60] == mark(0x60));
        free(s);
    }
    // A2: c542 alone (no_xpc off): same — pins the gate is c542-only.
    {
        C54xState *s = marked_core(0, 1);
        CHECK("A2 c542-alone reset keeps prog[0..0x80]",
              sweep_markers(s) == 0);
        free(s);
    }
    // B1: ROM4 (no_xpc-only) still plants exactly — bit-identical stub.
    {
        C54xState *s = marked_core(1, 0);
        CHECK("B1 ROM4 reset plants RET/FRET stub exactly",
              sweep_plant(s) == 0);
        free(s);
    }
    // B2: legacy gate-off (neither flag) still plants.
    {
        C54xState *s = marked_core(0, 0);
        CHECK("B2 legacy reset plants RET/FRET stub exactly",
              sweep_plant(s) == 0);
        free(s);
    }
}

static void test_lifecycle(void)
{
    // C1: production lifecycle order — reset runs pre-c542 (plants), the
    // 0->1 transition restores the TRUE bytes stashed at reset.
    {
        C54xState *s = c54x_init();
        if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
        c54x_set_no_xpc(s, 1);
        for (unsigned i = 0; i < 0x80; i++)
            s->prog[i] = mark(i);
        c54x_reset(s);
        CHECK("C1 pre-set prog[] holds the plant (create-time reset)",
              sweep_plant(s) == 0);
        c54x_set_c542(s, 1);
        CHECK("C1 post-set TRUE bytes restored (full sweep)",
              sweep_markers(s) == 0);
        // Transition guard: a repeat set must not clobber live prog[].
        s->prog[0x10] = 0xBEEFu;
        c54x_set_c542(s, 1);
        CHECK("C1 repeat set_c542 never re-restores (sentinel survives)",
              s->prog[0x10] == 0xBEEFu);
        // Gate-on reset preserves (warm_reset path under c542).
        s->prog[0x10] = mark(0x10);
        c54x_reset(s);
        CHECK("C1 gate-on reset preserves prog[0..0x80]",
              sweep_markers(s) == 0);
        free(s);
    }
    // C2: negative control — gate-off lifecycle plants end-to-end.
    {
        C54xState *s = marked_core(1, 0);
        CHECK("C2 gate-off prog[0..0x80] is the stub, not markers",
              sweep_plant(s) == 0 && sweep_markers(s) == 0x80);
        free(s);
    }
}

int main(void)
{
    test_reset_gate();
    test_lifecycle();
    printf("l3plant: %d pass %d fail\n", g_pass, g_fail);
    return g_fail != 0;
}
