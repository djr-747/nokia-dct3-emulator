// OVLY=0 bus-law model (ROM6 ARTIFACT fix + bench-measured law).
//
// Pins: (1) MVDP/WRITA to [0x80, ovly_end) are DARAM-only when OVLY=1 (no
// prog[] shadow) and dropped-to-off-chip when OVLY=0 (neither store
// touched); (2) a program-space fetch with OVLY=0 returns the measured
// law — 64-word periodic of (a&0x3F) on [0x80, 0x2000), FFFF on
// [0x2000, 0xE000) (PROM0 NOT visible) — never the prog[] shadow/0-fill;
// (3) OVLY=1 DARAM/mask-ROM fetch is intact; (4) the OVLY0BUS counter
// observes the off-chip reads (the ROM4-shadow-independence proof knob).
//
// Method: fresh c54x_init()+c54x_reset() core (PMST=0xFFA8, OVLY=1, no
// api_ram so the OVLY path falls back to data[]) + c542=1 (the folding
// law below is ROM6/MAD2-measured, C542-scoped on fetch); OVLY=0 via
// clearing PMST_OVLY. MVDP/WRITA execute as real 2-word/1-word
// instructions from a prog[]-only site (0x3000, above both bounds);
// fetches are observed via the first program-space edge-hook read like
// test_dsp_ovly_window.c.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define CODE_AT  0x3000u   // insn site: above both bounds, prog[] under either OVLY
#define SRC      0x0400u   // MVDP/WRITA source cell (plain DARAM)
#define TGT      0x0590u   // in-window target (== the old 0x590 shadow site)
#define SRC_VAL  0xA5A5u
#define PSENT    0x1111u   // prog[] sentinel (must survive: no shadow)
#define DSENT    0x2222u   // data[] sentinel (must survive OVLY=0 drop)

static int g_n;
static uint32_t g_addr;
static uint16_t g_val;

static void edge_tap(void *opaque, int space, int access,
                     uint32_t addr, uint16_t value)
{
    (void)opaque; (void)access;
    if (space != C54X_EDGE_SPACE_PROG)
        return;
    if (g_n == 0) { g_addr = addr; g_val = value; }
    g_n++;
}

static C54xState *fresh(int ovly1, uint16_t bound_set, int use_setter)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);   // PMST=0xFFA8 (OVLY=1); poke code/data after
    c54x_set_c542(s, 1);   // OVLY=0 bus law is ROM6/MAD2-measured:
                           // fetch serves it on C542-class cores only
    if (use_setter)
        c54x_set_ovly_end(s, bound_set);
    if (!ovly1)
        s->pmst = (uint16_t)(s->pmst & ~PMST_OVLY);
    return s;
}

// Fetch probe: distinct prog[]/data[] words at pc, one insn, first fetch.
static uint16_t fetch_once(int ovly1, uint16_t bound_set, int use_setter,
                           uint16_t pc, uint16_t pval, uint16_t dval)
{
    C54xState *s = fresh(ovly1, bound_set, use_setter);
    s->prog[pc] = pval;
    s->data[pc] = dval;
    c54x_set_initial_pc(s, pc);
    g_n = 0; g_addr = 0; g_val = 0;
    c54x_set_edge_hook(s, edge_tap, NULL);
    c54x_run(s, 1);
    if (g_n < 1) { printf("  FATAL: no program fetch at 0x%04X\n", pc); exit(2); }
    if (g_addr != pc) {
        printf("  FATAL: first fetch at 0x%04X, want 0x%04X\n",
               (unsigned)g_addr, (unsigned)pc);
        exit(2);
    }
    free(s);
    return g_val;
}

// Execute one MVDP *AR2,pmad (words 0x7D82+pmad) or WRITA *AR2 (0x7F82,
// A=pmad) from CODE_AT and report the target cells afterwards.
static void run_store(int is_mvdp, int ovly1, uint16_t pmad,
                      uint16_t *prog_after, uint16_t *data_after)
{
    C54xState *s = fresh(ovly1, 0x2000u, 1);   // ROM6 geometry (either works)
    s->prog[pmad] = PSENT;
    s->data[pmad] = DSENT;
    s->data[SRC] = SRC_VAL;
    s->ar[2] = SRC;                            // *AR2, no modify
    if (is_mvdp) {
        s->prog[CODE_AT] = 0x7D82u;             // MVDP *AR2,pmad
        s->prog[CODE_AT + 1] = pmad;
    } else {
        s->a = pmad;                           // WRITA *AR2 (PAR := A)
        s->prog[CODE_AT] = 0x7F82u;
    }
    s->prog[CODE_AT + 2] = 0xF495u;             // NOP padding
    c54x_set_initial_pc(s, CODE_AT);
    c54x_run(s, 1);
    *prog_after = s->prog[pmad];
    *data_after = s->data[pmad];
    free(s);
}

int main(void)
{
    uint16_t p, d;

    // 1. OVLY=1 MVDP: DARAM-only, prog[] shadow gone.
    run_store(1, 1, TGT, &p, &d);
    CHECK("OVLY=1 MVDP: data[] gets source", d == SRC_VAL);
    CHECK("OVLY=1 MVDP: prog[] shadow gone", p == PSENT);

    // 2. OVLY=0 MVDP: dropped to off-chip, both stores untouched.
    run_store(1, 0, TGT, &p, &d);
    CHECK("OVLY=0 MVDP: prog[] untouched", p == PSENT);
    CHECK("OVLY=0 MVDP: data[] untouched", d == DSENT);

    // 3. OVLY=1 WRITA: DARAM-only, prog[] shadow gone.
    run_store(0, 1, TGT + 1, &p, &d);
    CHECK("OVLY=1 WRITA: data[] gets source", d == SRC_VAL);
    CHECK("OVLY=1 WRITA: prog[] shadow gone", p == PSENT);

    // 4. OVLY=0 WRITA: dropped to off-chip, both stores untouched.
    run_store(0, 0, TGT + 1, &p, &d);
    CHECK("OVLY=0 WRITA: prog[] untouched", p == PSENT);
    CHECK("OVLY=0 WRITA: data[] untouched", d == DSENT);

    // 5. OVLY=0 fetch: 64-word law of (a&0x3F), not shadow/zeros.
    // Bench law: 00-1B:0001, 1C-2D:0000, 2E-2F:0001, 30-33:00BB, 34-3F:0000.
    CHECK("OVLY=0 fetch 0x0590 (r=0x10) -> 0001",
          fetch_once(0, 0x2000u, 1, TGT, PSENT, DSENT) == 0x0001u);
    CHECK("OVLY=0 fetch 0x1000 (r=0x00, bound 0x2800) -> 0001",
          fetch_once(0, 0x2800u, 1, 0x1000u, 0x0000u, 0x0000u) == 0x0001u);
    CHECK("OVLY=0 fetch 0x10B0 (r=0x30, bound 0x2800) -> 00BB",
          fetch_once(0, 0x2800u, 1, 0x10B0u, PSENT, DSENT) == 0x00BBu);
    // Period boundaries, both sides of each transition.
    CHECK("OVLY=0 fetch 0x009B (r=1B) -> 0001",
          fetch_once(0, 0x2000u, 1, 0x009Bu, PSENT, DSENT) == 0x0001u);
    CHECK("OVLY=0 fetch 0x009C (r=1C) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x009Cu, PSENT, DSENT) == 0x0000u);
    CHECK("OVLY=0 fetch 0x00AD (r=2D) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x00ADu, PSENT, DSENT) == 0x0000u);
    CHECK("OVLY=0 fetch 0x00AE (r=2E) -> 0001",
          fetch_once(0, 0x2000u, 1, 0x00AEu, PSENT, DSENT) == 0x0001u);
    CHECK("OVLY=0 fetch 0x00AF (r=2F) -> 0001",
          fetch_once(0, 0x2000u, 1, 0x00AFu, PSENT, DSENT) == 0x0001u);
    CHECK("OVLY=0 fetch 0x00B0 (r=30) -> 00BB",
          fetch_once(0, 0x2000u, 1, 0x00B0u, PSENT, DSENT) == 0x00BBu);
    CHECK("OVLY=0 fetch 0x00B3 (r=33) -> 00BB",
          fetch_once(0, 0x2000u, 1, 0x00B3u, PSENT, DSENT) == 0x00BBu);
    CHECK("OVLY=0 fetch 0x00B4 (r=34) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x00B4u, PSENT, DSENT) == 0x0000u);
    CHECK("OVLY=0 fetch 0x00FF (r=3F) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x00FFu, PSENT, DSENT) == 0x0000u);
    CHECK("OVLY=0 fetch 0x0100 (r=00) -> 0001",
          fetch_once(0, 0x2000u, 1, 0x0100u, PSENT, DSENT) == 0x0001u);
    // Periodicity across periods + top of the law window.
    CHECK("OVLY=0 fetch 0x059C (r=1C) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x059Cu, PSENT, DSENT) == 0x0000u);
    CHECK("OVLY=0 fetch 0x05B0 (r=30) -> 00BB",
          fetch_once(0, 0x2000u, 1, 0x05B0u, PSENT, DSENT) == 0x00BBu);
    CHECK("OVLY=0 fetch 0x1FFF (r=3F) -> 0000",
          fetch_once(0, 0x2000u, 1, 0x1FFFu, PSENT, DSENT) == 0x0000u);

    // 6. OVLY=1 DARAM/mask-ROM fetch intact (unchanged paths).
    CHECK("OVLY=1 fetch 0x0590 (bound 0x2000) -> data[]",
          fetch_once(1, 0x2000u, 1, TGT, PSENT, DSENT) == DSENT);
    CHECK("OVLY=1 fetch 0x2000 (bound 0x2000) -> prog[] (mask ROM visible)",
          fetch_once(1, 0x2000u, 1, 0x2000u, PSENT, DSENT) == PSENT);
    CHECK("OVLY=1 fetch 0x2000 (bound 0x2800) -> data[] (DARAM window)",
          fetch_once(1, 0x2800u, 1, 0x2000u, PSENT, DSENT) == DSENT);

    // 7. OVLY=0 span break at 0x2000: upper bus FFFF, ROM above 0xE000.
    CHECK("OVLY=0 fetch 0x2000 (bound 0x2000) -> FFFF, not prog[]",
          fetch_once(0, 0x2000u, 1, 0x2000u, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS);
    CHECK("OVLY=0 fetch 0x2000 (bound 0x2800) -> FFFF, not prog[]",
          fetch_once(0, 0x2800u, 1, 0x2000u, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS);
    CHECK("OVLY=0 fetch 0x2800 -> FFFF",
          fetch_once(0, 0x2000u, 1, 0x2800u, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS);
    CHECK("OVLY=0 fetch 0x7FFF -> FFFF",
          fetch_once(0, 0x2000u, 1, 0x7FFFu, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS);
    CHECK("OVLY=0 fetch 0xDFFF -> FFFF",
          fetch_once(0, 0x2000u, 1, 0xDFFFu, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS);
    CHECK("OVLY=0 fetch 0xE000 -> prog[] (PROM1 ROM)",
          fetch_once(0, 0x2000u, 1, 0xE000u, PSENT, DSENT) == PSENT);
    CHECK("OVLY=0 fetch 0x007F -> prog[] (vectors below window)",
          fetch_once(0, 0x2000u, 1, 0x007Fu, PSENT, DSENT) == PSENT);

    // 8. Counter observes the off-chip reads (and only those).
    {
        uint64_t n0 = c54x_ovly0_bus_count();
        // >= 1 (not == 1): the TEST_HOOKS build re-fetches the opcode in
        // its per-instruction diagnostic decoder; lean fetches once.
        CHECK("counter: OVLY=0 law-region fetch counted",
              fetch_once(0, 0x2000u, 1, 0x0591u, PSENT, DSENT) == 0x0001u
              && c54x_ovly0_bus_count() > n0);
        n0 = c54x_ovly0_bus_count();
        CHECK("counter: OVLY=0 FFFF-region fetch counted",
              fetch_once(0, 0x2000u, 1, 0x2000u, PSENT, DSENT) == C54X_OVLY0_UPPER_BUS
              && c54x_ovly0_bus_count() > n0);
        n0 = c54x_ovly0_bus_count();
        fetch_once(1, 0x2000u, 1, TGT, PSENT, DSENT);    // OVLY=1: no count
        fetch_once(0, 0x2000u, 1, 0xE000u, PSENT, DSENT); // ROM: no count
        fetch_once(0, 0x2000u, 1, 0x007Fu, PSENT, DSENT); // vectors: no count
        CHECK("counter: OVLY=1/ROM/vector fetches not counted",
              c54x_ovly0_bus_count() == n0);
    }

    printf("dsp ovly0bus: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
