// prog_write() drop fix (ROM6 corrwin ARTIFACT fix + postwin PROM0 drop).
//
// Pins: (1) vector-bank [0,0x80) stores dropped in BOTH OVLY states
// (mask-ROM vector bank — the 5x feral WRITA that zeroed prog[0]);
// (2) OVLY=0 stores to [0x80,0xE000) dropped (off-chip no-RAM — the 10x
// feral MVDP/WRITA into PROM0-window/desert, incl. all 11 corrwin addrs);
// (3) OVLY=1 DARAM routing intact (loader-stub pattern, both bounds);
// (4) PROM1-ROM drop intact (5110-version path);
// (5) ROM6/C542 OVLY=1 stores to [0x2000,0xE000) dropped (PROM0 mask ROM —
// the 63 post-window feral stores were model-only scratch of bench-true
// words; loader/demand-paging/version/GO paths need no such store);
// (6) ROM4 (c542=0) OVLY=1 above-window stores INTACT (zero behavior
// change — the drop is c542-gated, and ROM4's [0x2000,0x2800) is DARAM
// under its own bound);
// (7) production-combo (c542=1, bound 0x2000) DARAM routing intact.
//
// Method: real MVDP/WRITA insns executed from a PROM1 site (0xE100 —
// fetchable under BOTH OVLY states, unlike the 0x3000 site which serves
// the FFFF law under OVLY=0 and would make drop cases vacuous). Every
// drop case also asserts PC advanced past the insn, proving the store
// opcode really executed (a drop asserted on a skipped insn is fiction).

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define CODE_AT  0xE100u   // insn site: PROM1 ROM, prog[] under either OVLY
#define SRC      0x0400u   // MVDP/WRITA source cell (plain DARAM)
#define SRC_VAL  0xA5A5u
#define PSENT    0x7C2Au   // prog[] sentinel (== TRUE prog[0] vector word)
#define DSENT    0x2222u   // data[] sentinel (must survive drops)

static C54xState *fresh(int c542, int ovly1, uint16_t bound_set)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_c542(s, c542);
    c54x_reset(s);   // PMST=0xFFA8 (OVLY=1); poke code/data after
    c54x_set_ovly_end(s, bound_set);
    if (!ovly1)
        s->pmst = (uint16_t)(s->pmst & ~PMST_OVLY);
    return s;
}

// Execute one MVDP *AR2,pmad (words 0x7D82+pmad) or WRITA *AR2 (0x7F82,
// A=pmad) from CODE_AT; report target cells + PC afterwards.
static void run_store(int is_mvdp, int c542, int ovly1, uint16_t bound_set,
                      uint16_t pmad, uint16_t *prog_after,
                      uint16_t *data_after, uint16_t *pc_after)
{
    C54xState *s = fresh(c542, ovly1, bound_set);
    s->prog[pmad] = PSENT;
    s->data[pmad] = DSENT;
    s->data[SRC] = SRC_VAL;
    s->ar[2] = SRC;                              // *AR2, no modify
    if (is_mvdp) {
        s->prog[CODE_AT] = 0x7D82u;               // MVDP *AR2,pmad
        s->prog[CODE_AT + 1] = pmad;
    } else {
        s->a = pmad;                             // WRITA *AR2 (PAR := A)
        s->prog[CODE_AT] = 0x7F82u;
    }
    s->prog[CODE_AT + 2] = 0xF495u;               // NOP padding
    c54x_set_initial_pc(s, CODE_AT);
    c54x_run(s, 1);
    *prog_after = s->prog[pmad];
    *data_after = s->data[pmad];
    *pc_after = s->pc;
    free(s);
}

static void check_drop(const char *tag, int is_mvdp, int c542, int ovly1,
                       uint16_t bound, uint16_t pmad)
{
    uint16_t p, d, pc;
    char buf[128];
    run_store(is_mvdp, c542, ovly1, bound, pmad, &p, &d, &pc);
    snprintf(buf, sizeof buf, "%s: prog[] survives", tag);
    CHECK(buf, p == PSENT);
    snprintf(buf, sizeof buf, "%s: data[] survives", tag);
    CHECK(buf, d == DSENT);
    snprintf(buf, sizeof buf, "%s: insn executed (pc=%04X)", tag, pc);
    CHECK(buf, pc == (uint16_t)(CODE_AT + (is_mvdp ? 2 : 1)));
}

typedef struct ApiCapture {
    C54xState *core;
    uint16_t expected_offset;
    unsigned count, bad_visibility;
} ApiCapture;

static void capture_api_store(void *opaque, uint16_t offset, uint16_t value)
{
    ApiCapture *capture = opaque;
    C54xState *s = capture->core;
    ++capture->count;
    if (offset >= C54X_API_SIZE || offset != capture->expected_offset ||
        !s->api_ram || s->api_ram[offset] != value ||
        c54x_data_peek(s, (uint16_t)(C54X_API_BASE + offset)) != value)
        capture->bad_visibility = 1u;
}

static void test_api_alias_notification(void)
{
    static const struct {
        uint16_t addr, bound;
        int c542, ovly, backing, listener, writes_api;
    } cases[] = {
        {0x0800u, 0x2000u, 1, 1, 1, 1, 1}, /* ROM6 lower API edge. */
        {0x0801u, 0x2000u, 1, 1, 1, 1, 1},
        {0x1FFFu, 0x2000u, 1, 1, 1, 1, 1}, /* Last ROM6 overlay cell. */
        {0x2000u, 0x2000u, 1, 1, 1, 1, 0}, /* ROM6 mask ROM. */
        {0x2000u, 0x2800u, 0, 1, 1, 1, 1}, /* ROM4 overlay continues. */
        {0x27FFu, 0x2800u, 0, 1, 1, 1, 1},
        {0x2800u, 0x2800u, 0, 1, 1, 1, 0}, /* Program RAM, not API. */
        {0x07FFu, 0x2000u, 1, 1, 1, 1, 0}, /* Ordinary DARAM. */
        {0x0801u, 0x2000u, 1, 0, 1, 1, 0}, /* Off-chip write drops. */
        {0xE000u, 0x2000u, 1, 1, 1, 1, 0}, /* PROM1 write drops. */
        {0x0801u, 0x2000u, 1, 1, 0, 1, 0}, /* Decode-only backing. */
        {0x0801u, 0x2000u, 1, 1, 1, 0, 1}, /* Native null listener. */
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        for (int mvdp = 0; mvdp <= 1; ++mvdp) {
            C54xState *s = fresh(cases[i].c542, cases[i].ovly, cases[i].bound);
            uint16_t *api = calloc(C54X_API_SIZE, sizeof *api);
            if (!api) exit(2);
            unsigned offset = (uint16_t)(cases[i].addr - C54X_API_BASE);
            ApiCapture capture = {s, (uint16_t)offset, 0u, 0u};
            if (offset < C54X_API_SIZE) api[offset] = DSENT;
            if (cases[i].backing) c54x_set_api_ram(s, api);
            if (cases[i].listener) {
                s->api_write_cb = capture_api_store;
                s->api_write_cb_opaque = &capture;
            }
            s->data[cases[i].addr] = DSENT;
            s->data[SRC] = SRC_VAL;
            s->ar[2] = SRC;
            s->a = cases[i].addr;
            s->prog[CODE_AT] = mvdp ? 0x7D82u : 0x7F82u;
            s->prog[CODE_AT + 1] = cases[i].addr;
            /* The second instruction store writes the same value again:
             * notification reports writes, not just value changes. */
            for (unsigned repeat = 1; repeat <= 2; ++repeat) {
                c54x_set_initial_pc(s, CODE_AT);
                CHECK("API alias instruction retires", c54x_run(s, 1) == 1);
                CHECK("API alias PC advances", s->pc == CODE_AT + (mvdp ? 2 : 1));
                CHECK("API alias notification count",
                      capture.count == (cases[i].writes_api && cases[i].listener
                                        ? repeat : 0u));
                CHECK("API alias callback sees committed cell", !capture.bad_visibility);
                if (offset < C54X_API_SIZE)
                    CHECK("API alias routing", api[offset] ==
                          (cases[i].writes_api ? SRC_VAL : DSENT));
                if (cases[i].writes_api)
                    CHECK("API alias preserves data mirror", s->data[cases[i].addr] == DSENT);
            }
            free(api);
            free(s);
        }
    }
}

int main(void)
{
    uint16_t p, d, pc;

    test_api_alias_notification();

    // 1. Vector-bank drop, BOTH OVLY states (mask-ROM vectors).
    check_drop("VEC MVDP OVLY=1 pmad=0000", 1, 0, 1, 0x2000u, 0x0000u);
    check_drop("VEC WRITA OVLY=1 pmad=0000", 0, 0, 1, 0x2000u, 0x0000u);
    check_drop("VEC MVDP OVLY=0 pmad=0000", 1, 0, 0, 0x2000u, 0x0000u);
    check_drop("VEC WRITA OVLY=0 pmad=0000", 0, 0, 0, 0x2000u, 0x0000u);
    check_drop("VEC MVDP OVLY=1 pmad=007F", 1, 0, 1, 0x2800u, 0x007Fu);
    check_drop("VEC WRITA OVLY=0 pmad=007F", 0, 0, 0, 0x2800u, 0x007Fu);

    // 2. OVLY=0 off-chip drop across [0x80,0xE000) (bound-independent).
    check_drop("O0 MVDP pmad=0080 b2000", 1, 0, 0, 0x2000u, 0x0080u);
    check_drop("O0 WRITA pmad=0590 b2000", 0, 0, 0, 0x2000u, 0x0590u);
    check_drop("O0 MVDP pmad=0590 b2800", 1, 0, 0, 0x2800u, 0x0590u);
    check_drop("O0 WRITA pmad=1FFF b2000", 0, 0, 0, 0x2000u, 0x1FFFu);
    check_drop("O0 MVDP pmad=2000 b2000", 1, 0, 0, 0x2000u, 0x2000u);
    check_drop("O0 WRITA pmad=2000 b2800", 0, 0, 0, 0x2800u, 0x2000u);
    check_drop("O0 MVDP pmad=2800 b2800", 1, 0, 0, 0x2800u, 0x2800u);
    check_drop("O0 WRITA pmad=7080 b2000", 0, 0, 0, 0x2000u, 0x7080u);
    check_drop("O0 MVDP pmad=7FFF b2000", 1, 0, 0, 0x2000u, 0x7FFFu);
    check_drop("O0 WRITA pmad=DFFF b2000", 0, 0, 0, 0x2000u, 0xDFFFu);

    // 3. All 11 corrwin addrs (0000 covered in §1; alternating op/bound).
    check_drop("CORR MVDP 7D47", 1, 0, 0, 0x2000u, 0x7D47u);
    check_drop("CORR WRITA 7DBC", 0, 0, 0, 0x2000u, 0x7DBCu);
    check_drop("CORR MVDP 7E59", 1, 0, 0, 0x2800u, 0x7E59u);
    check_drop("CORR WRITA 75A0", 0, 0, 0, 0x2000u, 0x75A0u);
    check_drop("CORR MVDP D748", 1, 0, 0, 0x2000u, 0xD748u);
    check_drop("CORR WRITA 6500", 0, 0, 0, 0x2800u, 0x6500u);
    check_drop("CORR MVDP 7BA3", 1, 0, 0, 0x2000u, 0x7BA3u);
    check_drop("CORR WRITA 7D70", 0, 0, 0, 0x2000u, 0x7D70u);
    check_drop("CORR MVDP 531A", 1, 0, 0, 0x2800u, 0x531Au);
    check_drop("CORR WRITA 9F71", 0, 0, 0, 0x2000u, 0x9F71u);

    // 4. OVLY=1 DARAM routing INTACT (loader-stub pattern, both bounds).
    run_store(1, 0, 1, 0x2000u, 0x0590u, &p, &d, &pc);
    CHECK("OVLY=1 MVDP 0590 b2000: data[] lands", d == SRC_VAL);
    CHECK("OVLY=1 MVDP 0590 b2000: prog[] clean", p == PSENT);
    CHECK("OVLY=1 MVDP 0590 b2000: pc advanced", pc == CODE_AT + 2);
    run_store(0, 0, 1, 0x2800u, 0x0590u, &p, &d, &pc);
    CHECK("OVLY=1 WRITA 0590 b2800: data[] lands", d == SRC_VAL);
    CHECK("OVLY=1 WRITA 0590 b2800: prog[] clean", p == PSENT);
    CHECK("OVLY=1 WRITA 0590 b2800: pc advanced", pc == CODE_AT + 1);
    // ROM4 window cell: DARAM under its own bound, prog[]-area under ROM6.
    run_store(1, 0, 1, 0x2800u, 0x2000u, &p, &d, &pc);
    CHECK("OVLY=1 MVDP 2000 b2800: data[] lands (ROM4 window)", d == SRC_VAL);
    CHECK("OVLY=1 MVDP 2000 b2800: prog[] clean", p == PSENT);
    // Gate-off control: the SAME addr §6 drops under c542=1 lands here.
    run_store(1, 0, 1, 0x2000u, 0x2000u, &p, &d, &pc);
    CHECK("OVLY=1 MVDP 2000 b2000 gateoff: prog[] lands (kept store)",
          p == SRC_VAL);
    CHECK("OVLY=1 MVDP 2000 b2000 gateoff: data[] clean", d == DSENT);

    // 5. PROM1-ROM drop INTACT (5110-version path), both OVLY states.
    check_drop("ROM MVDP FF87 OVLY=1", 1, 0, 1, 0x2000u, 0xFF87u);
    check_drop("ROM WRITA FF87 OVLY=1", 0, 0, 1, 0x2800u, 0xFF87u);
    check_drop("ROM MVDP E000 OVLY=0", 1, 0, 0, 0x2000u, 0xE000u);
    check_drop("ROM WRITA FFFF OVLY=0", 0, 0, 0, 0x2000u, 0xFFFFu);

    // 6. ROM6/C542 PROM0 drop: OVLY=1 [0x2000,0xE000) evaporates (mask ROM).
    check_drop("C542 MVDP OVLY=1 pmad=2000 (edge)", 1, 1, 1, 0x2000u, 0x2000u);
    check_drop("C542 WRITA OVLY=1 pmad=2206 (TARG space)", 0, 1, 1, 0x2000u, 0x2206u);
    check_drop("C542 MVDP OVLY=1 pmad=531A (postwin)", 1, 1, 1, 0x2000u, 0x531Au);
    check_drop("C542 WRITA OVLY=1 pmad=7FFF", 0, 1, 1, 0x2000u, 0x7FFFu);
    check_drop("C542 MVDP OVLY=1 pmad=DFFF (edge)", 1, 1, 1, 0x2000u, 0xDFFFu);

    // 7. ROM4 (c542=0) OVLY=1 above-window stores INTACT (zero change).
    run_store(1, 0, 1, 0x2800u, 0x2800u, &p, &d, &pc);
    CHECK("ROM4 OVLY=1 MVDP 2800 b2800: prog[] lands", p == SRC_VAL);
    CHECK("ROM4 OVLY=1 MVDP 2800 b2800: data[] clean", d == DSENT);
    run_store(0, 0, 1, 0x2800u, 0x531Au, &p, &d, &pc);
    CHECK("ROM4 OVLY=1 WRITA 531A b2800: prog[] lands", p == SRC_VAL);
    CHECK("ROM4 OVLY=1 WRITA 531A b2800: data[] clean", d == DSENT);

    // 8. Production combo (c542=1, bound 0x2000): DARAM routing intact.
    run_store(1, 1, 1, 0x2000u, 0x0590u, &p, &d, &pc);
    CHECK("C542 OVLY=1 MVDP 0590: data[] lands", d == SRC_VAL);
    CHECK("C542 OVLY=1 MVDP 0590: prog[] clean", p == PSENT);
    CHECK("C542 OVLY=1 MVDP 0590: pc advanced", pc == CODE_AT + 2);

    printf("dsp progwrite: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
