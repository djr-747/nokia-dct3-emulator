// ROM6 smear-value pins: CMPS guard-sign (i, REFUTED — behavior correct,
// pinned against the oracle) + 0x97xx reserved (ii, fixed to 1-word NOP).
//
// (i) CMPS src,Smem (0x8E/0x8F): TI SPRU172C p.4-35 + oracle ti-c54x
// src/isa/ops/store/op_cmps_smem_direct.c cmps_high_wins (L38-44) agree:
// signed-16 max of src(31:16) vs src(15:0), guard bits EXCLUDED; strictly
// hi>lo stores hi (TRN<<1|0, TC=0) else stores lo (TRN<<1|1, TC=1).
// Our extraction (calypso_c54x.c CMPS handler) is bit-identical to the
// oracle for every 40-bit A, so an FFFF-vs-FF8A divergence is
// irreproducible from CMPS semantics: FFFF out means bits 31:16 (or 15:0)
// of the HELD A were FFFF, and the oracle stores FFFF for that A too.
// Vectors below pin negative-A + zero + positive-A incl. the TI-manual
// worked example (A=00 2345 7899 -> 0x7899/TC=1/TRN 4444->8889).
// (ii) 0x97xx: reserved (oracle UNKNOWN, binutils ???, real ST #lk = 0x76)
// -> 1-word NOP via unimpl; legacy 2-word ST-#lk invented stores (ROM6
// PROM CF00 BF95-stores were model-only). Control: real ST #lk direct
// (0x7600, 2-word) + absolute (0x76F8, 3-word) still correct.
//
// New file (one-line justification): no existing DSP test covers CMPS or
// the 0x97 page, and the (i)/(ii) pins share one Smear/DP fixture —
// extending test_dsp_edxx_reserved.c would mix two reserved pages' stories.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define TPC     0xE700u   // PROM1 probe PC (XPC-independent fetch, no OVLY)
#define NOP     0xF495u
#define SMEM    0x009Fu   // CMPS direct target: DP=1, dma=0x1F (DARAM scratch)
#define TRN0    0x4444u   // TI-manual example TRN preset

static C54xState *fresh2(uint16_t op, uint16_t next)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);   // ST1=INTM|SXM|XF, SP=0x1100, A=B=0; poke code after
    s->prog[TPC] = op;
    s->prog[TPC + 1] = next;
    s->prog[TPC + 2] = NOP;
    s->prog[TPC + 3] = NOP;
    s->st0 = (uint16_t)((s->st0 & ~ST0_DP_MASK) | 1u);  // DP=1 direct page
    s->st0 = (uint16_t)(s->st0 & ~ST0_TC);              // deterministic TC baseline
    s->st1 = (uint16_t)(s->st1 & ~ST1_CPL);             // DP-concat, not SP-rel
    c54x_set_initial_pc(s, TPC);
    return s;
}

// Run one CMPS (src A: 0x8E1F, src B: 0x8F1F) with acc=av; check the
// oracle-pinned (stored, TRN, TC) triple. Returns data[SMEM] for chaining.
static void cmps_case(const char *tag, uint16_t op, int64_t av, int use_b,
                      uint16_t want_mem, uint16_t want_trn, int want_tc)
{
    C54xState *s = fresh2(op, NOP);
    char d[128];
    if (use_b) s->b = av; else s->a = av;
    s->trn = TRN0;
    s->st0 = (uint16_t)(s->st0 & ~ST0_TC);
    s->data[SMEM] = 0xA5A5u;   // poison: CMPS must overwrite
    c54x_run(s, 1);
    snprintf(d, sizeof d, "%s: pc+1 (1-word)", tag);
    CHECK(d, s->pc == TPC + 1);
    snprintf(d, sizeof d, "%s: Smem==0x%04x (got 0x%04x)",
             tag, want_mem, s->data[SMEM]);
    CHECK(d, s->data[SMEM] == want_mem);
    snprintf(d, sizeof d, "%s: TRN==0x%04x (got 0x%04x)",
             tag, want_trn, s->trn);
    CHECK(d, s->trn == want_trn);
    snprintf(d, sizeof d, "%s: TC==%d", tag, want_tc);
    CHECK(d, ((s->st0 & ST0_TC) != 0) == (want_tc != 0));
    free(s);
}

int main(void)
{
    // ---- (i) CMPS oracle-pinned triples (TRN0=0x4444 -> 0x8888|taken) ----
    // TI-manual worked example (SPRU172C p.4-35): lo wins.
    cmps_case("cmps-ti-ex", 0x8E1Fu, 0x0023457899LL, 0, 0x7899u, 0x8889u, 1);
    // Zero: tie -> lo path.
    cmps_case("cmps-zero", 0x8E1Fu, 0x0LL, 0, 0x0000u, 0x8889u, 1);
    // Positive, hi wins.
    cmps_case("cmps-pos-hi", 0x8E1Fu, 0x0000020001LL, 0, 0x0002u, 0x8888u, 0);
    // Negative A, FF8A-half vs positive lo: lo wins, guards excluded.
    cmps_case("cmps-neg-lo", 0x8E1Fu, 0xFFFF8A1234LL, 0, 0x1234u, 0x8889u, 1);
    // Negative A, FFFF-half wins: FFFF out is ORACLE-CORRECT here.
    cmps_case("cmps-neg-hi", 0x8E1Fu, 0xFFFFFF8A00LL, 0, 0xFFFFu, 0x8888u, 0);
    // Negative tie (-1): lo path, stores FFFF.
    cmps_case("cmps-neg-tie", 0x8E1Fu, 0xFFFFFFFFFFLL, 0, 0xFFFFu, 0x8889u, 1);
    // 40-bit negative but bit31 clear: guard-sign must NOT participate.
    cmps_case("cmps-guardneg", 0x8E1Fu, 0xFF00010002LL, 0, 0x0002u, 0x8889u, 1);
    // Guard-overflow positive: guards excluded.
    cmps_case("cmps-guardpos", 0x8E1Fu, 0x0100030004LL, 0, 0x0004u, 0x8889u, 1);
    // B source.
    cmps_case("cmps-b", 0x8F1Fu, 0x00AAAA5555LL, 1, 0x5555u, 0x8889u, 1);
    // Dirty upper int64 bits must not leak into halves (raw-40 + sext).
    cmps_case("cmps-dirtyhi", 0x8E1Fu, (int64_t)0xDEAD00020001LL, 0,
              0x0002u, 0x8888u, 0);
    cmps_case("cmps-sextneg", 0x8E1Fu, (int64_t)-1LL, 0, 0xFFFFu, 0x8889u, 1);

    // ---- (ii) 0x97xx reserved = 1-word NOP (no store, no consume) ----
    {   // Incident shape: 0x97xx followed by lk-like word (CF00/BF95).
        C54xState *s = fresh2(0x9734u, 0xBF95u);
        s->a = 0x1234; s->b = 0x5678;
        s->trn = TRN0;
        s->data[0xB4] = 0xA5A5u;   // old ST-target (DP=1,dma=0x34): poison
        c54x_run(s, 1);
        CHECK("97: pc+1 (1-word, next NOT consumed)", s->pc == TPC + 1);
        CHECK("97: Smem untouched (no store)", s->data[0xB4] == 0xA5A5u);
        CHECK("97: A/B untouched", s->a == 0x1234 && s->b == 0x5678);
        CHECK("97: sp untouched", s->sp == 0x1100u);
        CHECK("97: TRN/TC untouched",
              s->trn == TRN0 && !(s->st0 & ST0_TC));
        CHECK("97: routed via unimpl", s->unimpl_count == 1);
        free(s);
    }
    {   // Edge 0x9700 (direct dma=0 -> old target data[0x80]).
        C54xState *s = fresh2(0x9700u, 0xBF95u);
        s->data[0x80] = 0xA5A5u;
        c54x_run(s, 1);
        CHECK("9700: pc+1", s->pc == TPC + 1);
        CHECK("9700: data[0x80] untouched", s->data[0x80] == 0xA5A5u);
        free(s);
    }
    {   // Edge 0x97FF (I-bit set: old code ran indirect via AR7+postmod).
        C54xState *s = fresh2(0x97FFu, 0xBF95u);
        s->ar[7] = 0x0900u;
        s->data[0x0900] = 0xA5A5u;
        c54x_run(s, 1);
        CHECK("97ff: pc+1", s->pc == TPC + 1);
        CHECK("97ff: AR7 untouched (no indirect)", s->ar[7] == 0x0900u);
        CHECK("97ff: *AR7 untouched", s->data[0x0900] == 0xA5A5u);
        free(s);
    }

    // ---- Control: real ST #lk (0x76) still correct ----
    {   // Direct form: 2 words.
        C54xState *s = fresh2(0x7600u, 0x1234u);
        s->data[0x80] = 0xA5A5u;
        c54x_run(s, 1);
        CHECK("76-direct: pc+2 (2-word)", s->pc == TPC + 2);
        CHECK("76-direct: data[0x80]==lk", s->data[0x80] == 0x1234u);
        CHECK("76-direct: not unimpl", s->unimpl_count == 0);
        free(s);
    }
    {   // Absolute form 0x76F8: 3 words (addr, then lk).
        C54xState *s = fresh2(0x76F8u, 0x0090u);
        s->prog[TPC + 2] = 0x55AAu;
        s->prog[TPC + 3] = NOP;
        s->data[0x90] = 0xA5A5u;
        c54x_run(s, 1);
        CHECK("76-abs: pc+3 (3-word)", s->pc == TPC + 3);
        CHECK("76-abs: data[0x90]==lk", s->data[0x90] == 0x55AAu);
        free(s);
    }

    printf("dsp smear: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
