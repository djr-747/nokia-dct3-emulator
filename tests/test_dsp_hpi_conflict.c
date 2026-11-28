// HPI conflict-stall contract: EXACT TRUE-only detector (doc-derived, TI
// SPRS039C HPI SAM: "in case of conflict, the host has access priority and
// the DSP device waits one cycle").
//
// New-harness rationale (unchanged): no existing test covers the stall
// TIMING contract — test_dsp54_bridge_contracts pins handshake
// values/ordering, never the slice-budget debit — so the smallest focused
// home is this minimal core+dct3_dsp54 closure (same shape as the
// ovly_window/progwrite tests). The opcode fixtures are shared with
// test_dsp_hpi_observe.c (proven kProg timing there).
//
// Contract pinned here:
//  1. Colliding host writes (TRUE per the B-1/B cross-ref) stall exactly
//     N DSP cycles: resolve records N pending, take() debits N, observer
//     totals += N. NO enable call anywhere in this file — the exact
//     detector is default-ON (HW truth, lean+diag, no knob).
//  2. Non-colliding writes stall exact-0 while the SUPERSET side-counter
//     still tallies every stamped write (TRUE-vs-superset relationship:
//     exact <= sup, with equality iff every write collided).
//  3. Non-conflicting accesses stall exact-0: out-of-window addrs (no HPI
//     RAM cycle) and writes while the DSP is IDLE (no contender,
//     HOM-like); both also record sup 0.
//  4. Flag path bit-identical: values/order through the window unchanged.
//  5. Remainder carries across slices; HOM drop discards pending; take()
//     guards (budget<=0, NULL) never go negative.
//  6. Reads are uncounted (bridge-internal sampling + tracer re-reads are
//     not HPI bus cycles).
//  7. 5110 uniform-tail regression pin (model-internal port1/port2
//     rhythm vs touch-free DSP code resolves all-nonconflict).
//  8. Origin flags: DSP-origin colliding writes resolve TRUE (all-origin
//     exact unchanged) but record NO stall; HOST-origin keeps the stall.
//     Side-by-side: sup(all) vs exact(all) vs origin-exact(host); the
//     plain dsp54_hpi_write API is HOST-origin (delegate).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dct3_dsp54.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define PARK_PC 0x3000u   /* above the OVLY DARAM window: fetches prog[] */

#define OP_STM_AR2 0x7712u  /* STM #lk, AR2 (2 words; MMR store, no HPI touch) */
#define OP_LD_AR2  0x9400u  /* LD *AR2,0,A (1 word; data read) */
#define OP_STL_AR2 0x9800u  /* STL A,0,*AR2 (1 word; data write) */
#define OP_NOP     0xF495u  /* NOP (1 word; no data access) */
#define OP_IDLE1   0xF4E1u  /* IDLE1 (lift: 0xF4E1 mask 0xFCFF) */

#define TOUCH_ADDR 0x0801u  /* in-window DSP word (MCU 0x10002) */
#define TOUCH_MCU  0x10002u

/* Main probe program (7 insns): STM, LD(R@1), NOP, STL(W@3), NOP, NOP, NOP.
 * TRUE boundaries: B=1 (next), B=2 (prev), B=3 (next), B=4 (prev). */
static const uint16_t kProg[] = {
    OP_STM_AR2, TOUCH_ADDR, OP_LD_AR2, OP_NOP, OP_STL_AR2,
    OP_NOP, OP_NOP, OP_NOP,
};

static uint8_t *g_img;

static Dsp54 *fresh_prog(const uint16_t *code, unsigned nwords)
{
    unsigned i;
    Dsp54 *d;
    /* Sized for the longest fixture (600-NOP tail program) + margin. */
    g_img = calloc(2u * (PARK_PC + 1024u), 1);
    if (!g_img) { printf("  FAIL calloc image\n"); exit(1); }
    for (i = 0; i < nwords; i++) {
        g_img[2u * (PARK_PC + i)] = (uint8_t)(code[i] >> 8);
        g_img[2u * (PARK_PC + i) + 1u] = (uint8_t)(code[i] & 0xFFu);
    }
    d = dsp54_create(g_img, 2u * (PARK_PC + 1024u));
    if (!d) { printf("  FAIL dsp54_create returned NULL\n"); exit(1); }
    dsp54_set_pc(d, PARK_PC);
    /* W4: this contract asserts reporting counters alongside stalls —
     * declare the reporting subscription explicitly. */
    dsp54_hpi_reporting_enable(d, 1);
    return d;
}

static Dsp54 *fresh_zero(void)
{
    static uint8_t img[8];
    Dsp54 *d = dsp54_create(img, sizeof img);
    if (!d) { printf("  FAIL dsp54_create returned NULL\n"); exit(1); }
    dsp54_hpi_reporting_enable(d, 1);
    return d;
}

static void release(Dsp54 *d)
{
    dsp54_destroy(d);
    free(g_img);
    g_img = NULL;
}

static void scrub_env(void)
{
    /* Static-upload knobs + entry/DROM overrides must not perturb the closure. */
    unsetenv("DSP54_BLOCKS");
    unsetenv("DSP54_RESET");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_HPI_OBS_SHIFT");
    unsetenv("DSP54_HPI_WHO");
}

int main(void)
{
    int i;

    scrub_env();

    /* 1. Colliding writes stall exactly N (default-ON: no enable call). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_step(d, 1);                                  /* STM done, B=1 */
        for (i = 0; i < 4; i++)
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xA000u + i));
        CHECK("conflict: write-time pending still 0 (resolve records)",
              dsp54_hpi_stall_pending(d) == 0u);
        dsp54_step(d, 1);                                  /* LD done */
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("conflict: true=4", dsp54_hpi_obs_true_total(d) == 4u);
        CHECK("conflict: exact pending 4", dsp54_hpi_stall_pending(d) == 4u);
        CHECK("conflict: sup=4 (all collided)", dsp54_hpi_obs_sup_recorded(d) == 4u);
        CHECK("conflict: take(1000) debits exactly 4",
              dsp54_hpi_take_stall(d, 1000) == 4);
        CHECK("conflict: pending drained", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("conflict: exact total 4", dsp54_hpi_conflicts_total(d) == 4u);
        CHECK("conflict: second take is 0", dsp54_hpi_take_stall(d, 1000) == 0);
        release(d);
    }

    /* 2a. Non-colliding burst: sup=N, exact=0 (the retired superset
     * would have stalled all 16). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        for (i = 0; i < 16; i++)
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xB000u + i)); /* B=0 */
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("nonconf: true=0", dsp54_hpi_obs_true_total(d) == 0u);
        CHECK("nonconf: nonconf=16", dsp54_hpi_obs_nonconf(d) == 16u);
        CHECK("nonconf: sup=16", dsp54_hpi_obs_sup_recorded(d) == 16u);
        CHECK("nonconf: exact pending 0", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("nonconf: take 0", dsp54_hpi_take_stall(d, 100) == 0);
        CHECK("nonconf: exact total 0", dsp54_hpi_conflicts_total(d) == 0u);
        release(d);
    }

    /* 2b. Mixed burst: exact counts only the colliding half. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        for (i = 0; i < 8; i++)
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xC000u + i)); /* B=0: miss */
        dsp54_step(d, 1);
        for (i = 0; i < 8; i++)
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xD000u + i)); /* B=1: hit */
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("mixed: true=8 nonconf=8",
              dsp54_hpi_obs_true_total(d) == 8u && dsp54_hpi_obs_nonconf(d) == 8u);
        CHECK("mixed: sup=16 exact=8 (exact < sup)",
              dsp54_hpi_obs_sup_recorded(d) == 16u &&
              dsp54_hpi_stall_pending(d) == 8u);
        CHECK("mixed: take(3)==3", dsp54_hpi_take_stall(d, 3) == 3);
        CHECK("mixed: take(100)==5 remainder", dsp54_hpi_take_stall(d, 100) == 5);
        CHECK("mixed: exact total 8", dsp54_hpi_conflicts_total(d) == 8u);
        release(d);
    }

    /* 3a. Out-of-window writes: no HPI RAM cycle -> exact-0, sup-0. */
    {
        Dsp54 *d = fresh_zero();
        dsp54_hpi_write(d, 0x0FFFFu, 0x1234u);
        dsp54_hpi_write(d, 0x11000u, 0x1234u);
        dsp54_hpi_write(d, 0x20000u, 0x1234u);
        dsp54_step(d, 2);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("oob: pending 0", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("oob: take 0", dsp54_hpi_take_stall(d, 100) == 0);
        CHECK("oob: total 0", dsp54_hpi_conflicts_total(d) == 0u);
        CHECK("oob: sup/true 0",
              dsp54_hpi_obs_sup_recorded(d) == 0u && dsp54_hpi_obs_true_total(d) == 0u);
        CHECK("oob: read fail-closed 0", dsp54_hpi_read(d, 0x11000u) == 0u);
        dsp54_destroy(d);
    }

    /* 3b. Writes while DSP IDLE: no contender -> exact-0, sup-0.
     * Self-checking: if the IDLE1 had not taken, sup would read 8. */
    {
        static const uint16_t idle_prog[] = { OP_IDLE1 };
        Dsp54 *d = fresh_prog(idle_prog, 1);
        dsp54_step(d, 1);   /* executes IDLE1 -> core idle */
        for (i = 0; i < 8; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x55AAu);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("idle: pending 0", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("idle: take 0", dsp54_hpi_take_stall(d, 100) == 0);
        CHECK("idle: total 0", dsp54_hpi_conflicts_total(d) == 0u);
        CHECK("idle: sup/true 0",
              dsp54_hpi_obs_sup_recorded(d) == 0u && dsp54_hpi_obs_true_total(d) == 0u);
        /* The idle-window store still lands (host priority even in IDLE). */
        CHECK("idle: value still stored", dsp54_hpi_read(d, TOUCH_MCU) == 0x55AAu);
        release(d);
    }

    /* 4. Flag path bit-identical: values + ordering through the window. */
    {
        static const struct { uint32_t a; uint16_t v; } seq[] = {
            { 0x10000u, 0x1111u }, { 0x100E2u, 0x6008u }, { 0x100E4u, 0x00A4u },
            { 0x10100u, 0x0200u }, { 0x10FFEu, 0xBEEFu }, { 0x100E4u, 0x00A5u },
        };
        static const uint16_t dsp_addr[] = { 0x0800u, 0x0871u, 0x0872u, 0x0880u, 0x0FFFu };
        static const uint16_t expect[] = { 0x1111u, 0x6008u, 0x00A5u, 0x0200u, 0xBEEFu };
        Dsp54 *d = fresh_zero();
        int ok = 1;
        for (i = 0; i < 6; i++)
            dsp54_hpi_write(d, seq[i].a, seq[i].v);
        for (i = 0; i < 6; i++) {
            uint16_t want = (seq[i].a == 0x100E4u) ? 0x00A5u : seq[i].v; /* last-wins */
            if (dsp54_hpi_read(d, seq[i].a) != want) ok = 0;
        }
        for (i = 0; i < 5; i++) {
            uint16_t got = 0;
            if (!dsp54_hpi_shared_read(d, dsp_addr[i], &got) || got != expect[i]) ok = 0;
        }
        CHECK("flag: values/order bit-identical on both views", ok);
        dsp54_destroy(d);
    }

    /* 5. Remainder carries; HOM drop discards; guards never negative —
     * all against exact-recorded pending (colliding boundaries only). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_step(d, 1);                                  /* B=1: hit */
        for (i = 0; i < 10; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x1u);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("carry: pending 10", dsp54_hpi_stall_pending(d) == 10u);
        CHECK("carry: take(4)==4", dsp54_hpi_take_stall(d, 4) == 4);
        CHECK("carry: take(4)==4 again", dsp54_hpi_take_stall(d, 4) == 4);
        CHECK("carry: take(100)==2 remainder", dsp54_hpi_take_stall(d, 100) == 2);
        CHECK("carry: total 10", dsp54_hpi_conflicts_total(d) == 10u);
        CHECK("carry: drained take 0", dsp54_hpi_take_stall(d, 100) == 0);
        /* B=2 now: prev=touched(1) -> TRUE again. */
        for (i = 0; i < 8; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x1u);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("drop: pending 8", dsp54_hpi_stall_pending(d) == 8u);
        dsp54_hpi_drop_stall(d);
        CHECK("drop: pending 0", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("drop: take 0", dsp54_hpi_take_stall(d, 100) == 0);
        CHECK("drop: total still 10 (dropped never applied)",
              dsp54_hpi_conflicts_total(d) == 10u);
        /* B=3 now: next=touched(3) -> TRUE again. */
        for (i = 0; i < 3; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x1u);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("guard: take(0)==0", dsp54_hpi_take_stall(d, 0) == 0);
        CHECK("guard: take(-5)==0", dsp54_hpi_take_stall(d, -5) == 0);
        CHECK("guard: pending preserved 3", dsp54_hpi_stall_pending(d) == 3u);
        CHECK("guard: NULL take 0", dsp54_hpi_take_stall(NULL, 100) == 0);
        CHECK("guard: NULL total 0", dsp54_hpi_conflicts_total(NULL) == 0u);
        dsp54_hpi_drop_stall(NULL);
        release(d);
    }

    /* 6. Reads are uncounted (pinned scope: bridge-internal sampling + tracer
     * re-reads are not HPI bus cycles; genuine MCU reads ~6/3M steps). */
    {
        Dsp54 *d = fresh_zero();
        for (i = 0; i < 8; i++)
            (void)dsp54_hpi_read(d, 0x10000u + 2u * (unsigned)i);
        dsp54_step(d, 2);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("reads: pending 0", dsp54_hpi_stall_pending(d) == 0u);
        CHECK("reads: total 0", dsp54_hpi_conflicts_total(d) == 0u);
        CHECK("reads: sup/true 0",
              dsp54_hpi_obs_sup_recorded(d) == 0u && dsp54_hpi_obs_true_total(d) == 0u);
        dsp54_destroy(d);
    }

    /* Historical 5110 uniform-tail replay: the old API-aliased PA1/PA2
     * model generated ~1.5M never-colliding writes at 30M steps. Those
     * request/mask transitions now stay in independent peripheral state.
     * Retain the synthetic consecutive-boundary HPI writes against a
     * touch-free DSP program as a detector negative control: all 512
     * resolve non-conflict (sup tallies, exact stays 0). */
    {
        static uint16_t nop_prog[600];
        Dsp54 *d;
        for (i = 0; i < 600; i++)
            nop_prog[i] = OP_NOP;
        d = fresh_prog(nop_prog, 600);
        for (i = 0; i < 512; i++) {
            dsp54_hpi_write(d, (i & 1) ? 0x100AAu : 0x100A8u,
                            (uint16_t)(0xE000u + i));
            dsp54_step(d, 1);
            dsp54_hpi_observe_slice_end(d, 0);
        }
        CHECK("tail: true=0", dsp54_hpi_obs_true_total(d) == 0u);
        CHECK("tail: nonconf=512", dsp54_hpi_obs_nonconf(d) == 512u);
        CHECK("tail: sup=512 (side-counter tallies)",
              dsp54_hpi_obs_sup_recorded(d) == 512u);
        CHECK("tail: exact pending/total 0",
              dsp54_hpi_stall_pending(d) == 0u &&
              dsp54_hpi_take_stall(d, 1000) == 0 &&
              dsp54_hpi_conflicts_total(d) == 0u);
        CHECK("tail: no unknown/dropped",
              dsp54_hpi_obs_unknown(d) == 0u && dsp54_hpi_obs_dropped(d) == 0u);
        release(d);
    }

    /* 8. Origin flags: same-domain (DSP-origin) TRUEs count but never
     * stall; HOST-origin keeps the historic record. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_step(d, 1);                                  /* B=1: hit */
        for (i = 0; i < 4; i++)
            dsp54_hpi_write_origin(d, TOUCH_MCU, (uint16_t)(0xA000u + i),
                                   DSP54_HPI_ORIGIN_HOST);
        for (i = 0; i < 4; i++)
            dsp54_hpi_write_origin(d, TOUCH_MCU, (uint16_t)(0xD000u + i),
                                   DSP54_HPI_ORIGIN_DSP);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("origin: true_total 8 (all-origin exact unchanged)",
              dsp54_hpi_obs_true_total(d) == 8u);
        CHECK("origin: host 4 internal 4 + invariant",
              dsp54_hpi_obs_true_host(d) == 4u &&
              dsp54_hpi_obs_true_internal(d) == 4u &&
              dsp54_hpi_obs_true_total(d) ==
                  dsp54_hpi_obs_true_host(d) + dsp54_hpi_obs_true_internal(d));
        CHECK("origin: sup 8 (all-origins tally)",
              dsp54_hpi_obs_sup_recorded(d) == 8u);
        CHECK("origin: pending 4 (host-only record)",
              dsp54_hpi_stall_pending(d) == 4u);
        CHECK("origin: take debits 4", dsp54_hpi_take_stall(d, 100) == 4);
        CHECK("origin: total 4 (origin-exact applied)",
              dsp54_hpi_conflicts_total(d) == 4u);
        CHECK("origin: DSP store bit-identical (last-wins landed)",
              dsp54_hpi_read(d, TOUCH_MCU) == (uint16_t)(0xD000u + 3));
        /* B=5 now: prev=NOP(4), next=NOP(5) -> non-conflict for DSP origin. */
        dsp54_step(d, 3);
        dsp54_hpi_write_origin(d, TOUCH_MCU, 0xE555u, DSP54_HPI_ORIGIN_DSP);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("origin: DSP nonconf joins nonconf (no split there)",
              dsp54_hpi_obs_nonconf(d) == 1u &&
              dsp54_hpi_obs_true_total(d) == 8u);
        release(d);
    }

    /* 8b. The plain API is HOST-origin (delegate pins the default). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_step(d, 1);                                  /* B=1: hit */
        dsp54_hpi_write(d, TOUCH_MCU, 0xBEEFu);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("origin: plain write is HOST (host 1, internal 0, pending 1)",
              dsp54_hpi_obs_true_host(d) == 1u &&
              dsp54_hpi_obs_true_internal(d) == 0u &&
              dsp54_hpi_stall_pending(d) == 1u);
        release(d);
    }

    printf("[hpi_conflict] pass=%d fail=%d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
