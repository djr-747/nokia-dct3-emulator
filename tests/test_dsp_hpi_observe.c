// HPI conflict-OBSERVER contract (the exact detector's stamp/resolve
// pipeline, default ON — counters/buffers only, never memory/registers).
//
// New file (not an extension of test_dsp_hpi_conflict.c) because the
// observer needs crafted DSP programs + write/step choreography fixtures
// the stall-timing test has no use for, and must also pin the OFF state
// (explicit disable) plus the redundant-re-arm no-op.
//
// Rule under test (TI SPRS039C HPI shared-access mode: "in case of
// conflict, the host has access priority and the DSP device waits one
// cycle"): a host HPI write lands at DSP-cycle boundary B (insn_count,
// strictly between DSP insns B-1 and B) and is a TRUE conflict iff the
// DSP touched HPI-shared RAM (DSP 0x0800..0x0FFF) during insn B-1 or B.
//
// Contract pinned here:
//  1. The core records (cycle-stamp, addr, R/W) per DSP-side access.
//  2. Boundary writes resolve to exact TRUE/non-conflict counts with
//     exact prev/next-side attribution (incl. the both-sides overlap).
//  3. Same-cycle multi-touch counts once (OR semantics); same-boundary
//     multi-writes count per write; resolution defers until insn B runs.
//  4. OOB/IDLE/reads record nothing; held writes drop via observe_drop.
//  5. OFF (explicit disable): every counter reads 0, values still stored.
//  6. Timing buckets attribute to host_step>>17 (saturating).
//  7. Redundant enable(1) never resets live counts.
//  8. Exact coupling: each resolved TRUE records exactly one stall.
//  9. Origin split: HOST-TRUE stalls, DSP-TRUE counts only; prev/next
//     stay all-origins; off->on re-arm resets the split.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dct3_dsp54.h"
#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define PARK_PC 0x3000u   /* above the OVLY DARAM window: fetches prog[] */

#define OP_STM_AR2 0x7712u  /* STM #lk, AR2 (2 words; MMR store, no HPI touch) */
#define OP_STM_AR3 0x7713u  /* STM #lk, AR3 (2 words) */
#define OP_LD_AR2  0x9400u  /* LD *AR2,0,A (1 word; data read) */
#define OP_STL_AR2 0x9800u  /* STL A,0,*AR2 (1 word; data write) */
#define OP_MVDD    0xE501u  /* MVDD *AR2,*AR3 (1 word; read+write, one cycle) */
#define OP_NOP     0xF495u  /* NOP (1 word; no data access) */
#define OP_IDLE1   0xF4E1u  /* IDLE1 */

#define TOUCH_ADDR 0x0801u  /* in-window DSP word (MCU 0x10002) */
#define TOUCH_MCU  0x10002u

/* Main probe program (7 insns): STM, LD(R@1), NOP, STL(W@3), NOP, NOP, NOP. */
static const uint16_t kProg[] = {
    OP_STM_AR2, TOUCH_ADDR, OP_LD_AR2, OP_NOP, OP_STL_AR2,
    OP_NOP, OP_NOP, OP_NOP,
};
/* Dual-touch program (4 insns): STM AR2, STM AR3, MVDD(R@0x801+W@0x802), NOP. */
static const uint16_t kProgDual[] = {
    OP_STM_AR2, 0x0801u, OP_STM_AR3, 0x0802u, OP_MVDD, OP_NOP,
};
/* Adjacent-touch program (4 insns): STM, LD(R@1), STL(W@2), NOP. */
static const uint16_t kProgAdj[] = {
    OP_STM_AR2, TOUCH_ADDR, OP_LD_AR2, OP_STL_AR2, OP_NOP,
};

static uint8_t *g_img;

static Dsp54 *fresh_prog(const uint16_t *code, unsigned nwords)
{
    unsigned i;
    Dsp54 *d;
    g_img = calloc(2u * (PARK_PC + 32u), 1);
    if (!g_img) { printf("  FAIL calloc image\n"); exit(1); }
    for (i = 0; i < nwords; i++) {
        g_img[2u * (PARK_PC + i)] = (uint8_t)(code[i] >> 8);
        g_img[2u * (PARK_PC + i) + 1u] = (uint8_t)(code[i] & 0xFFu);
    }
    d = dsp54_create(g_img, 2u * (PARK_PC + 32u));
    if (!d) { printf("  FAIL dsp54_create returned NULL\n"); exit(1); }
    dsp54_set_pc(d, PARK_PC);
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
    scrub_env();

    /* Diagnostics can inspect a machine before its DSP backend exists. */
    {
        Dsp54Status status, zero = {0};
        memset(&status, 0xA5, sizeof status);
        dsp54_status(NULL, &status);
        CHECK("absent backend returns a zero status", !memcmp(&status, &zero, sizeof status));
        dsp54_status(NULL, NULL);
    }

    /* 1. Ring records (cycle-stamp, addr, R/W) per DSP-side access. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        uint32_t c0, c1, cl;
        uint16_t a0, a1, al;
        int w0, w1, wl;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        { int i; for (i = 0; i < 7; i++) dsp54_step(d, 1); }
        CHECK("ring: 2 touches", dsp54_hpi_obs_touches(d) == 2u);
        CHECK("ring: 2 touch cycles", dsp54_hpi_obs_touch_cycles(d) == 2u);
        CHECK("ring: [0]=(1,0x801,R)",
              c54x_hpi_obs_at(0, &c0, &a0, &w0) && c0 == 1u && a0 == 0x801u && !w0);
        CHECK("ring: [1]=(3,0x801,W)",
              c54x_hpi_obs_at(1, &c1, &a1, &w1) && c1 == 3u && a1 == 0x801u && w1);
        CHECK("ring: last=(3,0x801,W)",
              c54x_hpi_obs_last(&cl, &al, &wl) && cl == 3u && al == 0x801u && wl);
        CHECK("ring: [2] empty", !c54x_hpi_obs_at(2, &c0, &a0, &w0));
        CHECK("ring: per-addr r=1 w=1",
              c54x_hpi_obs_reads_at(1) == 1u && c54x_hpi_obs_writes_at(1) == 1u);
        release(d);
    }

    /* 2. Boundary choreography: writes at B=0..6 resolve exact counts. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        int i;
        const uint64_t H = (uint64_t)3 << 17 | 5u;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_hpi_write(d, TOUCH_MCU, 0xA000u);          /* B=0 */
        for (i = 0; i < 7; i++) {
            dsp54_step(d, 1);
            dsp54_hpi_observe_slice_end(d, H);
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xA001u + i)); /* B=i+1 */
        }
        CHECK("choreo: true=4", dsp54_hpi_obs_true_total(d) == 4u);
        CHECK("choreo: prev=2", dsp54_hpi_obs_true_prev(d) == 2u);
        CHECK("choreo: next=2", dsp54_hpi_obs_true_next(d) == 2u);
        CHECK("choreo: nonconf=3 (B=0,5,6)", dsp54_hpi_obs_nonconf(d) == 3u);
        CHECK("choreo: pending=1 (B=7 held)", dsp54_hpi_obs_pending(d) == 1u);
        CHECK("choreo: sup=8", dsp54_hpi_obs_sup_recorded(d) == 8u);
        CHECK("choreo: unknown=0", dsp54_hpi_obs_unknown(d) == 0u);
        CHECK("choreo: dropped=0", dsp54_hpi_obs_dropped(d) == 0u);
        CHECK("choreo: bucket3 true=4", dsp54_hpi_obs_true_bucket(d, 3) == 4u);
        CHECK("choreo: bucket3 sup=7 (B=7 drains next tick)",
              dsp54_hpi_obs_sup_bucket(d, 3) == 7u);
        dsp54_hpi_observe_slice_end(d, H);   /* no step: sup drains, B=7 held */
        CHECK("choreo: next tick drains sup=8, B=7 still held",
              dsp54_hpi_obs_sup_bucket(d, 3) == 8u &&
              dsp54_hpi_obs_pending(d) == 1u && dsp54_hpi_obs_true_total(d) == 4u);
        CHECK("choreo: bucket0/2/4 zero",
              dsp54_hpi_obs_true_bucket(d, 0) == 0u &&
              dsp54_hpi_obs_sup_bucket(d, 2) == 0u &&
              dsp54_hpi_obs_true_bucket(d, 4) == 0u &&
              dsp54_hpi_obs_true_bucket(d, 256) == 0u);
        CHECK("choreo: last-wins value", dsp54_hpi_read(d, TOUCH_MCU) == 0xA007u);
        release(d);
    }

    /* 3. Same-boundary multi-write: per-write counting. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 1);                                  /* STM done, B=1 */
        dsp54_hpi_write(d, TOUCH_MCU, 0x1111u);
        dsp54_hpi_write(d, TOUCH_MCU, 0x2222u);
        dsp54_step(d, 1);                                  /* LD done */
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("multi: true=2", dsp54_hpi_obs_true_total(d) == 2u);
        CHECK("multi: next=2 prev=0",
              dsp54_hpi_obs_true_next(d) == 2u && dsp54_hpi_obs_true_prev(d) == 0u);
        CHECK("multi: pending=0", dsp54_hpi_obs_pending(d) == 0u);
        release(d);
    }

    /* 4. Same-cycle read+write: OR semantics (one TRUE, two touches). */
    {
        Dsp54 *d = fresh_prog(kProgDual, 6);
        uint32_t c0, c1;
        uint16_t a0, a1;
        int w0, w1;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 2);                                  /* STMs done, B=2 */
        dsp54_hpi_write(d, TOUCH_MCU, 0x3333u);
        dsp54_step(d, 1);                                  /* MVDD done */
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("dual: true=1", dsp54_hpi_obs_true_total(d) == 1u);
        CHECK("dual: next=1 prev=0",
              dsp54_hpi_obs_true_next(d) == 1u && dsp54_hpi_obs_true_prev(d) == 0u);
        CHECK("dual: touches=2 cycles=1",
              dsp54_hpi_obs_touches(d) == 2u && dsp54_hpi_obs_touch_cycles(d) == 1u);
        CHECK("dual: same-cycle R+W pair",
              c54x_hpi_obs_at(0, &c0, &a0, &w0) && c54x_hpi_obs_at(1, &c1, &a1, &w1) &&
              c0 == 2u && c1 == 2u && a0 == 0x801u && a1 == 0x802u && !w0 && w1);
        release(d);
    }

    /* 5. Both-sides overlap: B=2 with touches at 1 AND 2. */
    {
        Dsp54 *d = fresh_prog(kProgAdj, 5);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 2);                                  /* STM+LD done, B=2 */
        dsp54_hpi_write(d, TOUCH_MCU, 0x4444u);
        dsp54_step(d, 1);                                  /* STL done */
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("both: true=1", dsp54_hpi_obs_true_total(d) == 1u);
        CHECK("both: prev=1 next=1",
              dsp54_hpi_obs_true_prev(d) == 1u && dsp54_hpi_obs_true_next(d) == 1u);
        release(d);
    }

    /* 6. Deferral: B=1 stays pending until insn 1 executes. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 1);
        dsp54_hpi_write(d, TOUCH_MCU, 0x5555u);             /* B=1 */
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("defer: pending=1 true=0",
              dsp54_hpi_obs_pending(d) == 1u && dsp54_hpi_obs_true_total(d) == 0u);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("defer: resolves to true=1",
              dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_true_total(d) == 1u);
        release(d);
    }

    /* 7. OOB writes record nothing. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_hpi_write(d, 0x0FFFFu, 0x1234u);
        dsp54_hpi_write(d, 0x11000u, 0x1234u);
        dsp54_hpi_write(d, 0x20000u, 0x1234u);
        dsp54_step(d, 2);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("oob: pending/sup/true zero",
              dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_sup_recorded(d) == 0u &&
              dsp54_hpi_obs_true_total(d) == 0u);
        release(d);
    }

    /* 8. IDLE writes record nothing (no contender; self-checking). */
    {
        static const uint16_t idle_prog[] = { OP_IDLE1 };
        Dsp54 *d = fresh_prog(idle_prog, 1);
        int i;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 1);
        for (i = 0; i < 8; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x55AAu);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("idle: pending/sup/true zero",
              dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_sup_recorded(d) == 0u &&
              dsp54_hpi_obs_true_total(d) == 0u);
        release(d);
    }

    /* 9. Held writes drop via observe_drop (HOM analog). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        int i;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        for (i = 0; i < 5; i++)
            dsp54_hpi_write(d, TOUCH_MCU, 0x1u);
        CHECK("drop: pending=5", dsp54_hpi_obs_pending(d) == 5u);
        dsp54_hpi_observe_drop(d);
        CHECK("drop: pending=0 discarded=5",
              dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_discarded(d) == 5u);
        dsp54_step(d, 2);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("drop: true still 0", dsp54_hpi_obs_true_total(d) == 0u);
        release(d);
    }

    /* 10. Host reads are uncounted. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        int i;
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        for (i = 0; i < 8; i++)
            (void)dsp54_hpi_read(d, TOUCH_MCU);
        dsp54_step(d, 2);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("reads: pending/sup/true zero",
              dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_sup_recorded(d) == 0u &&
              dsp54_hpi_obs_true_total(d) == 0u);
        release(d);
    }

    /* 11. Buckets: attribution + saturation. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_hpi_write(d, TOUCH_MCU, 0x1u);                /* B=0 */
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, (uint64_t)9 << 17);  /* resolves B=0 -> nonconf */
        CHECK("bkt: bucket9 sup=1 nonconf=1",
              dsp54_hpi_obs_sup_bucket(d, 9) == 1u &&
              dsp54_hpi_obs_nonconf(d) == 1u);
        dsp54_hpi_write(d, TOUCH_MCU, 0x2u);                /* B=1 */
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, (uint64_t)300 << 17);/* resolves B=1 -> true */
        CHECK("bkt: true lands in saturated bucket255",
              dsp54_hpi_obs_true_bucket(d, 255) == 1u &&
              dsp54_hpi_obs_sup_bucket(d, 255) == 1u &&
              dsp54_hpi_obs_true_bucket(d, 9) == 0u);
        release(d);
    }

    /* 12. OFF (explicit disable — the pipeline is default-ON now):
     * every observer counter reads 0, flag path intact. */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        int i, ok;
        dsp54_hpi_observe_enable(d, 0);
        for (i = 0; i < 7; i++)
            dsp54_step(d, 1);
        for (i = 0; i < 3; i++)
            dsp54_hpi_write(d, TOUCH_MCU, (uint16_t)(0xBE00u + i));
        dsp54_hpi_observe_slice_end(d, 0);
        dsp54_hpi_observe_slice_end(d, (uint64_t)7 << 17);
        ok = dsp54_hpi_obs_true_total(d) == 0u && dsp54_hpi_obs_true_prev(d) == 0u &&
             dsp54_hpi_obs_true_next(d) == 0u && dsp54_hpi_obs_true_host(d) == 0u &&
             dsp54_hpi_obs_true_internal(d) == 0u && dsp54_hpi_obs_nonconf(d) == 0u &&
             dsp54_hpi_obs_pending(d) == 0u && dsp54_hpi_obs_unknown(d) == 0u &&
             dsp54_hpi_obs_dropped(d) == 0u && dsp54_hpi_obs_discarded(d) == 0u &&
             dsp54_hpi_obs_sup_recorded(d) == 0u && dsp54_hpi_obs_touches(d) == 0u &&
             dsp54_hpi_obs_touch_cycles(d) == 0u &&
             dsp54_hpi_obs_true_bucket(d, 7) == 0u &&
             dsp54_hpi_obs_sup_bucket(d, 7) == 0u;
        CHECK("off: all counters zero", ok);
        CHECK("off: value still stored", dsp54_hpi_read(d, TOUCH_MCU) == 0xBE02u);
        CHECK("off: NULL-safe",
              dsp54_hpi_obs_true_total(NULL) == 0u && dsp54_hpi_obs_pending(NULL) == 0u &&
              dsp54_hpi_obs_true_host(NULL) == 0u &&
              dsp54_hpi_obs_true_internal(NULL) == 0u &&
              dsp54_hpi_obs_true_bucket(NULL, 0) == 0u &&
              dsp54_hpi_obs_sup_bucket(NULL, 0) == 0u);
        dsp54_hpi_observe_slice_end(NULL, 0);
        dsp54_hpi_observe_drop(NULL);
        dsp54_hpi_observe_enable(NULL, 1);
        dsp54_hpi_observe_autoreport(NULL);
        release(d);
    }

    /* 13. Redundant enable(1) is a no-op (never resets live counts —
     * the bridge lifecycle's DSP54_HPI_OBSERVE re-arm rides this). */
    {
        Dsp54 *d = fresh_prog(kProg, 8);
        /* W4: declare reporting BEFORE the stamped events (a subscription
         * covers the whole observed span, like a real subscriber). */
        dsp54_hpi_reporting_enable(d, 1);
        dsp54_step(d, 1);
        dsp54_hpi_write(d, TOUCH_MCU, 0x1111u);             /* B=1 */
        dsp54_hpi_observe_enable(d, 1);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("rearm: stamp survived redundant enable",
              dsp54_hpi_obs_true_total(d) == 1u &&
              dsp54_hpi_obs_sup_recorded(d) == 1u);
        release(d);
    }

    /* 14. Exact coupling: every resolved TRUE records exactly one stall. */
    {
        Dsp54 *d = fresh_prog(kProgAdj, 5);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 2);                                  /* B=2, both sides */
        dsp54_hpi_write(d, TOUCH_MCU, 0x2222u);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("couple: true=1 pending=1",
              dsp54_hpi_obs_true_total(d) == 1u &&
              dsp54_hpi_stall_pending(d) == 1u);
        CHECK("couple: take(1)==1 total=1",
              dsp54_hpi_take_stall(d, 1) == 1 &&
              dsp54_hpi_conflicts_total(d) == 1u);
        dsp54_hpi_observe_drop(d);
        CHECK("couple: drop keeps applied total",
              dsp54_hpi_conflicts_total(d) == 1u &&
              dsp54_hpi_stall_pending(d) == 0u);
        release(d);
    }

    /* 15. Origin side-by-side: mixed HOST/DSP colliding writes at a
     * both-sides boundary; prev/next stay all-origins; off->on re-arm
     * resets the split. */
    {
        Dsp54 *d = fresh_prog(kProgAdj, 5);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        dsp54_step(d, 2);                                  /* B=2, both sides */
        dsp54_hpi_write_origin(d, TOUCH_MCU, 0x1u, DSP54_HPI_ORIGIN_HOST);
        dsp54_hpi_write_origin(d, TOUCH_MCU, 0x2u, DSP54_HPI_ORIGIN_DSP);
        dsp54_step(d, 1);
        dsp54_hpi_observe_slice_end(d, 0);
        CHECK("origin: total 2 host 1 internal 1 + invariant",
              dsp54_hpi_obs_true_total(d) == 2u &&
              dsp54_hpi_obs_true_host(d) == 1u &&
              dsp54_hpi_obs_true_internal(d) == 1u &&
              dsp54_hpi_obs_true_total(d) ==
                  dsp54_hpi_obs_true_host(d) + dsp54_hpi_obs_true_internal(d));
        CHECK("origin: prev 2 next 2 (all-origins attribution)",
              dsp54_hpi_obs_true_prev(d) == 2u &&
              dsp54_hpi_obs_true_next(d) == 2u);
        CHECK("origin: sup 2 pending 1 (host-only record)",
              dsp54_hpi_obs_sup_recorded(d) == 2u &&
              dsp54_hpi_stall_pending(d) == 1u);
        dsp54_hpi_observe_enable(d, 0);
        dsp54_hpi_observe_enable(d, 1);
        dsp54_hpi_reporting_enable(d, 1);  /* W4: declare the reporting this test asserts */
        CHECK("origin: re-arm resets split",
              dsp54_hpi_obs_true_total(d) == 0u &&
              dsp54_hpi_obs_true_host(d) == 0u &&
              dsp54_hpi_obs_true_internal(d) == 0u &&
              dsp54_hpi_obs_sup_recorded(d) == 0u);
        release(d);
    }

    printf("[hpi_observe] pass=%d fail=%d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
