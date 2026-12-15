// MAD2 — root-cause attribution (refactor Phase 10: src/harness/diagnostics/
// diag.c): assertion ring + post-mortem and the eager panic-chain intercept.
// Extracted from mad2.c; entry points are public (mad2.h).
//
// All exported functions (mad2_record_*, mad2_render_postmortem,
// mad2_intercept_panic_early) are declared in mad2.h. The static helpers
// caller_label_symbol / fatal_mode_label are private to this file.

#include "hw/mad2/mad2.h"
#include "machine/machine.h" // Dct3Machine / MachineDiag ownership

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Auto-generated 3310 v5.79 symbol table for the post-mortem caller-LR fallback
// (nearest-symbol "near SYMBOL + 0xN" hints; binary search, ~185 entries).
// Regenerate via tools/symbols/gen_c_table.py 3310-v579.
#include "models/3310/symbols_3310_v579.h"

// --- Root-cause attribution (assertion ring + post-mortem) -------------------

void mad2_record_assertion(Dct3Machine* mach, uint16_t code, uint16_t data, uint32_t lr) {
    if (!mach) return;
    Mad2 *m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    uint32_t i = dg->assert_w & (MAD2_ASSERT_RING_N - 1u);
    dg->assert_ring[i].cyc  = m->rtc_mono;
    dg->assert_ring[i].code = code;
    dg->assert_ring[i].data = data;
    dg->assert_ring[i].lr   = lr;
    dg->assert_w++;
}

void mad2_record_stage(Dct3Machine* mach, uint8_t reason, uint32_t lr) {
    if (!mach) return;
    Mad2 *m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    uint32_t i = dg->stage_w & (MAD2_STAGE_RING_N - 1u);
    dg->stage_ring[i].cyc    = m->rtc_mono;
    dg->stage_ring[i].reason = reason;
    dg->stage_ring[i].lr     = lr;
    dg->stage_w++;
}

void mad2_record_fatal(Dct3Machine* mach, uint8_t cpsr_mode, uint32_t lr_banked, uint32_t spsr) {
    if (!mach) return;
    MachineDiag *dg = &mach->diag;
    dg->fatal_mode = cpsr_mode & 0x1Fu;
    dg->fatal_lr   = lr_banked;
    dg->fatal_spsr = spsr;
}

void mad2_record_heap_fail(Dct3Machine* mach, uint32_t lr) {
    if (!mach) return;
    Mad2 *m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    if (dg->heap_fail_count == 0) dg->heap_fail_first_cyc = m->rtc_mono;
    dg->heap_fail_count++;
    dg->heap_fail_lr  = lr;
    dg->heap_fail_cyc = m->rtc_mono;
}

// One-line semantic label for the reboot-fn / fatal-handler caller, resolved
// through the generated symbol table (the auto-generated
// dct3_symbols_3310_v579 array) as a "near SYMBOL + 0xN" hint. The hand-coded
// v5.79 return-address table used to live here; it was removed because pinned
// firmware PCs don't survive across builds — the reason byte is rendered
// separately by the caller, and the symbol store names these sites
// (FATAL_RESUME_THUMB, TASK2_REBOOT_REISSUE_SITE, REBOOT_FN, ...). `buf` is a
// caller-provided scratch for the nearest-symbol formatter. Returns NULL only
// if no nearby symbol is within 0x1000 bytes — rare.
static const char* caller_label_symbol(uint32_t lr, char* buf, size_t buflen) {
    uint32_t a = lr & ~1u;
    // Nearest-symbol from the generated table. Only useful if
    // the offset is small (< 0x1000) — anything further is "not near anything".
    if (buf && buflen) {
        int idx = dct3_symbols_3310_v579_nearest(a);
        if (idx >= 0) {
            uint32_t base = dct3_symbols_3310_v579[idx].addr;
            uint32_t delta = a - base;
            if (delta < 0x1000) {
                snprintf(buf, buflen, "near %s + 0x%X",
                         dct3_symbols_3310_v579[idx].name, (unsigned)delta);
                return buf;
            }
        }
    }
    return NULL;
}

// Exception-mode → exception-type label for reason 5. cpu->cpsr.mode at PC=fatal_handler
// is the mode the CPU switched into when the exception fired (HW-defined per the ARM ARM).
static const char* fatal_mode_label(uint8_t mode) {
    switch (mode & 0x1Fu) {
        case 0x11: return "FIQ (unexpected — FIQ handler shouldn't B to fatal)";
        case 0x12: return "IRQ (unexpected — IRQ handler shouldn't B to fatal)";
        case 0x13: return "SVC (software interrupt — SWI instruction executed)";
        case 0x17: return "Abort (data abort / prefetch abort — bad memory access)";
        case 0x1B: return "Undef (undefined instruction — bogus opcode reached)";
        default:   return "user/system (unexpected mode at fatal entry)";
    }
}

void mad2_render_postmortem(Dct3Machine* mach, uint32_t reason, uint32_t resume_pc,
                            uint32_t resume_cpsr, uint32_t lr_diag,
                            const char* source) {
    if (!mach) return;
    Mad2 *m = &mach->mad2;
    MachineDiag *dg = &mach->diag;
    char* buf = dg->postmortem;
    size_t cap = sizeof(dg->postmortem);
    int n = 0;
    uint32_t r8 = reason & 0xFFu;
    char lbl_scratch[80];   // scratch for the nearest-symbol fallback formatter
    const char* lbl = caller_label_symbol(lr_diag, lbl_scratch, sizeof lbl_scratch);
    n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
        "=== POST-MORTEM — reason %u (0x%02X)  source=%s  @cyc %.3f M ===\n",
        (unsigned)r8, (unsigned)r8,
        source ? source : "?",
        (double)m->rtc_mono / 1e6);
    if (lr_diag) {
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  caller-site:  LR=0x%06X%s%s\n",
            lr_diag & 0xFFFFFFu,
            lbl ? "  — " : "", lbl ? lbl : "");
    }
    if (resume_pc) {
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  resume-PC:    0x%06X  cpsr=0x%08X\n",
            resume_pc & 0xFFFFFFu, resume_cpsr);
    }
    if (r8 == 5 && dg->fatal_mode) {
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  fatal-mode:   0x%02X  — %s\n",
            (unsigned)dg->fatal_mode, fatal_mode_label(dg->fatal_mode));
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  fatal-LR:     0x%06X  (faulting PC + ARM offset — see ARM ARM)\n",
            dg->fatal_lr & 0xFFFFFFu);
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  fatal-SPSR:   0x%08X  (interrupted CPSR)\n",
            dg->fatal_spsr);
    }
    // Staged-resets ring — every reason staged via the reason_setter fn (v5.79 = 0x2E0ED8),
    // *before* the visible reset edge. The cycle gap between a stage and the fire IS the
    // graceful-shutdown duration; when the gap is big (e.g. 22 s for the SWDSP/DSP-reset chain),
    // the assertion-log tail will be dominated by unrelated post-stage activity, so the
    // stages are the real causal signal.
    uint32_t stage_total = dg->stage_w;
    if (stage_total) {
        uint32_t stage_show = stage_total > MAD2_STAGE_RING_N ? MAD2_STAGE_RING_N : stage_total;
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  staged resets (last %u of %u total):\n", stage_show, stage_total);
        for (uint32_t k = 0; k < stage_show; k++) {
            uint32_t idx = (dg->stage_w - 1u - k) & (MAD2_STAGE_RING_N - 1u);
            double gap = ((double)(int64_t)(m->rtc_mono - dg->stage_ring[idx].cyc)) / 13.0e6;
            uint32_t lr = dg->stage_ring[idx].lr;
            char lr_lbl[80] = "";
            int idx2 = dct3_symbols_3310_v579_nearest(lr & ~1u);
            if (idx2 >= 0) {
                uint32_t base = dct3_symbols_3310_v579[idx2].addr;
                uint32_t delta = (lr & ~1u) - base;
                if (delta < 0x1000)
                    snprintf(lr_lbl, sizeof lr_lbl, "  [%s+0x%X]",
                             dct3_symbols_3310_v579[idx2].name, (unsigned)delta);
            }
            n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
                "    @%.3fM  reason=0x%02X  from LR=0x%06X%s  (%.2f s before fire)\n",
                (double)dg->stage_ring[idx].cyc / 1e6,
                (unsigned)dg->stage_ring[idx].reason,
                lr & 0xFFFFFFu, lr_lbl, gap);
        }
    }

    // Heap-exhaustion — alloc-failure count from the malloc_fail hook (the blocking
    // allocator returned NULL and parked on the memory semaphore). A sustained climb means
    // the heap is exhausted; it's a common precursor to a heap-smash wild-PC. LR = a caller
    // that was left waiting for memory.
    if (dg->heap_fail_count) {
        uint32_t lr = dg->heap_fail_lr;
        char lr_lbl[80] = "";
        int hidx = dct3_symbols_3310_v579_nearest(lr & ~1u);
        if (hidx >= 0) {
            uint32_t base  = dct3_symbols_3310_v579[hidx].addr;
            uint32_t delta = (lr & ~1u) - base;
            if (delta < 0x1000)
                snprintf(lr_lbl, sizeof lr_lbl, "  [%s+0x%X]",
                         dct3_symbols_3310_v579[hidx].name, (unsigned)delta);
        }
        double span = ((double)(int64_t)(dg->heap_fail_cyc - dg->heap_fail_first_cyc)) / 13.0e6;
        n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
            "  heap: %llu alloc-failure(s) over %.2f s — last @%.3fM from LR=0x%06X%s%s\n",
            (unsigned long long)dg->heap_fail_count, span,
            (double)dg->heap_fail_cyc / 1e6, lr & 0xFFFFFFu, lr_lbl,
            dg->heap_fail_count >= 8 ? "  <- HEAP EXHAUSTION" : "");
    }

    // Assertion-log tail — newest-first, with consecutive identical entries collapsed
    // (same code AND same LR — a repeating heartbeat shows up as one line with ×N + the
    // cycle gap between fires). Walks the ring backward up to 8 raw slots to surface up
    // to 4 distinct events. The dedup is what surfaces signal in a sea of noise — the
    // charge-task heartbeat 0x5B0F repeats every ~12.6 M cyc; without dedup it would fill
    // the tail and hide the actual fault code 0x5B06. takeaways".
    uint32_t total = dg->assert_w;
    uint32_t ring_have = total > MAD2_ASSERT_RING_N ? MAD2_ASSERT_RING_N : total;
    n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
        "  assertion log (deduped tail of %u in ring; %u total):\n",
        ring_have, total);
    int shown = 0;
    uint32_t k = 0;
    while (k < ring_have && shown < 4) {
        uint32_t idx = (dg->assert_w - 1u - k) & (MAD2_ASSERT_RING_N - 1u);
        uint16_t code = dg->assert_ring[idx].code;
        uint32_t lr   = dg->assert_ring[idx].lr;
        uint64_t cyc  = dg->assert_ring[idx].cyc;
        // Collapse consecutive identical (code, lr) into one entry; advance k past the run.
        uint32_t run = 1;
        uint64_t prev_cyc = cyc;
        while (k + run < ring_have) {
            uint32_t jdx = (dg->assert_w - 1u - k - run) & (MAD2_ASSERT_RING_N - 1u);
            if (dg->assert_ring[jdx].code != code) break;
            if (dg->assert_ring[jdx].lr   != lr)   break;
            prev_cyc = dg->assert_ring[jdx].cyc;
            run++;
        }
        // Name the asserting LR via the symbol table — "[SYMBOL+0xN]" or empty
        // if no symbol within 0x1000 bytes. Surfaces who emitted the assertion
        // directly inline (BROKER_FAULT_NOTIFIER+0x13, CHARGE_HEARTBEAT_HELPER+0x21, …).
        char lr_lbl[80] = "";
        {
            int idx2 = dct3_symbols_3310_v579_nearest(lr & ~1u);
            if (idx2 >= 0) {
                uint32_t base = dct3_symbols_3310_v579[idx2].addr;
                uint32_t delta = (lr & ~1u) - base;
                if (delta < 0x1000)
                    snprintf(lr_lbl, sizeof lr_lbl, "  [%s+0x%X]",
                             dct3_symbols_3310_v579[idx2].name, (unsigned)delta);
            }
        }
        if (run > 1) {
            // newest -> oldest cyc gap, in ms (avoid pulling float ops dep on libm if not linked)
            double gap_ms = ((double)(int64_t)(cyc - prev_cyc)) / (13.0e3 * (double)(run - 1));
            n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
                "    @%.3fM  code=0x%04X  data=0x%04X  from LR=0x%06X%s  (x%u, ~%.1f ms apart)\n",
                (double)cyc / 1e6, code, dg->assert_ring[idx].data,
                lr & 0xFFFFFFu, lr_lbl, run, gap_ms);
        } else {
            n += snprintf(buf + n, (n < (int)cap) ? cap - (size_t)n : 0,
                "    @%.3fM  code=0x%04X  data=0x%04X  from LR=0x%06X%s\n",
                (double)cyc / 1e6, code, dg->assert_ring[idx].data,
                lr & 0xFFFFFFu, lr_lbl);
        }
        k += run;
        shown++;
    }
    dg->postmortem_len    = (uint16_t)((n < 0) ? 0 : (n >= (int)cap ? cap - 1 : n));
    dg->postmortem[dg->postmortem_len] = 0;
    dg->postmortem_at_cyc = m->rtc_mono;
}

// --- Retired eager panic-chain intercept --------------------------------------
// Kept as an ABI shim for existing host loops. Always returns 0 so firmware runs through
// its own panic/reset sequence and MAD2 captures the reason and assertion narrative.
int mad2_intercept_panic_early(Dct3Machine* mach, uint32_t reason, uint32_t resume_pc,
                               uint32_t resume_cpsr, uint32_t lr_diag,
                               uint32_t resume_sp, const char* source) {
    // Kept ABI-compatible for old drivers, but reset handling is hardware-request-only.
    // Let firmware execute its reset path so the MAD2 bit-2 write can latch the request
    // and capture the complete assertion/reason narrative.
    (void)mach;
    (void)reason;
    (void)resume_pc;
    (void)resume_cpsr;
    (void)lr_diag;
    (void)resume_sp;
    (void)source;
    return 0;
}

// Print the audit counters recorded by the MMIO router.
void mad2_mmio_audit_dump(const Dct3Machine* mach) {
    if (!getenv("MMIOAUDIT")) return;
    const MachineDiag *dg = &mach->diag;
    printf("\n=== MMIO_AUDIT — fall-through (unhandled) MMIO accesses ===\n");
    printf("  offset   reads first_pc   writes first_pc  first_val\n");
    for (int i = 0; i < 0x100; i++) {
        if (dg->mmio_audit_r[i] || dg->mmio_audit_w[i]) {
            printf("  0x%02X   %6u   0x%06X   %6u   0x%06X   0x%02X\n",
                   i,
                   dg->mmio_audit_r[i], dg->mmio_audit_first_pc[i],
                   dg->mmio_audit_w[i], dg->mmio_audit_first_pc_w[i],
                   dg->mmio_audit_first_val_w[i]);
        }
    }
    printf("===\n");
}
