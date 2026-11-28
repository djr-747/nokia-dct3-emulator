/* dsp54_bridge_ctsi: TDMA epoch/counter/compare machinery (Unit 11).
 * Extracted from the bridge body; all state is context-owned.  Reads
 * g_hot_env (shared immutable env config) and comm/diag seams via the
 * internal header. */
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_ctsi_p0f.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_rf_refill_trace.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mad2/cobba.h"
#include "dct3_dsp54.h"

static void ctsi_anchor_bump(Dsp54BridgeCtx *c)
{
    if (!c)
        return;
    if (c->epoch.unified_anchor_generation == UINT64_MAX)
        c->epoch.unified_anchor_generation = 1u;
    else
        ++c->epoch.unified_anchor_generation;
}

/* Keep the P0F GSM event bank on its own fixed 5000-qs phase lattice.  The
 * visible P10 counter remains programmable through P0E and may temporarily
 * run with another terminal; this companion phase is advanced only by whole
 * crystal qsteps and therefore cannot inherit a modulo fold from that
 * transient terminal. */

Dsp54MachineStamp dsp54_machine_stamp(const struct Mad2 *m)
{
    Dsp54MachineStamp stamp = { 0u, 0u };
    if (m) {
        stamp.mono_cycles = m->rtc_mono;
        stamp.dsp_steps = m->dsp_steps;
    }
    return stamp;
}

void dsp54_ctsi_p0f_phasebank_seed(Dsp54BridgeCtx *c)
{
    Dsp54CtsiP0fPhaseBank *bank;

    if (!c || !c->counter.valid || c->counter.period != 5000u)
        return;
    /* Once traffic has been observed, the retained bank is waiting for the
     * exact serving-return edge.  A repeated external seed must not rewrite
     * its phase or roll ownership back to the pre-traffic state. */
    if (c->ctsi_port0f_phasebank_selected ==
            DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED)
        return;
    bank = &c->ctsi_p0f_phasebank;
    bank->valid = 1;
    bank->phase_qs = c->counter.count % 5000u;
    bank->tick_cycle = c->counter.tick_cycle;
    /* A newly captured serving bank starts in the pre-traffic state.  Do not
     * disturb a bank that is already in the traffic-observed state: a second
     * external seed cannot make the pending serving-return edge disappear. */
    if (c->ctsi_port0f_phasebank_selected ==
            DSP54_CTSI_P0F_SELECTED_OFF)
        c->ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
}

uint32_t dsp54_ctsi_p0f_phasebank_value(Dsp54BridgeCtx *c,
                                        Dsp54MachineStamp now)
{
    Dsp54CtsiP0fPhaseBank *bank;
    uint64_t scale, ticks;

    if (!c)
        return 0u;
    bank = &c->ctsi_p0f_phasebank;
    if (!bank->valid)
        return bank->phase_qs % 5000u;
    scale = c->slottimer_scale > 0 ? (uint64_t)c->slottimer_scale : 12u;
    if (now.mono_cycles < bank->tick_cycle)
        return bank->phase_qs % 5000u;
    ticks = (now.mono_cycles - bank->tick_cycle) / scale;
    if (!ticks)
        return bank->phase_qs % 5000u;
    bank->tick_cycle += ticks * scale;
    bank->phase_qs = (uint32_t)((bank->phase_qs + ticks) % 5000u);
    return bank->phase_qs;
}

uint32_t dsp54_ctsi_p0f_phase_delta(uint32_t phase_qs,
                                    uint16_t target_qs)
{
    uint32_t phase = phase_qs % 5000u;
    uint32_t delta = (target_qs % 5000u + 5000u - phase) % 5000u;
    return delta ? delta : 5000u;
}

uint32_t dsp54_ctsi_p0f_phasebank_delta(Dsp54BridgeCtx *c,
                                        Dsp54MachineStamp now,
                                        uint16_t target_qs)
{
    return dsp54_ctsi_p0f_phase_delta(
        dsp54_ctsi_p0f_phasebank_value(c, now), target_qs);
}

int dsp54_ctsi_p0f_phasebank_owns_compare(const Dsp54BridgeCtx *c)
{
    return c && c->ctsi_p0f_phasebank.valid && c->counter.valid &&
           (c->ctsi_port0f_phasebank_selected ==
                DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC ||
            c->ctsi_port0f_phasebank_selected ==
                DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED);
}

void dsp54_ctsi_counter_advance(Dsp54BridgeCtx* c, Dsp54MachineStamp now)
{
    uint64_t scale, ticks;

    if (!g_hot_env.ctsi_counter_block || !c->counter.valid)
        return;
    scale = c->slottimer_scale > 0 ? (uint64_t)c->slottimer_scale : 12u;
    if (now.mono_cycles < c->counter.tick_cycle ||
        now.mono_cycles - c->counter.tick_cycle < scale)
        return;
    ticks = (now.mono_cycles - c->counter.tick_cycle) / scale;
    c->counter.tick_cycle += ticks * scale;
    /* Keep the retained P0F event bank independent from the visible P0E
     * terminal once the install-boundary transaction has seeded it. */
    if (c->ctsi_p0f_phasebank.valid)
        (void)dsp54_ctsi_p0f_phasebank_value(c, now);
    if (!c->counter.period)
        return;
    if (!g_hot_env.ctsi_counter_shadow_reload ||
        !c->counter.shadow_valid) {
        c->counter.count =
            (uint32_t)((c->counter.count + ticks) %
                       c->counter.period);
        return;
    }
    while (ticks) {
        uint64_t to_edge = c->counter.period -
                           c->counter.count;
        if (ticks < to_edge) {
            c->counter.count += (uint32_t)ticks;
            break;
        }
        ticks -= to_edge;
        c->counter.count = 0;
        if (c->counter.shadow_valid && c->counter.shadow_edges)
            --c->counter.shadow_edges;
        if (c->counter.shadow_valid && !c->counter.shadow_edges) {
            uint32_t old_period = c->counter.period;
            c->counter.period =
                c->counter.shadow_period;
            c->counter.shadow_valid = 0;
            c->counter.shadow_period = 0u;
            if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
                fprintf(stderr,
                        "[dsp54] CTSI-COUNTER shadow-commit gen=%u "
                        "host=%llu period=%u->%u remaining_ticks=%llu\n",
                        c->counter.generation,
                        (unsigned long long)c->counter.tick_cycle,
                        old_period, c->counter.period,
                        (unsigned long long)ticks);
        }
    }
}

void dsp54_ctsi_counter_sync(Dsp54BridgeCtx* c, Dsp54MachineStamp now)
{
    int64_t phase;
    uint64_t scale, raw_qs;
    uint32_t period;

    if (!g_hot_env.ctsi_counter_block)
        return;
    scale = c->slottimer_scale > 0 ? (uint64_t)c->slottimer_scale : 12u;
    period = c->slottimer_framelen
           ? (uint32_t)c->slottimer_framelen + 1u : 5000u;
    raw_qs = now.mono_cycles / scale;
    phase = (int64_t)raw_qs + c->epoch.phase_bias_qs;
    phase %= (int64_t)period;
    if (phase < 0)
        phase += period;
    c->counter.valid = 1;
    c->counter.count = (uint32_t)phase;
    c->counter.period = period;
    c->counter.tick_cycle = now.mono_cycles - (now.mono_cycles % scale);
    /* Acquisition replaces the local epoch, so it also retires any serving
     * P0F bank retained across an earlier channel detour.  A plain SCH sync
     * is not enough to select that second bank: the exact no-P04 P10/P0E
     * install transaction below owns its seed. */
    memset(&c->ctsi_p0f_phasebank, 0,
           sizeof c->ctsi_p0f_phasebank);
    /* The sync also starts a new counter/compare provenance epoch.  An
     * install transaction armed before this boundary cannot consume a later
     * P0F generation or restore its pre-sync phase into the fresh epoch. */
    memset(&c->ctsi_install_boundary, 0,
           sizeof c->ctsi_install_boundary);
    memset(&c->ctsi_serving_bank, 0, sizeof c->ctsi_serving_bank);
    /* SCH acquisition retires the retained phase bank, but it does not
     * change which external P0F compare path the hardware selected.  The
     * cold-registration path starts with the comparator selected and relies
     * on that path to deliver the first 0x80 scheduler edge.  Preserve OFF
     * as OFF; any active selection (including a stale traffic-observed
     * latch) is normalized to the fresh pre-traffic state so it cannot block
     * a subsequent seed. */
    if (c->ctsi_port0f_phasebank_selected !=
            DSP54_CTSI_P0F_SELECTED_OFF)
        c->ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    ++c->counter.generation;
    ctsi_anchor_bump(c);
    if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
        fprintf(stderr,
                "[dsp54] CTSI-COUNTER sync gen=%u host=%llu count=%u "
                "period=%u subtick=%llu bias=%lld\n",
                c->counter.generation,
                (unsigned long long)now.mono_cycles,
                c->counter.count, c->counter.period,
                (unsigned long long)(now.mono_cycles % scale),
                (long long)c->epoch.phase_bias_qs);
}

void dsp54_ctsi_counter_program_p0e(Dsp54BridgeCtx* c, Dsp54MachineStamp now,
                                    uint16_t value,
                                    int frame_anchor_commit)
{
    uint32_t old_period, new_period, old_count;

    if (!g_hot_env.ctsi_counter_block)
        return;
    new_period = (uint32_t)value + 1u;
    if (!new_period)
        new_period = 65536u;
    if (!c->counter.valid) {
        c->counter.valid = 1;
        c->counter.count = 0u;
        c->counter.period = new_period;
        c->counter.tick_cycle = now.mono_cycles;
        c->counter.frame_anchored = 0;
        ++c->counter.generation;
        if (!c->epoch.unified_anchor_generation)
            c->epoch.unified_anchor_generation = 1u;
        if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
            fprintf(stderr,
                    "[dsp54] CTSI-COUNTER p0e-init gen=%u host=%llu "
                    "value=%04x count=0 period=%u\n",
                    c->counter.generation,
                    (unsigned long long)now.mono_cycles, value, new_period);
        return;
    }
    dsp54_ctsi_counter_advance(c, now);
    old_period = c->counter.period;
    old_count = c->counter.count;
    if (old_period != new_period)
        ctsi_anchor_bump(c);
    /* The frame reload is a compound peripheral transaction: the ROM samples
     * P10 and immediately commits the new terminal through P0E.  It marks the
     * frame bank established for the active/shadow lifecycle, but P0E is not a
     * counter load and must preserve the sampled running phase.  The caller
     * classifies this solely from the external P10 -> P0E port ordering inside
     * one CTSI tick. */
    if (frame_anchor_commit && !c->counter.frame_anchored) {
        c->counter.frame_anchored = 1;
        if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
            fprintf(stderr,
                    "[dsp54] CTSI-COUNTER frame-commit gen=%u host=%llu "
                    "count=%u period=%u\n",
                    c->counter.generation,
                    (unsigned long long)now.mono_cycles,
                    c->counter.count, c->counter.period);
    }
    old_count = c->counter.count;
    if (new_period < old_period && old_count >= new_period) {
        /* The timer block itself owns both the running P10 count and the P0E
         * terminal.  When software programs a smaller terminal that the live
         * count has already passed, that replacement cannot wait for an
         * old-period edge: it becomes active immediately while preserving
         * elapsed phase, which the range fold below exposes in the new
         * domain.  This decision uses only externally programmable/readable
         * timer state; it does not inspect ROM PC, private memory,
         * descriptors, MDI traffic, or BTS time. */
        c->counter.period = new_period;
        c->counter.shadow_valid = 0;
        c->counter.shadow_period = 0u;
        c->counter.shadow_edges = 0u;
        if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
            fprintf(stderr,
                    "[dsp54] CTSI-COUNTER terminal-replace-immediate gen=%u "
                    "host=%llu count=%u period=%u->%u\n",
                    c->counter.generation,
                    (unsigned long long)now.mono_cycles,
                    c->counter.count, old_period, new_period);
    } else if (g_hot_env.ctsi_counter_shadow_reload &&
        c->counter.frame_anchored &&
        old_period != new_period && value == 0x1387u) {
        /* The normal reload follows the transient shortened cycle.  Preserve
         * the already-running edge and one complete old cycle, matching the
         * active/shadow lifecycle under test elsewhere, but apply it to the
         * actual p0E/p10/p0F counter domain.  Repeated steady writes must not
         * restart the pending bank switch. */
        if (!c->counter.shadow_valid ||
            c->counter.shadow_period != new_period) {
            c->counter.shadow_period = new_period;
            c->counter.shadow_edges =
                old_period == 0x249Fu &&
                        g_hot_env.ctsi_counter_249e_shadow_edges
                    ? g_hot_env.ctsi_counter_249e_shadow_edges
                    : g_hot_env.ctsi_counter_shadow_edges;
            c->counter.shadow_valid = 1;
        }
    } else if (!(g_hot_env.ctsi_counter_shadow_reload &&
                 c->counter.shadow_valid &&
                 c->counter.shadow_period == new_period)) {
        c->counter.period = new_period;
    }
    /* Keep P10 in range for the active bank.  A smaller shadow terminal is
     * not active yet: reducing the count against that pending value here can
     * prevent the old bank from ever reaching its commit edge. */
    if (c->counter.count >= c->counter.period)
        c->counter.count %= c->counter.period;
    if (g_hot_env.ctsi_counter_immediate_reload && value == 0x134Fu) {
        uint64_t scale = c->slottimer_scale > 0
                       ? (uint64_t)c->slottimer_scale : 12u;
        uint32_t to_edge = new_period - c->counter.count;
        uint64_t new_deadline = now.mono_cycles +
                                (uint64_t)to_edge * scale;
        /* This is deliberately an opt-in discriminator.  It models the
         * counter terminal edge moving with the p0E write, while leaving the
         * BTS timeline, ROM tuple and event cursor untouched. */
        c->sem.ctsi_counter_immediate_frame_pending = 1;
        c->sem.ctsi_counter_immediate_frame_deadline = new_deadline;
        c->epoch.ft_next_snapshot = new_deadline;
        fprintf(stderr,
                "[dsp54] CTSI-COUNTER immediate-reload host=%llu "
                "pc=%04x value=%04x count=%u period=%u "
                "new_deadline=%llu remaining_qs=%u\n",
                (unsigned long long)now.mono_cycles, dsp54_diag_pc(), value,
                c->counter.count, new_period,
                (unsigned long long)new_deadline, to_edge);
    }
    ++c->counter.generation;
    if (dsp54_diag_ctsi_counter_admit(g_hot_env.ctsi_counter_log_all))
        fprintf(stderr,
                "[dsp54] CTSI-COUNTER p0e gen=%u host=%llu pc=%04x "
                "value=%04x count=%u->%u period=%u->%u "
                "p03=%04x p04=%04x p10=%u/%04x p0f=%04x/%llu "
                "selected=%u retained=%u install=%u\n",
                c->counter.generation,
                (unsigned long long)now.mono_cycles, dsp54_diag_pc(), value,
                old_count, c->counter.count,
                old_period, c->counter.period,
                c->port3_latch, c->port4_latch,
                c->sem.ctsi_port10_latch_valid ? 1u : 0u,
                c->sem.ctsi_port10_latched_value,
                c->ctsi_port0f_active_value,
                (unsigned long long)c->sem.ctsi_port0f_generation,
                c->ctsi_port0f_phasebank_selected,
                c->ctsi_p0f_phasebank.valid ? 1u : 0u,
                c->ctsi_install_boundary.pending);
}

uint32_t dsp54_ctsi_counter_value(Dsp54BridgeCtx* c, Dsp54MachineStamp now)
{
    dsp54_ctsi_counter_advance(c, now);
    return c->counter.count;
}

/* Reconstruct the phase of the externally installed serving bank at the
 * commit boundary.  The saved arm tuple is the only provenance for this
 * bank; advance it with the same whole-tick/scale semantics as the resident
 * counter, then install the resulting phase in the live counter.  The
 * transient traffic-bank count must not leak into the serving bank. */
static void ctsi_install_boundary_restore_counter(
    Dsp54BridgeCtx *c, Dsp54MachineStamp now,
    const Dsp54CtsiInstallBoundary *install)
{
    uint64_t scale, ticks, tick_cycle;
    uint32_t period, count;

    if (!c || !install || !c->counter.valid)
        return;
    scale = c->slottimer_scale > 0 ? (uint64_t)c->slottimer_scale : 12u;
    period = install->period_qs ? install->period_qs : 5000u;
    count = install->arm_count;
    tick_cycle = install->arm_tick_cycle;
    if (now.mono_cycles >= tick_cycle && now.mono_cycles - tick_cycle >= scale) {
        ticks = (now.mono_cycles - tick_cycle) / scale;
        tick_cycle += ticks * scale;
        if (period)
            count = (uint32_t)((count + ticks) % period);
    }
    c->counter.count = count;
    c->counter.tick_cycle = tick_cycle;
    c->counter.period = period;
    /* The traffic-bank shadow belonged to the transient install epoch.  The
     * exact serving-bank commit consumes that shadow together with the
     * restored phase; leaving its edges armed would leak a later terminal
     * into the restored bank. */
    c->counter.shadow_valid = 0;
    c->counter.shadow_period = 0;
    c->counter.shadow_edges = 0;
}

static void ctsi_install_boundary_clear_serving_bank(Dsp54BridgeCtx *c)
{
    if (c)
        memset(&c->ctsi_serving_bank, 0, sizeof c->ctsi_serving_bank);
}

int dsp54_ctsi_install_boundary_p0e(Dsp54BridgeCtx *c, Dsp54MachineStamp now,
                                    uint16_t value,
                                    int frame_anchor_commit,
                                    uint16_t port4_latch,
                                    uint16_t sampled_p10,
                                    uint64_t p0f_generation)
{
    Dsp54CtsiInstallBoundary *install;
    int retained_bank;

    if (!c)
        return 0;
    install = &c->ctsi_install_boundary;
    /* Before a retained serving bank exists, the same externally visible
     * 249E -> 1387 pair establishes it without displacing a compare.  The
     * second write is atomic with ordinary P0E programming: advance the live
     * 9375-qs counter first, then capture its phase in the new 5000-qs bank.
     * Later identical transactions see that valid bank and take the normal
     * return path below. */
    if (install->pending == 3u) {
        install->pending = 0u;
        ctsi_install_boundary_clear_serving_bank(c);
        if (value == 0x1387u && port4_latch == 0x0834u &&
            c->ctsi_port0f_phasebank_selected !=
                DSP54_CTSI_P0F_SELECTED_OFF &&
            c->counter.valid && c->counter.period == 0x249Fu) {
            dsp54_ctsi_counter_advance(c, now);
            c->ctsi_p0f_phasebank.valid = 1;
            c->ctsi_p0f_phasebank.phase_qs =
                c->counter.count % 5000u;
            c->ctsi_p0f_phasebank.tick_cycle = c->counter.tick_cycle;
            if (c->ctsi_port0f_phasebank_selected ==
                    DSP54_CTSI_P0F_SELECTED_OFF)
                c->ctsi_port0f_phasebank_selected =
                    DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
            if (dsp54_diag_ctsi_install_admit(
                    g_hot_env.ctsi_counter_log_all))
                fprintf(stderr,
                        "[dsp54] CTSI-INSTALL-BANK bootstrap rtc=%llu "
                        "p0e=%04x count=%u tick=%llu period=5000\n",
                        (unsigned long long)now.mono_cycles, value,
                        c->ctsi_p0f_phasebank.phase_qs,
                        (unsigned long long)
                            c->ctsi_p0f_phasebank.tick_cycle);
            return 3;
        }
    }
    /* Once the first later 0x0ED8 has consumed the install-boundary
     * correction, only the very next normal 0x1387 write commits the
     * installed bank.  This is still a peripheral transaction: advance the
     * resident counter against its current (transient) period first, then
     * select the captured 5000-qs bank and retire the shadow in one edge.
     * Any other P0E write retires the one-shot without affecting the normal
     * counter programmer below. */
    if (install->pending == 2u) {
        if (value == 0x1387u) {
            ctsi_install_boundary_restore_counter(c, now, install);
            install->pending = 0u;
            ctsi_install_boundary_clear_serving_bank(c);
            if (dsp54_diag_ctsi_install_admit(
                    g_hot_env.ctsi_counter_log_all))
                fprintf(stderr,
                        "[dsp54] CTSI-INSTALL-BANK commit rtc=%llu "
                        "p0e=%04x arm_count=%u arm_tick=%llu "
                        "count=%u tick=%llu period=%u\n",
                        (unsigned long long)now.mono_cycles,
                        value, install->arm_count,
                        (unsigned long long)install->arm_tick_cycle,
                        c->counter.count,
                        (unsigned long long)c->counter.tick_cycle,
                        install->period_qs);
            return 2;
        }
        install->pending = 0u;
        ctsi_install_boundary_clear_serving_bank(c);
    } else {
        /* A new P0E write supersedes any unconsumed install transaction.
         * This bounds the one-shot to the compare epoch immediately
         * following the qualifying external write instead of letting it
         * reach an unrelated later 0x0ED8. */
        install->pending = 0u;
        ctsi_install_boundary_clear_serving_bank(c);
    }
    retained_bank = c->ctsi_p0f_phasebank.valid &&
                    c->ctsi_port0f_phasebank_selected !=
                        DSP54_CTSI_P0F_SELECTED_OFF;
    if (!frame_anchor_commit ||
        (port4_latch != 0u && port4_latch != 0x0834u) ||
        value != 0x249Eu ||
        !c->counter.valid || c->counter.period != 5000u)
        return 0;

    /* A no-P04 249E install can arrive before the prior traffic bank's
     * delayed 0155->0154 return edge.  Transfer only compare ownership back
     * to PRE_TRAFFIC so that stale edge cannot consume the new generation.
     * The retained phase, tick, validity, local retained-bank classification,
     * and every visible counter field remain exactly as captured by the
     * baseline path.  This is the validated hardware ownership contract, not
     * an optional diagnostic candidate. */
    if (port4_latch == 0u && retained_bank)
        c->ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;

    if (!retained_bank && port4_latch == 0x0834u) {
        if (c->ctsi_port0f_phasebank_selected ==
                DSP54_CTSI_P0F_SELECTED_OFF)
            return 0;
        install->arm_rtc = now.mono_cycles;
        install->arm_tick_cycle = c->counter.tick_cycle;
        install->arm_p0f_generation = p0f_generation;
        install->period_qs = 5000u;
        install->arm_count = c->counter.count;
        install->arm_counter_generation = c->counter.generation;
        install->sampled_p10 = sampled_p10;
        install->pending = 3u;
        c->ctsi_serving_bank.saved_valid = 1;
        c->ctsi_serving_bank.traffic_dedicated = 0;
        c->ctsi_serving_bank.dedicated = (port4_latch == 0u);
        if (dsp54_diag_ctsi_install_admit(
                g_hot_env.ctsi_counter_log_all))
            fprintf(stderr,
                    "[dsp54] CTSI-INSTALL-BANK bootstrap-arm rtc=%llu "
                    "p04=%04x p10=%04x p0e=%04x p0f_gen=%llu "
                    "count=%u tick=%llu counter_gen=%u\n",
                    (unsigned long long)now.mono_cycles, port4_latch,
                    sampled_p10, value,
                    (unsigned long long)p0f_generation,
                    install->arm_count,
                    (unsigned long long)install->arm_tick_cycle,
                    install->arm_counter_generation);
        return 3;
    }

    install->arm_rtc = now.mono_cycles;
    install->arm_p0f_generation = p0f_generation;
    install->period_qs = 5000u;
    if (retained_bank) {
        install->arm_count = dsp54_ctsi_p0f_phasebank_value(c, now);
        install->arm_tick_cycle = c->ctsi_p0f_phasebank.tick_cycle;
    } else {
        install->arm_count = c->counter.count;
        install->arm_tick_cycle = c->counter.tick_cycle;
    }
    install->arm_counter_generation = c->counter.generation;
    install->sampled_p10 = sampled_p10;
    install->pending = 1u;
    c->ctsi_serving_bank.saved_valid = 1;
    c->ctsi_serving_bank.traffic_dedicated = retained_bank ? 1 : 0;
    c->ctsi_serving_bank.dedicated = (port4_latch == 0u);
    /* The same external transaction captures the serving P0F compare bank
     * before normal P0E programming switches the visible counter to the
     * traffic terminal.  From here it advances continuously on 5000 qs. */
    if (!retained_bank)
        dsp54_ctsi_p0f_phasebank_seed(c);
    if (dsp54_diag_ctsi_install_admit(g_hot_env.ctsi_counter_log_all))
        fprintf(stderr,
                "[dsp54] CTSI-INSTALL-BANK arm rtc=%llu p04=%04x "
                "p10=%04x p0e=%04x p0f_gen=%llu period=%u count=%u "
                "tick=%llu counter_gen=%u retained=%u\n",
                (unsigned long long)now.mono_cycles, port4_latch,
                sampled_p10, value,
                (unsigned long long)p0f_generation, install->period_qs,
                install->arm_count,
                (unsigned long long)install->arm_tick_cycle,
                install->arm_counter_generation,
                retained_bank ? 1u : 0u);
    return 1;
}

uint64_t dsp54_ctsi_install_boundary_adjust_p0f(
    Dsp54BridgeCtx *c, Dsp54MachineStamp now, uint16_t value,
    uint64_t p0f_generation, uint64_t ticks)
{
    Dsp54CtsiInstallBoundary *install;
    uint64_t adjusted;

    if (!c)
        return ticks;
    install = &c->ctsi_install_boundary;
    if (install->pending != 1u || value != 0x0ED8u ||
        p0f_generation <= install->arm_p0f_generation ||
        !install->period_qs)
        return ticks;

    adjusted = ticks + install->period_qs;
    if (adjusted < ticks)
        adjusted = UINT64_MAX;
    install->pending = 2u;
    if (dsp54_diag_ctsi_install_admit(g_hot_env.ctsi_counter_log_all))
        fprintf(stderr,
                "[dsp54] CTSI-INSTALL-BANK consume rtc=%llu arm_rtc=%llu "
                "p10=%04x p0f=%04x p0f_gen=%llu ticks=%llu->%llu "
                "period=%u\n",
                (unsigned long long)now.mono_cycles,
                (unsigned long long)install->arm_rtc,
                install->sampled_p10, value,
                (unsigned long long)p0f_generation,
                (unsigned long long)ticks,
                (unsigned long long)adjusted, install->period_qs);
    return adjusted;
}




/* ---- active bridge instance + state aliases (mirrors monolith prelude) ---- */
#include "calypso_c54x.h"
Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"
/* Bounded immutable-air p0F/INT2 join.  The event context is populated only
 * at a p0F expiry selected by DSP54_CTSI_INT2_WINDOW; the C54x core consumes it
 * through the weak callback below when the request is raised, held pending,
 * or finally serviced.  No timer, IFR, or RF state is changed by this tape. */
static struct {
    int active;
    uint64_t generation;
    uint16_t value;
    uint64_t deadline;
    uint32_t qs;
    uint64_t host;
    uint64_t rtc;
    uint32_t frame;
    uint32_t pos;
    char burst;
    uint16_t assert_pc;
    uint16_t assert_ifr;
    uint16_t assert_ifr_known;
    uint16_t assert_st1;
    uint8_t assert_idle;
} g_ctsi_int2_window_event;
/* Keep the immutable-air ledger bounded while leaving enough headroom for the
 * full requested window; a p0F expiry normally contributes four lines
 * (expiry, raise, service, and the following arm). */
#define CTSI_INT2_WINDOW_LOG_CAP 65536u
/* Private A/B state for the mode-4 terminal-target ownership probe. */
/* Opt-in pending-event ownership probe.  A held compare is private bridge
 * state only; the ROM's event cursor and the immutable BTS remain untouched. */
/* Opt-in terminal compare ownership probe.  This private state records only
 * that the serving event-table 0x3A98 write was parked; a later ROM p0F write
 * replaces it through the normal programming path. */
/* Private serving-terminal epoch candidate.  The target is in host cycles;
 * it is never exposed to the ROM or used by acquisition/mode-4 paths. */
/* RX gate state is defined with the other bridge latches below; keep a
 * forward declaration here for the early commit-edge observer. */
/* Read-only provenance for the p13/p14/p15 timing-tuple ledger.  These are
 * intentionally raw last-programmed values, not a claim that the ports are
 * simple latches.  Keeping them outside the optional epoch candidate lets a
 * default replay show exactly what remains unmodelled. */
/* Opt-in shadow/commit discriminator state.  These identifiers are kept
 * separate from the monotonically increasing p0F programming generation:
 * the latter records a ROM write, while the shadow generation records the
 * candidate bank that is waiting for a real frame-boundary activation. */

const char *ctsi_compare_bank_label(void)
{
    if (!g_hot_env.ctsi_shadow_commit)
        return "single";
    if (g_ctsi_shadow_pending)
        return "shadow-pending";
    if (g_ctsi_shadow_active_generation)
        return "shadow-active";
    return "shadow-idle";
}
/* Opt-in event-script discriminator state.  The ROM's post-SCH port-0x0F
 * values are monotone positions within one script (with a decrease marking a
 * new script), rather than proof that the peripheral reloads a fresh relative
 * countdown from every write.  Keep this state separate from the historical
 * one-shot so the discriminator cannot affect acquisition unless explicitly
 * enabled. */
/* Read-only ownership-join provenance.  These counters describe observed
 * ROM/peripheral boundaries; they do not define an alternate CTSI model. */

/* Read-only commit-edge discriminator.  PC 0x58E0 is the earliest resident
 * instruction after CHCFG that can commit the channel timing tuple.  Keep the
 * observer at the instruction boundary (rather than a port-write callback),
 * because the question is whether the inherited p0F compare is still live at
 * the commit and what the very next DSP instruction does to that ownership.
 * This records no state and is intentionally separate from every CTSI model. */
void ctsi_58e0_trace(Dsp54MachineStamp now, const Dsp54Status *st, const char *edge)
{
    CobbaRfContractState rf;

    if (!g_hot_env.ctsi_58e0_trace || !g_dsp || !st ||
        g_ctsi_58e0_trace_n >= 256u)
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (rf.frame < g_hot_env.ctsi_58e0_frame_lo ||
        rf.frame > g_hot_env.ctsi_58e0_frame_hi)
        return;
    fprintf(stderr,
            "[dsp54] CTSI-58E0 #%u edge=%s rtc=%llu host=%llu dsp=%llu "
            "pc=%04x next=%04x p0f=%04x gen=%llu deadline=%llu qs=%u "
            "19fe=%04x 19ff=%04x mode=%04x desc=%04x p03=%u "
            "local=%04x/%04x/%04x/%04x air=fn:%u/t3:%u/pos:%u/%c "
            "master_qs=%llu phase=%u lock=%u\n",
            ++g_ctsi_58e0_trace_n, edge,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.dsp_steps,
            st->pc, dsp54_diag_pc(), g_ctsi_port0f_last_write,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_slottimer_deadline,
            (unsigned)g_slottimer_qs,
            dsp54_diag_data_peek(g_dsp, 0x19FEu), dsp54_diag_data_peek(g_dsp, 0x19FFu),
            dsp54_diag_data_peek(g_dsp, 0x00ACu), dsp54_diag_data_peek(g_dsp, 0x194Cu),
            (unsigned)g_rxstream_on,
            dsp54_diag_data_peek(g_dsp, 0x0913u), dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u), dsp54_diag_data_peek(g_dsp, 0x0916u),
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs, rf.bts_phase_qs, rf.bts_locked);
}
/* Bounded CTSI arm ledger. Port 0x0F writes are the ROM-visible
 * compare/event-programming boundary; keep them distinct from INT0 block
 * edges and INT2 expiries when auditing the channel-install event bank. */
/* Bounded local-frame deadline ownership ledger.  This is deliberately
 * separate from the INT0 edge ledger: a frame deadline can be created,
 * replaced, consumed, or stopped without an interrupt being accepted by the
 * DSP.  It is read-only and shares the existing CTSI ledger gate. */

static int ctsi_int2_window_frame(uint32_t frame)
{
    hot_env_lazy();
    return g_hot_env.ctsi_int2_window_on &&
           frame >= g_hot_env.ctsi_int2_window_lo &&
           frame <= g_hot_env.ctsi_int2_window_hi;
}

/* Weakly consumed by calypso_c54x.c.  Keeping the resolver here means the
 * core never parses the environment and the observer stays inert unless the
 * explicit immutable-air window is valid. */
int mad2_ctsi_int2_window_configured(void)
{
    hot_env_lazy();
    return g_hot_env.ctsi_int2_window_on;
}

int mad2_ctsi_int2_window_match(void)
{
    return g_ctsi_int2_window_event.active &&
           ctsi_int2_window_frame(g_ctsi_int2_window_event.frame);
}

/* Read-only join for the narrow native-core cycle ledger.  The core uses this
 * only to label an already active INT2 observation; returning zero leaves the
 * ledger's checkpoint path inert outside the explicit CTSIINT2 window. */
uint64_t mad2_ctsi_int2_window_generation(void)
{
    return mad2_ctsi_int2_window_match()
        ? g_ctsi_int2_window_event.generation : 0u;
}

void ctsi_int2_window_arm_log(Dsp54MachineStamp now, uint64_t old_deadline,
                                     uint64_t new_deadline, uint32_t qs)
{
    CobbaRfContractState rf;
    Dsp54Status st;

    if (!g_hot_env.ctsi_int2_window_on || !g_dsp ||
        g_ctsi_int2_window_log_n >= CTSI_INT2_WINDOW_LOG_CAP)
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (!ctsi_int2_window_frame(rf.frame))
        return;
    dsp54_diag_status(g_dsp, &st);
    fprintf(stderr,
            "[dsp54] CTSIINT2-WINDOW #%u stage=arm event_gen=%llu "
            "value=%04x old_deadline=%llu deadline=%llu qs=%u "
            "host=%llu rtc=%llu pre_pc=%04x post_pc=%04x "
            "pre_ifr=%04x post_ifr=%04x imr=%04x pre_st1=%04x "
            "post_st1=%04x pre_intm=%u post_intm=%u pre_idle=%u "
            "post_idle=%u mode=%04x desc=%04x idx=%04x limit=%04x "
            "state=%04x p03=%u air=%u/%u/%c st_ifr_known=%04x\n",
            ++g_ctsi_int2_window_log_n,
            (unsigned long long)g_ctsi_port0f_generation,
            g_ctsi_port0f_last_write,
            (unsigned long long)old_deadline,
            (unsigned long long)new_deadline, (unsigned)qs,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.mono_cycles,
            st.pc, st.pc, st.ifr, st.ifr, st.imr, st.st1, st.st1,
            (unsigned)!!(st.st1 & ST1_INTM),
            (unsigned)!!(st.st1 & ST1_INTM), (unsigned)st.idle,
            (unsigned)st.idle, dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu), dsp54_diag_data_peek(g_dsp, 0x19FEu),
            dsp54_diag_data_peek(g_dsp, 0x19FFu), dsp54_diag_data_peek(g_dsp, 0x195Bu),
            (unsigned)g_rxstream_on, rf.frame, rf.pos,
            rf.burst ? rf.burst : '-', st.ifr_known);
}

void ctsi_int2_window_expiry_begin(Dsp54MachineStamp now, uint64_t deadline,
                                           uint32_t qs)
{
    CobbaRfContractState rf;
    Dsp54Status st;

    if (!g_hot_env.ctsi_int2_window_on || !g_dsp)
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (!ctsi_int2_window_frame(rf.frame))
        return;

    memset(&g_ctsi_int2_window_event, 0,
           sizeof g_ctsi_int2_window_event);
    g_ctsi_int2_window_event.active = 1;
    g_ctsi_int2_window_event.generation = g_ctsi_port0f_generation;
    g_ctsi_int2_window_event.value = g_ctsi_port0f_last_write;
    g_ctsi_int2_window_event.deadline = deadline;
    g_ctsi_int2_window_event.qs = qs;
    g_ctsi_int2_window_event.host = g_host_cycle;
    g_ctsi_int2_window_event.rtc = now.mono_cycles;
    g_ctsi_int2_window_event.frame = rf.frame;
    g_ctsi_int2_window_event.pos = rf.pos;
    g_ctsi_int2_window_event.burst = rf.burst ? rf.burst : '-';
    dsp54_diag_status(g_dsp, &st);
    if (g_ctsi_int2_window_log_n >= CTSI_INT2_WINDOW_LOG_CAP)
        return;
    fprintf(stderr,
            "[dsp54] CTSIINT2-WINDOW #%u stage=expiry event_gen=%llu "
            "value=%04x deadline=%llu qs=%u host=%llu rtc=%llu "
            "pre_pc=%04x post_pc=%04x pre_ifr=%04x post_ifr=%04x "
            "imr=%04x pre_st1=%04x post_st1=%04x pre_intm=%u "
            "post_intm=%u pre_idle=%u post_idle=%u mode=%04x desc=%04x "
            "idx=%04x limit=%04x state=%04x p03=%u air=%u/%u/%c st_ifr_known=%04x\n",
            ++g_ctsi_int2_window_log_n,
            (unsigned long long)g_ctsi_int2_window_event.generation,
            g_ctsi_int2_window_event.value,
            (unsigned long long)deadline, (unsigned)qs,
            (unsigned long long)g_host_cycle,
            (unsigned long long)g_ctsi_int2_window_event.rtc,
            st.pc, st.pc, st.ifr, st.ifr, st.imr, st.st1, st.st1,
            (unsigned)!!(st.st1 & ST1_INTM),
            (unsigned)!!(st.st1 & ST1_INTM), (unsigned)st.idle,
            (unsigned)st.idle, dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu), dsp54_diag_data_peek(g_dsp, 0x19FEu),
            dsp54_diag_data_peek(g_dsp, 0x19FFu), dsp54_diag_data_peek(g_dsp, 0x195Bu),
            (unsigned)g_rxstream_on, rf.frame, rf.pos,
            rf.burst ? rf.burst : '-', st.ifr_known);
}

/* Called by the C54x interrupt core at the exact raise/service boundary.  The
 * callback receives the real pre/post IFR transition; it only emits a line
 * and retires the private event context after a service. */
void mad2_ctsi_int2_window_core_event(const char *stage, const C54xState *s,
                                      uint16_t ifr_before, uint16_t ifr_after)
{
    Dsp54CoreEventObservation obs;
    const char *event_stage = stage ? stage : "unknown";
    int service = !strcmp(event_stage, "service-run") ||
                  !strcmp(event_stage, "service-idle") ||
                  !strcmp(event_stage, "pending-replay");
    uint16_t pre_pc, pre_ifr, pre_st1;
    uint16_t post_pc, post_ifr, post_st1;
    uint16_t pre_ifr_known, post_ifr_known;
    unsigned pre_idle, post_idle;

    if (!s || !mad2_ctsi_int2_window_match() ||
        g_ctsi_int2_window_log_n >= CTSI_INT2_WINDOW_LOG_CAP)
        return;
    if (!dsp54_diag_core_event_observe(s, ifr_before, ifr_after, &obs))
        return;
    if (!strcmp(event_stage, "raise")) {
        g_ctsi_int2_window_event.assert_pc = obs.pc;
        g_ctsi_int2_window_event.assert_ifr = obs.ifr_before;
        g_ctsi_int2_window_event.assert_ifr_known = obs.ifr_known;
        g_ctsi_int2_window_event.assert_st1 = obs.st1;
        g_ctsi_int2_window_event.assert_idle = obs.idle;
    }
    pre_pc = g_ctsi_int2_window_event.assert_pc
           ? g_ctsi_int2_window_event.assert_pc : obs.pc;
    pre_ifr = g_ctsi_int2_window_event.assert_ifr
            ? g_ctsi_int2_window_event.assert_ifr : obs.ifr_before;
    pre_ifr_known = g_ctsi_int2_window_event.assert_pc
                 ? g_ctsi_int2_window_event.assert_ifr_known : obs.ifr_known;
    post_ifr_known = obs.ifr_known;
    if (!strcmp(event_stage, "raise"))
        post_ifr_known |= 0x0004u; /* definite INT2 input resolves its latch */
    pre_st1 = g_ctsi_int2_window_event.assert_st1;
    if (!pre_st1)
        pre_st1 = obs.st1;
    pre_idle = g_ctsi_int2_window_event.assert_pc
              ? (unsigned)g_ctsi_int2_window_event.assert_idle
              : (unsigned)obs.idle;
    post_pc = obs.pc;
    post_ifr = obs.ifr_after;
    post_st1 = obs.st1;
    post_idle = (unsigned)obs.idle;
    if (service) {
        /* c54x_interrupt_ex calls the observer immediately before committing
         * the vector and INTM bit.  Render the architectural post-state that
         * follows this callback, rather than mistaking the foreground PC for
         * the vector entry. */
        post_pc = (uint16_t)((((obs.pmst >> 7) & 0x01ffu) * 0x80u) +
                             18u * 4u);
        post_st1 = (uint16_t)(obs.st1 | ST1_INTM);
    }
    fprintf(stderr,
            "[dsp54] CTSIINT2-WINDOW #%u stage=%s event_gen=%llu "
            "value=%04x deadline=%llu qs=%u event_host=%llu event_rtc=%llu "
            "host=%llu rtc=%llu pre_pc=%04x post_pc=%04x "
            "pre_ifr=%04x post_ifr=%04x imr=%04x pre_st1=%04x "
            "post_st1=%04x pre_intm=%u post_intm=%u pre_idle=%u "
            "post_idle=%u mode=%04x desc=%04x idx=%04x limit=%04x "
            "state=%04x p03=%u event_air=%u/%u/%c air=%u/%u/%c "
            "pre_ifr_known=%04x post_ifr_known=%04x\n",
            ++g_ctsi_int2_window_log_n, event_stage,
            (unsigned long long)g_ctsi_int2_window_event.generation,
            g_ctsi_int2_window_event.value,
            (unsigned long long)g_ctsi_int2_window_event.deadline,
            (unsigned)g_ctsi_int2_window_event.qs,
            (unsigned long long)g_ctsi_int2_window_event.host,
            (unsigned long long)g_ctsi_int2_window_event.rtc,
            (unsigned long long)g_host_cycle,
            (unsigned long long)g_ctsi_tick_rtc,
            pre_pc, post_pc, pre_ifr, post_ifr, obs.imr, pre_st1, post_st1,
            (unsigned)!!(pre_st1 & ST1_INTM),
            (unsigned)!!(post_st1 & ST1_INTM), pre_idle, post_idle,
            dsp54_diag_data_peek(g_dsp, 0x00ACu), dsp54_diag_data_peek(g_dsp, 0x194Cu),
            dsp54_diag_data_peek(g_dsp, 0x19FEu), dsp54_diag_data_peek(g_dsp, 0x19FFu),
            dsp54_diag_data_peek(g_dsp, 0x195Bu), (unsigned)g_rxstream_on,
            g_ctsi_int2_window_event.frame, g_ctsi_int2_window_event.pos,
            g_ctsi_int2_window_event.burst,
            /* Trace-content only (opt-in INT2 window log): the C54x core observer
             * path carries no machine context (Phase 8-10 owns DSP observers),
             * so this reads the shared diagnostic instance. */
            dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
            dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-',
            pre_ifr_known, post_ifr_known);
    if (service)
        g_ctsi_int2_window_event.active = 0;
}

/* Defined with the epoch observer below; the frame ledger is declared before
 * that helper so the ownership record can include the model readback. */
uint16_t ctsi_epoch_port10(Dsp54MachineStamp now);

const char *ctsi_trace_compare_action(uint64_t old_deadline,
                                             uint64_t new_deadline,
                                             uint64_t now)
{
    if (!old_deadline)
        return new_deadline ? "arm" : "none";
    if (old_deadline > now) {
        if (!new_deadline)
            return "cancel";
        return new_deadline == old_deadline ? "preserve" : "replace";
    }
    return new_deadline ? "rearm_after_expiry" : "stale_expiry";
}

void ctsi_frame_ledger(const char *event, Dsp54MachineStamp now,
                              uint64_t old_deadline, uint64_t new_deadline)
{
    CobbaRfContractState rf;
    Dsp54Status st;
    uint16_t desc;
    unsigned *ledger_n;
    unsigned ledger_cap;

    /* Frame re-arms are frequent in capture mode.  Keep this strictly
     * opt-in, bounded, and off until the independent BTS is locked; no new
     * environment lookup or RF work is added to the sample path. */
    if (!g_hot_env.ctsi_ledger || !g_dsp || !dsp54_diag_rf_bts_timeline())
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (!rf.bts_locked)
        return;
    desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
    /* Most pre-serving mode-2 churn is not the acceptance frontier.  Keep a
     * small prefix for context, while reserving a full quota for descriptor
     * 0x0050 so the frame re-arm immediately surrounding PC 0x44AD cannot be
     * hidden by earlier search windows. */
    if (desc == 0x0050u) {
        ledger_n = &g_ctsi_frame_xcch_ledger_n;
        ledger_cap = 256u;
    } else {
        ledger_n = &g_ctsi_frame_ledger_n;
        ledger_cap = 32u;
    }
    if (*ledger_n >= ledger_cap)
        return;
    dsp54_diag_status(g_dsp, &st);
    fprintf(stderr,
            "[dsp54] CTSI-FRAME #%u event=%s rtc=%llu host=%llu "
            "old_deadline=%llu new_deadline=%llu raw_p10=%04x "
            "model_p10=%04x epoch_gen=%llu p0f_gen=%llu "
            "p0f_deadline=%llu p0e=%04x mode=%04x desc=%04x "
            "local=%04x/%04x/%04x/%04x event_idx=%04x event_limit=%04x "
            "state=%04x ifr=%04x imr=%04x air=%u/t3=%u/pos=%u/%c "
            "master_qs=%llu emit_qs=%llu st_ifr_known=%04x\n",
            ++g_ctsi_frame_sequence_n, event,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)old_deadline,
            (unsigned long long)new_deadline,
            (uint16_t)((now.mono_cycles / 12u) & 0xffffu),
            ctsi_epoch_port10(now),
            (unsigned long long)g_ctsi_trace_epoch_generation,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_slottimer_deadline,
            g_ctsi_port0e_last_write,
            dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu),
            dsp54_diag_data_peek(g_dsp, 0x0913u),
            dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u),
            dsp54_diag_data_peek(g_dsp, 0x0916u),
            dsp54_diag_data_peek(g_dsp, 0x19FEu),
            dsp54_diag_data_peek(g_dsp, 0x19FFu),
            dsp54_diag_data_peek(g_dsp, 0x195Bu), st.ifr, st.imr,
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs, st.ifr_known);
}

/* This state belongs solely to the opt-in CTSI epoch discriminator.  It does
 * not define a new timer: it only remembers the ROM-visible programming
 * boundaries while the existing bridge one-shot keeps its normal semantics. */

/* Opt-in register-level CTSI counter discriminator.  Unlike phase_bias_qs
 * modulo arithmetic, this retains a live count when p0E changes the terminal
 * count.  Host time advances it, p10 observes it, and p0F compares against
 * it.  No BTS state participates. */

#ifdef DSP54_TEST_HOOKS
uint64_t mad2_dsp_c54x_test_frame_roll_strict(uint64_t deadline, uint64_t now,
                                              uint64_t period)
{
    return ctsi_frame_roll_strict(deadline, now, period);
}

int mad2_dsp_c54x_test_tick_ratio_budget(uint64_t elapsed, uint64_t num,
                                         uint64_t den, uint64_t *remainder)
{
    return dsp54_tick_ratio_budget(elapsed, num, den, remainder);
}

#endif

/* Default log quotas are unchanged (32/128, boot-biased).  The opt-in
 * DSP54_CTSI_COUNTERLOG_ALL lifts them so a bounded detour-window
 * observation can capture the p0E/frame-commit/shadow timeline. */
static const char *ctsi_epoch_policy_name(void)
{
    switch (g_hot_env.ctsi_epoch_policy) {
    case 1: return "move";
    case 2: return "cancel";
    case 3: return "separate";
    default:
        if (g_hot_env.ctsi_shared_counter)
            return "shared-counter";
        if (g_hot_env.ctsi_port0f_epoch_absolute)
            return "epoch-absolute";
        if (g_hot_env.ctsi_port0f_phasebank ||
            g_hot_env.ctsi_port0f_phasebank_full)
            return "phasebank";
        if (g_hot_env.ctsi_port0f_persistent)
            return "persistent";
        if (g_hot_env.ctsi_shared_phase)
            return "shared-phase";
        if (g_hot_env.ctsi_unified)
            return "unified";
        return g_hot_env.ctsi_epoch_compare ? "epoch-compare" : "off";
    }
}

uint16_t ctsi_epoch_port10(Dsp54MachineStamp now)
{
    int64_t raw_qs = (int64_t)(now.mono_cycles / 12u);
    return (uint16_t)(raw_qs + g_ctsi_epoch.phase_bias_qs);
}

/* The legacy epoch observer uses phase_bias_qs to describe the frame-deadline
 * correction itself.  That is not the RF mapping: at the confirmed SCH edge
 * the handset-local deadline and the independently running BTS cursor give us
 * one measured affine relation.  The shared-counter candidate keeps that
 * relation separately so p0F phase targets and the frame/RX compare consume
 * the same local quarter-symbol domain. */
int64_t ctsi_shared_local_qs(Dsp54MachineStamp now)
{
    int64_t raw_qs = (int64_t)(now.mono_cycles / 12u);
    if (g_hot_env.ctsi_shared_counter && g_ctsi_epoch.shared_epoch_valid)
        return raw_qs + g_ctsi_epoch.shared_air_offset_qs;
    return raw_qs + g_ctsi_epoch.phase_bias_qs;
}

int ctsi_shared_counter_enabled(void)
{
    return g_hot_env.ctsi_shared_counter &&
           g_ctsi_epoch.shared_epoch_valid;
}

int ctsi_epoch_candidate_enabled(void)
{
    /* LB5: the nine knobs are immutable after hot_env_lazy; the OR is
     * cached there (ctsi_epoch_any). Pre-init this reads 0, exactly
     * as the uncached form did. */
    return g_hot_env.ctsi_epoch_any;
}

/* ROM6 P10 is the nine-bit P0D rollover count, not elapsed quarter-symbols.
 * Older profiles retain their independent counter/epoch discriminators. */
uint16_t ctsi_port10_return_value(Dsp54MachineStamp now)
{
    if (g_bc && dsp54_bridge_rf_counter_selected(
            g_bc->selected_image_protocol, g_bc->selected_image_protocol_valid)) {
        uint16_t rollovers = 0u;
        dsp54_rf_counter_read_rollovers(&g_bc->rf_frame_counter.counter,
                                      now.mono_cycles / 12u, &rollovers);
        return rollovers;
    }
    if (g_hot_env.ctsi_counter_block && g_ctsi_counter_block.valid)
        return (uint16_t)dsp54_ctsi_counter_value(g_bc, now);
    if (ctsi_shared_counter_enabled())
        return (uint16_t)ctsi_shared_local_qs(now);
    if (ctsi_epoch_candidate_enabled())
        return ctsi_epoch_port10(now);
    if (g_hot_env.ctsi_port10_model)
        return (uint16_t)((now.mono_cycles / 12u) & 0xffffu);
    return 0;
}

/* ROM6's P0E latch (1387/07CF/0000 bench controls, 2026-11-13) supplies the
 * firmware's negative-phase wrap; zero hid behind sign-extended LDM.
 * Other profiles and explicit diagnostic modes keep their existing rules. */
uint16_t ctsi_port0e_return_value(Dsp54MachineStamp now)
{
    uint64_t elapsed_qs;

    if (g_hot_env.ctsi_port0e_model == 1 ||
        (g_hot_env.ctsi_port0e_model == 0 && g_bc &&
         dsp54_bridge_rf_counter_selected(g_bc->selected_image_protocol,
                                         g_bc->selected_image_protocol_valid)))
        return g_ctsi_port0e_last_write;
    if (g_hot_env.ctsi_port0e_model != 2 || g_slottimer_scale <= 0)
        return 0;
    /* A reset/reinitialisation can move the emulated RTC behind the write
     * anchor.  The diagnostic countdown must not wrap through uint64_t and
     * turn that transient into a large apparent phase. */
    if (now.mono_cycles < g_ctsi_port0e_anchor_host)
        return g_ctsi_port0e_anchor_value;
    elapsed_qs = (now.mono_cycles - g_ctsi_port0e_anchor_host) /
                 (uint64_t)g_slottimer_scale;
    if (elapsed_qs >= g_ctsi_port0e_anchor_value)
        return 0;
    return (uint16_t)(g_ctsi_port0e_anchor_value - elapsed_qs);
}

/* Ports 0x13..0x15 are an unresolved ROM timing tuple.  This observer is
 * deliberately exact about provenance but deliberately inert: it neither
 * retains a write nor changes the historical zero read.  The separate quotas
 * leave a small boot prefix and retain the post-SCH lifecycle, where the
 * proposed CTSI relationship is actually tested. */
void ctsi_port1315_trace(Dsp54MachineStamp now, int is_write, uint16_t pa,
                                uint16_t value)
{
    CobbaRfContractState rf;
    Dsp54Status st;
    unsigned *quota;
    unsigned cap;
    uint16_t mode, desc, found, idx, limit, state;
    uint16_t raw_p10, epoch_p10, port10_rv;

    hot_env_lazy();
    if (!g_hot_env.ctsi_port1315_trace || !g_dsp)
        return;

    dsp54_diag_rf_contract_state(&rf);
    if (g_hot_env.ctsi_int2_window_on &&
        (rf.frame < g_hot_env.ctsi_int2_window_lo ||
         rf.frame > g_hot_env.ctsi_int2_window_hi))
        return;
    if (is_write)
        quota = rf.bts_locked ? &g_ctsi_port1315_write_n
                              : &g_ctsi_port1315_write_prelock_n;
    else
        quota = rf.bts_locked ? &g_ctsi_port1315_trace_n
                              : &g_ctsi_port1315_prelock_n;
    cap = rf.bts_locked ? 256u : 16u;
    if (*quota >= cap)
        return;

    memset(&st, 0, sizeof st);
    dsp54_diag_status(g_dsp, &st);
    mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
    desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
    found = dsp54_diag_data_peek(g_dsp, 0x1949u);
    idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
    limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
    state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
    raw_p10 = (uint16_t)((now.mono_cycles / 12u) & 0xffffu);
    epoch_p10 = ctsi_epoch_port10(now);
    port10_rv = ctsi_port10_return_value(now);

    fprintf(stderr,
            "[dsp54] CTSI-PORT1315-%s #%u p%02x=%04x rtc=%llu host=%llu "
            "dsp=%llu pc=%04x image=live mode=%04x desc=%04x "
            "found=%04x idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
            "op02_17ad=%04x p10raw=%04x p10epoch=%04x p10rv=%04x "
            "p0e_last=%04x p0f_last=%04x p0f_gen=%llu p0f_deadline=%llu "
            "p0f_qs=%u framelen=%04x fcch=%u/%u det=%u scharm=%u lock=%u "
            "air=%u/t3=%u/pos=%u/%c master_qs=%llu emit_qs=%llu\n",
            is_write ? "WR" : "RD", ++*quota, pa, value,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.dsp_steps, st.pc,
            mode, desc, found, idx, limit, state,
            dsp54_diag_data_peek(g_dsp, 0x0913u),
            dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u),
            dsp54_diag_data_peek(g_dsp, 0x0916u),
            dsp54_diag_data_peek(g_dsp, 0x17ADu),
            raw_p10, epoch_p10, port10_rv,
            g_ctsi_port0e_last_write, g_ctsi_port0f_last_write,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_slottimer_deadline,
            (unsigned)g_slottimer_qs, g_slottimer_framelen,
            rf.last_fcch_valid, rf.fcch_reference_valid,
            rf.detector_synced, rf.sch_capture_armed, rf.bts_locked,
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs);
}

void ctsi_epoch_log(const char *event, Dsp54MachineStamp now,
                           uint64_t old_ft_next, uint64_t new_ft_next,
                           uint64_t old_deadline, uint64_t new_deadline,
                           int64_t delta_qs)
{
    CobbaRfContractState rf;
    uint16_t mode, desc;
    uint16_t raw_p10 = (uint16_t)((now.mono_cycles / 12u) & 0xffffu);

    if (!g_hot_env.ctsi_epoch_trace || !ctsi_epoch_candidate_enabled() ||
        g_ctsi_epoch.log_n >= g_hot_env.ctsi_epoch_trace_max)
        return;
    dsp54_diag_rf_contract_state(&rf);
    /* Keep a tiny boot prefix for provenance, then preserve this bounded
     * ledger for the acquired lifecycle.  A rebase is the discriminator's
     * decisive record, so it is never suppressed merely for being pre-lock. */
    if (strncmp(event, "rebase", 6) != 0 && !rf.bts_locked &&
        g_ctsi_epoch.log_n >= 8u)
        return;
    mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
    desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
    fprintf(stderr,
            "[dsp54] CTSI-EPOCH #%u event=%s policy=%s rtc=%llu "
            "raw_p10=%04x epoch_p10=%04x bias_qs=%lld p0e=%04x "
            "p0f_gen=%llu p0f=%04x armed=%u old_ft_next=%llu new_ft_next=%llu "
            "old_p0f_deadline=%llu new_p0f_deadline=%llu delta_qs=%lld "
            "mode=%04x desc=%04x master_qs=%llu bts_phase=%u\n",
            ++g_ctsi_epoch.log_n, event, ctsi_epoch_policy_name(),
            (unsigned long long)now.mono_cycles, raw_p10,
            ctsi_epoch_port10(now), (long long)g_ctsi_epoch.phase_bias_qs,
            g_ctsi_epoch.p0e_last,
            (unsigned long long)g_ctsi_epoch.p0f_generation,
            g_ctsi_epoch.p0f_last, (unsigned)g_ctsi_epoch.p0f_armed,
            (unsigned long long)old_ft_next, (unsigned long long)new_ft_next,
            (unsigned long long)old_deadline, (unsigned long long)new_deadline,
            (long long)delta_qs, mode, desc,
            (unsigned long long)rf.master_qs, rf.bts_phase_qs);
}

/* Opt-in local CTSI frame compare.  ``ft_next`` below is reused for 32-qs
 * FIFO blocks while RX is open, so it cannot by itself represent the
 * free-running 5000-qs local frame epoch. */

void ctsi_epoch_reset(void)
{
    memset(&g_ctsi_epoch, 0, sizeof g_ctsi_epoch);
    memset(&g_ctsi_counter_block, 0, sizeof g_ctsi_counter_block);
    if (dsp54_bridge_active_ctx())
        memset(&dsp54_bridge_active_ctx()->ctsi_p0f_phasebank, 0,
               sizeof dsp54_bridge_active_ctx()->ctsi_p0f_phasebank);
    if (dsp54_bridge_active_ctx())
        dsp54_bridge_active_ctx()->ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_OFF;
    dsp54_diag_ctsi_install_reset();
    dsp54_rf_refill_trace_reset();
    /* Preserve the retired serving-bank bytes only for snapshot layout
     * compatibility; they no longer participate in timing decisions. */
    if (dsp54_bridge_active_ctx())
        memset(&dsp54_bridge_active_ctx()->ctsi_serving_bank, 0,
               sizeof dsp54_bridge_active_ctx()->ctsi_serving_bank);
    if (dsp54_bridge_active_ctx())
        memset(&dsp54_bridge_active_ctx()->ctsi_install_boundary, 0,
               sizeof dsp54_bridge_active_ctx()->ctsi_install_boundary);
    g_ctsi_port10_latch_valid = 0;
    g_ctsi_port10_latched_value = 0;
    g_ctsi_port10_latched_rtc = 0;
    g_ctsi_port0e_shadow_pending = 0;
    g_ctsi_port0e_shadow_value = 0;
    g_ctsi_port0e_shadow_edges = 0;
    g_ctsi_port0e_shadow_generation = 0;
    g_ctsi_port0f_script_prev = 0;
    g_ctsi_port0f_script_valid = 0;
    g_ctsi_port0f_script_seq = 0;
    g_ctsi_trace_epoch_generation = 0;
    g_ctsi_free_frame_valid = 0;
    g_ctsi_free_frame_next = 0;
    g_ctsi_free_frame_generation = 0;
    /* The typed CTSI provider is part of the reset domain too.  Retiring only
     * the legacy observer bank would leave a stale scheduler clock usable. */
    if (g_bc)
        memset(&g_bc->counter, 0, sizeof g_bc->counter);
    g_bc->tx_frame_epoch_valid = 0;
    g_bc->tx_frame_epoch_next = 0;
    g_bc->tx_frame_epoch_generation = 0;
    g_bc->tx_frame_epoch_phase_qs = 0;
    g_ctsi_shadow_pending = 0;
    g_ctsi_shadow_value = 0;
    g_ctsi_shadow_program_generation = 0;
    g_ctsi_shadow_program_epoch = 0;
    g_ctsi_shadow_program_host = 0;
    g_ctsi_shadow_bank_generation = 0;
    g_ctsi_shadow_active_generation = 0;
    g_ctsi_shadow_program_n = 0;
    g_ctsi_shadow_commit_n = 0;
}

/* This flag belongs to a deliberately narrow executor probe.  A real
 * SCH-derived rephase has occurred, so later closed-RX handling must not
 * silently discard that phase and recreate it from host "now".  It does not
 * imply an interpretation of port 0x0F or of a complete CTSI event bank. */

/* Return the first deadline strictly after `now`, measured from the prior
 * absolute deadline.  In particular, this is intentionally not
 * `now + period`: host/DSP service latency must not define CTSI phase. */
uint64_t ctsi_frame_roll_strict(uint64_t deadline, uint64_t now,
                                       uint64_t period)
{
    /* First deadline strictly after `now`, measured from the prior absolute
     * deadline.  Saturates at UINT64_MAX ("no representable future edge",
     * matching the DspOps idle convention) instead of wrapping past the top
     * of the time domain -- a wrap would re-enter the past and violate the
     * strictly-after contract.  The time domain is host rtc_mono cycles,
     * which cannot reach the saturation region in any real run. */
    uint64_t elapsed, k;

    if (!period || deadline > now)
        return deadline;
    elapsed = now - deadline;
    k = elapsed / period + 1u;
    if (k > (UINT64_MAX - deadline) / period)
        return UINT64_MAX;
    return deadline + k * period;
}

uint64_t ctsi_free_frame_period_cycles(void)
{
    /* GSM's nominal local frame is 5000 quarter-symbols.  Keep this probe
     * independent of the bridge's live port-0E retunes: those are precisely
     * the other event/capture surfaces under investigation. */
    long scale = g_slottimer_scale > 0 ? g_slottimer_scale : 12;
    return 5000u * (uint64_t)scale;
}

static void ctsi_tx_frame_epoch_seed(Dsp54MachineStamp now, uint64_t target_qs)
{
    uint64_t scale;

    if (!g_hot_env.ctsi_freeframe || !target_qs)
        return;
    scale = g_slottimer_scale > 0 ? (uint64_t)g_slottimer_scale : 12u;
    if (target_qs > UINT64_MAX / scale)
        return;
    g_bc->tx_frame_epoch_next = target_qs * scale;
    g_bc->tx_frame_epoch_phase_qs = (uint32_t)(target_qs % 5000u);
    g_bc->tx_frame_epoch_valid = 1;
    ++g_bc->tx_frame_epoch_generation;
    if (dsp54_diag_ctsi_freeframe_admit())
        fprintf(stderr,
                "[dsp54] CTSI-TX-FRAME seed source=sch-p29 host=%llu "
                "target_qs=%llu frame_next=%llu period=%llu phase_qs=%llu "
                "gen=%u\n",
                (unsigned long long)now.mono_cycles,
                (unsigned long long)target_qs,
                (unsigned long long)g_bc->tx_frame_epoch_next,
                (unsigned long long)ctsi_free_frame_period_cycles(),
                (unsigned long long)g_bc->tx_frame_epoch_phase_qs,
                g_bc->tx_frame_epoch_generation);
}

/* Keep the TX frame comparator on its own local epoch.  The normal frame
 * executor reuses g_frame_tick_next for the 32-qs RX FIFO while P03 is open,
 * so that deadline is not a stable source for a native TX schedule.  This
 * probe is intentionally opt-in: only the validated SCH/P29 commit below
 * seeds the copy, and subsequent calls merely roll it by whole 5000-qs
 * periods.  In particular, no P10/P0E readback or counter write participates
 * in the phase mapping. */
int ctsi_tx_frame_epoch_advance(Dsp54MachineStamp now)
{
    uint64_t period, old_next, next;

    if (!g_hot_env.ctsi_freeframe ||
        !g_bc->tx_frame_epoch_valid)
        return 0;
    period = ctsi_free_frame_period_cycles();
    if (!period)
        return 0;
    old_next = g_bc->tx_frame_epoch_next;
    if (!old_next)
        return 0;
    next = ctsi_frame_roll_strict(old_next, now.mono_cycles, period);
    if (next != old_next) {
        g_bc->tx_frame_epoch_next = next;
        ++g_bc->tx_frame_epoch_generation;
        if (dsp54_diag_ctsi_freeframe_admit())
            fprintf(stderr,
                    "[dsp54] CTSI-TX-FRAME roll gen=%u host=%llu "
                    "old=%llu next=%llu period=%llu phase_qs=%llu\n",
                    g_bc->tx_frame_epoch_generation,
                    (unsigned long long)now.mono_cycles,
                    (unsigned long long)old_next,
                    (unsigned long long)next,
                    (unsigned long long)period,
                    (unsigned long long)g_bc->tx_frame_epoch_phase_qs);
    }
    return 1;
}

/* P0E is a reload-period register: changing one long CTSI period to another
 * does not restart the active count.  Crossing between the long CTSI compare
 * and the 32-qs COBBA FIFO producer is a real clock-source change and does
 * require a fresh producer deadline. */
int ctsi_frame_clock_domain_changed(uint64_t old_period,
                                    uint64_t new_period,
                                    uint64_t cycles_per_qs)
{
    uint64_t block_period;

    if (!old_period || !new_period || !cycles_per_qs)
        return 0;
    block_period = 32u * cycles_per_qs;
    return (old_period <= block_period) != (new_period <= block_period);
}

/* Long-frame INT0 delivery (settled 2026-10-08; supersedes F1's RX gate).
 * The compare ticks for L1 timekeeping with RX closed: the fw scheduler is
 * calibrated on it (clean pre/post-F1 A/B on one tree: post-F1 suppresses a
 * 702-long rx=0 run from boot@144k host, drifts RX phase 656 qs by 60M
 * steps, and the fw misses call/cipher SDCCH blocks -- 6x identical SABM,
 * zero native D2M, MT-SMS stuck at wait-cipher-complete; pre-F1 progresses
 * to TRAFFIC-SVC/sms-complete). RX-window timing cannot fix it: the fw
 * itself closes RX per burst (DSP 44be, both runs identical), so no
 * faithful RX-open signal exists through SDCCH gaps. Delivery-side
 * run-length/recency discrimination is likewise impossible (MT-early needs
 * 702-run longs; the 3210 wedge is 38 -- the runs overlap with no
 * bridge-observable separator).
 * The wedge's actual separator is McBSP ownership: vec16 (0x3204) and vec20
 * (0x3416, the McBSP0 codec frame) share the 33B4 FIR engine, which has no
 * ownership check; the 38 strays re-enter it while tone-armed (vec20 runs
 * 47x around one stray; SPC0 RRST=1 frozen from 250678233 DSP steps) and
 * march cursor [0xB1] 0x1ca2->0x1f02 into the ISR stack (tones dead,
 * serving 80->02). The tick therefore withholds only longs with RX closed
 * AND a McBSP0 codec transfer in flight (ctsi_frame_serial_hold, SPC0
 * RRST); idle-serial longs always tick. P03 gates the FIFO producer and
 * the short 32-qs edge only. */
int ctsi_frame_terminal_deliverable(uint64_t period,
                                    int rx_enabled,
                                    uint64_t cycles_per_qs)
{
    if (!period || !cycles_per_qs)
        return 0;
    return period > 32u * cycles_per_qs || rx_enabled;
}

/* A falling P03 edge completes the finite 0834 receive profile.  When the
 * active compare is the selected phase-bank 01F4 terminal, the frame-source
 * interrupt remains masked until the next P03 rising edge. */
int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                             uint16_t active_port0f_value,
                             int active_phasebank)
{
    return port4_latch == 0x0834u &&
           active_port0f_value == 0x01F4u && active_phasebank;
}

/* RX stream/producer state is declared before the INT0 ownership helper so
 * the helper can report the physical gate without touching the sample path. */

/* Deliver one INT0 edge with an explicit producer label.  The default path
 * remains a direct host interrupt; the bounded ledger records host-side
 * producer and timing metadata only.  same_host_edge marks another producer
 * delivery at the same host cycle; this trace does not inspect DSP IFR or
 * infer interrupt coalescing. */
void ctsi_int0_deliver(Dsp54MachineStamp now, const char *source,
                              uint64_t events)
{
    static uint64_t last_host;
    static unsigned same_host;
    static unsigned trace_n;
    int same_host_edge;
    const char *trace_source;

    hot_env_lazy();
    if (!g_hot_env.ctsi_int0_source_trace || !g_dsp || trace_n >= 4096u) {
        dsp54_bridge_interrupt(g_bc, 16);
        return;
    }
    if (g_host_cycle < g_hot_env.ctsi_int0_source_trace_after) {
        dsp54_bridge_interrupt(g_bc, 16);
        return;
    }
    /* Keep the source label visible even when multiple producers deliver on
     * the same host edge; this observer cannot tell whether C54x IFR coalesced
     * an earlier request. */
    trace_source = source && *source ? source : "unknown";
    same_host_edge = last_host == g_host_cycle && same_host != 0;
    if (same_host_edge)
        ++same_host;
    else {
        last_host = g_host_cycle;
        same_host = 1;
    }

    /* Count before entering the core because interrupt service can re-enter
     * the bridge; counting afterward would not bound recursive source rows. */
    ++trace_n;
    dsp54_bridge_interrupt(g_bc, 16);
    fprintf(stderr,
            "[dsp54] INT0-SOURCE source=%s same_host_edge=%u events=%llu "
            "host=%llu rtc=%llu rx=%u "
            "rf_block_next=%llu frame_snapshot=%llu\n",
            trace_source, (unsigned)same_host_edge,
            (unsigned long long)events,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.mono_cycles,
            (unsigned)g_rxstream_on,
            (unsigned long long)g_rf_block_next,
            (unsigned long long)g_ctsi_epoch.ft_next_snapshot);
}

/* Definitions live below the port/trace helpers; keep the async producer
 * helper above the frame executor without relying on implicit declarations. */

/* P03 is the physical RX/FIFO enable.  Before the first SCH-derived local
 * CTSI rephase, acquisition normally retains the shared executor.  The exact
 * P04/P0F deferred-hunt terminal advances the external FCCH transaction to
 * REFINEMENT, which is also a valid local CTSI origin for its independent
 * 32-qs producer.  Neither CTSI nor COBBA can inspect the resident's
 * mode/descriptor DARAM, so those cells must not participate in this
 * decision.  The explicit async knob remains only as a diagnostic force. */
static int ctsi_rx_block_async_contract(int clock_enabled,
                                        int diagnostic_force,
                                        int rx_enabled,
                                        int rf_enabled,
                                        int local_epoch_valid,
                                        int deadline_armed)
{
    return clock_enabled && rx_enabled && rf_enabled &&
           deadline_armed &&
           (local_epoch_valid || diagnostic_force);
}

/* P04=0032 is the repeatedly observed measurement-scan profile. Those P03
 * windows advance on the programmed shared CTSI cadence; treating every open
 * P03 as a 32-qs capture compressed a full scan from about 134M to 19M MCU
 * steps. Initial hunt/capture runs before the first P04 write, and the known
 * 0834/0299 capture profiles retain a 32-qs terminal after the active shared
 * deadline matures. The acquisition P29 transaction remains on the shared
 * compare until its shadow-bank commit below. */
static int ctsi_rx_short_block_profile(uint16_t port4_latch,
                                       int p29_transaction_pending)
{
    return port4_latch != 0x0032u && !p29_transaction_pending;
}

/* The completed scan-to-hunt transaction is externally unique: P04=3A98,
 * active P0F=3A98 in the non-phase bank, then P03 assertion.  It first waits
 * on that programmed long compare; expiry transfers the still-open hunt to
 * the independent 32-qs producer.  P04 alone is deliberately insufficient. */
static int ctsi_rx_deferred_block_profile(uint16_t port4_latch,
                                          uint16_t active_port0f_value,
                                          int active_phasebank,
                                          int p29_transaction_pending)
{
    return port4_latch == 0x3A98u &&
           active_port0f_value == 0x3A98u &&
           !active_phasebank && !p29_transaction_pending;
}

/* A short terminal and an immediate independent producer are separate CTSI
 * contracts. P04=0834 is shared by both: active phase-bank P0F=01F4 starts
 * serving-measurement blocks immediately, while absolute P0F=3A98 retains the
 * already-running shared deadline before the first SCH block. P04=0299 and
 * the pre-P04 hunt own the immediate producer; other control scripts fail
 * closed. Every input is an external port/bank latch. */
static int ctsi_rx_immediate_block_profile(uint16_t port4_latch,
                                           int p29_transaction_pending,
                                           uint16_t active_port0f_value,
                                           int active_phasebank)
{
    if (p29_transaction_pending)
        return 0;
    if (port4_latch == 0u || port4_latch == 0x0299u)
        return 1;
    return port4_latch == 0x0834u &&
           active_port0f_value == 0x01F4u && active_phasebank;
}

int ctsi_rx_short_block_profile_active(void)
{
    return ctsi_rx_short_block_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u);
}

int ctsi_rx_deferred_block_profile_active(void)
{
    return ctsi_rx_deferred_block_profile(
        g_port4_latch, g_bc->ctsi_port0f_active_value,
        g_bc->ctsi_port0f_active_phasebank != 0u,
        g_bc->fcch_epoch_p29_stage != 0u);
}

int ctsi_rx_immediate_block_profile_active(void)
{
    return ctsi_rx_immediate_block_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u,
        g_bc->ctsi_port0f_active_value,
        g_bc->ctsi_port0f_active_phasebank != 0u);
}

/* P04=0032 selects the untimed power-scan producer. Read the live latch so
 * the P03-close reset (which zeroes the latch with no replacing P04 write)
 * ends scan production on the same edge the trace observes. */
int ctsi_rx_scan_block_profile_active(void)
{
    return g_port4_latch == 0x0032u;
}

/* NSK/NSB pre-P04 search dwell: the MCU search tunes each ARFCN with a
 * direct pa31/32 walk and never completes the pa31->32->04 triplet, so the
 * P04 timing latch stays consumed (0) after the first P03 close. Armed only
 * on these models with a programmed, unlocked tune; timing-latch owners
 * (scan/short/deferred/immediate/terminal) keep their nonzero latches. */
static int ctsi_search_dwell_model_gated(void)
{
    unsigned model;
    if (!g_bc)
        return 0;
    model = (unsigned)g_bc->tick_svc.radio.rf_synth_model;
    return model == (unsigned)RF_SYNTH_NSK ||
           model == (unsigned)RF_SYNTH_NSB;
}

int ctsi_rx_search_dwell_profile_active(int bts_locked, uint16_t synth_arfcn)
{
    if (!ctsi_search_dwell_model_gated())
        return 0;
    if (g_port4_latch != 0u)
        return 0;
    if (bts_locked)
        return 0;
    return synth_arfcn != 0xFFFFu;
}

/* Serving-cell audibility: the dwell is on the BTS camped carrier and the
 * cell-table level for it clears the observer noise floor. */
int ctsi_rx_search_audible_dwell_active(uint16_t channel, uint16_t camped_arfcn,
                                        const CobbaRadio *radio, int noise_dbm)
{
    int i;
    if (!ctsi_search_dwell_model_gated())
        return 0;
    if (!radio || channel != camped_arfcn)
        return 0;
    for (i = 0; i < radio->ncells; ++i) {
        if (radio->cell_arfcn[i] == channel)
            return radio->cell_dbm[i] > noise_dbm;
    }
    return 0;
}

/* Search channel walk: consecutive-deduped unlocked tunes, newest at
 * hist_n - 1 modulo the window. The count itself is monotonic. */
void ctsi_search_dwell_record_tune(struct Dsp54BridgeCtx *bc,
                                   uint16_t channel)
{
    uint32_t n;
    if (!bc)
        return;
    n = bc->search_dwell_hist_n;
    if (n > 0u &&
        bc->search_dwell_hist[(n - 1u) % SEARCH_DWELL_HIST_N] == channel)
        return;
    bc->search_dwell_hist[n % SEARCH_DWELL_HIST_N] = channel;
    bc->search_dwell_hist_n = n + 1u;
}

/* Out-of-sequence verify revisit: the current tune already sits in the walk
 * window behind the newest entry, so this dwell re-enters a ranked channel
 * rather than extending the sweep. */
int ctsi_rx_search_verify_dwell_active(uint16_t synth_arfcn)
{
    uint16_t channel;
    uint32_t n, window, k;
    if (!ctsi_search_dwell_model_gated())
        return 0;
    channel = synth_arfcn;
    if (channel == 0xFFFFu)
        return 0;
    n = g_bc->search_dwell_hist_n;
    window = n < SEARCH_DWELL_HIST_N ? n : SEARCH_DWELL_HIST_N;
    for (k = 1u; k < window; ++k) {
        if (g_bc->search_dwell_hist[(n - 1u - k) % SEARCH_DWELL_HIST_N] ==
            channel)
            return 1;
    }
    return 0;
}

/* SCH-capture terminal: P04=0834 with a phase-bank compare while an FCCH P29
 * transaction is in flight (observed: P0F=03e8 with mode=000a/desc=0040).
 * Production is the live 32-qs service the tick already provides; naming it
 * keeps the unknown-profile halt off the hunt's own terminal.  P0F=01F4 under
 * the same latches belongs to the serving-measurement immediate profile once
 * the P29 transaction settles, so it is excluded here. */
static int ctsi_rx_sch_terminal_profile(uint16_t port4_latch,
                                        int p29_transaction_pending,
                                        uint16_t active_port0f_value,
                                        int active_phasebank)
{
    if (!p29_transaction_pending)
        return 0;
    if (port4_latch != 0x0834u || !active_phasebank)
        return 0;
    return active_port0f_value != 0x01F4u;
}

int ctsi_rx_sch_terminal_profile_active(void)
{
    return ctsi_rx_sch_terminal_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u,
        g_bc->ctsi_port0f_active_value,
        g_bc->ctsi_port0f_active_phasebank != 0u);
}

/* Coverage over the four RX producers.  Anything this rejects is a profile
 * the bridge has no model for: the tick would silently serve live air (or a
 * stale scan) and swallow the edge.  The unknown-profile halt below fires on
 * exactly this predicate. */
int ctsi_rx_profile_known(void)
{
    if (ctsi_rx_scan_block_profile_active())
        return 1;
    if (ctsi_rx_short_block_profile_active())
        return 1;
    if (ctsi_rx_deferred_block_profile_active())
        return 1;
    if (ctsi_rx_immediate_block_profile_active())
        return 1;
    if (ctsi_rx_sch_terminal_profile_active())
        return 1;
    return 0;
}

/* Default-off unknown-profile catcher.  When DSP54_UNKNOWN_PROFILE_HALT is
 * set, a P04/P0F programming that matches no known profile dumps the full
 * external transaction plus the resident RF-window intent (mode/descriptor)
 * and stops the run with a fault exit instead of swallowing the edge. */
static int unknown_profile_halt_init;
static int unknown_profile_halt_on;
static int unknown_profile_halt_fired;
#ifdef DSP54_TEST_HOOKS
static int unknown_profile_halt_return_for_test;

void mad2_dsp_c54x_test_unknown_profile_halt(int return_instead_of_exit,
                                             int reset_fired)
{
    unknown_profile_halt_return_for_test = return_instead_of_exit != 0;
    if (reset_fired)
        unknown_profile_halt_fired = 0;
}
#endif

int ctsi_unknown_profile_halt_armed(void)
{
    if (!unknown_profile_halt_init) {
        unknown_profile_halt_init = 1;
        {
            const char *e = getenv("DSP54_UNKNOWN_PROFILE_HALT");
            if (e && *e)
                unknown_profile_halt_on = 1;
        }
    }
    return unknown_profile_halt_on;
}

void ctsi_unknown_profile_halt(Dsp54MachineStamp now, const char *trigger,
                               uint16_t written)
{
    uint16_t mode = 0u, desc = 0u, count = 0u, b1 = 0u;
    int seen = 0;
    if (unknown_profile_halt_fired)
        return;
    unknown_profile_halt_fired = 1;
    seen = rf_window_core_state(&mode, &desc, &count, &b1);
    fprintf(stderr,
            "[dsp54] UNKNOWN-PROFILE-HALT trigger=%s written=%04x "
            "host=%llu rtc=%llu dsp=%llu "
            "p03=%04x p04=%04x p0f=%04x/%04x bank=%u/%u "
            "p29=sweep:%04x/image:%04x/capture:%04x "
            "counter=%u/%u deadline=%llu "
            "mode=%04x desc=%04x count=%04x b1=%04x seen=%d\n",
            trigger ? trigger : "-",
            written,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)now.dsp_steps,
            g_port3_latch, g_port4_latch,
            g_bc->ctsi_port0f_active_value,
            g_ctsi_port0f_last_write,
            (unsigned)g_bc->ctsi_port0f_active_phasebank,
            (unsigned)g_bc->ctsi_port0f_phasebank_selected,
            g_bc->ctsi_p29_sweep_state,
            g_bc->ctsi_p29_image_state,
            g_bc->capture_p29_stage,
            g_ctsi_counter_block.count, g_ctsi_counter_block.period,
            (unsigned long long)g_rf_block_next,
            mode, desc, count, b1, seen);
    fflush(stderr);
#ifdef DSP54_TEST_HOOKS
    if (unknown_profile_halt_return_for_test)
        return;
#endif
    exit(1);
}

int ctsi_fcch_sweep_origin(uint64_t close_qs, int sweep_complete,
                           uint64_t *origin_qs)
{
    const uint64_t frame_qs = 5000u;
    uint64_t origin;
    unsigned guard;

    if (!origin_qs || !close_qs || !sweep_complete)
        return 0;
    origin = close_qs - close_qs % frame_qs;
    /* The +52-frame SCH capture schedule below is defined from an FCCH
     * frame: origin phases (frame mod 51) 0/10/20/30/40 land the target on
     * SCH frames 1/11/21/31/41, the same lattice gsm_ts0_sched transmits.
     * A hunt close that lands off the FCCH grid (the DSP closes when its
     * own refinement loop finishes, not necessarily on a burst) would aim
     * the capture at a non-SCH frame, so the serving burst never arrives
     * and the epoch strands at READY.  Resolve the origin back to the
     * FCCH frame the refinement keyed on: the most recent FCCH frame at
     * or before the close.  A close already on an FCCH frame is unchanged.
     * Fail closed at the air epoch (never underflow to a wrapped origin). */
    guard = 0u;
    while (origin >= frame_qs && guard < 64u &&
           (unsigned)((origin / frame_qs) % 51u) % 10u != 0u) {
        origin -= frame_qs;
        ++guard;
    }
    if (!origin)
        return 0;
    *origin_qs = origin;
    return 1;
}

/* P03.8 is the receiver-transfer active latch.  The terminal receive event
 * is the active compare programmed with raw P0F=0ED8; its expiry is the
 * external ASIC completion edge that drops transfer-active before raising
 * the receiver interrupt.  Acquisition reaches this compare before the
 * SCH-derived phase epoch exists, so its relative-bank form is admitted only
 * while the external receiver gate is open.  Closed-gate acquisition scans
 * program the same raw word without owning a receiver transfer. */
uint16_t ctsi_p03_compare_completion(uint16_t port3_latch,
                                     uint16_t active_port0f_value,
                                     int active_phasebank)
{
    if (active_port0f_value == 0x0ED8u &&
        (active_phasebank || (port3_latch & 0x0001u)))
        port3_latch &= (uint16_t)~0x0100u;
    return port3_latch;
}

/* A complete FCCH search window closes inside the detected local GSM frame.
 * The immediate SCH is already too close for the resident control path; the
 * matching capture is one 51-frame multiframe later, at the CTSI capture edge
 * (32 qs). This is relative elapsed local time only. */
static uint64_t ctsi_fcch_sch_target_qs(uint64_t origin_qs)
{
    return origin_qs + 52u * 5000u + 32u;
}

static uint64_t ctsi_sch_serving_target_qs(uint64_t origin_qs)
{
    return ctsi_fcch_sch_target_qs(origin_qs) + 51u * 5000u;
}

/* The hunt-completion origin feeds a fixed +103-frame capture/serve
 * schedule (one 51-multiframe to the SCH capture, another to serving).
 * A resident that runs its SCH transaction after that horizon (observed:
 * the 8810 runs its 0834 SCH transaction ~160 frames after the 0884 hunt
 * arm, after intervening 0299 measurements and 0834 captures) can never
 * commit from the stored origin: the serving target lies in the past and
 * every retry refuses the same way, stranding the epoch at READY.
 * Staleness is a pure function of the stored origin and live handset
 * time; no descriptor, DSP PC/RAM or BTS cursor participates. */
int ctsi_fcch_origin_stale(uint64_t origin_qs, uint64_t now_qs)
{
    if (!origin_qs)
        return 0;
    return ctsi_sch_serving_target_qs(origin_qs) <= now_qs;
}

/* P29's low bits and bit 12 come from handset calibration arithmetic, not
 * a timer phase or command opcode (6130's hunt continues with bit 12
 * clear), so bit 12 selects nothing on any word. Track the externally
 * visible transaction on order alone: a valid-profile closed-gate setup
 * followed by two open-gate updates. */
static int ctsi_p29_transaction_advance(uint16_t *stage, uint16_t value,
                                 int p03_enabled, int profile_valid)
{
    (void)value;
    if (!stage)
        return 0;
    if (!profile_valid) {
        *stage = 0u;
        return 0;
    }
    if (!p03_enabled) {
        *stage = 1u;
        return 0;
    }
    if (*stage == 1u) {
        *stage = 2u;
        return 0;
    }
    if (*stage == 2u) {
        *stage = 0u;
        return 1;
    }
    return 0;
}

/* P04=0834 publishes the acquisition/SCH receive profile. Admit only its
 * complete external transaction; no resident state or network cursor enters
 * the decision, and calibration values do not select the capture edge. */
int ctsi_fcch_p29_sequence_advance(uint16_t *sequence_stage,
                                   uint16_t value, int p03_enabled,
                                   uint16_t port4_latch)
{
    return ctsi_p29_transaction_advance(sequence_stage, value, p03_enabled,
                                         port4_latch == 0x0834u);
}

/* P04/P29 expose finite receive-image transactions before a dedicated
 * assignment exists. Both receive profiles share the ordering contract;
 * missing setup, scan profiles and low-bit-12 traffic writes fail closed. */
int ctsi_capture_p29_sequence_advance(uint16_t *sequence_stage,
                                      uint16_t value, int p03_enabled,
                                      uint16_t port4_latch)
{
    return ctsi_p29_transaction_advance(sequence_stage, value, p03_enabled,
                                         port4_latch == 0x0299u ||
                                         port4_latch == 0x0834u);
}

/* Called at the receiver-gate falling edge. The retained refinement compare
 * owns completion, not the final numerical gain value written to P29.
 * READY retains the latest completed window until its P29 transaction commits;
 * another completed refinement may replace that pending origin. */
int ctsi_fcch_refinement_complete(uint16_t epoch_stage, uint16_t p04,
                                   uint16_t active_p0f, int phasebank)
{
    return (epoch_stage == FCCH_EPOCH_REFINEMENT ||
            epoch_stage == FCCH_EPOCH_READY) &&
           p04 != 0x3A98u && p04 != 0x0032u &&
           active_p0f == 0x3A98u && !phasebank;
}

/* A full measurement sweep is distinct from the short finite-image P29
 * transaction above.  The external words walk a phase window down from
 * 0x13FD to the 5,000-qs frame boundary (0x138D here), then back upward.  A
 * falling P03 edge before the normal trailing 101F/1031 pair commits that
 * sweep and transfers the timer from the receive compare bank to the frame
 * source.  Accepted turns at 138D and reaches 13EC; the de-oracled path turns
 * at 139C and reaches 13FD.  Both are coherent refinement terminals, while an
 * ordinary image continues into the low trailing pair and clears completion
 * before P03 falls.  Pack direction plus the last 14-bit port word in one
 * hardware state cell; no profile label, resident PC/RAM or radio timeline
 * participates. */
#define CTSI_P29_SWEEP_DESC     0x8000u
#define CTSI_P29_SWEEP_ASC      0x4000u
#define CTSI_P29_SWEEP_WORDMASK 0x3FFFu
#define CTSI_P29_SWEEP_COMPLETE 0xFFFFu

int ctsi_measurement_p29_sweep_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    uint16_t state, last;

    if (!sequence_state)
        return 0;
    (void)port4_latch;
    state = *sequence_state;
    if (!p03_enabled) {
        *sequence_state = 0u;
        return 0;
    }
    if (state == CTSI_P29_SWEEP_COMPLETE) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 0u) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 1u) {
        *sequence_state = value == 0x100Du ? 2u
                        : value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 2u) {
        *sequence_state = value == 0x13FDu
                        ? (uint16_t)(CTSI_P29_SWEEP_DESC | value) : 0u;
        return 0;
    }
    last = state & CTSI_P29_SWEEP_WORDMASK;
    if (state & CTSI_P29_SWEEP_DESC) {
        if (value >= 0x138Du && value < last) {
            *sequence_state = (uint16_t)(CTSI_P29_SWEEP_DESC | value);
            return 0;
        }
        if (last <= 0x139Cu && value > last && value <= 0x13FDu) {
            *sequence_state = (uint16_t)(CTSI_P29_SWEEP_ASC | value);
            if (value >= 0x13ECu) {
                *sequence_state = CTSI_P29_SWEEP_COMPLETE;
                return 1;
            }
            return 0;
        }
        *sequence_state = 0u;
        return 0;
    }
    if ((state & CTSI_P29_SWEEP_ASC) && value > last && value <= 0x13FDu) {
        if (value >= 0x13ECu) {
            *sequence_state = CTSI_P29_SWEEP_COMPLETE;
            return 1;
        }
        *sequence_state = (uint16_t)(CTSI_P29_SWEEP_ASC | value);
        return 0;
    }
    *sequence_state = 0u;
    return 0;
}

int ctsi_measurement_p29_sweep_complete(uint16_t sequence_state)
{
    return sequence_state == CTSI_P29_SWEEP_COMPLETE;
}

/* The ordinary measurement image is finite even though P03 remains open.
 * Its external script descends toward the frame boundary, returns to 13FD,
 * and closes with 101F/1031.  This classifier records that externally visible
 * boundary, but completion is not itself a clock-disable command: the working
 * trace receives later block edges under the same P03/P04 transaction and
 * begins another P29 sweep without any intervening port reconfiguration. */
#define CTSI_P29_IMAGE_DESC       0x8000u
#define CTSI_P29_IMAGE_ASC        0x4000u
#define CTSI_P29_IMAGE_WORDMASK   0x3FFFu
#define CTSI_P29_IMAGE_TAIL_101F  0xFFFEu
#define CTSI_P29_IMAGE_TAIL_1031  0xFFFDu
#define CTSI_P29_IMAGE_COMPLETE   0xFFFCu

int ctsi_measurement_p29_image_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    uint16_t state, last;

    if (!sequence_state)
        return 0;
    state = *sequence_state;
    if (!p03_enabled ||
        (port4_latch != 0x0299u && port4_latch != 0x0834u)) {
        *sequence_state = 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_COMPLETE) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_TAIL_101F) {
        *sequence_state = value == 0x101Fu
                        ? CTSI_P29_IMAGE_TAIL_1031 : 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_TAIL_1031) {
        if (value == 0x1031u) {
            *sequence_state = CTSI_P29_IMAGE_COMPLETE;
            return 1;
        }
        *sequence_state = 0u;
        return 0;
    }
    if (state == 0u) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 1u) {
        *sequence_state = value == 0x100Du ? 2u
                        : value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 2u) {
        *sequence_state = value == 0x13FDu
                        ? (uint16_t)(CTSI_P29_IMAGE_DESC | value) : 0u;
        return 0;
    }
    last = state & CTSI_P29_IMAGE_WORDMASK;
    if (state & CTSI_P29_IMAGE_DESC) {
        if (value >= 0x138Du && value < last) {
            *sequence_state = (uint16_t)(CTSI_P29_IMAGE_DESC | value);
            return 0;
        }
        if (last <= 0x139Cu && value > last && value <= 0x13FDu) {
            *sequence_state = (uint16_t)(CTSI_P29_IMAGE_ASC | value);
            if (value == 0x13FDu)
                *sequence_state = CTSI_P29_IMAGE_TAIL_101F;
            return 0;
        }
        *sequence_state = 0u;
        return 0;
    }
    if ((state & CTSI_P29_IMAGE_ASC) && value > last && value <= 0x13FDu) {
        *sequence_state = value == 0x13FDu
                        ? CTSI_P29_IMAGE_TAIL_101F
                        : (uint16_t)(CTSI_P29_IMAGE_ASC | value);
        return 0;
    }
    *sequence_state = 0u;
    return 0;
}

int ctsi_measurement_p29_image_complete(uint16_t sequence_state)
{
    return sequence_state == CTSI_P29_IMAGE_COMPLETE;
}

int ctsi_fcch_epoch_commit(Dsp54MachineStamp now, uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!origin_qs || !g_frame_tick_next)
        return 0;
    scale = g_slottimer_scale > 0 ? (uint64_t)g_slottimer_scale : 12u;
    target_qs = ctsi_fcch_sch_target_qs(origin_qs);
    now_qs = now.mono_cycles / scale;
    if (target_qs <= now_qs)
        return 0;
    remaining_qs = g_frame_tick_next > now.mono_cycles
                 ? (g_frame_tick_next - now.mono_cycles) / scale : 0u;
    predicted_qs = now_qs + remaining_qs;
    if (target_qs <= predicted_qs)
        return 0;
    delta_qs = target_qs - predicted_qs;

    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-FCCH-EPOCH origin=%llu now=%llu "
                "predicted=%llu target=%llu delta=%llu host=%llu\n",
                (unsigned long long)origin_qs,
                (unsigned long long)now_qs,
                (unsigned long long)predicted_qs,
                (unsigned long long)target_qs,
                (unsigned long long)delta_qs,
                (unsigned long long)now.mono_cycles);

    /* The timer deadline and its readable counter are one CTSI peripheral.
     * Rebase both from the same local transaction so later P10/P0F activity
     * cannot observe a split epoch. */
    g_frame_tick_next = target_qs * scale;
    g_ctsi_epoch.ft_next_snapshot = g_frame_tick_next;
    /* The pending P03 setup transaction and the long frame compare are two
     * outputs of the same CTSI shadow-bank switch.  While the FCCH epoch is
     * READY, the setup window deliberately remains on the shared compare;
     * committing the bank installs the first short-block edge at the SCH
     * capture deadline.  This preserves the physical P03 gate without
     * consulting resident mode/descriptor state or the BTS cursor. */
    if (g_rxstream_on && g_hot_env.ctsi_rx_block_clock) {
        Dsp54RfScheduleSnapshot rf_before =
            dsp54_bridge_rf_schedule_snapshot(g_bc);
        dsp54_bridge_rf_block_deadline_set(g_bc, g_frame_tick_next);
        dsp54_bridge_rf_schedule_edge(g_bc,
            DSP54_RF_SCHEDULE_REASON_FCCH_SEED, rf_before, g_host_cycle,
            now.mono_cycles, now.dsp_steps, 0u, 0u, 0);
    }
    /* A complete FCCH/P03/P04/P29 transaction selects a replacement phase
     * bank; it is not a trim applied on top of an earlier, abandoned cell
     * search.  Accumulating the old bias made a second acquisition retain the
     * first attempt's local-counter phase even though the frame deadline was
     * replaced by this transaction's SCH target.  Replace both halves of the
     * timer epoch together.  All inputs are the external receive transaction
     * and handset-local CTSI deadlines derived above. */
    g_ctsi_epoch.phase_bias_qs = -(int64_t)delta_qs;
    g_ctsi_counter_block.shadow_valid = 0;
    g_ctsi_counter_block.shadow_period = 0u;
    g_ctsi_counter_block.shadow_edges = 0u;
    ++g_ctsi_trace_epoch_generation;
    dsp54_ctsi_counter_sync(g_bc, now);
    /* A new acquisition invalidates any previous diagnostic TX epoch.  The
     * replacement is intentionally seeded only when the validated serving
     * SCH/P29 transaction commits below. */
    g_bc->tx_frame_epoch_valid = 0;
    g_bc->tx_frame_epoch_next = 0;
    g_bc->tx_frame_epoch_phase_qs = 0;
    /* The FCCH shadow-bank commit rebases the running counter and publishes
     * the future SCH terminal, but it does not itself load the serving-frame
     * phase.  Leave that load pending for the next external P10/P0E sampling
     * transaction.  This keeps acquisition and serving-bank ownership
     * distinct without consulting DSP PC, DARAM, descriptors or BTS time. */
    g_ctsi_counter_block.frame_anchored = 0;
    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-FCCH-EPOCH-COMMIT deadline=%llu "
                "counter=%u period=%u tick=%llu anchored=%u bias=%lld\n",
                (unsigned long long)g_frame_tick_next,
                g_ctsi_counter_block.count, g_ctsi_counter_block.period,
                (unsigned long long)g_ctsi_counter_block.tick_cycle,
                (unsigned)g_ctsi_counter_block.frame_anchored,
                (long long)g_ctsi_epoch.phase_bias_qs);
    return 1;
}

/* P03 closes one finite FIFO/readout window; it does not deselect the block
 * source established by the deferred P0F terminal.  Keep refinement live
 * across incomplete windows until an external detector sweep supplies the
 * FCCH origin. READY retains that origin across unrelated receive windows
 * while awaiting commit. Pre-terminal scan windows remain idle. */
uint16_t ctsi_fcch_close_stage(uint16_t current_stage,
                               int detector_terminal)
{
    if (detector_terminal)
        return FCCH_EPOCH_READY;
    return current_stage == FCCH_EPOCH_REFINEMENT ||
           current_stage == FCCH_EPOCH_READY
         ? current_stage : FCCH_EPOCH_IDLE;
}

int ctsi_sch_epoch_commit(Dsp54MachineStamp now, struct CobbaRfState *rf,
                          uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!origin_qs || !g_frame_tick_next)
        return 0;
    scale = g_slottimer_scale > 0 ? (uint64_t)g_slottimer_scale : 12u;
    target_qs = ctsi_sch_serving_target_qs(origin_qs);
    now_qs = now.mono_cycles / scale;
    if (target_qs <= now_qs)
        return 0;
    remaining_qs = g_frame_tick_next > now.mono_cycles
                 ? (g_frame_tick_next - now.mono_cycles) / scale : 0u;
    predicted_qs = now_qs + remaining_qs;
    if (target_qs <= predicted_qs)
        return 0;
    delta_qs = target_qs - predicted_qs;

    /* Closing the armed SCH receive gate commits the validated capture.  The
     * next same-position SCH edge is one 51-frame multiframe later and forms
     * the serving epoch.  Both operands are handset-local CTSI timestamps;
     * no descriptor, DSP PC, private RAM or BTS cursor participates. */
    g_frame_tick_next = target_qs * scale;
    g_ctsi_epoch.ft_next_snapshot = g_frame_tick_next;
    if (g_hot_env.ctsi_freeframe) {
        /* Retain the validated handset-local SCH deadline as the frame-side
         * event-bank terminal.  The shared live deadline is later reused by
         * the 32-qs P03/FIFO block source; keeping this second peripheral
         * terminal lets a return to the frame source resume the same local
         * epoch instead of restarting at host ``now``.  This is the deadline
         * derived above from external capture/timer transactions: no BTS
         * cursor, DSP PC, private RAM, mode or descriptor participates. */
        g_ctsi_free_frame_valid = 1;
        g_ctsi_free_frame_next = g_frame_tick_next;
        ++g_ctsi_free_frame_generation;
    }
    g_ctsi_epoch.phase_bias_qs -= (int64_t)delta_qs;
    ++g_ctsi_trace_epoch_generation;
    dsp54_ctsi_counter_sync(g_bc, now);
    g_ctsi_counter_block.frame_anchored = 0;
    /* This is the sole seed point for the investigation-only TX frame epoch.
     * target_qs carries the local SCH compare (phase 32 in the current
     * peripheral contract); it is independent of the running P10 value. */
    ctsi_tx_frame_epoch_seed(now, target_qs);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_align_sch(&cobba_owner);
    /* Fresh SCH-handoff lock (if acquired): surface the tuned carrier. */
    cobba_meas_join_update(g_bc, rf->handset.synth_arfcn);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    cobba_rf_ctsi_sync_consume(&cobba_owner2);
    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-SCH-EPOCH-COMMIT host=%llu target=%llu "
                "delta=%llu counter=%u period=%u tick=%llu bias=%lld\n",
                (unsigned long long)now.mono_cycles,
                (unsigned long long)g_frame_tick_next,
                (unsigned long long)delta_qs,
                g_ctsi_counter_block.count, g_ctsi_counter_block.period,
                (unsigned long long)g_ctsi_counter_block.tick_cycle,
                (long long)g_ctsi_epoch.phase_bias_qs);
    return 1;
}

Dsp54RfRxBlockGateVector ctsi_rx_block_gate_vector(int rf_enabled)
{
    Dsp54RfRxBlockGateVector gates = { 0 };
    int p29_pending = g_bc->fcch_epoch_p29_stage != 0u;

    gates.clock_enabled = g_hot_env.ctsi_rx_block_clock ? 1u : 0u;
    gates.async_force = g_hot_env.ctsi_rx_block_async ? 1u : 0u;
    gates.rx_enabled = g_rxstream_on ? 1u : 0u;
    gates.rf_enabled = rf_enabled ? 1u : 0u;
    gates.short_profile = ctsi_rx_short_block_profile(
        g_port4_latch, p29_pending) ? 1u : 0u;
    gates.p04_scan_profile = g_port4_latch == 0x0032u ? 1u : 0u;
    gates.p29_pending = p29_pending ? 1u : 0u;
    gates.local_epoch_valid =
        g_ctsi_trace_epoch_generation != 0u ||
        g_bc->fcch_epoch_stage == FCCH_EPOCH_REFINEMENT ||
        (g_bc->fcch_epoch_stage == FCCH_EPOCH_READY &&
         g_bc->ctsi_port0f_active_value == 0x3A98u &&
         !g_bc->ctsi_port0f_active_phasebank) ? 1u : 0u;
    gates.deadline_armed = g_rf_block_next != 0u ? 1u : 0u;
    gates.active = ctsi_rx_block_async_contract(
        gates.clock_enabled, gates.async_force, gates.rx_enabled,
        gates.rf_enabled, gates.local_epoch_valid,
        gates.deadline_armed) ? 1u : 0u;
    return gates;
}

/* Process-local observer state for the frame-expiry ledger.  It is deliberately
 * not part of D54SNAP: a resumed machine must not gain or lose a hardware edge
 * because a diagnostic remembered the host cycle of an earlier block. */
static uint64_t g_ctsi_rx_block_last_delivery_host;

uint64_t ctsi_rx_block_last_delivery_host(void)
{
    return g_ctsi_rx_block_last_delivery_host;
}

void ctsi_rx_block_note_delivery(uint64_t host)
{
    g_ctsi_rx_block_last_delivery_host = host;
}

/* Deferred RX contract ledger --------------------------------------------
 *
 * This is deliberately an observer, not another timing model.  The fixed
 * process-local ring keeps only externally visible CTSI/port/RF contract
 * facts; there is no fprintf or other I/O on a DSP/port callback.  Records
 * are emitted once by ctsi_rx_edge_ledger_flush(), also registered with
 * atexit for command-line runs.  The state is not part of D54SNAP, so
 * enabling it cannot alter snapshot size or restore ABI.
 *
 * DSP PC, private DARAM, descriptors, modes and BTS cursors are intentionally
 * absent.  The RF fields below are the public COBBA contract (FIFO/sample
 * provenance, serving/assignment epochs and lock state), useful for comparing
 * a registered A5 transaction with a post-release invalid/B6 transaction. */
#define CTSI_RX_EDGE_LEDGER_CAP 8192u
typedef struct {
    uint8_t kind;                 /* 1=p03, 2=port, 3=block, 4/5=p27 */
    uint8_t dir;                  /* 'R'/'W' for port records */
    uint8_t rise;
    uint8_t source_have;
    uint16_t pa, val, old_p03, new_p03;
    uint16_t p03, p04, p0f, p0e, p10;
    uint16_t counter_count, counter_period;
    uint16_t source_pos;
    uint16_t source_block;
    uint32_t counter_generation;
    uint32_t seq;
    uint32_t rf_frame, rf_pos;
    uint32_t rf_config_epoch, rf_assignment_generation;
    uint32_t rf_assignment_config_epoch, rf_assignment_native_config_epoch;
    uint64_t rf_master_qs;
    uint64_t rf_emitted_qs;
    uint64_t capture_source_qs;
    uint32_t source_fn;
    uint32_t source_capture_epoch, source_capture_index;
    uint32_t source_capture_expected_epoch;
    uint64_t source_qs;
    uint64_t host, dsp, rtc;
    uint64_t frame_next, frame_snapshot, rf_next, deadline, next_deadline;
    uint64_t events;
    uint64_t arm_now, counter_tick, p10_rtc;
    unsigned counter_valid:1;
    unsigned counter_anchored:1;
    unsigned p10_valid:1;
    unsigned rf_locked:1;
    unsigned rf_cfg_frozen:1;
    unsigned rf_rx_enabled:1;
    unsigned rf_sample_fifo:1;
    unsigned rf_sample_empty:1;
    unsigned capture_valid:1;
    unsigned capture_active:1;
    unsigned capture_setup:1;
    unsigned capture_token_valid:1;
    unsigned capture_slot_carried:1;
    unsigned capture_source_valid:1;
    unsigned source_capture:1;
    unsigned p27_activated:1;
    unsigned p27_discarded:1;
    unsigned rf_fifo_count:16;
    uint32_t capture_epoch, capture_block_generation, capture_fifo_generation;
    uint32_t capture_arm_generation;
    uint32_t capture_cursor, capture_count, capture_token_config_epoch;
    uint32_t capture_token_assignment_generation;
    uint32_t capture_token_native_config_epoch;
    uint32_t capture_source_fn;
    uint16_t capture_source_pos, capture_first_word;
    char capture_source_burst;
    char source_burst;
    char source_lane;
    char path[16];
} CtsiRxEdgeLedgerRecord;

typedef struct {
    int init, on, flushed;
    uint64_t after;
    /* The bounded ledger is a prefix plus a rotating suffix.  The prefix
     * keeps the first records (the transaction setup), while the suffix is
     * the chronological tail (the final records at shutdown).  Keeping the
     * two cursors separate avoids evicting the useful setup when a long idle
     * run produces a large number of middle records. */
    unsigned max, count, first_count, tail_head, tail_count, dropped, seq;
    int pending, p27_capture_pending;
    uint32_t p27_capture_epoch;
    unsigned port_window;
    uint16_t old_p03, new_p03, p04_latch, p0f_active;
    uint64_t arm_now, edge_host, edge_dsp, frame_next, frame_snapshot;
    uint64_t old_rf_next, new_rf_next;
    CtsiRxEdgeLedgerRecord records[CTSI_RX_EDGE_LEDGER_CAP];
} CtsiRxEdgeLedger;

static CtsiRxEdgeLedger g_ctsi_rx_edge_ledger;

void ctsi_rx_edge_ledger_flush(void);

static void ctsi_rx_edge_ledger_lazy(void)
{
    const char *v;

    if (g_ctsi_rx_edge_ledger.init)
        return;
    g_ctsi_rx_edge_ledger.init = 1;
    v = getenv("DSP54_RX_EDGE_LEDGER");
    g_ctsi_rx_edge_ledger.on = v && *v && strcmp(v, "0") != 0;
    g_ctsi_rx_edge_ledger.max = CTSI_RX_EDGE_LEDGER_CAP;
    v = getenv("DSP54_RX_EDGE_LEDGER_MAX");
    if (v && *v) {
        unsigned n = (unsigned)strtoul(v, NULL, 0);
        if (n)
            g_ctsi_rx_edge_ledger.max = n > CTSI_RX_EDGE_LEDGER_CAP
                                      ? CTSI_RX_EDGE_LEDGER_CAP : n;
    }
    v = getenv("DSP54_RX_EDGE_LEDGER_AFTER");
    if (v && *v)
        g_ctsi_rx_edge_ledger.after = strtoull(v, NULL, 0);
    if (g_ctsi_rx_edge_ledger.on)
        (void)atexit(ctsi_rx_edge_ledger_flush);
}

static int ctsi_rx_edge_ledger_visible(Dsp54MachineStamp now)
{
    return now.dsp_steps >= g_ctsi_rx_edge_ledger.after;
}

/* Retain at least one record in the permanent prefix, including for the
 * smallest odd override (max=1).  The remaining slots form the rotating
 * chronological tail.  These helpers intentionally take max as an argument
 * so all index math remains safe when an environment override changes the
 * capacity. */
static unsigned ctsi_rx_edge_ledger_first_cap(unsigned max)
{
    return max ? (max + 1u) / 2u : 0u;
}

static unsigned ctsi_rx_edge_ledger_tail_cap(unsigned max)
{
    unsigned first = ctsi_rx_edge_ledger_first_cap(max);
    return max >= first ? max - first : 0u;
}

static unsigned ctsi_rx_edge_ledger_tail_slot(unsigned max,
                                               unsigned tail_head,
                                               unsigned tail_index)
{
    unsigned first = ctsi_rx_edge_ledger_first_cap(max);
    unsigned tail = ctsi_rx_edge_ledger_tail_cap(max);

    /* Callers only request a slot when tail is non-zero.  Keep the helper
     * fail-closed anyway so a malformed diagnostic override cannot divide by
     * zero or index outside records[]. */
    if (!tail)
        return first < max ? first : 0u;
    return first + (tail_head + tail_index) % tail;
}

static void ctsi_rx_edge_ledger_fill(CtsiRxEdgeLedgerRecord *r,
                                     Dsp54MachineStamp now,
                                     struct CobbaRfState *rf_state)
{
    CobbaRfContractState rf;

    memset(r, 0, sizeof *r);
    r->source_lane = '-';
    r->source_capture_index = UINT32_MAX;
    r->host = g_host_cycle;
    r->dsp = now.dsp_steps;
    r->rtc = now.mono_cycles;
    r->p03 = g_port3_latch;
    r->p04 = g_port4_latch;
    r->p0f = g_ctsi_port0f_last_write;
    r->p0e = g_ctsi_port0e_last_write;
    r->p10 = g_ctsi_port10_latch_valid ? g_ctsi_port10_latched_value : 0u;
    r->p10_valid = g_ctsi_port10_latch_valid ? 1u : 0u;
    r->p10_rtc = g_ctsi_port10_latched_rtc;
    r->frame_next = g_frame_tick_next;
    r->frame_snapshot = g_ctsi_epoch.ft_next_snapshot;
    r->rf_next = g_rf_block_next;
    r->counter_valid = g_ctsi_counter_block.valid ? 1u : 0u;
    r->counter_count = (uint16_t)g_ctsi_counter_block.count;
    r->counter_period = (uint16_t)g_ctsi_counter_block.period;
    r->counter_tick = g_ctsi_counter_block.tick_cycle;
    r->counter_anchored = g_ctsi_counter_block.frame_anchored ? 1u : 0u;
    r->counter_generation = g_ctsi_counter_block.generation;
    memset(&rf, 0, sizeof rf);
    /* Host/BTS contract facts are diagnostic authority, even for a deferred
     * observer.  Keep them behind the audited, fail-closed seam; callers that
     * need these fields opt in with DSP54_HOST_OBS=1 alongside the ledger. */
    dsp54_diag_rf_contract_state(&rf);
    r->rf_frame = rf.frame;
    r->rf_pos = rf.pos;
    r->rf_config_epoch = rf.config_epoch;
    r->rf_assignment_generation = rf.assignment_generation;
    r->rf_assignment_config_epoch = rf.assignment_config_epoch;
    r->rf_assignment_native_config_epoch = rf.assignment_native_config_epoch;
    r->rf_master_qs = rf.master_qs;
    r->rf_emitted_qs = rf.emitted_qs;
    r->rf_fifo_count = rf.fifo_count > 0xffffu ? 0xffffu
                                               : (unsigned)rf.fifo_count;
    r->rf_locked = rf.bts_locked ? 1u : 0u;
    r->rf_cfg_frozen = rf.bts_cfg_frozen ? 1u : 0u;
    r->rf_rx_enabled = rf.rx_enabled ? 1u : 0u;
    r->rf_sample_fifo = rf.last_sample_from_fifo ? 1u : 0u;
    r->rf_sample_empty = rf.last_sample_empty ? 1u : 0u;
    r->source_burst = rf.burst ? rf.burst : '-';
    {
        CobbaRfCaptureSetupState cap;
        memset(&cap, 0, sizeof cap);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
        cobba_rf_capture_setup_state(&cobba_owner, &cap);
        r->capture_epoch = cap.capture_epoch;
        r->capture_block_generation = cap.capture_block_generation;
        r->capture_fifo_generation = cap.fifo_block_generation;
        r->capture_arm_generation = cap.capture_setup_arm_generation;
        r->capture_cursor = cap.capture_cursor;
        r->capture_count = cap.capture_count;
        r->capture_token_config_epoch = cap.token_config_epoch;
        r->capture_token_assignment_generation =
            cap.token_assignment_generation;
        r->capture_token_native_config_epoch =
            cap.token_native_config_epoch;
        r->capture_valid = cap.capture_valid ? 1u : 0u;
        r->capture_active = cap.capture_active ? 1u : 0u;
        r->capture_setup = cap.setup_pending ? 1u : 0u;
        r->capture_token_valid = cap.token_valid ? 1u : 0u;
        r->capture_slot_carried = cap.assigned_slot_carried ? 1u : 0u;
        r->capture_source_valid = cap.source_valid ? 1u : 0u;
        r->capture_source_qs = cap.source_qs;
        r->capture_source_fn = cap.source_fn;
        r->capture_source_pos = cap.source_pos > 0xffffu ? 0xffffu
                                                           : (uint16_t)cap.source_pos;
        r->capture_source_burst = cap.source_burst ? cap.source_burst : '-';
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf_state);
        r->capture_first_word = cobba_rf_capture_peek_word(&cobba_owner2, 0u);
    }
}

static void ctsi_rx_edge_ledger_push(CtsiRxEdgeLedgerRecord *record)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    unsigned slot, first_cap, tail_cap;

    if (!l->on || !l->max || l->flushed)
        return;
    record->kind = record->kind ? record->kind : 2u;
    first_cap = ctsi_rx_edge_ledger_first_cap(l->max);
    tail_cap = ctsi_rx_edge_ledger_tail_cap(l->max);

    if (l->first_count < first_cap) {
        /* Prefix records occupy [0, first_cap) and are never overwritten. */
        slot = l->first_count++;
    } else if (!tail_cap) {
        /* max=1 has no suffix: retain the first record and count all later
         * records as omitted middle/tail observations. */
        ++l->dropped;
        return;
    } else if (l->tail_count < tail_cap) {
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head,
                                             l->tail_count++);
    } else {
        /* Once the suffix is full, rotate only that suffix. */
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head, 0u);
        l->tail_head = (l->tail_head + 1u) % tail_cap;
        ++l->dropped;
    }
    /* count is the number of records retained, not the number observed.  A
     * full suffix overwrites one retained record, so its rotation must not
     * grow the advertised bounded count. */
    l->count = l->first_count + l->tail_count;
    record->seq = ++l->seq;
    l->records[slot] = *record;
}

void ctsi_rx_edge_ledger_p03(Dsp54MachineStamp now, struct CobbaRfState *rf,
                             uint16_t old_p03,
                             uint16_t new_p03, uint16_t p04_latch,
                             uint16_t p0f_active, uint64_t arm_now,
                             uint64_t old_rf_next, uint64_t new_rf_next)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    int rising, selected;

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || old_p03 == new_p03)
        return;
    selected = old_p03 == 0x0154u || old_p03 == 0x0155u ||
               new_p03 == 0x0154u || new_p03 == 0x0155u;
    if (!selected)
        return;

    rising = (new_p03 & 1u) != 0 && (old_p03 & 1u) == 0;
    l->old_p03 = old_p03;
    l->new_p03 = new_p03;
    l->p04_latch = p04_latch;
    l->p0f_active = p0f_active;
    l->arm_now = arm_now;
    l->edge_host = g_host_cycle;
    l->edge_dsp = now.dsp_steps;
    l->frame_next = g_frame_tick_next;
    l->frame_snapshot = g_ctsi_epoch.ft_next_snapshot;
    l->old_rf_next = old_rf_next;
    l->new_rf_next = new_rf_next;

    /* The first short-block edge after a P03 rising edge is the join point
     * with the RF source.  A falling edge closes the pending transaction. */
    l->pending = rising ? 1 : 0;
    l->port_window = 128u;

    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 1u;
    record.rise = rising ? 1u : 0u;
    record.old_p03 = old_p03;
    record.new_p03 = new_p03;
    record.p04 = p04_latch;
    record.p0f = p0f_active;
    record.arm_now = arm_now;
    record.rf_next = new_rf_next;
    record.deadline = old_rf_next;
    record.next_deadline = new_rf_next;
    ctsi_rx_edge_ledger_push(&record);
}

void ctsi_rx_edge_ledger_block(Dsp54MachineStamp now, struct CobbaRfState *rf,
                               const char *path,
                               uint64_t deadline, uint64_t next_deadline,
                               uint64_t events)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    char src_burst = '-', src_lane = '-';
    int have_source;

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || !l->pending || !ctsi_rx_edge_ledger_visible(now))
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    have_source = cobba_rf_last_sample_source(&cobba_owner,
        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block);
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 3u;
    record.p03 = l->new_p03;
    record.p04 = l->p04_latch;
    record.p0f = l->p0f_active;
    record.deadline = deadline;
    record.next_deadline = next_deadline;
    record.events = events;
    record.source_have = have_source ? 1u : 0u;
    record.source_qs = src_qs;
    record.source_fn = src_fn;
    record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
    record.source_block = src_block > 0xffffu ? 0xffffu : (uint16_t)src_block;
    record.source_burst = src_burst ? src_burst : '-';
    record.source_lane = src_lane ? src_lane : '-';
    if (path)
        snprintf(record.path, sizeof record.path, "%s", path);
    ctsi_rx_edge_ledger_push(&record);
    l->pending = 0;
}

void ctsi_rx_edge_ledger_p27_setup(
    Dsp54MachineStamp now, struct CobbaRfState *rf, uint16_t value,
    const CobbaRfCaptureSetupState *before,
    unsigned activated, unsigned discarded)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;
    char src_burst = '-', src_lane = '-';

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || !before || (!activated && !discarded))
        return;
    if (activated) {
        /* Activation flushes the old FIFO before selecting this immutable
         * image.  Keep watching until a later P27 pop actually returns a word
         * tagged with this epoch; the activation read itself can underrun. */
        l->p27_capture_pending = 1;
        l->p27_capture_epoch = before->capture_epoch;
    }
    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 4u;
    record.dir = 'R';
    record.pa = 0x27u;
    record.val = value;
    record.p27_activated = activated ? 1u : 0u;
    record.p27_discarded = discarded ? 1u : 0u;
    record.source_capture_expected_epoch = before->capture_epoch;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    record.source_have = cobba_rf_last_sample_source(&cobba_owner,
        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)
                             ? 1u : 0u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.source_capture = cobba_rf_last_sample_capture_source(&cobba_owner2,
        &capture_epoch, &capture_index) ? 1u : 0u;
    record.source_qs = src_qs;
    record.source_fn = src_fn;
    record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
    record.source_block = src_block > 0xffffu
                            ? 0xffffu : (uint16_t)src_block;
    record.source_burst = src_burst ? src_burst : '-';
    record.source_lane = src_lane ? src_lane : '-';
    record.source_capture_epoch = capture_epoch;
    record.source_capture_index = capture_index;
    snprintf(record.path, sizeof record.path, "p27-activate");
    ctsi_rx_edge_ledger_push(&record);
}

void ctsi_rx_edge_ledger_port(Dsp54MachineStamp now, struct CobbaRfState *rf,
                              int is_write,
                              uint16_t pa, uint16_t value)
{
    CtsiRxEdgeLedgerRecord record;

    ctsi_rx_edge_ledger_lazy();
    if (!g_ctsi_rx_edge_ledger.on)
        return;
    /* An activation read can precede the producer edge and return an empty
     * FIFO.  Wait for the first P27 pop whose transport provenance actually
     * names the activated finite image. */
    if (pa == 0x27u) {
        uint64_t src_qs = 0u;
        uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
        uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;
        char src_burst = '-', src_lane = '-';

        if (is_write || !g_ctsi_rx_edge_ledger.p27_capture_pending)
            return;
        if (!ctsi_rx_edge_ledger_visible(now))
            return;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
        if (!cobba_rf_last_sample_capture_source(&cobba_owner,
                &capture_epoch, &capture_index))
            return;
        ctsi_rx_edge_ledger_fill(&record, now, rf);
        record.kind = 5u;
        record.dir = 'R';
        record.pa = pa;
        record.val = value;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.source_have = cobba_rf_last_sample_source(&cobba_owner2,
            &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)
                                 ? 1u : 0u;
        record.source_capture = 1u;
        record.source_qs = src_qs;
        record.source_fn = src_fn;
        record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
        record.source_block = src_block > 0xffffu
                                ? 0xffffu : (uint16_t)src_block;
        record.source_burst = src_burst ? src_burst : '-';
        record.source_lane = src_lane ? src_lane : '-';
        record.source_capture_epoch = capture_epoch;
        record.source_capture_index = capture_index;
        record.source_capture_expected_epoch =
            g_ctsi_rx_edge_ledger.p27_capture_epoch;
        snprintf(record.path, sizeof record.path, "p27-capture");
        ctsi_rx_edge_ledger_push(&record);
        g_ctsi_rx_edge_ledger.p27_capture_pending = 0;
        return;
    }
    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    /* P03 edge records carry the full latch transition.  P04 publication is
     * itself an externally visible transaction and is sampled on writes.
     * Timer reads/writes are retained only in the short transition window
     * opened by a P03 edge; this prevents idle P0E/P0F/P10 polling from
     * evicting the pre-call and post-release records we need to compare. */
    if (pa == 0x04u) {
        if (!is_write)
            return;
    } else if (pa != 0x0Eu && pa != 0x0Fu && pa != 0x10u) {
        return;
    } else if (!g_ctsi_rx_edge_ledger.port_window) {
        return;
    }
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 2u;
    record.dir = is_write ? 'W' : 'R';
    record.pa = pa;
    record.val = value;
    ctsi_rx_edge_ledger_push(&record);
    if (pa != 0x04u && g_ctsi_rx_edge_ledger.port_window)
        --g_ctsi_rx_edge_ledger.port_window;
}

static void ctsi_rx_edge_ledger_print_record(
    const CtsiRxEdgeLedgerRecord *r)
{
    fprintf(stderr,
            "[dsp54] RXLEDGER seq=%u kind=%u dir=%c pa=%02x val=%04x "
            "old=%04x new=%04x rise=%u path=%s host=%llu dsp=%llu rtc=%llu "
            "p03=%04x p04=%04x p0f=%04x p0e=%04x p10=%04x/v%u "
            "frame_next=%llu frame_snapshot=%llu rf_next=%llu "
            "deadline=%llu next=%llu events=%llu "
            "counter=%u/%u/%u/%llu/%u/gen%u "
            "rf=frame:%u/pos:%u/lock:%u/frozen:%u/rx:%u/fifo:%u/sample_fifo:%u/empty:%u/"
            "cfg:%u/asg:%u/acfg:%u/anative:%u/master_qs:%llu/emitted_qs:%llu "
            "cap=e%u/bg%u/fg%u/arm%u/cur%u/%u/v%u/a%u/setup%u/tok%u/%u/%u/%u/slot%u/"
            "src=%u/%llu/%u/%u/%c/word:%04x "
            "source=%u/%llu/%u/%u/%c/%c/%u/cap%u/e%u/i%u "
            "p27=%u/%u/expect%u\n",
            r->seq, r->kind, r->dir ? r->dir : '-', r->pa, r->val,
            r->old_p03, r->new_p03, r->rise, r->path,
            (unsigned long long)r->host, (unsigned long long)r->dsp,
            (unsigned long long)r->rtc, r->p03, r->p04, r->p0f, r->p0e,
            r->p10, r->p10_valid,
            (unsigned long long)r->frame_next,
            (unsigned long long)r->frame_snapshot,
            (unsigned long long)r->rf_next,
            (unsigned long long)r->deadline,
            (unsigned long long)r->next_deadline,
            (unsigned long long)r->events,
            r->counter_valid, r->counter_count, r->counter_period,
            (unsigned long long)r->counter_tick, r->counter_anchored,
            r->counter_generation,
            r->rf_frame, r->rf_pos, r->rf_locked, r->rf_cfg_frozen,
            r->rf_rx_enabled, r->rf_fifo_count, r->rf_sample_fifo,
            r->rf_sample_empty, r->rf_config_epoch,
            r->rf_assignment_generation, r->rf_assignment_config_epoch,
            r->rf_assignment_native_config_epoch,
            (unsigned long long)r->rf_master_qs,
            (unsigned long long)r->rf_emitted_qs,
            r->capture_epoch, r->capture_block_generation,
            r->capture_fifo_generation, r->capture_arm_generation,
            r->capture_cursor,
            r->capture_count, r->capture_valid, r->capture_active,
            r->capture_setup, r->capture_token_valid,
            r->capture_token_config_epoch,
            r->capture_token_assignment_generation,
            r->capture_token_native_config_epoch,
            r->capture_slot_carried, r->capture_source_valid,
            (unsigned long long)r->capture_source_qs,
            r->capture_source_fn, r->capture_source_pos,
            r->capture_source_burst, r->capture_first_word,
            r->source_have,
            (unsigned long long)r->source_qs,
            r->source_fn, r->source_pos, r->source_burst,
            r->source_lane, r->source_block,
            r->source_capture, r->source_capture_epoch,
            r->source_capture_index, r->p27_activated,
            r->p27_discarded, r->source_capture_expected_epoch);
}

void ctsi_rx_edge_ledger_flush(void)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    unsigned i, slot, tail_cap;

    if (!l->on || l->flushed)
        return;
    l->flushed = 1;
    tail_cap = ctsi_rx_edge_ledger_tail_cap(l->max);
    fprintf(stderr, "[dsp54] RXLEDGER-BEGIN records=%u dropped=%u max=%u "
                    "first=%u tail=%u/%u retention=first+last after=%llu\n",
            l->count, l->dropped, l->max, l->first_count, l->tail_count,
            tail_cap,
            (unsigned long long)l->after);
    /* Prefix is already chronological. */
    for (i = 0u; i < l->first_count; ++i) {
        CtsiRxEdgeLedgerRecord *r;
        slot = i;
        r = &l->records[slot];
        ctsi_rx_edge_ledger_print_record(r);
    }
    /* Suffix starts at tail_head (the oldest retained tail record) and is
     * emitted in chronological order, wrapping within the suffix only. */
    for (i = 0u; i < l->tail_count; ++i) {
        CtsiRxEdgeLedgerRecord *r;
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head, i);
        r = &l->records[slot];
        ctsi_rx_edge_ledger_print_record(r);
    }
    fprintf(stderr, "[dsp54] RXLEDGER-END records=%u dropped=%u first=%u tail=%u\n",
            l->count, l->dropped, l->first_count, l->tail_count);
}

/* P04=0x0000 one-window transaction ledger --------------------------------
 *
 * Lean-safe, default-off observer for the pre-epoch hunt cadence question:
 * captures exactly one sustained producer-armed P03-bit0 open window (any
 * P04; the value is recorded per record), reporting P03 edges, every 32-word
 * producer delivery (each block
 * service raises exactly one INT0 with the same event count, so block
 * records give the INT0 cadence), P0F one-shot expiries, FIFO occupancy,
 * and P27 sample reads.  All inputs are external port/bank latches and the
 * public COBBA contract (FIFO count, last-sample provenance); no DSP PC,
 * private DARAM, descriptor, mode, payload, model ID, or BTS cursor
 * participates, and nothing here feeds back into timing or FIFO behavior.
 * Enable with DSP54_P0000_LEDGER=1; DSP54_P0000_LEDGER_AFTER gates the arming
 * host cycle; DSP54_P0000_LEDGER_MAX bounds retained records.  State is
 * process-local and not part of D54SNAP, so enabling it cannot alter
 * snapshot size or restore ABI. */
#define P0000_LEDGER_CAP 512u
#define P0000_LEDGER_MAXCAP 2048u
typedef struct {
    uint8_t kind; /* 1=p03 edge, 2=block, 3=p27, 4=p0f expiry */
    uint8_t rise;
    uint8_t empty;
    uint8_t from_fifo;
    uint8_t p29_fcch;
    uint8_t p29_cap;
    uint16_t srcfn;
    uint16_t p03, p04, p0f;
    uint16_t rv;
    uint16_t fifo;
    uint16_t old_p03, new_p03;
    uint64_t host, dsp, rtc;
    uint64_t deadline, next_deadline;
    uint64_t events;
    uint64_t arm_host;
    char burst, lane;
    char path[16];
} P0000LedgerRecord;
static struct {
    int init, on, armed, done, flushed;
    uint64_t after;
    unsigned max, count, dropped;
    uint64_t arm_host;
    unsigned arm_count;
    P0000LedgerRecord records[P0000_LEDGER_MAXCAP];
} g_p0000_ledger;

void p0000_window_flush(void);

static void p0000_ledger_lazy(void)
{
    const char *v;

    if (g_p0000_ledger.init)
        return;
    g_p0000_ledger.init = 1;
    v = getenv("DSP54_P0000_LEDGER");
    g_p0000_ledger.on = v && *v && strcmp(v, "0") != 0;
    g_p0000_ledger.max = P0000_LEDGER_CAP;
    v = getenv("DSP54_P0000_LEDGER_MAX");
    if (v && *v) {
        unsigned n = (unsigned)strtoul(v, NULL, 0);
        if (n)
            g_p0000_ledger.max = n > P0000_LEDGER_MAXCAP
                                     ? P0000_LEDGER_MAXCAP : n;
    }
    v = getenv("DSP54_P0000_LEDGER_AFTER");
    if (v && *v)
        g_p0000_ledger.after = strtoull(v, NULL, 0);
    if (g_p0000_ledger.on)
        (void)atexit(p0000_window_flush);
}

static void p0000_ledger_fill(P0000LedgerRecord *r, Dsp54MachineStamp now,
                              struct CobbaRfState *rf_state)
{
    memset(r, 0, sizeof *r);
    r->burst = '-';
    r->lane = '-';
    r->host = g_host_cycle;
    r->dsp = now.dsp_steps;
    r->rtc = now.mono_cycles;
    r->p03 = g_port3_latch;
    r->p04 = g_port4_latch;
    r->p0f = g_bc->ctsi_port0f_active_value;
    r->p29_fcch = (uint8_t)(g_bc->fcch_epoch_p29_stage & 0xFFu);
    r->p29_cap = (uint8_t)(g_bc->capture_p29_stage & 0xFFu);
    {   /* P0000 ledger is diagnostic: observe the FIFO through the named
         * diag seam (DSP54_PRIVATE_OBS-gated), never the raw RF API. */
        unsigned fifo = dsp54_diag_rf_fifo_count();
        (void)rf_state;
        r->fifo = fifo > 0xffffu ? 0xffffu : (uint16_t)fifo;
    }
    r->arm_host = g_p0000_ledger.arm_host;
}

static void p0000_ledger_push(P0000LedgerRecord *record)
{
    if (!g_p0000_ledger.on || g_p0000_ledger.flushed)
        return;
    if (g_p0000_ledger.count < g_p0000_ledger.max)
        g_p0000_ledger.records[g_p0000_ledger.count++] = *record;
    else
        ++g_p0000_ledger.dropped;
}

static void p0000_ledger_sample_source(P0000LedgerRecord *r,
                                       struct CobbaRfState *rf_state)
{
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    char src_burst = '-', src_lane = '-';
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
    if (cobba_rf_last_sample_source(&cobba_owner,
            &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)) {
        r->burst = src_burst ? src_burst : '-';
        r->lane = src_lane ? src_lane : '-';
    }
}

void p0000_window_p03(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t old_p03, uint16_t new_p03, uint16_t p04_latch,
                      uint16_t p0f_active, uint64_t arm_now,
                      uint64_t old_rf_next, uint64_t new_rf_next)
{
    int rising;
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || g_p0000_ledger.done)
        return;
    if (((old_p03 ^ new_p03) & 1u) == 0u)
        return;
    rising = (new_p03 & 1u) != 0;
    if (rising) {
        if (g_p0000_ledger.armed)
            return;
        /* Require the armed independent deadline so P04=0x0032 scan windows
         * (which leave it zero) never open a transaction.  P04 is recorded
         * per record; the hunt handoff uses 0x3A98, captures 0x0834/0x0299. */
        if (new_rf_next == 0u)
            return;
        if (g_host_cycle < g_p0000_ledger.after)
            return;
        g_p0000_ledger.armed = 1;
        g_p0000_ledger.arm_host = g_host_cycle;
        g_p0000_ledger.arm_count = g_p0000_ledger.count;
    } else if (!g_p0000_ledger.armed) {
        return;
    } else if (g_host_cycle - g_p0000_ledger.arm_host < 128u) {
        /* Latch-write blip, not a receive dwell: a genuine producer window
         * must hold at least a fraction of one 32-qs block period (384 host
         * cycles at scale 12).  Drop the blip's edge records and keep
         * looking; still external host-cycle state only. */
        g_p0000_ledger.count = g_p0000_ledger.arm_count;
        g_p0000_ledger.armed = 0;
        g_p0000_ledger.arm_host = 0u;
        return;
    }
    p0000_ledger_fill(&record, now, rf);
    record.kind = 1u;
    record.rise = rising ? 1u : 0u;
    record.old_p03 = old_p03;
    record.new_p03 = new_p03;
    record.p04 = p04_latch;
    record.p0f = p0f_active;
    record.deadline = old_rf_next;
    record.next_deadline = new_rf_next;
    (void)arm_now;
    p0000_ledger_push(&record);
    if (!rising) {
        g_p0000_ledger.armed = 0;
        g_p0000_ledger.done = 1;
        p0000_window_flush();
    }
}

void p0000_window_block(Dsp54MachineStamp now, struct CobbaRfState *rf,
                        const char *path, uint64_t deadline,
                        uint64_t next_deadline, uint64_t events)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 2u;
    record.deadline = deadline;
    record.next_deadline = next_deadline;
    record.events = events;
    /* Provenance of the just-clocked tail word (not last_sample_*, which
     * still reflects the previous P27 read).  Bridge-visible FIFO tags;
     * no DSP state. */
    if (rf->handset.fifo_count > 0u) {
        unsigned tail = (rf->handset.fifo_head +
                         rf->handset.fifo_count - 1u) % RF_FIFO_WORDS;
        uint32_t src_fn = rf->handset.fifo_src_fn[tail];
        record.rv = rf->handset.fifo[tail];
        record.burst = rf->handset.fifo_src_burst[tail] ?
                       rf->handset.fifo_src_burst[tail] : '-';
        record.lane = rf->handset.fifo_src_lane[tail] ?
                      rf->handset.fifo_src_lane[tail] : '-';
        record.srcfn = src_fn > 0xffffu ? 0xffffu : (uint16_t)src_fn;
    } else {
        p0000_ledger_sample_source(&record, rf);
    }
    if (path)
        snprintf(record.path, sizeof record.path, "%s", path);
    p0000_ledger_push(&record);
}

void p0000_window_p27(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t rv)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 3u;
    record.rv = rv;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    record.empty = cobba_rf_last_sample_empty(&cobba_owner) ? 1u : 0u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.from_fifo = cobba_rf_last_sample_from_fifo(&cobba_owner2) ? 1u : 0u;
    p0000_ledger_sample_source(&record, rf);
    p0000_ledger_push(&record);
}

void p0000_window_p0f(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint64_t deadline)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 4u;
    record.deadline = deadline;
    p0000_ledger_push(&record);
}

void p0000_window_flush(void)
{
    unsigned i;
    static const char *const kinds[] = {
        "?", "p03", "block", "p27", "p0f"
    };

    if (!g_p0000_ledger.init || !g_p0000_ledger.on ||
        g_p0000_ledger.flushed)
        return;
    g_p0000_ledger.flushed = 1;
    fprintf(stderr,
            "[p0000] BEGIN records=%u dropped=%u max=%u after=%llu\n",
            g_p0000_ledger.count, g_p0000_ledger.dropped,
            g_p0000_ledger.max,
            (unsigned long long)g_p0000_ledger.after);
    for (i = 0u; i < g_p0000_ledger.count; ++i) {
        P0000LedgerRecord *r = &g_p0000_ledger.records[i];
        fprintf(stderr,
                "[p0000] seq=%u kind=%s host=%llu dsp=%llu rtc=%llu "
                "p03=%04x->%04x p04=%04x p0f=%04x rise=%u "
                "p29f=%u p29c=%u srcfn=%u "
                "fifo=%u empty=%u fdf=%u rv=%04x burst=%c lane=%c "
                "deadline=%llu next=%llu events=%llu arm_host=%llu "
                "path=%s\n",
                i + 1u, kinds[r->kind <= 4u ? r->kind : 0u],
                (unsigned long long)r->host,
                (unsigned long long)r->dsp,
                (unsigned long long)r->rtc,
                r->old_p03, r->new_p03, r->p04, r->p0f, r->rise,
                r->p29_fcch, r->p29_cap, r->srcfn,
                r->fifo, r->empty, r->from_fifo, r->rv, r->burst,
                r->lane,
                (unsigned long long)r->deadline,
                (unsigned long long)r->next_deadline,
                (unsigned long long)r->events,
                (unsigned long long)r->arm_host,
                r->path);
    }
    fprintf(stderr, "[p0000] END records=%u dropped=%u\n",
            g_p0000_ledger.count, g_p0000_ledger.dropped);
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_rx_block_async_contract(int clock_enabled,
                                                int diagnostic_force,
                                                int rx_enabled,
                                                int rf_enabled,
                                                int local_epoch_valid,
                                                int deadline_armed)
{
    return ctsi_rx_block_async_contract(clock_enabled, diagnostic_force,
                                        rx_enabled, rf_enabled,
                                        local_epoch_valid,
                                        deadline_armed);
}

int mad2_dsp_c54x_test_rx_short_block_profile(uint16_t port4_latch,
                                               int p29_transaction_pending)
{
    return ctsi_rx_short_block_profile(port4_latch,
                                       p29_transaction_pending);
}

int mad2_dsp_c54x_test_rx_deferred_block_profile(
    uint16_t port4_latch, uint16_t active_port0f_value,
    int active_phasebank, int p29_transaction_pending)
{
    return ctsi_rx_deferred_block_profile(port4_latch, active_port0f_value,
                                          active_phasebank,
                                          p29_transaction_pending);
}

int mad2_dsp_c54x_test_rx_immediate_block_profile(
    uint16_t port4_latch, int p29_transaction_pending,
    uint16_t active_port0f_value, int active_phasebank)
{
    return ctsi_rx_immediate_block_profile(
        port4_latch, p29_transaction_pending, active_port0f_value,
        active_phasebank);
}

uint64_t mad2_dsp_c54x_test_fcch_sch_target_qs(uint64_t origin_qs)
{
    return ctsi_fcch_sch_target_qs(origin_qs);
}

int mad2_dsp_c54x_test_fcch_sweep_origin(uint64_t close_qs,
                                         int sweep_complete,
                                         uint64_t *origin_qs)
{
    return ctsi_fcch_sweep_origin(close_qs, sweep_complete, origin_qs);
}

int mad2_dsp_c54x_test_fcch_origin_stale(uint64_t origin_qs,
                                          uint64_t now_qs)
{
    return ctsi_fcch_origin_stale(origin_qs, now_qs);
}

int mad2_dsp_c54x_test_fcch_refinement_complete(uint16_t epoch_stage,
                                                uint16_t p04,
                                                uint16_t active_p0f,
                                                int phasebank)
{
    return ctsi_fcch_refinement_complete(epoch_stage, p04, active_p0f, phasebank);
}

uint16_t mad2_dsp_c54x_test_fcch_close_stage(uint16_t current_stage,
                                             int detector_terminal)
{
    return ctsi_fcch_close_stage(current_stage, detector_terminal);
}

int mad2_dsp_c54x_test_fcch_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_fcch_p29_sequence_advance(sequence_stage, value,
                                          p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_capture_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_capture_p29_sequence_advance(sequence_stage, value,
                                             p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_sweep_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_measurement_p29_sweep_advance(sequence_state, value,
                                              p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_sweep_complete(
    uint16_t sequence_state)
{
    return ctsi_measurement_p29_sweep_complete(sequence_state);
}

int mad2_dsp_c54x_test_measurement_p29_image_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_measurement_p29_image_advance(sequence_state, value,
                                              p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_image_complete(
    uint16_t sequence_state)
{
    return ctsi_measurement_p29_image_complete(sequence_state);
}

uint16_t mad2_dsp_c54x_test_p03_compare_completion(
    uint16_t port3_latch, uint16_t active_port0f_value,
    int active_phasebank)
{
    return ctsi_p03_compare_completion(port3_latch, active_port0f_value,
                                       active_phasebank);
}

#endif

void ctsi_rx_block_async_service(Dsp54MachineStamp now, struct CobbaRfState *rf)
{
    Dsp54RfBlockAdvance advance;
    Dsp54RfRxBlockGateVector producer_gates;
    uint64_t deadline, events, elapsed_qs;
    Dsp54RfScheduleSnapshot rf_before;

    /* Nothing can produce before the peripheral's next deadline. Keep the
     * full gate snapshot and due-advance on the actual edge; their not-due
     * paths have no device or observer side effects. */
    if (!g_rf_block_next || now.mono_cycles < g_rf_block_next)
        return;
    producer_gates = ctsi_rx_block_gate_vector(rf && rf->radio.on);
    if (!producer_gates.active ||
        !dsp54_bridge_rf_block_deadline_advance_due(
            g_bc, now.mono_cycles, DSP54_RF_BLOCK_SERVICE_ASYNC, &advance))
        return;
    producer_gates.due = 1u;
    deadline = advance.deadline;
    events = advance.events;
    elapsed_qs = advance.elapsed_qs;
    rf_before = advance.before;
    ++g_rf_block_generation;
    dsp54_bridge_rf_schedule_edge(g_bc,
        advance.reason, rf_before, g_host_cycle,
        now.mono_cycles, now.dsp_steps, deadline, events, 1);

    if (g_hot_env.ctsi_fcch_epoch_trace &&
        g_bc->fcch_epoch_stage == FCCH_EPOCH_COMMITTED &&
        deadline == g_frame_tick_next)
        fprintf(stderr,
                "[dsp54] CTSI-SCH-BLOCK edge=%llu now=%llu p03=%04x "
                "p04=%04x mode=%04x desc=%04x win=%04x events=%llu\n",
                (unsigned long long)deadline,
                (unsigned long long)now.mono_cycles,
                g_port3_latch, g_port4_latch,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00AFu) : 0u,
                (unsigned long long)events);

#if C54X_DIAGNOSTIC_BUILD
    int refill_trace_admitted = dsp54_rf_refill_trace_admit(now.dsp_steps);
    CobbaRfContractState refill_rf;
    uint32_t refill_fifo_generation;
    if (refill_trace_admitted) {
        refill_fifo_generation = rf->handset.fifo_block_generation;
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_begin(&refill_rf, refill_fifo_generation);
    }
#endif
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    Dsp54RfProducerOwnership ownership = dsp54_bridge_rf_produce_window_with_gates(
        &cobba_owner, cobba_rf_receiver_channel(&cobba_owner), elapsed_qs,
        DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE, producer_gates);
#if C54X_DIAGNOSTIC_BUILD
    if (refill_trace_admitted) {
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_finish(&refill_rf,
            rf->handset.fifo_block_generation, g_host_cycle,
            now.mono_cycles, now.dsp_steps, deadline, g_rf_block_next,
            events, g_rf_block_generation);
    }
#endif
    if (ownership == DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM)
        return; /* Deadline/air service advanced, diagnostic INT0 already sent. */
    rf_window_note_block((unsigned)events);
    ctsi_rx_block_note_delivery(now.mono_cycles);
    if (!g_bc->pa09_compare.live_edge_block_hidden)
        ctsi_int0_deliver(now, "rf-block", events);
    ctsi_rx_edge_ledger_block(now, rf, "async-service", deadline,
                              g_rf_block_next, events);
    p0000_window_block(now, rf, "async-service", deadline,
                       g_rf_block_next, events);
}

/* The seven words immediately preceding the 0x3695 terminal handler are the
 * only ROM event positions that fit the observed one-frame phase script.  Keep
 * the classifier explicit: values read past DROM[0xB00E] (0x3986, 0x3A09,
 * ...) must not silently become new phase targets in the unified probe. */
int ctsi_unified_active_word(uint16_t val, uint32_t *phase_qs)
{
    uint32_t phase;

    switch (val) {
    case 0x1072u: phase = 4210u; break;
    case 0x01F4u: phase = 500u; break;
    case 0x03E8u: phase = 1000u; break;
    case 0x0612u: phase = 1554u; break;
    case 0x09C4u: phase = 2500u; break;
    case 0x0BB8u: phase = 3000u; break;
    case 0x0ED8u: phase = 3800u; break;
    default:
        return 0;
    }
    if (phase_qs)
        *phase_qs = phase;
    return 1;
}

/* DSP54_CTSI_CANDIDATE is deliberately an observer, not another CTSI model.
 * `raw_qs` is the unmodified hardware-clock view, `epoch_qs`/`epoch_bias_qs`
 * describe a hypothetical local counter, and `frame_deadline` mirrors the
 * legacy ft_next executor.  The port-0F record similarly observes the
 * existing one-shot; neither record is used to calculate or dispatch an
 * event. */
static struct {
    uint64_t raw_qs;
    uint64_t epoch_qs;
    int64_t epoch_bias_qs;
    int64_t last_rephase_qs;
    uint64_t frame_deadline;
    uint64_t frame_generation;
    struct {
        uint16_t value;
        uint64_t generation;
        uint64_t programmed_raw_qs;
        uint64_t old_deadline;
        uint64_t deadline;
        int armed;
    } p0f;
    unsigned log_n;
    unsigned boot_log_n;
    unsigned postlock_log_n;
    unsigned mandatory_log_n;
} g_ctsi_candidate;

static uint64_t ctsi_candidate_raw_qs(Dsp54MachineStamp now)
{
    return now.mono_cycles / 12u;
}

static uint16_t ctsi_candidate_local_p10(void)
{
    return (uint16_t)((int64_t)g_ctsi_candidate.raw_qs +
                      g_ctsi_candidate.epoch_bias_qs);
}

void ctsi_candidate_log(const char *event,
                               uint64_t old_frame, uint64_t new_frame)
{
    CobbaRfContractState rf;
    int mandatory;

    if (!g_hot_env.ctsi_candidate)
        return;
    /* Keep a compact provenance prefix, then reserve the regular ledger for
     * the acquired lifecycle.  Rephase and HOLD-clear are explicit candidate
     * state transitions, so they use their own bounded reserve and cannot be
     * hidden by boot timer churn or consume the post-lock quota. */
    mandatory = !strcmp(event, "frame-sync") || !strcmp(event, "dsp-hold-clear");
    dsp54_diag_rf_contract_state(&rf);
    if (mandatory) {
        if (g_ctsi_candidate.mandatory_log_n >= 32u)
            return;
        g_ctsi_candidate.mandatory_log_n++;
    } else if (rf.bts_locked) {
        if (g_ctsi_candidate.postlock_log_n >= 128u)
            return;
        g_ctsi_candidate.postlock_log_n++;
    } else {
        if (g_ctsi_candidate.boot_log_n >= 8u)
            return;
        g_ctsi_candidate.boot_log_n++;
    }
    fprintf(stderr,
            "[dsp54] CTSI-CANDIDATE #%u event=%s raw_qs=%llu raw_p10=%04x "
            "epoch_qs=%llu epoch_bias_qs=%lld rephase_qs=%lld local_p10=%04x "
            "frame=%llu->%llu frame_gen=%llu p0f_gen=%llu p0f=%04x "
            "p0f_raw_qs=%llu p0f_legacy_deadline=%llu->%llu armed=%u bts_locked=%u\n",
            ++g_ctsi_candidate.log_n, event,
            (unsigned long long)g_ctsi_candidate.raw_qs,
            (unsigned)(g_ctsi_candidate.raw_qs & 0xffffu),
            (unsigned long long)g_ctsi_candidate.epoch_qs,
            (long long)g_ctsi_candidate.epoch_bias_qs,
            (long long)g_ctsi_candidate.last_rephase_qs,
            ctsi_candidate_local_p10(),
            (unsigned long long)old_frame, (unsigned long long)new_frame,
            (unsigned long long)g_ctsi_candidate.frame_generation,
            (unsigned long long)g_ctsi_candidate.p0f.generation,
            g_ctsi_candidate.p0f.value,
            (unsigned long long)g_ctsi_candidate.p0f.programmed_raw_qs,
            (unsigned long long)g_ctsi_candidate.p0f.old_deadline,
            (unsigned long long)g_ctsi_candidate.p0f.deadline,
            (unsigned)g_ctsi_candidate.p0f.armed,
            (unsigned)rf.bts_locked);
}

void ctsi_candidate_frame_set(Dsp54MachineStamp now, unsigned long long *frame,
                                     unsigned long long value, const char *event)
{
    uint64_t old = *frame;
    *frame = value;                 /* the legacy executor remains authoritative */
    ctsi_frame_ledger(event, now, old, value);
    if (!g_hot_env.ctsi_candidate)
        return;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
    if (value && !old)
        g_ctsi_candidate.epoch_qs = g_ctsi_candidate.raw_qs;
    g_ctsi_candidate.frame_deadline = value;
    g_ctsi_candidate.frame_generation++;
    ctsi_candidate_log(event, old, value);
}

void ctsi_candidate_frame_add(Mad2 *m, unsigned long long *frame,
                                     unsigned long long delta, const char *event)
{
    ctsi_candidate_frame_set(dsp54_machine_stamp(m), frame, *frame + delta, event);
}

/* A frame-sync correction already has a legacy executor below.  This helper
 * performs that same arithmetic, then records the inverse local-counter
 * rebase as a signed observation; the hypothetical p10 value is log-only. */
void ctsi_candidate_frame_rephase(Dsp54MachineStamp now, unsigned long long *frame,
                                         uint64_t delta_qs)
{
    uint64_t old = *frame;
    *frame += delta_qs * 12u;       /* preserve the existing executor exactly */
    ctsi_frame_ledger("frame-sync", now, old, *frame);
    if (!g_hot_env.ctsi_candidate)
        return;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
    g_ctsi_candidate.last_rephase_qs = -(int64_t)delta_qs;
    g_ctsi_candidate.epoch_bias_qs += g_ctsi_candidate.last_rephase_qs;
    g_ctsi_candidate.frame_deadline = *frame;
    g_ctsi_candidate.frame_generation++;
    ctsi_candidate_log("frame-sync", old, *frame);
}

/* DSP HOLD is a lifecycle boundary for the candidate ledger only.  It makes
 * no statement about hardware retention and does not touch the bridge timer,
 * RF cursor, DSP RAM, or any executor state. */
void ctsi_candidate_reset_on_dsp_hold(Dsp54MachineStamp now)
{
    unsigned log_n, boot_log_n, postlock_log_n, mandatory_log_n;

    if (!g_hot_env.ctsi_candidate)
        return;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
    ctsi_candidate_log("dsp-hold-clear",
                       g_ctsi_candidate.frame_deadline, 0);
    log_n = g_ctsi_candidate.log_n;
    boot_log_n = g_ctsi_candidate.boot_log_n;
    postlock_log_n = g_ctsi_candidate.postlock_log_n;
    mandatory_log_n = g_ctsi_candidate.mandatory_log_n;
    memset(&g_ctsi_candidate, 0, sizeof g_ctsi_candidate);
    g_ctsi_candidate.log_n = log_n;
    g_ctsi_candidate.boot_log_n = boot_log_n;
    g_ctsi_candidate.postlock_log_n = postlock_log_n;
    g_ctsi_candidate.mandatory_log_n = mandatory_log_n;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
}

void ctsi_candidate_p0f_program(Dsp54MachineStamp now, uint16_t value,
                                       uint64_t old_deadline,
                                       uint64_t deadline)
{
    if (!g_hot_env.ctsi_candidate)
        return;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
    g_ctsi_candidate.p0f.value = value;
    g_ctsi_candidate.p0f.generation++;
    g_ctsi_candidate.p0f.programmed_raw_qs = g_ctsi_candidate.raw_qs;
    g_ctsi_candidate.p0f.old_deadline = old_deadline;
    g_ctsi_candidate.p0f.deadline = deadline;
    g_ctsi_candidate.p0f.armed = deadline > now.mono_cycles;
    ctsi_candidate_log("p0f-program",
                       g_ctsi_candidate.frame_deadline,
                       g_ctsi_candidate.frame_deadline);
}

void ctsi_candidate_p0f_expiry(Dsp54MachineStamp now, uint64_t deadline)
{
    if (!g_hot_env.ctsi_candidate)
        return;
    g_ctsi_candidate.raw_qs = ctsi_candidate_raw_qs(now);
    g_ctsi_candidate.p0f.old_deadline = deadline;
    g_ctsi_candidate.p0f.deadline = 0;
    g_ctsi_candidate.p0f.armed = 0;
    ctsi_candidate_log("p0f-expiry",
                       g_ctsi_candidate.frame_deadline,
                       g_ctsi_candidate.frame_deadline);
}
