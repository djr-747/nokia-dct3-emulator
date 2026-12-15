/* dsp54_ctsi_p0f: P0F phase-bank ownership and assignment edges. */
#include "dsp54_ctsi_p0f.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_diag.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Keep the P0F GSM event bank on its own fixed 5000-qs phase lattice.  The
 * visible P10 counter remains programmable through P0E and may temporarily
 * run with another terminal; this companion phase is advanced only by whole
 * crystal qsteps and therefore cannot inherit a modulo fold from that
 * transient terminal. */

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

uint32_t dsp54_ctsi_p0f_compare_phase(Dsp54BridgeCtx *c,
                                    Dsp54MachineStamp now, uint16_t target_qs,
                                    int *retained_bank)
{
    const uint32_t phase = dsp54_ctsi_p0f_phasebank_value(c, now);
    /* During the extended P0E period, the 0x1072 compare starts the
     * event sequence. If the retained phase has already passed it while
     * the running P10 counter has it ahead, use the running counter for
     * this arm. The retained bank continues advancing for later events. */
    *retained_bank = !(target_qs == 0x1072u && c->counter.period > 5000u &&
                       c->counter.count < target_qs && phase >= target_qs);
    return *retained_bank ? phase : c->counter.count;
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

/* Diag-only, off-default: DSP54_CTSI_BANKTRACE=1 logs every P0F bank
 * ownership edge (traffic-mark, serving-return, new-assignment retire)
 * with retained-vs-visible phase context.  Fires-only (no per-compare
 * output, capped); air frame needs DSP54_HOST_OBS=1. */
static int ctsi_banktrace_enabled(void)
{
    static int resolved = -1;

    if (resolved < 0) {
        const char *e = getenv("DSP54_CTSI_BANKTRACE");
        resolved = (e && *e) ? 1 : 0;
    }
    return resolved;
}

/* Before-state snapshot for the bank-trace line (diag-only). */
typedef struct {
    int valid;
    unsigned sel;
    int owns;
    unsigned inst;
    unsigned sh_valid;
    unsigned sh_edges;
    uint32_t sh_period;
} CtsiBankBefore;

static CtsiBankBefore ctsi_banktrace_snap(const Dsp54BridgeCtx *c)
{
    CtsiBankBefore b;

    memset(&b, 0, sizeof b);
    if (!c)
        return b;
    b.valid = c->ctsi_p0f_phasebank.valid ? 1 : 0;
    b.sel = c->ctsi_port0f_phasebank_selected;
    b.owns = dsp54_ctsi_p0f_phasebank_owns_compare(c) ? 1 : 0;
    b.inst = c->ctsi_install_boundary.pending;
    b.sh_valid = c->counter.shadow_valid ? 1u : 0u;
    b.sh_edges = c->counter.shadow_edges;
    b.sh_period = c->counter.shadow_period;
    return b;
}

static void ctsi_banktrace_log(const Dsp54BridgeCtx *c, const char *event,
                               uint32_t gen, uint16_t p03_old,
                               uint16_t p03_new, uint16_t p04_old,
                               CtsiBankBefore before)
{
    static unsigned n;
    CobbaRfContractState rf;
    int valid_after, owns_after;

    if (!ctsi_banktrace_enabled() || !c || !event || n >= 4096u)
        return;
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    valid_after = c->ctsi_p0f_phasebank.valid ? 1 : 0;
    owns_after = dsp54_ctsi_p0f_phasebank_owns_compare(c) ? 1 : 0;
    fprintf(stderr,
            "[dsp54] CTSI-BANK #%u event=%s air=%u lock=%u pc=%04x gen=%u "
            "p03=%04x->%04x p04=%04x valid=%d->%d sel=%u->%u "
            "bank_phase=%u bank_tick=%llu vis_count=%u vis_period=%u "
            "vis_tick=%llu owns=%d->%d flip=%d "
            "inst=%u sh=%u/%u/%u fa=%u tx=%u/%u/%llu/%u\n",
            ++n, event, rf.frame, rf.bts_locked ? 1u : 0u,
            dsp54_diag_pc(), gen, p03_old, p03_new, p04_old,
            before.valid, valid_after,
            before.sel, c->ctsi_port0f_phasebank_selected,
            c->ctsi_p0f_phasebank.phase_qs,
            (unsigned long long)c->ctsi_p0f_phasebank.tick_cycle,
            c->counter.count, c->counter.period,
            (unsigned long long)c->counter.tick_cycle,
            before.owns, owns_after,
            (before.valid && !valid_after) ? 1 : 0,
            before.inst,
            before.sh_valid, before.sh_edges, before.sh_period,
            c->counter.frame_anchored ? 1u : 0u,
            c->tx_frame_epoch_valid ? 1u : 0u,
            c->tx_frame_epoch_generation,
            (unsigned long long)c->tx_frame_epoch_next,
            c->tx_frame_epoch_phase_qs);
}

/* The first traffic close is an observation edge, not a phase transfer.  Keep
 * this predicate pure: only the externally visible P03/P04/P0F tuple and the
 * owned counter/bank latches may admit it. */
int dsp54_ctsi_p0f_traffic_mark_guard(const Dsp54BridgeCtx *c,
                                      uint16_t p03_old,
                                      uint16_t p03_new,
                                      uint16_t p04_old)
{
    return c &&
           p03_old == 0x0055u && p03_new == 0x0054u &&
           p04_old == 0x0299u &&
           c->ctsi_port0f_active_value == 0x01F4u &&
           c->ctsi_port0f_active_phasebank != 0u &&
           c->ctsi_port0f_phasebank_selected ==
               DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC &&
           c->ctsi_p0f_phasebank.valid &&
           c->counter.valid && c->counter.period == 5000u &&
           c->ctsi_install_boundary.pending == 0u;
}

/* Mark the first exact traffic close.  Repeated traffic closes are harmless:
 * once selected==2 this function leaves the state unchanged. */
int dsp54_ctsi_p0f_traffic_mark(Dsp54BridgeCtx *c,
                                uint16_t p03_old,
                                uint16_t p03_new,
                                uint16_t p04_old)
{
    CtsiBankBefore before = ctsi_banktrace_snap(c);

    if (!dsp54_ctsi_p0f_traffic_mark_guard(c, p03_old, p03_new, p04_old))
        return 0;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    ctsi_banktrace_log(c, "traffic-mark", 0u, p03_old, p03_new, p04_old,
                       before);
    return 1;
}

/* The serving-return edge is deliberately a different external tuple from
 * the first traffic close.  It retires the retained bank and releases its
 * compare ownership; the visible counter remains the ROM-programmed source
 * of truth throughout this external handoff. */
int dsp54_ctsi_p0f_serving_return_guard(const Dsp54BridgeCtx *c,
                                       uint16_t p03_old,
                                       uint16_t p03_new,
                                       uint16_t p04_old)
{
    return c &&
           p03_old == 0x0155u && p03_new == 0x0154u &&
           p04_old == 0x0834u &&
           c->ctsi_port0f_active_value == 0x01F4u &&
           c->ctsi_port0f_active_phasebank != 0u &&
           c->ctsi_port0f_phasebank_selected ==
               DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED &&
           c->ctsi_p0f_phasebank.valid &&
           c->counter.valid && c->counter.period == 5000u &&
           c->ctsi_install_boundary.pending == 0u;
}

/* Retire the retained bank at the serving-return edge.  This is an ownership
 * release only: do not advance or copy its phase into the visible counter.
 * Counter count/tick/period/generation, active compare classification, and
 * shadow reload are all externally visible ROM state and must remain exactly
 * as programmed.  Keep the hardware-selected P0F compare path selected while
 * invalidating only the retained phase validity; the scheduler then naturally
 * falls through to the visible counter until a later seed captures a fresh
 * retained bank. */
int dsp54_ctsi_p0f_serving_return(Dsp54BridgeCtx *c,
                                  uint16_t p03_old, uint16_t p03_new,
                                  uint16_t p04_old)
{
    CtsiBankBefore before = ctsi_banktrace_snap(c);

    if (!dsp54_ctsi_p0f_serving_return_guard(c, p03_old, p03_new, p04_old))
        return 0;
    c->ctsi_p0f_phasebank.valid = 0;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    ctsi_banktrace_log(c, "serving-return", 0u, p03_old, p03_new, p04_old,
                       before);
    return 1;
}

/* New-assignment retire.  A freshly activated Immediate Assignment is a
 * new transaction: the prior call's traffic P0F bank, install boundary,
 * and TX epoch must not survive into it.  No retune or SCH commit fires
 * on this path (the FCCH stage stays LOCKED across the release), so the
 * activation itself performs the serving-return/SCH-sync retire: ownership
 * release only (no counter/bias/compare-value edits).  The CTSI timebase
 * free-runs across the release, so the TX epoch is re-seeded from its own
 * retained SCH phase: the retained grid is still valid; only the absolute
 * next is re-based (it re-rolls strictly after now on first use) and the
 * generation advances.  An epoch that never committed (all-zero triple)
 * is left untouched rather than forged.  A NULL context selects the
 * active bridge for the RF-layer caller; unit tests pass an explicit
 * context.
 *
 * Same-cell exception (preserve_bank): when the new assignment is on
 * the same cell and the retained bank is clean (PRE_TRAFFIC: pre-traffic
 * or already returned), the BTS timebase never changed, so the retained
 * serving bank is still air-true even across an SDCCH <-> TCH channel
 * change: it keeps its validity, phase, tick, and selection untouched.
 * Only the install boundary and TX epoch reset as the new transaction.
 * A traffic-entangled bank (TRAFFIC_OBSERVED) belongs to the old
 * transaction and always fully retires.  The lazy gate below is the
 * sole preserve caller. */
static int dsp54_ctsi_p0f_new_assignment_inner(Dsp54BridgeCtx *c,
                                               int preserve_bank)
{
    Dsp54BridgeCtx *ctx = c ? c : dsp54_bridge_active_ctx();
    uint64_t scale;
    uint32_t phase;

    if (!ctx)
        return 0;
    {
        CtsiBankBefore before = ctsi_banktrace_snap(ctx);

        if (!preserve_bank) {
            ctx->ctsi_p0f_phasebank.valid = 0;
            if (ctx->ctsi_port0f_phasebank_selected !=
                    DSP54_CTSI_P0F_SELECTED_OFF)
                ctx->ctsi_port0f_phasebank_selected =
                    DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
        }
        ctsi_banktrace_log(ctx,
                           preserve_bank ? "new-assignment-preserved"
                                         : "new-assignment",
                           0u, 0u, 0u, 0u, before);
    }
    memset(&ctx->ctsi_install_boundary, 0,
           sizeof ctx->ctsi_install_boundary);
    if (!g_hot_env.ctsi_freeframe)
        return 1;
    if (!ctx->tx_frame_epoch_valid && !ctx->tx_frame_epoch_next &&
        !ctx->tx_frame_epoch_phase_qs)
        return 1;
    scale = ctx->slottimer_scale > 0 ?
            (uint64_t)ctx->slottimer_scale : 12u;
    phase = ctx->tx_frame_epoch_phase_qs % 5000u;
    ctx->tx_frame_epoch_next = ((uint64_t)phase + 5000u) * scale;
    ctx->tx_frame_epoch_phase_qs = phase;
    ctx->tx_frame_epoch_valid = 1;
    ++ctx->tx_frame_epoch_generation;
    return 1;
}

int dsp54_ctsi_p0f_new_assignment(Dsp54BridgeCtx *c)
{
    return dsp54_ctsi_p0f_new_assignment_inner(c, 0);
}

/* Lazy generation gate for the P0F program path: a new channel
 * assignment is a new transaction, so the first P0F program observed
 * under a new live rx_assignment generation retires the previous
 * transaction's bank before any compare model reads it.  Same-
 * generation programs (multi-compare P0F scripts) and unassigned idle
 * programs never retire.  Takes the cookie as plain values (no RF
 * aggregate reference) per DEBT-RADIO-001.
 *
 * Same-cell exception: when the new generation is on the same cell as
 * the previous one (arfcn/bsic equal on a fully-identified cell) and
 * the retained bank is clean (PRE_TRAFFIC), the BTS timebase never
 * changed, so the retained serving bank stays air-true even across an
 * SDCCH <-> TCH channel change and is preserved instead of released.
 * The install boundary and TX epoch still reset as the new
 * transaction.  A traffic-entangled bank (TRAFFIC_OBSERVED) belongs
 * to the old transaction and always fully retires, as does anything
 * on an unidentified cell (ARFCN 0): both fail closed to the full
 * retire. */
void dsp54_ctsi_p0f_retire_for_assignment(Dsp54BridgeCtx *ctx,
                                          unsigned valid,
                                          uint32_t generation,
                                          uint16_t arfcn,
                                          uint8_t bsic)
{
    Dsp54BridgeCtx *c = ctx ? ctx : dsp54_bridge_active_ctx();
    int same_cell;
    int preserve;

    if (!c || !valid || !generation ||
        generation == c->sem.ctsi_p0f_assignment_generation)
        return;
    same_cell = c->sem.ctsi_p0f_assignment_generation && arfcn != 0u &&
                c->sem.ctsi_p0f_assignment_arfcn == arfcn &&
                c->sem.ctsi_p0f_assignment_bsic == bsic;
    c->sem.ctsi_p0f_assignment_generation = generation;
    c->sem.ctsi_p0f_assignment_arfcn = arfcn;
    c->sem.ctsi_p0f_assignment_bsic = bsic;
    preserve = same_cell &&
               c->ctsi_p0f_phasebank.valid &&
               c->ctsi_port0f_phasebank_selected ==
                   DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    {
        CtsiBankBefore before = ctsi_banktrace_snap(c);

        (void)dsp54_ctsi_p0f_new_assignment_inner(c, preserve);
        ctsi_banktrace_log(c,
                           preserve ? "retire-for-assignment-preserved"
                                    : "retire-for-assignment",
                           generation, 0u, 0u, 0u, before);
    }
}
