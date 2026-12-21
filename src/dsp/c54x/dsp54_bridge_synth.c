#include "dsp54_bridge_synth.h"
#include "dsp54_rf_synth.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_rf_edge_contract.h"
#include "dct3_dsp54.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "dsp/host/dsp54_synth_trace.h"
#include "hw/cobba/cobba.h"
#include <stdio.h>
#include <stdlib.h>

static int synth_trace(void)
{
    static int enabled = -1;
    if (enabled < 0)
        enabled = getenv("DSP54_SYNTHTRACE") ? 1 : 0;
    return enabled;
}

/* A retune starts a new front-end dwell on real hardware: the synthesizer
 * settles on the new carrier and the 32-qs RX producer restarts.  DISARM
 * zeroes rf_block_next, so a tune landing inside a stream-closed gap leaves
 * no deadline for the tick AND-gate (radio.on && g_rxstream_on) to mature
 * in the brief post-tune windows.  Re-seed the same relative deadline the
 * P03 ARM path programs so those windows yield samples on the new carrier.
 * Re-seed only when a lock mapping exists (a previous acquisition): a tune
 * with no acquisition behind it — synth probing during the DSP firmware
 * download, as the 6150 does — must stay silent, or the spurious stream
 * wedges the boot handshake.  Post-acquisition scan retunes always find a
 * mapping, and the mapping (written once by the SCH handoff, preserved
 * across retune resets) outlives every excursion. */
static void synth_reseed_dwell(struct Dsp54BridgeCtx *ctx, uint32_t lock_fn,
                              uint64_t lock_read)
{
    uint64_t scale;
    uint64_t period;
    Dsp54RfScheduleSnapshot rf_before;

    hot_env_lazy();
    if (!g_hot_env.ctsi_rx_block_clock)
        return;
    if (!lock_fn && !lock_read)
        return;
    if (ctx->rf_block_next)
        return;
    scale = (uint64_t)(ctx->slottimer_scale > 0 ? ctx->slottimer_scale : 12);
    period = 32u * scale;
    rf_before = dsp54_bridge_rf_schedule_snapshot(ctx);
    dsp54_bridge_rf_block_deadline_set(
        ctx, ctx->tick_svc.clock.rtc_mono + period);
    ++ctx->rf_block_generation;
    dsp54_bridge_rf_schedule_edge(ctx,
        DSP54_RF_SCHEDULE_REASON_RETUNE_RESEED, rf_before,
        ctx->sem.host_cycle, ctx->tick_svc.clock.rtc_mono,
        ctx->tick_svc.clock.dsp_steps, 0u, 0u, 0);
}

/* ROM TX/RX builder mirror (mask-ROM fns 3FFB/4006, selected at A261,
 * identical across 6150/3210/5110): the RX builder adds the RX offset
 * [0x216B] to its channel word, the TX builder adds the TX offset [0x216C]
 * to [0x1931].  Both converge at the untagged 402A queue-store, so a queued
 * P31/P32 pair is TX-built iff it satisfies the TX-builder arithmetic
 * against the live words AND the ROM took the TX branch (both A261 flag
 * bits clear).  A TX pair must never retune RX: 6150 TX N=5051 (ch1 + 5050)
 * blanket-decoded as RX ch11 drags the receiver to dead air, and the
 * channel-0 runt N=5050 queuing ahead of the programmed TX channel does the
 * same via ch10.  The RX builder always wins ties (RX and TX decode to the
 * same channel, as on 3210 where both offsets are 5030). The IF73/193
 * formatter also emits the verified DCS half-step pair and an initial
 * GSM channel-zero pair during DCS acquisition. Other dual-band formula
 * matches use the GSM P0C latch. Remaining pairs can use the band-agnostic
 * camped-cell check (channel word == tuned carrier: 6150 TCH/MO uplink
 * pairs program with P0C bit4 clear).  Any unreadable/insane selector
 * state fails safe to the historical RX decode — so 3210/7110 keep exact
 * behavior.  LEGACY (5110/6110) joins the classification: its offsets tie
 * at 5030 so the formula can only tie (RX wins), and only the camped
 * outcome swallows — the MO RACH-TX pair (N=5090, RX-decodes ch60) while
 * camped on ch1.  Scan probes and RX-built pairs keep the historical tune.
 *
 * UNFAITHFULL: this samples DSP-private selector words at pair-decode time
 * to re-derive the ROM's A261 decision. The faithful replacement tags each
 * queued pair from the real TX/RX builder execution and preserves its timing.
 * Real RF hardware never sees that RAM; a faithful model would tag each
 * pair at queue time from observed execution (builder entry 3FFB vs 4006).
 * Sampling at decode time could misread intent if firmware mutated the
 * flags between deciding and queuing — hence the fail-safe-to-RX shape.
 * Step-exact 3210/7110 controls (plus 6150 MT/MO E2E) are the standing
 * proof it does not steer execution; remove this if execution-observed
 * tagging lands.  5110/6110 LEGACY changed intentionally (camped-TX
 * swallow), covered by their MT/MO E2E controls.
 * The NSK/NSB arming below extends this caveat to those models: same four
 * words, same fail-safe shape, no new private-RAM reads. */
static void synth_tx_release_stale_lock(struct Dsp54BridgeCtx *ctx);
/* Camped-cell TX shares the live-divider reads below (no new private-RAM
 * words): a genuine serving-cell uplink pair (6150 MO RACH-TX 27AC/0030,
 * N=5100) misses the N == [0x1931] + [0x216C] formula, whose mapping mirrors
 * scan-time TX probing and differs from live uplink bursts by an unmodeled
 * duplex offset.  The scalar selector is passed to the pure ROM4 adapter;
 * its result is the same band-agnostic camped-cell action. */
static Dsp54RfSynthSelector synth_selector_read(
    const struct Dsp54BridgeCtx *ctx)
{
    Dsp54RfSynthSelector selector = { 0 };

    if (!ctx || !ctx->dsp)
        return selector;
    selector.available = 1u;
    selector.tx_offset = dsp54_data_peek(ctx->dsp, 0x216Cu);
    selector.tx_channel = dsp54_data_peek(ctx->dsp, 0x1931u);
    selector.tx_flags_a = dsp54_data_peek(ctx->dsp, 0x194Au);
    selector.tx_flags_b = dsp54_data_peek(ctx->dsp, 0x194Bu);
    if (ctx->tick_svc.radio.rf) {
        selector.rx_available = 1u;
        selector.rx_channel = ctx->tick_svc.radio.rf->handset.synth_arfcn;
    }
    return selector;
}

/* A TX-builder pair is latched consumed like any tuned pair, but it must
 * never tune nor untune the receiver: only the RX-side tune is skipped, so
 * latch bytes and freshness match the legacy path and a later P0C edge
 * still sees a consumed pair.  Join-as-lock-only: release a stale
 * synth-lock mapping in acquisition/scan only (fresh locks preserved, and
 * in dedicated/assigned mode the swallow is a pure no-op consume with the
 * lock untouched — real HW keeps the RX synth on the assigned ARFCN while
 * TX-slot programming targets the TX path). */
static void synth_swallow_tx_pair(struct Dsp54BridgeCtx *ctx)
{
    Dsp54RfSynthState *s = &ctx->sem.synth;
    s->pll_valid = 1u;
    synth_tx_release_stale_lock(ctx);
    s->staged_lo = 0u;
}

/* Camped-cell TX consume: latch bookkeeping exactly like
 * synth_swallow_tx_pair, but no stale-lock release.  The release mirrors
 * the off-channel reset the scan-time TX pairs used to cause (blanket RX
 * decode dragging the receiver to dead air, lock cleared, ROM re-locking
 * on the next SCH commit).  An on-channel uplink pair causes no such
 * reset — the dedicated-mode lock is live (captures publishing) though
 * its FN timestamp predates the quiet establishment window — and no SCH
 * commit promptly restores it, so releasing drops every later capture
 * and stalls the very establishment the swallow was meant to unblock.
 * Real TX programming leaves the RX lock alone; so does this. */
static void synth_consume_camped_tx_pair(struct Dsp54BridgeCtx *ctx)
{
    Dsp54RfSynthState *s = &ctx->sem.synth;
    s->pll_valid = 1u;
    s->staged_lo = 0u;
}

/* Join-as-lock-only (6150 original-table TX pairs, N=5051 = ch1 + TX offset):
 * a TX-built pair must never retune RX, but in acquisition/scan the stale
 * synth-lock mapping must not survive it either.  Pre-tag code
 * blanket-decoded the pair as RX ch11, whose off-channel reset cleared
 * bts_locked; the ROM's next SCH commit then took a fresh mapping lock
 * (epoch 3->4, word187 reference form).  Mirror the lock effect alone:
 * when the held lock mapping is stale — older than one 51-multiframe
 * against the live air FN — release the flag so the ROM's own SCH handoff
 * re-locks fresh through the existing align_sch sites.  A fresh lock (e.g.
 * post-commit TX pairs) is preserved, as is an already-unlocked receiver.
 * In dedicated/assigned mode the swallow is a pure no-op consume: the
 * SCH re-lock rationale is acquisition/camping-era logic, and on real HW
 * the RX synth stays on the assigned ARFCN while TX-slot programming
 * targets the TX path.  Past first network access the same no-op applies:
 * a genuine RACH burst on the air (exact sync + CRC + re-encode match at
 * emission, or a lock-gated W0 request) proves the camping lock is
 * synchronized, and no SCH handoff follows a clear there — the release
 * tail would only strand post-release idle deaf on the camping cell.
 * Nothing else moves: no RF retune/untune (synth_arfcn kept), no
 * meas/AGC/status/serial change, no counter/clock/FN touch.  Legacy
 * models and RX ties retain the ROM4 adapter's RX decode. */
static void synth_tx_release_stale_lock(struct Dsp54BridgeCtx *ctx)
{
    uint32_t now_fn, lock_fn;

    /* Reuse the bridge-owned radio reference the tune path below reads;
     * no new aggregate spelling, no new consumer.  The dedicated gate is
     * the same rx_assignment.valid the tune path reads as was_assigned;
     * the post-access gate is the BTS RACH request count, which scans
     * (always pre-first-RACH) and fresh fixtures (zero) leave clear. */
    if (!ctx || !ctx->tick_svc.radio.rf ||
        !ctx->tick_svc.radio.rf->bts_locked)
        return;
    if (ctx->tick_svc.radio.rf->radio.rx_assignment.valid)
        return;
    if (ctx->tick_svc.radio.rf->bts.rach.request_count)
        return;
    now_fn = ctx->tick_svc.radio.rf->radio.fn;
    lock_fn = ctx->tick_svc.radio.rf->bts_lock_fn;
    if (now_fn > lock_fn && now_fn - lock_fn > 51u)
        ctx->tick_svc.radio.rf->bts_locked = 0;
}

static void synth_tune(struct Dsp54BridgeCtx *ctx, uint16_t channel)
{
    CobbaRfState *rf = ctx->tick_svc.radio.rf;
    uint16_t old_arfcn;
    int was_assigned;
    int stream_was_open;
    if (!rf)
        return;
    /* Every completed retune restarts the pre-P04 dwell persistence count:
     * power-scan dwells stay on tone; only a retune-free persistent hunt
     * reaches live air. Unconditional: the count is read solely by the
     * NSK/NSB dwell serve. */
    ctx->search_serve_n = 0;
    old_arfcn = rf->handset.synth_arfcn;
    was_assigned = rf->radio.rx_assignment.valid;
    stream_was_open = ctx->sem.rxstream_on != 0u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_receiver_tune(&cobba_owner, channel);
    /* Only a genuine unassigned retune into a closed stream restarts the
     * dwell: replaying the completed PLL pair for the current carrier
     * (scan scripts replay tables) keeps the cadence the ARM path
     * selected; dedicated-mode neighbour measurements (assignment valid)
     * and tunes with the stream already open keep theirs — a spurious
     * deadline there breaks the MM exchange (5110 service latch).  The
     * radio-off early return above leaves synth_arfcn unchanged, so it is
     * excluded here as well. */
    if (rf->handset.synth_arfcn != old_arfcn && !was_assigned &&
        !stream_was_open && !dsp54_bridge_timed_output_selected(ctx))
        synth_reseed_dwell(ctx, rf->bts_lock_fn, rf->bts_lock_read);
    /* NSK/NSB search-dwell channel walk: record unlocked tunes only (a
     * locked serving-cell camp is not search), on these models only. The
     * walk is read solely by the verify-revisit predicate, so recording
     * is behavior-free everywhere else. */
    {
        unsigned model = (unsigned)ctx->tick_svc.radio.rf_synth_model;
        if ((model == (unsigned)RF_SYNTH_NSK ||
             model == (unsigned)RF_SYNTH_NSB) && !rf->bts_locked)
            ctsi_search_dwell_record_tune(ctx, channel);
    }
    /* Tuned-power carrier→measurement join: latches this ARFCN's
     * carrier-derived codes when it is on the air above the floor
     * (locked or not), restores defaults otherwise. */
    cobba_meas_join_update(ctx, channel);
}

/* Retain P31/P32 for diagnostics. Only the timed output can deliver the
 * serial command. The SUMMA band pin acts on already delivered state. */
static int synth_serial_write(struct Dsp54BridgeCtx *ctx,
                              uint16_t pa, uint16_t value)
{
    Dsp54RfSynthState *s = &ctx->sem.synth;
    const char *chip = dsp54_bridge_summa_selected(ctx) ? "SUMMA" : "HAGAR";

    if (pa == 0x31u) {
        s->staged_lo = value;
        if (synth_trace())
            fprintf(stderr, "[synth] %s-OPAQUE P31<=%04X pc=%04X dsp=%llu\n",
                    chip, value, dsp54_diag_pc(),
                    (unsigned long long)ctx->tick_svc.clock.dsp_steps);
        return 1;
    }
    if (pa == 0x0Cu) {
        s->band_control = value;
        return 0;
    }
    if (pa != 0x32u)
        return 0;
    /* Retain the last complete raw command pair for observation. This is
     * separate from committed ROM6 chip state, updated only on P04 delivery. */
    s->pll_lo = s->staged_lo;
    s->pll_hi = value;
    s->pll_valid = 2u;
    if (synth_trace())
        fprintf(stderr,
                "[synth] %s-OPAQUE pair lo=%04X hi=%04X p0c=%04X pc=%04X dsp=%llu\n",
                chip, s->staged_lo, value, s->band_control, dsp54_diag_pc(),
                (unsigned long long)ctx->tick_svc.clock.dsp_steps);
    /* ROM6 P32 updates a retained command latch. The selected P04 timed
     * output path owns any later decode/apply; P32 must not tune early. */
    return 1;
}

static const char *rom6_resolution_label(Dsp54Rom6SynthStatus status)
{
    switch (status) {
    case DSP54_ROM6_SYNTH_NO_PLL: return "no-delivered-pll";
    case DSP54_ROM6_SYNTH_NO_CONFIG: return "no-delivered-config";
    case DSP54_ROM6_SYNTH_UNKNOWN_CONFIG: return "unmodeled-config";
    case DSP54_ROM6_SYNTH_INVALID_PLL: return "invalid-pll";
    case DSP54_ROM6_SYNTH_UNMODELED_PLL_MODE: return "unmodeled-pll-mode";
    case DSP54_ROM6_SYNTH_NO_MATCH: return "known-no-modeled-carrier";
    case DSP54_ROM6_SYNTH_UNKNOWN_GAIN: return "unmodeled-gain";
    case DSP54_ROM6_SYNTH_RESOLVED: return "resolved";
    }
    return "unmodeled-status";
}

static const char *rom6_gain_phase_label(const Dsp54Rom6SynthState *chip)
{
    switch (dsp54_rf_synth_rom6_gain_phase(chip)) {
    case DSP54_ROM6_GAIN_UNPROGRAMMED: return "unprogrammed";
    case DSP54_ROM6_GAIN_ORDINAL: return "ordinal";
    case DSP54_ROM6_GAIN_COMPANION: return "companion-hold";
    case DSP54_ROM6_GAIN_SETUP: return "setup-hold";
    case DSP54_ROM6_GAIN_UNKNOWN: return "unknown";
    }
    return "unknown";
}

static Dsp54Rom6SynthResult synth_resolve(const struct Dsp54BridgeCtx *ctx)
{
    const Dsp54RfSynthState *s = &ctx->sem.synth;
    return dsp54_bridge_summa_selected(ctx)
        ? dsp54_rf_synth_summa_resolve(&s->rom6, s->band_control)
        : dsp54_rf_synth_rom6_resolve(&s->rom6);
}

void dsp54_rf_synth_trace_resolution(const struct Dsp54BridgeCtx *ctx,
                                      Dsp54SynthTraceEvent *event)
{
    const Dsp54Rom6SynthState *chip;
    Dsp54Rom6SynthResult r;
    if (!ctx || !event)
        return;
    chip = &ctx->sem.synth.rom6;
    r = synth_resolve(ctx);
    event->resolution_label = rom6_resolution_label(r.status);
    event->resolution_status = (uint8_t)r.status;
    event->rx_config = chip->rx_config;
    event->config_valid = chip->config_valid;
    event->delivered_pll_lo = chip->pll_lo;
    event->delivered_pll_hi = chip->pll_hi;
    event->pll_valid = chip->pll_valid;
    event->candidate_mask = r.candidates.valid_mask;
    event->gsm_candidate = r.candidates.gsm_channel;
    event->dcs_candidate = r.candidates.dcs_channel;
    event->resolved_channel = r.channel;
    event->gain_word = chip->gain_word;
    event->gain_phase_label = rom6_gain_phase_label(chip);
    event->gain_present = chip->gain_present;
    event->gain_valid = chip->gain_valid;
    event->gain_index = chip->gain_index;
    event->gain_q15 = chip->gain_q15;
}

void dsp54_rf_synth_require_receiver(struct Dsp54BridgeCtx *ctx,
                                    const char *boundary)
{
    Dsp54Rom6SynthResult r;
    Dsp54SynthTraceEvent event = { 0 };
    if (!dsp54_bridge_timed_output_selected(ctx))
        return;
    r = synth_resolve(ctx);
    if (ctx->tick_svc.radio.rf &&
        (!ctx->sem.synth.rom6.gain_valid ||
         (ctx->tick_svc.radio.rf->handset.rx_gain_valid &&
          cobba_rf_receiver_gain_q15(&ctx->tick_svc.radio.rf->handset) ==
              ctx->sem.synth.rom6.gain_q15)) &&
        ((r.status == DSP54_ROM6_SYNTH_RESOLVED &&
          ctx->tick_svc.radio.rf->handset.synth_arfcn == r.channel) ||
         (r.status == DSP54_ROM6_SYNTH_NO_MATCH &&
          ctx->tick_svc.radio.rf->handset.synth_arfcn == COBBA_RF_ARFCN_NO_MATCH)))
        return;
    event.kind = DSP54_SYNTH_TRACE_RF_CONSUMPTION_FAULT;
    event.boundary_label = boundary;
    event.host_cycle = ctx->sem.host_cycle;
    event.rtc_mono = ctx->tick_svc.clock.rtc_mono;
    event.dsp_steps = ctx->tick_svc.clock.dsp_steps;
    dsp54_rf_synth_trace_resolution(ctx, &event);
    if (r.status == DSP54_ROM6_SYNTH_RESOLVED ||
        r.status == DSP54_ROM6_SYNTH_NO_MATCH)
        event.resolution_label = "receiver-sink-mismatch";
    dsp54_synth_trace_emit(&event);
    /* An unresolved receiver must not enter COBBA's existing last-channel or
     * BTS fallback. Observation and staging alone never invoke this guard. */
    dsp54_rf_edge_fault_terminate();
}

static int synth_apply_effect(struct Dsp54BridgeCtx *ctx, Dsp54Rom6RxEffect effect)
{
    if (!ctx->tick_svc.radio.rf)
        return -1;
    switch (effect.kind) {
    case DSP54_ROM6_RX_EFFECT_GAIN: {
        CobbaRfOwner owner = cobba_rf_owner_from_state(ctx->tick_svc.radio.rf);
        cobba_rf_receiver_gain_set(&owner, effect.gain_q15);
        break;
    }
    case DSP54_ROM6_RX_EFFECT_TUNE:
    case DSP54_ROM6_RX_EFFECT_NO_CARRIER: {
        const uint16_t selection = effect.kind == DSP54_ROM6_RX_EFFECT_NO_CARRIER
            ? COBBA_RF_ARFCN_NO_MATCH : effect.channel;
        /* Replaying an unchanged PLL/configuration must not restart dwell,
         * acquisition, or FIFO state. Apply only a needed sink selection.
         * A known unmatched count is never an untuned/BTS fallback. */
        if (ctx->tick_svc.radio.rf->handset.synth_arfcn != selection)
            synth_tune(ctx, selection);
        break;
    }
    case DSP54_ROM6_RX_EFFECT_UNTUNE:
        cobba_rf_receiver_untune(&ctx->tick_svc.radio.rf->handset);
        break;
    case DSP54_ROM6_RX_EFFECT_NONE:
        break;
    }
    return 1;
}

int dsp54_rf_synth_timed_output_apply(struct Dsp54BridgeCtx *ctx,
                                      uint16_t p30, uint16_t lo, uint16_t hi,
                                      Dsp54Rom6SynthResult *result)
{
    Dsp54Rom6SynthResult r;
    if (!ctx)
        return -1;
    Dsp54RfSynthState *s = &ctx->sem.synth;
    const int summa = dsp54_bridge_summa_selected(ctx);
    const int handled = summa
        ? dsp54_rf_synth_summa_deliver(&s->rom6, s->band_control, p30, lo, hi, &r)
        : dsp54_rf_synth_rom6_deliver(&s->rom6, lo, hi, &r);
    if (!handled)
        return 0;
    if (result)
        *result = r;
    return synth_apply_effect(ctx, summa ? dsp54_rf_synth_pll_effect(&r)
        : dsp54_rf_synth_rom6_rx_effect(&s->rom6, hi, &r));
}

int dsp54_rf_synth_port_write(struct Dsp54BridgeCtx *ctx,
                              uint16_t pa, uint16_t value)
{
    Dsp54RfSynthState *s;
    Dsp54RfSynthRoute route;
    RfSynthModel model;
    int valid;

    if (!ctx || !ctx->tick_svc.radio.rf)
        return 0;
    route = dsp54_rf_synth_classify(
        (Dsp54RfProtocol)ctx->tick_svc.radio.dsp_image_protocol);
    s = &ctx->sem.synth;
    if (route == DSP54_RF_SYNTH_ROUTE_TIMED_SERIAL) {
        const uint16_t old_band = s->band_control;
        int handled = synth_serial_write(ctx, pa, value);
        if (pa == 0x0Cu && dsp54_bridge_summa_selected(ctx) &&
            ((old_band ^ value) & 0x10u) && s->rom6.pll_valid) {
            Dsp54Rom6SynthResult r = synth_resolve(ctx);
            s->rom6.rx_path = r.rx_path;
            s->rom6.status = r.status;
            s->rom6.channel = r.channel;
            synth_apply_effect(ctx, dsp54_rf_synth_pll_effect(&r));
        }
        return handled;
    }
    if (route != DSP54_RF_SYNTH_ROUTE_ROM4_PACKED)
        return 0;
    model = (RfSynthModel)ctx->tick_svc.radio.rf_synth_model;

    if (pa == 0x31u) {
        s->staged_lo = value;
        if (synth_trace())
            fprintf(stderr, "[synth] P31<=%04X pc=%04X dsp=%llu\n", value,
                    dsp54_diag_pc(), (unsigned long long)ctx->tick_svc.clock.dsp_steps);
        return 1;
    }
    if (pa == 0x0Cu) {
        uint16_t old = s->band_control;
        uint16_t old_synth;
        int trace;
        s->band_control = value;
        /* P0C remains an ordinary peripheral write for generic readback. */
        if (model != RF_SYNTH_LEGACY && s->pll_valid == 2u &&
            ((old ^ value) & 0x0010u)) {
            s->pll_valid = 1u;
            Dsp54RfSynthAction action = dsp54_rf_synth_rom4_action(
                model, value, s->pll_lo, s->pll_hi,
                DSP54_RF_SYNTH_COMMAND_BAND_RESELECT, NULL);
            valid = action.kind == DSP54_RF_SYNTH_ACTION_RX_TUNE;
            trace = (valid || model == RF_SYNTH_DUAL_IF71_187 ||
                     model == RF_SYNTH_DUAL_IF73_193) ? synth_trace() : 0;
            old_synth = trace && !valid ?
                ctx->tick_svc.radio.rf->handset.synth_arfcn : 0u;
            if (valid)
                synth_tune(ctx, action.channel);
            if (trace)
                fprintf(stderr,
                        valid ? "[synth] TUNE ch=%u p0c=%04X\n" :
                                "[synth] P0C-REDECODE-UNTUNE pc=%04X p0c=%04X "
                                "dsp=%llu pll=%04X/%04X synth=%04X->%04X\n",
                        valid ? (unsigned)action.channel :
                                (unsigned)dsp54_diag_pc(),
                        (unsigned)value,
                        (unsigned long long)ctx->tick_svc.clock.dsp_steps,
                        (unsigned)s->pll_lo, (unsigned)s->pll_hi,
                        (unsigned)old_synth,
                        valid ? (unsigned)action.channel :
                                (unsigned)COBBA_RF_ARFCN_UNTUNED);
            if (action.kind == DSP54_RF_SYNTH_ACTION_RX_UNTUNE)
                cobba_rf_receiver_untune(&ctx->tick_svc.radio.rf->handset);
        }
        return 0;
    }
    if (pa != 0x32u)
        return 0;

    if (synth_trace())
        fprintf(stderr, "[synth] P32<=%04X lo=%04X p0c=%04X pc=%04X dsp=%llu\n",
                value, s->staged_lo, s->band_control, dsp54_diag_pc(),
                (unsigned long long)ctx->tick_svc.clock.dsp_steps);

    /* Non-PLL setup writes do not replace the last completed PLL pair. */
    if (value == 0x0030u) {
        Dsp54RfSynthSelector selector = synth_selector_read(ctx);
        Dsp54RfSynthAction action = dsp54_rf_synth_rom4_action(
            model, s->band_control, s->staged_lo, value,
            DSP54_RF_SYNTH_COMMAND_COMMIT, &selector);

        s->pll_lo = s->staged_lo;
        s->pll_hi = value;
        s->pll_valid = 2u;
        switch (action.kind) {
        case DSP54_RF_SYNTH_ACTION_TX_CONSUME:
            synth_swallow_tx_pair(ctx);
            return 1;
        case DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME:
            synth_consume_camped_tx_pair(ctx);
            return 1;
        case DSP54_RF_SYNTH_ACTION_RX_TUNE:
            s->pll_valid = 1u;
            synth_tune(ctx, action.channel);
            if (synth_trace())
                fprintf(stderr, "[synth] TUNE ch=%u\n", action.channel);
            break;
        case DSP54_RF_SYNTH_ACTION_RX_UNTUNE:
            cobba_rf_receiver_untune(&ctx->tick_svc.radio.rf->handset);
            if (synth_trace())
                fprintf(stderr,
                        "[synth] REJECT lo=%04X hi=%04X p0c=%04X\n",
                        s->staged_lo, value, s->band_control);
            break;
        case DSP54_RF_SYNTH_ACTION_NONE:
        case DSP54_RF_SYNTH_ACTION_OPAQUE:
            break;
        }
    }
    s->staged_lo = 0u;
    return 1;
}
