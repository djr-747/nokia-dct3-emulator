#include "gsm/radio/clocks.h"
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
static void synth_reseed_dwell(struct Dsp54BridgeCtx *ctx)
{
    if (ctx->rf_block_next)
        return;
    Dsp54RfScheduleSnapshot rf_before = dsp54_bridge_rf_schedule_snapshot(ctx);
    dsp54_bridge_rf_block_deadline_set(
        ctx, ctx->tick_svc.clock.rtc_mono + 32u * GSM_QS_PER_MCU_CYCLE);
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
 * outcome consumes a divider. A pending PLUSSA receive profile owns its
 * programmed pair even while the TX selector still names the serving cell.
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
    DspRadioReceiver rx;
    if (dsp_radio_read_receiver(&ctx->tick_svc.radio, &rx)) {
        selector.rx_available = 1u;
        selector.rx_channel = rx.channel;
    }
    return selector;
}

/* The ROM4 divider test consumes TX pairs without changing the RX
 * synthesizer. Only a search probe may expire the old acquisition lock.
 * A camped uplink burst must keep its lock until the next SCH handoff. */
static void synth_consume_tx_pair(struct Dsp54BridgeCtx *ctx, bool search)
{
    ctx->sem.synth.pll_valid = 1u;
    if (search) {
        CobbaRfOwner owner = cobba_rf_owner_from_radio(&ctx->tick_svc.radio);
        cobba_rf_expire_scan_lock(&owner);
    }
    ctx->sem.synth.staged_lo = 0u;
}

static int synth_apply_effect(struct Dsp54BridgeCtx *ctx, DspRadioRxEffect effect)
{
    CobbaRfOwner owner = cobba_rf_owner_from_radio(&ctx->tick_svc.radio);
    if (!owner.radio)
        return -1;
    bool stream_open = ctx->sem.rxstream_on != 0;
    CobbaRfTune tune = cobba_rf_receiver_apply(&owner, effect);
    if (!tune.delivered)
        return 1;

    /* Packed writes restart the search count even on the same channel.
     * Reseed the deadline only on a real unassigned change with a prior
     * SCH mapping. Open streams and timed output retain their cadence. */
    ctx->search_serve_n = 0;
    if (tune.changed_unassigned && tune.mapped && !stream_open &&
        !dsp54_bridge_timed_output_selected(ctx))
        synth_reseed_dwell(ctx);

    RfSynthModel model = (RfSynthModel)ctx->tick_svc.radio.rf_synth_model;
    if (!tune.locked && (model == RF_SYNTH_NSK || model == RF_SYNTH_NSB))
        ctsi_search_dwell_record_tune(ctx, tune.channel);
    cobba_meas_join_update(ctx, tune.channel);
    return 1;
}

static void synth_tune(struct Dsp54BridgeCtx *ctx, uint16_t channel)
{
    synth_apply_effect(ctx, (DspRadioRxEffect){
        .kind = DSP_RADIO_RX_TUNE_STROBE, .channel = channel,
    });
}

static void synth_untune(struct Dsp54BridgeCtx *ctx)
{
    synth_apply_effect(ctx, (DspRadioRxEffect){ .kind = DSP_RADIO_RX_UNTUNE });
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
        if (dsp54_synth_trace_routine_enabled())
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
    if (dsp54_synth_trace_routine_enabled())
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

Dsp54RxPath dsp54_bridge_rx_path(const Dsp54BridgeCtx *ctx)
{
    if (!ctx)
        return DSP54_RX_NORMAL;
    const Dsp54RfTopology topology = ctx->tick_svc.radio.rf_topology;
    const uint16_t reset = dsp54_rf_receive_clock(topology).reset_release_mask;
    if (!reset || (topology == DSP54_RF_TOPOLOGY_HAGAR && !dsp54_bridge_timed_output_selected(ctx)))
        return DSP54_RX_NORMAL;
    if (!(ctx->port0c_latch & reset))
        return DSP54_RX_COBBA_RESET;
    if (topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU)
        return ctx->sem.synth.pll_valid ? DSP54_RX_NORMAL : DSP54_RX_UNPROGRAMMED;
    const Dsp54Rom6SynthState *chip = &ctx->sem.synth.rom6;
    return chip->pll_valid || chip->config_valid || chip->gain_present
        ? DSP54_RX_NORMAL : DSP54_RX_UNPROGRAMMED;
}

void dsp54_rf_synth_require_receiver(struct Dsp54BridgeCtx *ctx,
                                    const char *boundary)
{
    Dsp54Rom6SynthResult r;
    Dsp54SynthTraceEvent event = { 0 };
    if (!dsp54_bridge_timed_output_selected(ctx))
        return;
    r = synth_resolve(ctx);
    const Dsp54Rom6SynthState *chip = &ctx->sem.synth.rom6;
    DspRadioReceiver rx;
    if (dsp_radio_read_receiver(&ctx->tick_svc.radio, &rx) &&
        (!chip->gain_valid || (rx.gain_valid && rx.gain_q15 == chip->gain_q15)) &&
        ((r.status == DSP54_ROM6_SYNTH_RESOLVED && rx.channel == r.channel) ||
         (r.status == DSP54_ROM6_SYNTH_NO_MATCH && rx.channel == COBBA_RF_ARFCN_NO_MATCH)))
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

static void synth_rom4_commit(struct Dsp54BridgeCtx *ctx, uint16_t lo, uint16_t value,
                              DspRadioRxEffectKind effect, bool timed)
{
    Dsp54RfSynthState *s = &ctx->sem.synth;
    const RfSynthModel model = (RfSynthModel)ctx->tick_svc.radio.rf_synth_model;

    /* Non-PLL setup writes do not replace the last completed PLL pair. */
    if (value == 0x0030u) {
        /* The single-band 71/116 MHz IFs share the same UHF divider.
         * During a capture the PLL can move to a neighbour while the
         * resident's TX selector still names the camped channel. */
        const bool capture = model == RF_SYNTH_LEGACY &&
            (ctx->port3_latch & 0x0100u) &&
            ctsi_plussa_capture_pending(ctx->rx.compare_selected, ctx->port4_latch,
                                        ctx->tick_svc.radio.rf_topology);
        Dsp54RfSynthSelector selector = {0};
        /* A timed transfer owns its pair at the compare. A direct
         * P31/P32 write can still be a serving-cell TX command. */
        if (!capture && !timed)
            selector = synth_selector_read(ctx);
        Dsp54RfSynthAction action = dsp54_rf_synth_rom4_action(
            model, s->band_control, lo, value,
            DSP54_RF_SYNTH_COMMAND_COMMIT, &selector);

        s->pll_lo = lo;
        s->pll_hi = value;
        s->pll_valid = 2u;
        switch (action.kind) {
        case DSP54_RF_SYNTH_ACTION_TX_CONSUME:
        case DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME:
            synth_consume_tx_pair(ctx, action.kind == DSP54_RF_SYNTH_ACTION_TX_CONSUME);
            return;
        case DSP54_RF_SYNTH_ACTION_RX_TUNE:
            s->pll_valid = 1u;
            synth_apply_effect(ctx, (DspRadioRxEffect){
                .kind = effect, .channel = action.channel,
            });
            if (dsp54_synth_trace_routine_enabled())
                fprintf(stderr, "[synth] TUNE ch=%u\n", action.channel);
            break;
        case DSP54_RF_SYNTH_ACTION_RX_UNTUNE:
            synth_untune(ctx);
            if (dsp54_synth_trace_routine_enabled())
                fprintf(stderr,
                        "[synth] REJECT lo=%04X hi=%04X p0c=%04X\n",
                        lo, value, s->band_control);
            break;
        case DSP54_RF_SYNTH_ACTION_NONE:
        case DSP54_RF_SYNTH_ACTION_OPAQUE:
            break;
        }
    }
}

void dsp54_rf_synth_plussa_deliver(struct Dsp54BridgeCtx *ctx, uint16_t target,
                                   uint16_t lo, uint16_t hi)
{
    CobbaRfOwner owner = cobba_rf_owner_from_radio(&ctx->tick_svc.radio);
    if (!owner.radio || !cobba_rf_enabled(&owner))
        return;
    /* ROM4 queues an inter-cell measurement and a return in the same
     * frame. The divider in each tuple supplies the actual carrier. */
    const DspRadioRxEffectKind effect =
        target == DSP54_PLUSSA_P04_MEASURE ? DSP_RADIO_RX_MEASURE :
        target == DSP54_PLUSSA_P04_RETURN ? DSP_RADIO_RX_RETURN : DSP_RADIO_RX_TUNE_STROBE;
    synth_rom4_commit(ctx, lo, hi, effect, true);
}

int dsp54_rf_synth_port_write(struct Dsp54BridgeCtx *ctx,
                              uint16_t pa, uint16_t value)
{
    Dsp54RfSynthState *s;
    Dsp54RfSynthRoute route;
    RfSynthModel model;
    int valid;

    if (!ctx || !dsp_radio_bound(&ctx->tick_svc.radio))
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
        if (dsp54_synth_trace_routine_enabled())
            fprintf(stderr, "[synth] P31<=%04X pc=%04X dsp=%llu\n", value,
                    dsp54_diag_pc(), (unsigned long long)ctx->tick_svc.clock.dsp_steps);
        return 1;
    }
    if (pa == 0x0Cu) {
        uint16_t old = s->band_control;
        DspRadioReceiver before = {0};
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
                     model == RF_SYNTH_DUAL_IF73_193) &&
                    dsp54_synth_trace_routine_enabled();
            if (trace && !valid)
                dsp_radio_read_receiver(&ctx->tick_svc.radio, &before);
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
                        (unsigned)before.channel,
                        valid ? (unsigned)action.channel :
                                (unsigned)COBBA_RF_ARFCN_UNTUNED);
            if (action.kind == DSP54_RF_SYNTH_ACTION_RX_UNTUNE)
                synth_untune(ctx);
        }
        return 0;
    }
    if (pa != 0x32u)
        return 0;

    if (dsp54_synth_trace_routine_enabled())
        fprintf(stderr, "[synth] P32<=%04X lo=%04X p0c=%04X pc=%04X dsp=%llu\n",
                value, s->staged_lo, s->band_control, dsp54_diag_pc(),
                (unsigned long long)ctx->tick_svc.clock.dsp_steps);

    synth_rom4_commit(ctx, s->staged_lo, value, DSP_RADIO_RX_TUNE_STROBE, false);
    s->staged_lo = 0u;
    return 1;
}
