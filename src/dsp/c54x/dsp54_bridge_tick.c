#include "dsp54_bridge_tick.h"
#include "mad2_dsp_c54x.h"
#include "dsp54_descriptor_oracle.h"
/* Tick order: radio master clock, CTSI receive deadlines, C54x slice,
 * transmit service, then PCM output. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_bridge_rf_edge.h"
#include "mad2/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_acquisition.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_rf_monitor_bridge.h"
#include <stdlib.h>
#include <stdio.h>
#include <limits.h>
#include <string.h>

#include "dsp54_bridge_tick_empty_rf.h"
#include "dsp54_bridge_tick_pa09_private.h"

#if defined(DSP54_TEST_HOOKS)
unsigned g_test_fifo_counter_fault;
uint64_t g_test_confirmed_edge_qs;
uint64_t g_test_hidden_feed_count;
int g_test_confirmed_edge_pending;
int g_test_hidden_feed_failure;
int g_test_fifo_source_gap;
int16_t g_test_sch_window[DSP54_PA09_ACQUISITION_WINDOW_WORDS];
unsigned g_test_sch_window_offset;
int g_test_sch_window_active;

void dsp54_bridge_pa09_test_load_sch_window(const int16_t *window,
                                            unsigned count)
{
    if (!window || count != DSP54_PA09_ACQUISITION_WINDOW_WORDS) {
        g_test_sch_window_active = 0;
        g_test_sch_window_offset = 0u;
        return;
    }
    memcpy(g_test_sch_window, window, sizeof g_test_sch_window);
    g_test_sch_window_offset = 0u;
    g_test_sch_window_active = 1;
}

void dsp54_bridge_pa09_test_clear_sch_window(void)
{
    g_test_sch_window_active = 0;
    g_test_sch_window_offset = 0u;
}

void dsp54_bridge_pa09_test_confirm_edge_on_next_hidden_feed(uint64_t edge_qs)
{
    g_test_confirmed_edge_qs = edge_qs;
    g_test_confirmed_edge_pending = 1;
}

uint64_t dsp54_bridge_pa09_test_hidden_feed_count(void)
{
    return g_test_hidden_feed_count;
}

void dsp54_bridge_pa09_test_fail_next_hidden_feed(void)
{
    g_test_hidden_feed_failure = 1;
}

void dsp54_bridge_test_rf_fifo_source_gap(void)
{
    g_test_fifo_source_gap = 1;
}

void pa09_test_publish_confirmed_edge(
    CobbaRadioAcquisition *acquisition, CobbaRfOwner *owner)
{
    CobbaRadioFcchSignal *signal;
    if (!g_test_confirmed_edge_pending || !acquisition || !owner ||
        !owner->radio)
        return;
    signal = &acquisition->fcch_signal;
    if (g_test_confirmed_edge_qs == UINT64_MAX &&
        signal->last_sample_qs >= DSP54_PA09_PRODUCER_CADENCE_QS - 1u)
        g_test_confirmed_edge_qs = signal->last_sample_qs -
            (DSP54_PA09_PRODUCER_CADENCE_QS - 1u);
    signal->anchor_qs = g_test_confirmed_edge_qs;
    signal->lattice_period_qs = acquisition->rpf > 0
        ? (uint64_t)(unsigned)acquisition->rpf : 50000u;
    signal->anchor_confidence = 32u;
    signal->anchor_arfcn = cobba_rf_receiver_channel(owner);
    signal->anchor_capture_epoch = owner->radio->capture_epoch;
    signal->anchor_owner_epoch = signal->owner_epoch;
    signal->anchor_counter_epoch = signal->counter_epoch;
    signal->anchor_stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
    signal->anchor_valid = 1u;
    g_test_confirmed_edge_pending = 0;
}

void dsp54_bridge_test_rf_fifo_counter_fault(unsigned counter)
{
    g_test_fifo_counter_fault = counter <= 2u ? counter : 0u;
}
#endif

void dsp54_bridge_tx_iq_observer_bind(
    struct Dsp54BridgeCtx *bridge,
    const struct GsmRadioTxIqObserver *observer)
{
    if (bridge)
        bridge->rach_service.tx_iq_observer = observer;
}

/* The local serving clock also supplies the release edge of a queued
 * RACH. Before serving sync, a programmed GSM period and an armed fine
 * match expose wrap and compare independently to the TX scheduler. */
int c54x_native_tx_timing(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                          CobbaRfTxTiming *out)
{
    const uint64_t scale = GSM_QS_PER_MCU_CYCLE;
    if (!out || !bridge)
        return 0;
    if (bridge->sem.rf_runtime)
        bridge->sem.rf_runtime->tail_until = 0;
    *out = (CobbaRfTxTiming){
        .now_cycle = now.mono_cycles,
        .cycles_per_qs = GSM_QS_PER_MCU_CYCLE,
    };
    if (bridge->sch_frame_origin) {
        out->frame_next = ctsi_sch_frame_next(bridge, now.mono_cycles);
        out->frame_period_cycles = GSM_MCU_CYCLES_PER_FRAME;
        out->timing_generation = ctsi_sch_frame_generation(bridge, out->frame_next);
        out->anchor_generation = bridge->sem.rf_sync_generation;
        out->frame_phase_qs = (bridge->sch_frame_origin / scale) % GSM_QS_PER_FRAME;
    } else {
        Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
        const uint64_t tick = now.mono_cycles / scale;
        uint64_t wrap, compare;
        if (!fc->counter.epoch_generation || !c54x_rf_frame_period(fc) ||
            !fc->compare_valid || !fc->compare_armed ||
            dsp54_rf_counter_next_equality_tick(&fc->counter, tick, 0u,
                DSP54_RF_COUNTER_STRICTLY_FUTURE, &wrap) != DSP54_RF_COUNTER_OK ||
            dsp54_rf_counter_next_equality_tick(&fc->counter, tick, fc->compare,
                DSP54_RF_COUNTER_STRICTLY_FUTURE, &compare) != DSP54_RF_COUNTER_OK ||
            wrap > UINT64_MAX / scale || compare > UINT64_MAX / scale)
            return 0;
        out->frame_wrap_cycle = wrap * scale;
        out->frame_next = out->compare_edge_cycle = compare * scale;
        out->frame_period_cycles = ((uint64_t)fc->counter.top + 1u) * scale;
        out->compare_value = fc->compare;
        out->compare_armed = out->compare_valid = 1;
        out->timing_generation = fc->timing_generation;
        out->anchor_generation = dsp54_bridge_rf_anchor_epoch(fc);
    }
    out->phase_valid = out->unified_valid = 1;
    return 1;
}

/* The opt-in descriptor oracle owns INT0 for its admitted edge. */
void dsp54_bridge_descriptor_oracle_service(Dsp54BridgeCtx *bridge,
    Dsp54MachineStamp now, CobbaRfOwner *owner, uint64_t cycles_per_qs)
{
    if (bridge && bridge == dsp54_bridge_active_ctx() &&
        dsp54_descriptor_oracle_tick(bridge, bridge->dsp, owner,
                                               now.mono_cycles, cycles_per_qs))
        ctsi_int0_deliver(now, "descriptor-oracle-UNFAITHFULL", 1u);
}

void dsp54_bridge_accif_service(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    uint16_t requests = dsp54_accessory_service(&bridge->accessory, dsp54_bridge_accif_baud(bridge),
                                                now.mono_cycles, dsp54_bridge_requests_read_pa1(bridge));
    if (requests) {
        dsp54_bridge_requests_assert(bridge, now, requests);
        cmdlevel_eval();
    }
}

void dsp54_bridge_rf_master_at(CobbaRfOwner *owner, uint64_t rtc)
{
    GsmBtsState *bts = owner->bts;
    if (bts && *owner->rf_master_service_valid && !*owner->rf_master_service_dirty &&
        *owner->bts_on && rtc >= bts->clock.cycle &&
        gsm_bts_clock_qs_for_cycle(rtc) == bts->clock.qs)
        bts->clock.cycle = rtc;
    else
        cobba_rf_master_cycle_after_init(owner, rtc);
}

static bool rf_grant_projects_ports(Dsp54BridgeCtx *bridge,
                                    const DspTickServices *svc, bool ports_clear)
{
    uint64_t end = svc->clock.rtc_mono;
    uint64_t start = bridge->sem.dsp_advanced_cycle;
    if (end <= start || end - start <= 1u ||
        (start + 1u) / GSM_QS_PER_MCU_CYCLE == end / GSM_QS_PER_MCU_CYCLE)
        return false;
    if (bridge->state != 1 || !bridge->dsp_run || !bridge->cosim_active ||
        /* P03 fills the FIFO before this grant. Its last word must
         * already be on air, including when the grant ends on a tick. */
        (bridge->rf_block_next && bridge->rf_block_next <= end) ||
        (!ports_clear && dsp54_bridge_port_deadline(bridge, 0) <= end) ||
        dsp54_pa09_busy(&bridge->pa09_compare))
        return false;
    uint64_t remainder = bridge->dsp_cycle_remainder;
    unsigned max_ratio_num = dsp54_clock_state(bridge->dsp).enabled
        ? 12u : (unsigned)bridge->sem.ratio_num;
    return dsp54_tick_ratio_clocks(end - start, max_ratio_num, bridge->sem.ratio_den,
                                   &remainder) <= INT_MAX;
}

CobbaRfOwner *dsp54_port_radio_owner(Dsp54BridgeCtx *bridge, CobbaRfOwner *scratch)
{
    const DspRadioPort *radio = bridge ? &bridge->tick_svc.radio : NULL;
    Dsp54 *dsp = bridge ? bridge->dsp : NULL;
    if (dsp && dsp_radio_same_binding(radio, &dsp->tick_radio) &&
        !dsp->tick_rf_owner.producer_observer)
        return &dsp->tick_rf_owner;
    *scratch = cobba_rf_owner_from_radio(radio);
    return scratch;
}

static void tick_radio_detach(Dsp54BridgeCtx *bridge)
{
    if (bridge->dsp) {
        bridge->dsp->tick_radio = (DspRadioPort){0};
        bridge->dsp->tick_rf_owner = (CobbaRfOwner){0};
    }
    bridge->rach_service = (GsmRfRachServiceContext){
        .tx_iq_observer = bridge->rach_service.tx_iq_observer,
    };
}

void c54x_tick(void *ctx, const DspTickServices *svc)
{
    dsp54_bridge_tick_grant(ctx, svc, false);
}

void dsp54_bridge_tick_grant(void *ctx, const DspTickServices *svc, bool ports_clear)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !svc)
        return;
    /* No device is attached during a binding change. A powered-down
     * receiver still has a binding and must service the normal tick. */
    if (!dsp_radio_bound(&svc->radio)) {
        tick_radio_detach(bridge);
        return;
    }
    DspClock clk = svc->clock;
    Dsp54MachineStamp now = { clk.rtc_mono, clk.dsp_steps };
    if (!ports_clear && dsp54_accessory_deadline(&bridge->accessory) <= clk.rtc_mono)
        dsp54_bridge_accif_service(bridge, now);
    int timed_output = dsp54_bridge_timed_output_selected(bridge);
    /* Fault a restored unsupported scan latch before servicing RF. */
    if (!timed_output && dsp54_rf_p04_result((Dsp54RfProtocol)svc->radio.dsp_image_protocol,
                                             bridge->port4_latch).tick_preflight &&
        dsp54_bridge_rf_edge_preflight(
            bridge, &svc->radio, clk, bridge->port4_latch,
            bridge->port4_latch, DSP54_RF_EDGE_TICK))
        return;
    /* A sample belongs only to the current host tick.  Make consumers fall
     * back to live reads until the post-slice sample below is published
     * (important when a DSP store hook invokes CMDLEVEL during the slice). */
    if (bridge->dsp)
        bridge->dsp->ring_sample.valid = 0;
    CobbaRfOwner boot_owner;
    CobbaRfOwner *cobba_owner = dsp54_tick_radio_owner(
        bridge->state == 1 ? bridge->dsp : NULL, &svc->radio, &boot_owner);
    if (!cobba_owner->radio->init || !cobba_owner->observer->tx_trace_init)
        (void)cobba_rf_enabled(cobba_owner);
    if (bridge->rach_service.bts != cobba_owner->bts)
        bridge->rach_service = cobba_rf_rach_context(
            cobba_owner, bridge->rach_service.tx_iq_observer);

    /* Service already-due output before the master clock and DSP. */
    if (!ports_clear && timed_output && bridge->timed_output.pending)
        dsp54_bridge_timed_output_service(bridge, now, bridge->sem.host_cycle);

    /* RF/BTS time and CTSI deadlines share the emulated 13 MHz cadence, but
     * the BTS source keeps its own immutable phase.  A DSP read or receive arm
     * is not allowed to advance or retime the network clock. */
    /* A clean quarter-symbol still records the current host cycle. */
    bool project_rf_ports = false;
    GsmBtsState *bts = cobba_owner->bts;
    bool new_rf_qs = gsm_bts_clock_qs_for_cycle(clk.rtc_mono) != bts->clock.qs;
    if (!new_rf_qs && *cobba_owner->rf_master_service_valid &&
        !*cobba_owner->rf_master_service_dirty && *cobba_owner->bts_on &&
        clk.rtc_mono >= bts->clock.cycle) {
        bts->clock.cycle = clk.rtc_mono;
    } else if (new_rf_qs &&
               dsp54_bridge_rf_counter_selected(bridge->selected_image_protocol,
                                                bridge->selected_image_protocol_valid) &&
               rf_grant_projects_ports(bridge, svc, ports_clear)) {
        project_rf_ports = true;
    } else {
        cobba_rf_master_cycle_after_init(cobba_owner, clk.rtc_mono);
    }
    /* A live PA09 capture also has work between compare deadlines. */
    if (!ports_clear || dsp54_pa09_busy(&bridge->pa09_compare))
        (void)dsp54_bridge_pa09_probe_service(
            bridge, now, bridge->sem.host_cycle, cobba_owner);
    /* UNFAITHFULL independent diagnostic deadline: request-row polling and
     * one block do not require physical P03/RX/PLL/capture gates. */
    dsp54_bridge_descriptor_oracle_service(bridge, now, cobba_owner,
        GSM_QS_PER_MCU_CYCLE);
    /* Publish compares already due before the DSP slice. */
    if (!ports_clear)
        dsp54_bridge_slot_enter(bridge, now);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    if (bridge->sem.rxstream_on)
        dsp54_diag_fifo_window(bridge, cobba_owner);
#endif
    /* A P03 clock can also expire between frame edges. */
    if (bridge->rf_block_next && !timed_output &&
        !dsp54_bridge_pa09_scheduler_owned(bridge))
        (void)ctsi_rx_block_service(now, cobba_owner, DSP54_RF_BLOCK_SERVICE_ASYNC);
    /* Lazy binding can select the timed-output policy for this tick. */
    if (!bridge->state || bridge != g_bc) {
        c54x_hub_lazy_init(ctx);
        timed_output = dsp54_bridge_timed_output_selected(bridge);
    }
    if (bridge->state == 1 && bridge->cosim_active) {
        /* A stall-only grant can still clock a timer edge. */
        const bool advanced = dsp54_bridge_run_grant(
            bridge, project_rf_ports ? cobba_owner : NULL, now);
        if (advanced)
            dsp54_hpi_after_grant(bridge);

        /* Check the current deadline. A port write may have armed it. */
        if (timed_output &&
            dsp54_bridge_timed_output_deadline(&bridge->timed_output) <= now.mono_cycles)
            dsp54_bridge_timed_output_service(bridge, now, bridge->sem.host_cycle);

        /* A PA09 write inside the slice can arm the current counter tick.
         * Publish that FIFO edge before moving to another MCU timestamp. */
        if (dsp54_pa09_due(&bridge->pa09_compare, now.mono_cycles))
            (void)dsp54_bridge_pa09_probe_service(
                bridge, now, bridge->sem.host_cycle, cobba_owner);

        /* Service native physical lanes only at the post-slice boundary.
         * The explicit BTS-reference option is UNFAITHFULL and diagnostic;
         * the canonical branch requires a validated local RF-counter or CTSI
         * provider. */
        if (advanced) {
            CobbaRfTxTiming tx_timing;
            /* The DSP frame counter supplies TX timing before SCH.
             * P09 wiring only selects the receiver block clock. */
            const bool local = dsp54_bridge_rf_counter_selected(
                bridge->selected_image_protocol, bridge->selected_image_protocol_valid);
            int timing_ready = c54x_native_tx_timing_or_service_empty(
                bridge, now, local ? cobba_owner : NULL, &tx_timing);
            if (timing_ready) {
                /* The receiver crosses the independent master clock before
                 * the local TX scheduler can publish a newly due event.  A
                 * lane therefore cannot be decoded in the same host slice in
                 * which its deadline is enqueued. */
                cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(cobba_owner,
                    &tx_timing, NULL,
                    bridge->rach_service.tx_iq_observer);
                dsp54_bridge_tx_service_current(bridge, bridge->dsp, cobba_owner, &tx_timing);
            }
        }

        /* RACH service remains available to a future external TX transaction,
         * but private resident tuple stores cannot enqueue it. */
        cobba_rf_rach_service_ctx(&bridge->rach_service, cobba_owner);

        dsp54_hpi_resolve(bridge->dsp);
        if (bridge->dsp_run && dsp54_halted(bridge->dsp)) {
            fprintf(stderr, "[dsp54] execution stopped (%s) at %llu clocks\n",
                    bridge->dsp->stop == C54_STOP_UNMAPPED ? "unmapped" : "unsupported",
                    (unsigned long long)dsp54_elapsed_cycles(bridge->dsp));
            bridge->dsp_run = 0;
            return;
        }
        if (bridge->dsp_run)
            dsp54_hpi_service_hint(bridge, &svc->irq, clk.dsp_steps);
    }
    /* Only PA1 writes raise ARM FIQ0/1. Ring cursors are shared with
     * the scheduler and observer, including when a write repeats. */
    if (bridge->dsp_run) {
        const MdiCursorSnapshot *sample = dsp54_ring_snapshot_current(bridge);
        if (sample) {
            bridge->sem.ring_fiq_rcv = sample->rcv_tail;
            bridge->sem.ring_fiq_snd = sample->snd_head;
            bridge->mdi_post_tail = sample->snd_tail;
            bridge->mdi_post_seen = 1u;
        }
        bridge->dsp->quiet_ring_sample_valid =
            !sample || bridge->dsp->quiet_full_sample_current;
        dsp54_bridge_frame_service(bridge, now, cobba_owner, timed_output);
        if (bridge->dsp_run && g_hot_env.cobba)
            dsp54_bridge_codec_service(bridge, now, cobba_owner);
    }
    /* Catch requests posted by a peripheral during the grant. */
    if (!bridge->cmdlevel_sample_current)
        cmdlevel_eval();
    /* Covers equality and newly armed compares in an unprojected grant. */
    dsp54_bridge_slottimer_service(bridge, now);
    /* The pass-through mailbox is silent in native co-simulation. */
    c54x_hub_mailbox_tick(ctx);
    /* DSP-side traffic is visible through HPI, independently of MCU RAM. */
    if (bridge->dsp && bridge->dsp->mdi_pending)
        dsp54_hpi_trace(bridge);
}
