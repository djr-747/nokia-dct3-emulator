/* Native clock-only projection and the normal RF tail share the same
 * locally owned timing, assignment and empty-transport admission. */
#include "dsp54_bridge_tick.h"
#include "dsp54_bridge_tick_empty_rf.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_descriptor_oracle.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "dsp/mdi/mdi_trace.h"
#include "gsm/radio/radio_ports.h"

/* Private to the tick orchestrator. Reuse a live RF counter projection
 * across an empty interval while preserving the native TX/RX cursors. */
static bool c54x_tail_stats_quiet(const CobbaRfTxScheduler *scheduler,
                                  uint64_t through, bool allow_future)
{
    const CobbaRfTxBridgeStats *stats = &scheduler->stats;
    if (!scheduler->count)
        return !stats->pending && !stats->air_pending && !stats->next_deadline;
    if (!allow_future || stats->pending != scheduler->count || stats->air_pending ||
        stats->next_deadline != scheduler->pending[0].deadline_cycle)
        return false;
    for (unsigned i = 0; i < scheduler->count; ++i)
        if (scheduler->pending[i].deadline_cycle <= through)
            return false;
    return true;
}

/* Projection returned a strictly future RF wrap/compare on its last slow
 * visit. The live counter key is invalidated at hardware programming, and
 * the alternative timing providers remain explicitly excluded. */
static bool c54x_tail_rf_provider(Dsp54BridgeCtx *bridge, CobbaRfOwner *owner)
{
    Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    return owner && owner->radio && owner->observer && owner->bts &&
        owner->bts_on && runtime && !(g_hot_env.ctsi_freeframe && bridge->tx_frame_epoch_valid) &&
        !(bridge->counter.valid && bridge->counter.frame_anchored);
}

static bool c54x_tail_transport_quiet(const CobbaRfOwner *owner, uint64_t rtc,
                                       uint64_t master_rtc, bool allow_future,
                                       uint64_t timing, uint64_t anchor)
{
    const CobbaRadio *radio = owner->radio;
    const CobbaRfTxScheduler *tx = &radio->scheduler;
    return radio->init && owner->observer->tx_trace_init &&
           *owner->bts_on && owner->bts->clock.cycle == master_rtc &&
           !(radio->ul_initialized && radio->ul.completed_count) &&
           !radio->air_count && !radio->lanes.published_count &&
           !radio->target.lanes.published_count && tx->have_timing &&
           tx->have_last_service == 1u && rtc >= tx->last_service_cycle &&
           tx->last_timing_generation == timing && tx->last_anchor_generation == anchor &&
           c54x_tail_stats_quiet(tx, rtc, allow_future) &&
           c54x_tail_stats_quiet(&radio->target.scheduler, rtc, allow_future);
}

static bool c54x_tail_empty_at(Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
                               uint64_t rtc, uint64_t master_rtc, bool allow_future)
{
    Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    bool lease_current = runtime->tail_until > rtc &&
        rtc >= runtime->tail_since &&
        fc->cache_valid && fc->compare_armed &&
        fc->timing_generation == runtime->tail_timing_generation &&
        dsp54_bridge_rf_anchor_epoch(fc) == bridge->epoch.rf_anchor_epoch_seen &&
        bridge->slottimer_scale > 0 &&
        fc->epoch_scale == (uint32_t)bridge->slottimer_scale &&
        bridge->epoch.unified_anchor_generation == runtime->tail_anchor_generation;
    return lease_current && c54x_tail_transport_quiet(
        owner, rtc, master_rtc, allow_future,
        runtime->tail_timing_generation, runtime->tail_anchor_generation);
}

static bool c54x_tail_receive_clock_only(CobbaRfOwner *owner, uint64_t rtc)
{
    CobbaRfTxScheduler *scheduler = &owner->radio->scheduler;
    return scheduler->have_receive_cycle == 1u &&
           rtc >= scheduler->last_receive_cycle &&
           rf_tx_active_assignment(owner->bts, owner->radio);
}

int c54x_native_tx_timing_or_service_empty(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                            CobbaRfOwner *owner, CobbaRfTxTiming *timing)
{
    Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    bool rf_only = c54x_tail_rf_provider(bridge, owner);
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    if (rf_only && c54x_tail_empty_at(bridge, owner, now.mono_cycles, now.mono_cycles, false)) {
        /* An empty, unassigned receiver leaves its cursor untouched. Once
         * assigned, keep the normal cursor initialization and regression
         * paths until a clock-only update is safe. */
        bool assigned = owner->radio->rx_assignment.valid;
        if (!assigned || c54x_tail_receive_clock_only(owner, now.mono_cycles)) {
            if (assigned)
                owner->radio->scheduler.last_receive_cycle = now.mono_cycles;
            owner->radio->scheduler.last_service_cycle = now.mono_cycles;
            return 0;
        }
    }
    int ready = c54x_native_tx_timing(bridge, now, timing);
    /* A valid local projection under these mutually exclusive provider
     * conditions can only originate from the live RF counter. No grant or
     * RF side effect is deferred, including on this first slow-path grant. */
    if (ready && rf_only && fc->cache_valid && fc->compare_valid &&
        fc->compare_armed && c54x_rf_frame_period(fc) &&
        fc->counter.configured && fc->counter.valid &&
        timing->frame_wrap_cycle > now.mono_cycles &&
        timing->compare_edge_cycle > now.mono_cycles) {
        runtime->tail_since = now.mono_cycles;
        runtime->tail_until = timing->frame_wrap_cycle < timing->compare_edge_cycle
            ? timing->frame_wrap_cycle : timing->compare_edge_cycle;
        runtime->tail_timing_generation = timing->timing_generation;
        runtime->tail_anchor_generation = timing->anchor_generation;
    }
    return ready;
}


static uint64_t quiet_codec_deadline(const Dsp54BridgeCtx *bridge)
{
    return c54x_cobba_quiet_deadline(dsp54_serial_rx_enabled(bridge->dsp, 0u),
                                      bridge->sem.cobba_cb_next);
}

/* The older counter uses the SCH-seeded frame, with a separate receiver
 * block clock. A roll of either clock belongs to the ordinary tick. */
static bool c54x_legacy_tail_ready(const Dsp54BridgeCtx *bridge, const CobbaRfOwner *owner,
                                   uint64_t rtc, uint64_t before)
{
    if (!owner->radio || !owner->observer || !owner->bts_on ||
        !g_hot_env.ctsi_freeframe || !bridge->tx_frame_epoch_valid ||
        bridge->tx_frame_epoch_next <= rtc || bridge->tx_frame_epoch_phase_qs >= GSM_QS_PER_FRAME ||
        bridge->slottimer_scale <= 0 ||
        bridge->tx_frame_epoch_next < (uint64_t)bridge->tx_frame_epoch_phase_qs * bridge->slottimer_scale ||
        (bridge->rf_block_next && bridge->rf_block_next <= rtc) ||
        (bridge->slottimer_deadline && bridge->slottimer_deadline <= rtc))
        return false;
    const uint64_t anchor = g_ctsi_trace_epoch_generation ? g_ctsi_trace_epoch_generation : 1u;
    const uint64_t generation = bridge->tx_frame_epoch_generation ?
        bridge->tx_frame_epoch_generation : 1u;
    return owner->radio->scheduler.last_service_cycle == before &&
           c54x_tail_transport_quiet(owner, rtc, before, true, generation, anchor);
}

/* Private to the native tick. Every deadline is exclusive: its ordinary
 * grant owns delivery, including when several sources share an RTC. */
static unsigned dsp54_quiet_debit(Dsp54BridgeCtx *bridge, const DspTickServices *svc,
                                  uint64_t rtc)
{
    if (!bridge || !svc || bridge != g_bc || !bridge->owner ||
        bridge->state != 1 || !bridge->dsp || !bridge->dsp_run || !bridge->cosim_active ||
        bridge->sem.ratio_den != 2 ||
        bridge->dsp_cycle_remainder > 1u || rtc <= bridge->sem.dsp_advanced_cycle)
        return 0;

    Dsp54 *dsp = bridge->dsp;
    unsigned debit = dsp54_quiet_clocks(dsp, rtc - bridge->sem.dsp_advanced_cycle);
    const bool legacy = dsp54_bridge_rf_counter_legacy_selected(
        bridge->selected_image_protocol, bridge->selected_image_protocol_valid);
    if (!debit)
        return 0;
    if (legacy) {
        if (!dsp54_idle_sample_current(dsp) ||
            !dsp54_legacy_requests_quiet(bridge, dsp54_ring_snapshot_current()))
            return 0;
    } else if (!dsp->quiet_ring_sample_valid || !dsp54_bridge_requests_selected(bridge) ||
               !bridge->cmdlevel_sample_current ||
               !dsp54_rf_topology_has_pa09(svc->radio.rf_topology) ||
               !dsp54_bridge_timed_output_selected(bridge)) {
        return 0;
    }

    if (bridge->sem.hint_irq_seen != dsp54_hint_edges(dsp) ||
        !bridge->owner->dsp_hle_quiet ||
        quiet_codec_deadline(bridge) <= rtc ||
        !g_cobba_loopback_done || dsp54_halted(dsp))
        return 0;

    if (!bridge->frame_tick_next || bridge->frame_tick_next <= rtc ||
        bridge->sem.intrepeat || bridge->sem.ctsi_counter_immediate_frame_pending ||
        dsp54_bridge_rom6_slot_deadline(bridge) <= rtc ||
        dsp54_accessory_deadline(&bridge->accessory) <= rtc ||
        dsp54_bridge_timed_output_deadline(&bridge->timed_output) <= rtc ||
        dsp54_bridge_slottimer_due(bridge, (Dsp54MachineStamp){rtc, svc->clock.dsp_steps}))
        return 0;

    const Dsp54Pa09CompareState *pa09 = &bridge->pa09_compare;
    if ((pa09->pending && pa09->deadline_rtc_mono <= rtc) ||
        pa09->inflight || pa09->phase_capture_pending ||
        pa09->phase_deferred || pa09->phase_queued ||
        pa09->acquisition_origin_pending || pa09->acquisition_origin_valid ||
        pa09->acquisition_replay_active ||
        pa09->live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
        return 0;

    CobbaRfOwner *owner = &dsp->tick_rf_owner;
    uint64_t before = bridge->sem.dsp_advanced_cycle;
    if (!svc->radio.rf || owner->state != svc->radio.rf || owner->producer_observer ||
        !owner->bts || !owner->rf_master_service_valid || !owner->rf_master_service_dirty ||
        !owner->rf_master_service_qs || !owner->bts_locked || !owner->bts_phase_qs ||
        bridge->rach_service.bts != owner->bts || (!legacy && !c54x_tail_rf_provider(bridge, owner)) ||
        !*owner->rf_master_service_valid || *owner->rf_master_service_dirty ||
        owner->bts->clock.qs != *owner->rf_master_service_qs ||
        !(legacy ? c54x_legacy_tail_ready(bridge, owner, rtc, before)
                 : c54x_tail_empty_at(bridge, owner, rtc, before, true)) ||
        (owner->radio->rx_assignment.valid && !c54x_tail_receive_clock_only(owner, rtc)) ||
        !rf_can_advance_quiet_frame(owner->bts, owner->radio, *owner->bts_locked, *owner->bts_phase_qs, rtc) ||
        bridge->frame_tick_last_cur != (int64_t)(bridge->slottimer_framelen ?
            (unsigned)bridge->slottimer_framelen + 1u : 5000u) * bridge->slottimer_scale)
        return 0;

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    if (g_hot_env.collect_grant_stats || g_hot_env.ctsi_58e0_trace)
        return 0;
#endif
    if (g_hot_env.ctsi_pre_dsp_expiry || g_hot_env.ctsi_hold_serving3800 ||
        g_hot_env.ctsi_hold_terminal_service ||
        dsp54_descriptor_oracle_active(bridge) || dsp54_diag_hwtrace_active() ||
        dsp54_diag_host_observation_enabled() || dsp54_diag_private_observation_enabled() ||
        dsp54_sync_probe_enabled() || mdi_trace_level() || g_log)
        return 0;
    return debit;
}

static void quiet_min(uint64_t *until, uint64_t other)
{
    if (*until > other)
        *until = other;
}

/* The device proves IDLE or a stable DARAM wait. The board also checks
 * the first hardware event that can change its inputs or deliver an edge. */
static uint64_t dsp54_early_quiet_until(Dsp54BridgeCtx *bc, const DspTickServices *svc)
{
    uint64_t rtc = bc->sem.dsp_advanced_cycle;
    Dsp54 *d = bc->dsp;
    unsigned clocks = dsp54_quiet_clocks(d, 192u);
    if (!clocks || bc != g_bc || !bc->owner || !bc->owner->dsp_hle_quiet ||
        !bc->dsp_run || !bc->cosim_active ||
        bc->sem.ratio_den != 2 ||
        bc->sem.intrepeat ||
        bc->sem.ctsi_counter_immediate_frame_pending || g_hot_env.ctsi_pre_dsp_expiry ||
        g_hot_env.ctsi_hold_serving3800 || g_hot_env.ctsi_hold_terminal_service ||
        (!bc->cmdlevel_sample_current) ||
        !dsp54_bridge_requests_selected(bc) || !dsp54_bridge_timed_output_selected(bc) ||
        !dsp54_rf_topology_has_pa09(svc->radio.rf_topology) ||
        !g_cobba_loopback_done || dsp54_halted(d) ||
        dsp54_descriptor_oracle_active(bc) ||
        dsp54_diag_hwtrace_active() || dsp54_diag_host_observation_enabled() ||
        dsp54_diag_private_observation_enabled() || dsp54_sync_probe_enabled() ||
        mdi_trace_level() || g_log)
        return 0;
    Dsp54ClockState clock = dsp54_clock_state(d);
    if (!clock.enabled || !clock.pll_rate || clock.elapsed < clock.divider_at)
        return 0;
    uint64_t until = rtc + 192u;
    quiet_min(&until, rtc + clocks / clock.pll_rate + 1u);
    quiet_min(&until, bc->frame_tick_next);
    quiet_min(&until, dsp54_bridge_rom6_slot_deadline(bc));
    quiet_min(&until, dsp54_accessory_deadline(&bc->accessory));
    quiet_min(&until, dsp54_bridge_timed_output_deadline(&bc->timed_output));
    quiet_min(&until, quiet_codec_deadline(bc));
    const Dsp54Pa09CompareState *pa = &bc->pa09_compare;
    if (pa->inflight || pa->phase_capture_pending || pa->phase_deferred ||
        pa->phase_queued || pa->acquisition_origin_pending ||
        pa->acquisition_origin_valid || pa->acquisition_replay_active ||
        pa->live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
        return 0;
    if (pa->pending)
        quiet_min(&until, pa->deadline_rtc_mono);
    if (!d->quiet_ring_sample_valid || dsp54_hint_edges(d) != bc->sem.hint_irq_seen)
        return 0;
    return until;
}

/* Without a native TX projection neither scheduler cursor moves. */
static uint64_t c54x_native_early_quiet_until(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !svc || !bridge->dsp || bridge->dsp_cycle_remainder > 1u ||
        bridge->sem.dsp_advanced_cycle > UINT64_MAX - 192u)
        return 0;
    const Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    const bool scan = c54x_scan_period(fc);
    if ((!scan && fc->compare_armed) || (fc->cache_valid && !fc->cache_compare_armed) ||
        (bridge->counter.valid && bridge->counter.frame_anchored) ||
        (g_hot_env.ctsi_freeframe && bridge->tx_frame_epoch_valid) ||
        bridge->slottimer_scale <= 0 ||
        fc->epoch_scale != (uint32_t)bridge->slottimer_scale ||
        (!scan && fc->counter.epoch_generation &&
         (dsp54_bridge_rf_anchor_epoch(fc) != bridge->epoch.rf_anchor_epoch_seen ||
          !bridge->epoch.unified_anchor_generation)))
        return 0;
    CobbaRfOwner *owner = &bridge->dsp->tick_rf_owner;
    const CobbaRadio *radio = owner->radio;
    if (!svc->radio.rf || owner->state != svc->radio.rf || !radio ||
        owner->producer_observer || bridge->rach_service.bts != owner->bts ||
        !*owner->bts_on || !*owner->rf_master_service_valid ||
        *owner->rf_master_service_dirty || owner->bts->clock.qs != *owner->rf_master_service_qs ||
        owner->bts->clock.cycle != bridge->sem.dsp_advanced_cycle ||
        radio->rx_assignment.valid || radio->scheduler.have_timing ||
        radio->scheduler.count || radio->target.scheduler.count ||
        radio->air_count || radio->lanes.published_count || radio->target.lanes.published_count ||
        bridge->frame_tick_last_cur != (int64_t)(bridge->slottimer_framelen ?
            (unsigned)bridge->slottimer_framelen + 1u : 5000u) * bridge->slottimer_scale)
        return 0;
    uint64_t until = dsp54_early_quiet_until(ctx, svc);
    if (until <= bridge->sem.dsp_advanced_cycle ||
        !rf_can_advance_quiet_frame(owner->bts, radio, *owner->bts_locked, *owner->bts_phase_qs, until - 1u))
        return 0;
    return until;
}

bool c54x_native_quiet_offer(void *ctx, const DspTickServices *svc, uint64_t through)
{
    return dsp54_quiet_debit(ctx, svc, through) != 0;
}

uint64_t c54x_native_quiet_until(void *ctx, const DspTickServices *svc,
                                 uint64_t now)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !svc || now > UINT64_MAX - 192u)
        return 0;
    const bool legacy = dsp54_bridge_rf_counter_legacy_selected(
        bridge->selected_image_protocol, bridge->selected_image_protocol_valid);
    if (!legacy && (!bridge->rf_frame_counter.compare_armed || c54x_scan_period(&bridge->rf_frame_counter)))
        return c54x_native_early_quiet_until(ctx, svc);

    const Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    if (!runtime)
        return 0;
    uint64_t until = now + 192u;
    if (legacy) {
        quiet_min(&until, bridge->tx_frame_epoch_next);
        if (bridge->rf_block_next)
            quiet_min(&until, bridge->rf_block_next);
        if (bridge->slottimer_deadline)
            quiet_min(&until, bridge->slottimer_deadline);
    } else {
        quiet_min(&until, runtime->tail_until);
    }
    quiet_min(&until, bridge->frame_tick_next);
    quiet_min(&until, quiet_codec_deadline(bridge));
    quiet_min(&until, dsp54_bridge_rom6_slot_deadline(bridge));
    quiet_min(&until, dsp54_accessory_deadline(&bridge->accessory));
    quiet_min(&until, dsp54_bridge_timed_output_deadline(&bridge->timed_output));
    if (bridge->pa09_compare.pending)
        quiet_min(&until, bridge->pa09_compare.deadline_rtc_mono);
    if (until <= now + 16u)
        return 0;

    /* Check the last stamp inside the exclusive bound. A core timer or
     * an RF delivery may still admit only one of the shorter spans. */
    if (c54x_native_quiet_offer(ctx, svc, until - 1u))
        return until;
    if (until > now + 64u && c54x_native_quiet_offer(ctx, svc, now + 63u))
        return now + 64u;
    return until > now + 24u && c54x_native_quiet_offer(ctx, svc, now + 23u) ? now + 24u : 0u;
}

bool c54x_native_quiet_apply(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!svc)
        return false;
    uint64_t rtc = svc->clock.rtc_mono;
    unsigned debit = dsp54_quiet_debit(bridge, svc, rtc);
    bool early = false;
    if (!debit) {
        if (!bridge || rtc <= bridge->sem.dsp_advanced_cycle ||
            rtc >= c54x_native_early_quiet_until(ctx, svc))
            return false;
        Dsp54ClockState clock = dsp54_clock_state(bridge->dsp);
        uint64_t host = rtc - bridge->sem.dsp_advanced_cycle;
        debit = (unsigned)host * clock.pll_rate;
        early = true;
    }

    dsp54_install_tick_services(bridge, svc);
    bridge->tick_svc.clock.dsp_steps = svc->clock.dsp_steps + 1u;
    bridge->sem.host_cycle = rtc;
    bridge->sem.ctsi_tick_rtc = rtc;
    bridge->sem.dsp_advanced_cycle = rtc;
    dsp54_step_cycles(bridge->dsp, (int)debit);

    CobbaRfOwner *owner = &bridge->dsp->tick_rf_owner;
    const uint64_t prior_tx = owner->radio->scheduler.last_service_cycle;
    const uint64_t prior_rx = owner->radio->scheduler.last_receive_cycle;
    rf_advance_quiet_frame(owner->bts, owner->radio, owner->observer,
                           *owner->bts_phase_qs, owner->rf_master_service_qs, rtc);
    if (early)
        owner->radio->scheduler.last_service_cycle = prior_tx;
    /* Mirror the empty RF tail. Without an assignment there is no
     * receiver cursor to advance, even when TX timing is armed. */
    if (early || !owner->radio->rx_assignment.valid)
        owner->radio->scheduler.last_receive_cycle = prior_rx;
    c54x_hub_ring_snapshot_sample(bridge);
    return true;
}
