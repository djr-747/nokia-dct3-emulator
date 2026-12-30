/* Native clock-only projection and the normal RF tail share the same
 * locally owned timing, assignment and empty-transport admission. */
#include "gsm/radio/clocks.h"
#include "dsp54_bridge_tick.h"
#include "dsp54_bridge_tick_empty_rf.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_descriptor_oracle.h"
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

static bool c54x_tail_bound(const CobbaRfOwner *owner)
{
    return owner && owner->radio && owner->observer && owner->bts && owner->bts_on;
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
           !radio->air_count && !rf_tx_publication_needs_service(radio) &&
           tx->have_timing &&
           tx->have_last_service == 1u && rtc >= tx->last_service_cycle &&
           tx->last_timing_generation == timing && tx->last_anchor_generation == anchor &&
           c54x_tail_stats_quiet(tx, rtc, allow_future) &&
           c54x_tail_stats_quiet(&radio->target.scheduler, rtc, allow_future);
}

static bool c54x_tail_empty_at(Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
                               uint64_t rtc, uint64_t master_rtc, bool allow_future)
{
    /* For a quiet interval the master and scheduler start at the
     * previous grant. On a normal tick the master has already run.
     * In either case the current SCH generation must still own TX. */
    if (bridge->sch_frame_origin) {
        const uint64_t next = ctsi_sch_frame_next(bridge, master_rtc);
        const uint64_t anchor = bridge->sem.rf_sync_generation;
        if (!anchor || next <= rtc ||
            (master_rtc != rtc && owner->radio->scheduler.last_service_cycle != master_rtc))
            return false;
        return c54x_tail_transport_quiet(owner, rtc, master_rtc, allow_future,
            ctsi_sch_frame_generation(bridge, next), anchor);
    }

    /* The counter lease ends at its first wrap or compare. */
    Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    bool lease_current = runtime && runtime->tail_until > rtc &&
        rtc >= runtime->tail_since &&
        fc->compare_valid && fc->compare_armed &&
        fc->timing_generation == runtime->tail_timing_generation &&
        dsp54_bridge_rf_anchor_epoch(fc) == runtime->tail_anchor_generation;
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
    const bool bound = c54x_tail_bound(owner);
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    /* Let the first SCH projection invalidate any earlier counter lease. */
    if (bound && !(bridge->sch_frame_origin && runtime && runtime->tail_until) &&
        c54x_tail_empty_at(bridge, owner, now.mono_cycles, now.mono_cycles, false)) {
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
    if (ready && bound && runtime && !bridge->sch_frame_origin && fc->compare_valid &&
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

/* A retune can leave a saved P03 dwell even after the P09 counter
 * takes over the receiver. Match the clock owner used on both sides
 * of the DSP slice. The port deadline still includes P09 itself. */
static uint64_t quiet_block_deadline(const Dsp54BridgeCtx *bridge, bool legacy)
{
    return legacy && bridge->rf_block_next && !dsp54_bridge_pa09_scheduler_owned(bridge)
        ? bridge->rf_block_next : UINT64_MAX;
}

/* The ROM4 scheduler requires unchanged queue data and a current sample
 * of all three interrupt inputs before skipping an idle slice. */
bool dsp54_legacy_requests_quiet(const Dsp54BridgeCtx *bridge,
                                 const MdiCursorSnapshot *sample)
{
    if (!bridge->cmdlevel_sample_current || !sample || !sample->valid ||
        !bridge->mdi_post_seen ||
        sample->snd_tail != bridge->mdi_post_tail ||
        sample->snd_head != bridge->sem.ring_fiq_snd ||
        sample->rcv_tail != bridge->sem.ring_fiq_rcv)
        return false;
    uint16_t requests = dsp54_bridge_requests_read_pa1(bridge);
    uint16_t active = requests & (uint16_t)~bridge->requests.mask;
    bool high = (active & DSP54_REQUEST_DISPATCH) != 0;
    if (bridge->requests.line == DSP54_REQUEST_LINE_UNKNOWN)
        return false;
    return high == (bridge->requests.line == DSP54_REQUEST_LINE_HIGH);
}

/* Quiet advancement bypasses the individual grant and its observers.
 * Check again when applying a span offered before observation started. */
static bool individual_grants_required(const Dsp54BridgeCtx *bridge)
{
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    if (dsp54_grant_stats_active())
        return true;
#endif
    return dsp54_descriptor_oracle_active(bridge) || dsp54_diag_hwtrace_active() ||
           dsp54_diag_host_observation_enabled() ||
           dsp54_diag_private_observation_enabled() || bridge->trace.policy.ports.log;
}

/* No transmit projection exists before the first local compare, or
 * while the receiver uses the scan period. Neither cursor moves. */
static bool c54x_unprojected(const Dsp54BridgeCtx *bridge)
{
    const Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    return !bridge->sch_frame_origin && (!fc->compare_armed || c54x_scan_period(fc));
}

static bool c54x_early_transport_quiet(const CobbaRadio *radio)
{
    return !radio->rx_assignment.valid && !radio->scheduler.have_timing &&
        !radio->scheduler.count && !radio->target.scheduler.count &&
        !radio->air_count && !radio->lanes.published_count &&
        !radio->target.lanes.published_count;
}

/* Private to the native tick. Every deadline is exclusive: its ordinary
 * grant owns delivery, including when several sources share an RTC. */
static unsigned dsp54_quiet_debit(Dsp54BridgeCtx *bridge, const DspTickServices *svc,
                                  uint64_t rtc, bool early)
{
    if (!bridge || !svc || bridge != g_bc || !bridge->owner ||
        bridge->state != 1 || !bridge->dsp || !bridge->dsp_run || !bridge->cosim_active ||
        bridge->sem.ratio_den != 2 ||
        bridge->dsp_cycle_remainder > 1u || rtc <= bridge->sem.dsp_advanced_cycle)
        return 0;

    Dsp54 *dsp = bridge->dsp;
    unsigned debit = dsp54_quiet_clocks(dsp, rtc - bridge->sem.dsp_advanced_cycle);
    const bool legacy = dsp54_bridge_rom4_selected(
        bridge->selected_image_protocol, bridge->selected_image_protocol_valid);
    if (!debit || dsp->mdi_pending)
        return 0;
    if (legacy) {
        /* quiet_clocks has proved IDLE or a stable DARAM poll. Both
         * preserve a complete ROM4 cursor sample until the next edge. */
        if (!dsp->quiet_full_sample_current ||
            !dsp54_legacy_requests_quiet(bridge, dsp54_ring_snapshot_current(bridge)))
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
        !bridge->sem.cobba_loopback_done || dsp54_halted(dsp))
        return 0;

    if (!bridge->frame_tick_next || bridge->frame_tick_next <= rtc ||
        dsp54_bridge_port_deadline(bridge, 0) <= rtc ||
        quiet_block_deadline(bridge, legacy) <= rtc ||
        dsp54_pa09_busy(&bridge->pa09_compare))
        return 0;

    CobbaRfOwner *owner = &dsp->tick_rf_owner;
    uint64_t before = bridge->sem.dsp_advanced_cycle;
    if (!dsp_radio_same_binding(&svc->radio, &dsp->tick_radio) ||
        !owner->radio || !owner->observer || owner->producer_observer ||
        !owner->bts || !owner->rf_master_service_valid || !owner->rf_master_service_dirty ||
        !owner->rf_master_service_qs || !owner->bts_locked || !owner->bts_phase_qs ||
        bridge->rach_service.bts != owner->bts ||
        !*owner->rf_master_service_valid || *owner->rf_master_service_dirty ||
        owner->bts->clock.qs != *owner->rf_master_service_qs ||
        !rf_can_advance_quiet_frame(owner->bts, owner->radio, *owner->bts_locked, *owner->bts_phase_qs, rtc) ||
        bridge->frame_period_cycles != GSM_QS_PER_MCU_CYCLE *
            dsp54_bridge_frame_period_qs(&bridge->rf_frame_counter))
        return 0;

    if (early) {
        if (rtc - before >= 192u || !owner->bts_on || !*owner->bts_on ||
            bridge->sch_frame_origin || owner->bts->clock.cycle != before ||
            !c54x_early_transport_quiet(owner->radio))
            return 0;
    } else {
        if ((bridge->sch_frame_origin && !legacy) || !c54x_tail_bound(owner) ||
            !c54x_tail_empty_at(bridge, owner, rtc, before, true))
            return 0;
        if (owner->radio->rx_assignment.valid && !c54x_tail_receive_clock_only(owner, rtc))
            return 0;
    }
    /* A stable poll or idle leaves the MDI cursors unchanged. */
    if (individual_grants_required(bridge))
        return 0;
    return debit;
}

static void quiet_min(uint64_t *until, uint64_t other)
{
    if (*until > other)
        *until = other;
}

uint64_t c54x_native_quiet_until(void *ctx, const DspTickServices *svc,
                                 uint64_t now)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !svc || !bridge->dsp || now > UINT64_MAX - 192u)
        return 0;
    const bool legacy = dsp54_bridge_rom4_selected(
        bridge->selected_image_protocol, bridge->selected_image_protocol_valid);
    const bool early = c54x_unprojected(bridge);
    const Dsp54RfRuntime *runtime = bridge->sem.rf_runtime;
    if (!early && !runtime)
        return 0;
    uint64_t until = now + 192u;
    /* Use the live clock selected by c54x_native_tx_timing. ROM4 can
     * use the local counter, have no TX projection during a receive
     * scan, then acquire a synchronization burst and use CTSI. */
    if (legacy && bridge->sch_frame_origin) {
        quiet_min(&until, ctsi_sch_frame_next(bridge, now));
    } else if (early) {
        /* A worker may have received the first stamp after the last
         * completed grant. Keep the early bound relative to that grant. */
        if (bridge->sem.dsp_advanced_cycle < now)
            until = bridge->sem.dsp_advanced_cycle + 192u;
    } else {
        quiet_min(&until, runtime->tail_until);
    }
    quiet_min(&until, quiet_block_deadline(bridge, legacy));
    quiet_min(&until, bridge->frame_tick_next);
    quiet_min(&until, quiet_codec_deadline(bridge));
    quiet_min(&until, dsp54_bridge_port_deadline(bridge, 0));
    if (until <= now + (early ? 1u : 16u))
        return 0;

    /* Check the last stamp inside the exclusive bound. A core timer or
     * an RF delivery may still admit only one of the shorter spans. */
    if (dsp54_quiet_debit(bridge, svc, until - 1u, early))
        return until;
    if (until > now + 64u && dsp54_quiet_debit(bridge, svc, now + 63u, early))
        return now + 64u;
    if (until > now + 24u && dsp54_quiet_debit(bridge, svc, now + 23u, early))
        return now + 24u;
    return 0;
}

bool c54x_native_quiet_apply(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !svc)
        return false;
    const uint64_t rtc = svc->clock.rtc_mono;
    const bool early = c54x_unprojected(bridge);
    const unsigned debit = dsp54_quiet_debit(bridge, svc, rtc, early);
    if (!debit)
        return false;

    dsp54_install_tick_services(bridge, svc);
    bridge->tick_svc.clock.dsp_steps = svc->clock.dsp_steps + 1u;
    bridge->slice_rtc = bridge->sem.dsp_advanced_cycle;
    bridge->slice_dsp = dsp54_elapsed_cycles(bridge->dsp);
    bridge->slice_remainder = bridge->dsp_cycle_remainder;
    bridge->sem.host_cycle = rtc;
    bridge->sem.dsp_advanced_cycle = rtc;
    dsp54_advance_quiet(bridge->dsp, debit);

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
    dsp54_hpi_after_grant(bridge);
    return true;
}

/* Native ticks install current services. Core callbacks use the live
 * post-increment clock while the tick keeps its original input stamp. */
static inline void c54x_native_tick_at(Dsp54BridgeCtx *bc,
                                       const DspTickServices *svc, bool ports_clear)
{
    dsp54_install_tick_services(bc, svc);
    /* The scheduler increments dsp_steps immediately before this entry; make
     * synchronous core-port callbacks observe that same live stamp. But the
     * emulated timeline is the tick's input stamp, NOT the owner's live
     * rtc_mono: in parallel execution the owner has already advanced past
     * this grant, so reloading rtc_mono here would execute it in the
     * future. dsp_steps stays live (only this engine advances it). */
    if (bc->owner) bc->tick_svc.clock = (DspClock){ svc->clock.rtc_mono,
                                                     bc->owner->dsp_steps };
    g_host_cycle = svc->clock.rtc_mono;
    dsp54_bridge_tick_grant(bc, svc, ports_clear);
}

/* A grant crossing a HAGAR edge needs its own copy of the input view. */
static void __attribute__((noinline))
c54x_native_tick_before_rf_edge(Dsp54BridgeCtx *bc, const DspTickServices *svc,
                                 uint64_t due)
{
    const uint64_t end = svc->clock.rtc_mono;
    DspTickServices slice = *svc;
    while (bc->dsp_run) {
        uint64_t start = bc->sem.dsp_advanced_cycle;
        if (due <= start || due > end)
            break;

        /* Service the RF edge between earlier DSP clocks and clocks at due. */
        uint64_t boundary = due;
        if (due - start > 1u)
            --boundary;
        if (boundary == end)
            break;
        slice.clock.rtc_mono = boundary;
        c54x_native_tick_at(bc, &slice, false);
        if (bc->sem.dsp_advanced_cycle != boundary)
            break;
        due = dsp54_bridge_port_deadline(bc, 0);
    }
}

void c54x_native_tick_fast(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bc = ctx;
    if (!bc || !svc)
        return;

    bool ports_clear = false;
    if (bc->dsp_run && bc->cosim_active) {
#if !C54X_DIAGNOSTIC_BUILD && !defined(DSP54_TEST_HOOKS)
        /* The MCU can be busy during DSP IDLE. For one grant, leave
         * polling code to the core so it decodes the wait only once.
         * A longer offer can still amortise the stable-poll check. */
        if (bc->dsp && dsp54_in_idle(bc->dsp) && bc->owner &&
            bc->owner->dsp_steps == svc->clock.dsp_steps + 1u &&
            c54x_native_quiet_apply(bc, svc))
            return;
#endif
        /* P03 still consumes each ordinary grant on boards without P09.
         * A quiet grant checks its dwell separately at offer and use. */
        if (dsp54_rf_topology_has_pa09(svc->radio.rf_topology)) {
            const uint64_t due = dsp54_bridge_port_deadline(bc, 0);
            ports_clear = due > svc->clock.rtc_mono;
            if (!ports_clear)
                c54x_native_tick_before_rf_edge(bc, svc, due);
        }
    }
    c54x_native_tick_at(bc, svc, ports_clear);
}
