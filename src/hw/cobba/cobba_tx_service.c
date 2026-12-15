/* COBBA TX service (refactor Phase 9B-7).
 * TX service plus its private pending/epoch/remove helpers — moved from
 * gsm/radio/gsm_radio_tx_sched.c (which cannot take the aggregate state
 * header under gsmpurity) and narrowed from field bundles to
 * CobbaRfState*. Lane/air/schedule/trace owners stay linked
 * transitionally via the decls below. */

#include <stdint.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx.h"

/* TX-service helpers arrive via gsm/radio/radio_ports.h above. */

static void rf_tx_pending_remove(CobbaRfTxScheduler *scheduler,
                                 unsigned index);

static void rf_tx_target_stats_refresh(CobbaRadio *radio)
{
    CobbaRfTxScheduler *scheduler;

    if (!radio)
        return;
    scheduler = &radio->target.scheduler;
    scheduler->stats.pending = scheduler->count;
    scheduler->stats.air_pending = radio->air_count;
    scheduler->stats.next_deadline = scheduler->count
                                    ? scheduler->pending[0].deadline_cycle
                                    : 0u;
}

static void rf_tx_service_clock_finish(CobbaRadio *radio,
                                       const CobbaRfTxTiming *timing)
{
    radio->scheduler.last_service_cycle = timing->now_cycle;
    radio->scheduler.have_last_service = 1;
    rf_tx_stats_refresh_pending(radio);
    rf_tx_target_stats_refresh(radio);
}

static int rf_tx_pending_due(const CobbaRfTxScheduler *scheduler,
                              uint64_t now)
{
    /* Publication order is not a deadline ordering contract. Check every
     * entry, including an overdue entry behind a future first element. */
    for (unsigned i = 0; i < scheduler->count; ++i)
        if (scheduler->pending[i].deadline_cycle <= now)
            return 1;
    return 0;
}

int cobba_rf_tx_try_clock_only(CobbaRadio *radio,
                                const CobbaObserverState *observer,
                                const CobbaRfTxTiming *timing)
{
    CobbaRfTxScheduler *scheduler;
    if (!radio || !observer)
        return 0;
    scheduler = &radio->scheduler;
    /* Decline without mutation until initialization, timing/epoch and
     * monotonicity are established. Those edges own functional rejection
     * and collector/reset effects in the full service. */
    if (!radio->init || !observer->tx_trace_init ||
        !rf_tx_timing_valid(timing) || !scheduler->have_timing ||
        !scheduler->have_last_service || timing->rephase ||
        timing->anchor_generation != scheduler->last_anchor_generation ||
        timing->now_cycle < scheduler->last_service_cycle ||
        radio->lanes.published_count ||
        radio->target.lanes.published_count ||
        rf_tx_pending_due(scheduler, timing->now_cycle) ||
        rf_tx_pending_due(&radio->target.scheduler, timing->now_cycle))
        return 0;
    /* Every remaining full-service operation is either a pure assignment /
     * observer projection, an empty publication drain, or a future deadline
     * scan. Preserve its clock/epoch and public stats writes exactly. */
    scheduler->last_timing_generation = timing->timing_generation;
    scheduler->last_anchor_generation = timing->anchor_generation;
    rf_tx_service_clock_finish(radio, timing);
    return 1;
}

/* P39 publications belong to the BTS IA active at the port commit.  Keep the
 * service drain on that same assignment identity; the handset's NativeD2m
 * mirror is observer-only and may remain empty. */
static const GsmBtsRxAssignment *rf_tx_service_active_assignment(
    const GsmBtsState *bts, const CobbaRadio *radio)
{
    const GsmBtsRxAssignment *a;

    if (!bts || !radio)
        return NULL;
    a = &radio->rx_assignment;
    if (!bts->frozen || !a->valid || !a->locked || !a->config_frozen ||
        !a->generation || !a->config_epoch || a->config_epoch != bts->epoch ||
        a->generation != bts->assignment_generation || !a->source_seq ||
        !a->transaction_seq || a->tn >= 8u || a->tsc >= 8u ||
        a->arfcn == 0u || a->arfcn > 1023u || a->bsic >= 64u ||
        !((a->channel_type == 1u && a->subslot == 0u) ||
          (a->channel_type >= 4u && a->channel_type <= 15u &&
           a->subslot < 8u)))
        return NULL;
    return a;
}

int rf_tx_service_assignment_snapshot(
    const GsmBtsState *bts, const CobbaRadio *radio,
    CobbaRfTxAssignmentSnapshot *snapshot)
{
    const GsmBtsRxAssignment *a;

    if (!snapshot)
        return 0;
    memset(snapshot, 0, sizeof *snapshot);
    if (!bts || !radio)
        return 0;
    a = &radio->rx_assignment;
    snapshot->bts_frozen = bts->frozen ? 1u : 0u;
    snapshot->valid = a->valid ? 1u : 0u;
    snapshot->locked = a->locked ? 1u : 0u;
    snapshot->config_frozen = a->config_frozen ? 1u : 0u;
    snapshot->bts_epoch = bts->epoch;
    snapshot->generation = a->generation;
    snapshot->config_epoch = a->config_epoch;
    snapshot->native_config_epoch = a->native_config_epoch;
    snapshot->source_seq = a->source_seq;
    snapshot->transaction_seq = a->transaction_seq;
    snapshot->arfcn = a->arfcn;
    snapshot->bsic = a->bsic;
    snapshot->channel_type = a->channel_type;
    snapshot->tn = a->tn;
    snapshot->subslot = a->subslot;
    snapshot->tsc = a->tsc;
    return rf_tx_service_active_assignment(bts, radio) != NULL;
}

static void rf_tx_pending_service(
    GsmRadioTxServicePort *port, uint64_t previous, uint64_t now,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel,
    CobbaRfTxScheduler *scheduler)
{
    GsmBtsState *bts = port->bts;
    CobbaRadio *radio = port->radio;
    CobbaObserverState *observer = port->observer;
    unsigned i = 0;

    if (!scheduler)
        return;
    while (i < scheduler->count) {
        CobbaRfTxPending *pending = &scheduler->pending[i];
        if (pending->deadline_cycle <= previous) {
            ++scheduler->stats.missed;
            ++scheduler->stats.schedule_rejected;
            rf_tx_trace_event(radio, observer,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                              pending->record.generation,
                              pending->record.lane,
                              COBBA_RF_TX_REASON_LATE, previous,
                              pending->deadline_cycle);
            rf_tx_pending_remove(scheduler, i);
            continue;
        }
        if (pending->deadline_cycle <= now) {
            if (monitor)
                (void)rf_tx_air_enqueue_with_monitor(
                    bts, radio, observer, pending,
                    monitor, channel);
            else
                (void)rf_tx_air_enqueue(
                    bts, radio, observer, pending);
            rf_tx_pending_remove(scheduler, i);
            continue;
        }
        ++i;
    }
}
static void rf_tx_timing_epoch_check(
    GsmRadioTxServicePort *port, const CobbaRfTxTiming *timing)
{
    GsmBtsState *bts = port->bts;
    CobbaRadio *radio = port->radio;
    CobbaObserverState *observer = port->observer;

    if (!radio->scheduler.have_timing) {
        radio->scheduler.last_timing_generation = timing->timing_generation;
        radio->scheduler.last_anchor_generation = timing->anchor_generation;
        radio->scheduler.have_timing = 1;
        return;
    }
    /* A new handset-local anchor is a rephase, not a periodic frame roll.
     * Pending local deadlines and already queued air events belong to the old
     * phase and must be discarded explicitly. */
    if (timing->rephase ||
        timing->anchor_generation != radio->scheduler.last_anchor_generation) {
        radio->scheduler.count = 0;
        rf_tx_air_reset(radio);
        radio->scheduler.have_generation = 0;
        radio->scheduler.have_last_service = 0;
        rf_tx_lanes_invalidate(bts, radio, observer,
                               COBBA_RF_TX_REASON_STALE_ANCHOR);
        ++radio->scheduler.stats.timing_rejected;
        ++radio->scheduler.stats.schedule_rejected;
        rf_tx_trace_event(radio, observer,
                          COBBA_RF_TX_EVENT_SCHEDULE_REJECT, 0u, 0u,
                          COBBA_RF_TX_REASON_BAD_TIMING,
                          timing->now_cycle, timing->anchor_generation);
    }
    radio->scheduler.last_timing_generation = timing->timing_generation;
    radio->scheduler.last_anchor_generation = timing->anchor_generation;
}
static void rf_tx_pending_remove(CobbaRfTxScheduler *scheduler,
                                 unsigned index) {
    if (!scheduler || index >= scheduler->count)
        return;
    if (index + 1u < scheduler->count)
        memmove(&scheduler->pending[index],
                &scheduler->pending[index + 1u],
                (scheduler->count - index - 1u) *
                sizeof scheduler->pending[0]);
    --scheduler->count;
}

static void rf_tx_monitor_channel(
    const GsmRadioTxServicePort *port, GsmRadioTxMonitorChannel *channel)
{
    const CobbaRadio *radio;
    const GsmBtsState *bts;
    const GsmBtsRxAssignment *assignment;

    if (!port || !channel)
        return;
    radio = port->radio;
    bts = port->bts;
    memset(channel, 0, sizeof *channel);
    assignment = rf_tx_service_active_assignment(bts, radio);
    if (assignment) {
        channel->arfcn = assignment->arfcn;
        channel->bsic = assignment->bsic;
        channel->channel_type = assignment->channel_type;
        channel->subslot = assignment->subslot;
        channel->tsc = assignment->tsc;
    }
}

static int cobba_rf_tx_service_impl(
    GsmRadioTxServicePort *port, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor)
{
    GsmBtsState *bts = port->bts;
    CobbaRadio *radio = port->radio;
    CobbaHandset *handset = port->handset;
    CobbaObserverState *observer = port->observer;
    CobbaRfTxLaneRecord record;
    GsmRadioTxMonitorChannel monitor_channel;
    const GsmRadioTxMonitorChannel *channel = NULL;
    const GsmBtsRxAssignment *assignment;
    uint64_t previous;

    if (!radio->init || !observer->tx_trace_init)
        rf_lazy(bts, radio, handset, observer,
                port->bts_on, port->bts_phase_qs, port->ctsi_oracle,
                port->ctsi_bcch_sch, port->log_on, port->lcg);
    if (!rf_tx_timing_valid(timing)) {
        ++radio->scheduler.stats.timing_rejected;
        ++radio->scheduler.stats.schedule_rejected;
        rf_tx_trace_event(radio, observer,
                          COBBA_RF_TX_EVENT_SCHEDULE_REJECT, 0u, 0u,
                          COBBA_RF_TX_REASON_BAD_TIMING,
                          timing ? timing->now_cycle : bts->clock.cycle, 0u);
        return 0;
    }
    rf_tx_timing_epoch_check(port, timing);
    if (monitor) {
        rf_tx_monitor_channel(port, &monitor_channel);
        channel = &monitor_channel;
    }
    assignment = rf_tx_service_active_assignment(bts, radio);
    if (radio->scheduler.have_last_service &&
        timing->now_cycle < radio->scheduler.last_service_cycle) {
        radio->scheduler.stats.missed += radio->scheduler.count;
        radio->scheduler.count = 0;
        rf_tx_air_reset(radio);
        radio->target.scheduler.stats.missed +=
            radio->target.scheduler.count;
        rf_tx_target_clear(radio);
        radio->scheduler.have_last_service = 0;
        rf_tx_stats_refresh_pending(radio);
        ++radio->scheduler.stats.timing_rejected;
        ++radio->scheduler.stats.schedule_rejected;
        rf_tx_trace_event(radio, observer,
                          COBBA_RF_TX_EVENT_SCHEDULE_REJECT, 0u, 0u,
                          COBBA_RF_TX_REASON_BAD_TIMING,
                          timing->now_cycle,
                          radio->scheduler.last_service_cycle);
        return -1;
    }
    previous = radio->scheduler.have_last_service
             ? radio->scheduler.last_service_cycle : timing->now_cycle;
    rf_tx_pending_service(port, previous, timing->now_cycle, monitor, channel,
                          &radio->scheduler);
    rf_tx_pending_service(port, previous, timing->now_cycle, monitor, channel,
                          &radio->target.scheduler);

    /* Leave publications queued until the BTS has an active IA.  Once a new
     * assignment is active, stale records are rejected against its immutable
     * generation rather than silently relabelled. */
    while (assignment && cobba_rf_tx_lanes_ready(radio, NULL)) {
        if (cobba_rf_tx_lanes_pop(radio, observer, &record) != 1)
            break;
        if (record.config_epoch != assignment->generation) {
            (void)rf_tx_schedule_reject(bts, radio, observer,
                                        &record,
                                        COBBA_RF_TX_REASON_BAD_GENERATION);
            continue;
        }
        if (monitor)
            (void)rf_tx_schedule_record_with_monitor(
                bts, radio, observer, &record, timing,
                monitor, channel);
        else
            (void)rf_tx_schedule_record(
                bts, radio, observer, &record, timing);
    }
    /* The target queue is independent from the legacy SDCCH collector.  Do
     * not apply the legacy generation-only gate here: the target scheduler
     * revalidates the complete BTS-owned cookie at every publication and
     * again when its deadline reaches the physical P39 service. */
    while (assignment && cobba_rf_tx_target_lanes_ready(radio)) {
        if (cobba_rf_tx_target_lanes_pop(radio, observer, &record) != 1)
            break;
        if (monitor)
            (void)rf_tx_schedule_record_with_monitor(
                bts, radio, observer, &record, timing,
                monitor, channel);
        else
            (void)rf_tx_schedule_record(
                bts, radio, observer, &record, timing);
    }
    rf_tx_service_clock_finish(radio, timing);
    return 1;
}

int cobba_rf_tx_service_observed(CobbaRfOwner *o, const CobbaRfTxTiming *timing,
                                 struct TxEventMonitor *monitor)
{
    CobbaRfState *rf = o->state;
    GsmRadioTxServicePort port = {
        &rf->bts, &rf->radio, &rf->handset, &rf->observer,
        &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle,
        &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg
    };

    return cobba_rf_tx_service_impl(&port, timing, monitor);
}

int cobba_rf_tx_service(CobbaRfOwner *o, const CobbaRfTxTiming *timing)
{
    return cobba_rf_tx_service_observed(o, timing, NULL);
}

int cobba_rf_tx_service_with_monitor(
    const GsmRadioTxServicePort *port, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor)
{
    GsmRadioTxServicePort local;

    if (!port)
        return 0;
    local = *port;
    return cobba_rf_tx_service_impl(&local, timing, monitor);
}

uint64_t cobba_rf_next_wake(const CobbaRfState *rf)
{
    return rf && rf->bts_on ? gsm_bts_facch_dl_next_cycle(&rf->bts, rf->bts_phase_qs)
                            : UINT64_MAX;
}

void cobba_rf_service_wake(CobbaRfState *rf, uint64_t cycle,
                           const struct GsmRadioTxIqObserver *observer)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    cobba_rf_master_cycle(&owner, cycle, NULL);
    cobba_rf_rach_service_observed(&owner, observer);
}
