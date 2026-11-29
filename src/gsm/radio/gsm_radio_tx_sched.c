/* Radio TX air/scheduler (refactor Phase 9.11d).
 * Air enqueue, pending service, stats refresh, timing epoch check, and
 * tx service. Lane/enqueue owners live in gsm_radio_tx.c and the bts
 * package; their ports arrive via gsm/radio/radio_ports.h. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/clocks.h"

/* Lane/enqueue/trace helpers arrive via gsm/radio/radio_ports.h above. */

void rf_tx_emission_note(CobbaRadio *radio, uint64_t start_cycle,
                         uint64_t end_cycle, uint8_t lane,
                         uint8_t steal_mask)
{
    CobbaRfTxEmissionLedger *ledger;
    CobbaRfTxEmission *event;
    unsigned index;

    if (!radio || end_cycle <= start_cycle)
        return;
    ledger = &radio->emissions;
    if (++ledger->next_sequence == 0u)
        ++ledger->next_sequence;
    if (ledger->count == COBBA_RF_TX_EMISSIONS) {
        index = ledger->head;
        ledger->head = (ledger->head + 1u) % COBBA_RF_TX_EMISSIONS;
    } else {
        index = (ledger->head + ledger->count) % COBBA_RF_TX_EMISSIONS;
        ++ledger->count;
    }
    event = &ledger->events[index];
    event->sequence = ledger->next_sequence;
    event->start_cycle = start_cycle;
    event->end_cycle = end_cycle;
    event->lane = lane;
    event->steal_mask = steal_mask;
}

/* TX records are bound to the current BTS IA generation at P39 commit.  A
 * monitor or scheduler must not recover the tuple from the native MDI mirror. */
static const GsmBtsRxAssignment *rf_tx_sched_active_assignment(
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

static int rf_tx_schedule_reject_on(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, CobbaRfTxScheduler *scheduler,
    unsigned reason);

int cobba_rf_tx_emission_after(const CobbaRadio *radio,
                               uint64_t after_sequence,
                               CobbaRfTxEmission *out)
{
    unsigned i;

    if (!radio || !out)
        return 0;
    for (i = 0u; i < radio->emissions.count; ++i) {
        unsigned index = (radio->emissions.head + i) %
                         COBBA_RF_TX_EMISSIONS;
        const CobbaRfTxEmission *event = &radio->emissions.events[index];
        if (event->sequence > after_sequence) {
            *out = *event;
            return 1;
        }
    }
    return 0;
}

static int rf_tx_air_enqueue_impl(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxPending *pending, struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel)
{
    CobbaRfTxAirEvent *event;
    const GsmBtsRxAssignment *assignment;
    GsmBtsRxAssignment target_assignment;
    CobbaRfTxScheduler *scheduler;
    GsmRadioTxMonitorChannel target_channel;
    const GsmRadioTxMonitorChannel *emit_channel = channel;
    unsigned reason = COBBA_RF_TX_REASON_NONE;
    uint64_t burst_cycles;

    scheduler = pending && pending->record.stream
              ? &radio->target.scheduler : &radio->scheduler;
    if (!pending || !pending->cycles_per_qs ||
        radio->air_count >= COBBA_RF_TX_AIR_EVENTS) {
        ++scheduler->stats.overflow;
        ++scheduler->stats.missed;
        ++scheduler->stats.schedule_rejected;
        rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                          pending ? pending->record.generation : 0u,
                          pending ? pending->record.lane : 0u,
                          COBBA_RF_TX_REASON_AIR_OVERFLOW,
                          bts->clock.cycle, radio->air_count);
        return 0;
    }
    if (pending->record.stream) {
        if (!rf_tx_target_record_assignment(
                bts, radio, &pending->record, &target_assignment, &reason))
            return rf_tx_schedule_reject_on(
                bts, radio, obs, &pending->record, scheduler, reason);
        assignment = &target_assignment;
        if (monitor) {
            memset(&target_channel, 0, sizeof target_channel);
            target_channel.arfcn = assignment->arfcn;
            target_channel.bsic = assignment->bsic;
            target_channel.channel_type = assignment->channel_type;
            target_channel.subslot = assignment->subslot;
            target_channel.tsc = assignment->tsc;
            emit_channel = &target_channel;
        }
    } else {
        assignment = rf_tx_sched_active_assignment(bts, radio);
        if (!assignment ||
            pending->record.config_epoch != assignment->generation)
            return rf_tx_schedule_reject(
                bts, radio, obs, &pending->record,
                assignment ? COBBA_RF_TX_REASON_BAD_GENERATION
                           : COBBA_RF_TX_REASON_NO_CONFIG);
    }
    burst_cycles = 592u * (uint64_t)pending->cycles_per_qs;
    if (pending->deadline_cycle > UINT64_MAX - burst_cycles) {
        ++scheduler->stats.overflow;
        ++scheduler->stats.missed;
        ++scheduler->stats.schedule_rejected;
        rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                          pending->record.generation, pending->record.lane,
                          COBBA_RF_TX_REASON_AIR_INVALID,
                          bts->clock.cycle, pending->deadline_cycle);
        return 0;
    }
    event = &radio->air[radio->air_count++];
    memset(event, 0, sizeof *event);
    event->record = pending->record;
    event->start_cycle = pending->deadline_cycle;
    event->end_cycle = pending->deadline_cycle + burst_cycles;
    event->timing_generation = pending->timing_generation;
    event->anchor_generation = pending->anchor_generation;
    event->cycles_per_qs = pending->cycles_per_qs;
    /* RF power occupies the complete GSM timeslot, including its guard
     * interval.  Receiver decoding intentionally retains the 592-QS active
     * modulation boundary above. */
    rf_tx_emission_note(radio, event->start_cycle,
                        event->start_cycle +
                            625u * (uint64_t)event->cycles_per_qs,
                        event->record.lane, event->record.steal_mask);
    ++scheduler->stats.air_queued;
    ++scheduler->stats.air_enqueued;
    ++scheduler->stats.emitted;
    rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_AIR_ENQUEUE,
                      event->record.generation, event->record.lane,
                      COBBA_RF_TX_REASON_NONE, event->start_cycle,
                      event->end_cycle);
    if (monitor) {
        (void)gsm_radio_tx_monitor_air_event_with_channel(
            monitor, event, assignment->tn, emit_channel);
    }
    return 1;
}

int rf_tx_air_enqueue(GsmBtsState *bts, CobbaRadio *radio,
                     CobbaObserverState *obs, const CobbaRfTxPending *pending)
{
    return rf_tx_air_enqueue_impl(bts, radio, obs, pending, NULL, NULL);
}

int rf_tx_air_enqueue_with_monitor(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxPending *pending, struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel)
{
    return rf_tx_air_enqueue_impl(bts, radio, obs, pending, monitor, channel);
}


void rf_tx_stats_refresh_pending(CobbaRadio *radio)
{
    radio->scheduler.stats.pending = radio->scheduler.count;
    radio->scheduler.stats.air_pending = radio->air_count;
    radio->scheduler.stats.next_deadline = radio->scheduler.count
                                           ? radio->scheduler.pending[0].deadline_cycle
                                           : 0;
}

int rf_tx_target_scheduler_pending(const CobbaRadio *radio)
{
    return radio ? (int)radio->target.scheduler.count : 0;
}

int cobba_rf_tx_target_lanes_ready(CobbaRadio *radio)
{
    return radio && radio->target.lanes.published_count ? 1 : 0;
}

int cobba_rf_tx_target_lanes_pop(CobbaRadio *radio, CobbaObserverState *obs,
                                 CobbaRfTxLaneRecord *record)
{
    CobbaRfTxTargetLaneCollector *target;

    if (!radio || !record)
        return -1;
    target = &radio->target.lanes;
    if (!target->published_count)
        return 0;
    *record = target->published[target->published_head];
    target->published_head = (target->published_head + 1u) %
                             COBBA_RF_TX_RECORDS;
    --target->published_count;
    ++radio->target.scheduler.stats.lane_popped;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_LANE_POP,
                      record->generation, record->lane,
                      COBBA_RF_TX_REASON_NONE, record->host_cycle,
                      target->published_count);
    return 1;
}



/* Phase 9.8s: timing/pending/schedule builders folded from the mad2 sources. */

int rf_tx_diagnostic_bts_reference_timing(
    const CobbaRfOwner *owner, uint64_t expected_master_cycle,
    CobbaRfTxTiming *out)
{
    if (!out)
        return 0;
    memset(out, 0, sizeof *out);
#if !defined(C54X_DIAGNOSTIC_BUILD) || !C54X_DIAGNOSTIC_BUILD
    (void)owner; (void)expected_master_cycle;
    return 0;
#else
    const GsmBtsState *bts;
    uint64_t frame, frame_period;
    uint32_t phase;

    if (!owner || !owner->bts || !owner->radio || !owner->bts_on ||
        !owner->bts_phase_qs || !owner->rf_master_service_valid ||
        !owner->radio->init || !*owner->bts_on ||
        !*owner->rf_master_service_valid)
        return 0;
    bts = owner->bts;
    phase = *owner->bts_phase_qs;
    if (!bts->frozen || !bts->epoch || phase >= 5000u ||
        bts->clock.cycle != expected_master_cycle ||
        bts->clock.qs != gsm_bts_clock_qs_for_cycle(bts->clock.cycle) ||
        bts->clock.qs > UINT64_MAX - phase)
        return 0;
    frame = (bts->clock.qs + phase) / 5000u + 1u;
    frame_period = 5000u * 12u;
    if (frame > UINT64_MAX / frame_period)
        return 0;

    /* UNFAITHFULL: this explicit diagnostic reference borrows network time
     * for handset transmission. It does not establish a lawful UE phase.
     * Keep the anchor stable across periodic rolls so future lanes survive. */
    out->now_cycle = bts->clock.cycle;
    out->frame_next = frame * frame_period;
    out->frame_period_cycles = frame_period;
    out->timing_generation = frame;
    out->anchor_generation = ((uint64_t)bts->epoch << 32) | phase;
    out->cycles_per_qs = 12u;
    out->frame_phase_qs = phase;
    out->unified_valid = 1u;
    out->phase_valid = 1u;
    return 1;
#endif
}

int rf_tx_timing_valid(const CobbaRfTxTiming *timing)
{
    uint64_t phase_cycles;

    if (!timing || !timing->unified_valid || !timing->phase_valid ||
        !timing->cycles_per_qs || !timing->frame_period_cycles ||
        !timing->timing_generation || !timing->anchor_generation ||
        timing->frame_phase_qs >= 5000u)
        return 0;
    if (timing->compare_valid &&
        (!timing->compare_armed || !timing->frame_wrap_cycle ||
         !timing->compare_edge_cycle ||
         timing->frame_next != timing->compare_edge_cycle))
        return 0;
    if (!timing->compare_valid && timing->compare_armed)
        return 0;
    phase_cycles = (uint64_t)timing->frame_phase_qs * timing->cycles_per_qs;
    if (timing->frame_next < phase_cycles)
        return 0;
    if (timing->frame_period_cycles < 5000u *
                                    (uint64_t)timing->cycles_per_qs)
        return 0;
    return 1;
}

static int rf_tx_deadline_after_cycle(const CobbaRfTxTiming *timing,
                                      uint8_t tn, uint64_t after_cycle,
                                      uint64_t *deadline)
{
    uint64_t base, candidate, offset, periods;

    if (!rf_tx_timing_valid(timing) || !deadline || tn >= 8u)
        return 0;
    base = timing->frame_next -
           (uint64_t)timing->frame_phase_qs * timing->cycles_per_qs;
    offset = (uint64_t)tn * 625u * timing->cycles_per_qs;
    if (base > UINT64_MAX - offset)
        return 0;
    candidate = base + offset;
    if (candidate <= after_cycle) {
        periods = (after_cycle - candidate) /
                  timing->frame_period_cycles + 1u;
        if (periods > (UINT64_MAX - candidate) /
                       timing->frame_period_cycles)
            return 0;
        candidate += periods * timing->frame_period_cycles;
    } else if (candidate - after_cycle > timing->frame_period_cycles) {
        /* `frame_next` may belong to a later periodic timing snapshot than
         * the immutable producer record.  Walk backwards on the same frame
         * lattice to the first assigned-TN slot strictly after that record;
         * never fit it to the later service time. */
        periods = (candidate - after_cycle - 1u) /
                  timing->frame_period_cycles;
        candidate -= periods * timing->frame_period_cycles;
    }
    *deadline = candidate;
    return 1;
}

static int rf_tx_first_deadline(const CobbaRfTxTiming *timing,
                                uint8_t tn, uint64_t *deadline)
{
    return timing && rf_tx_deadline_after_cycle(timing, tn,
                                                timing->now_cycle, deadline);
}

static int rf_tx_csd_deadline(const CobbaRfTxTiming *timing,
                              const CobbaRfTxLaneRecord *record,
                              uint8_t tn, uint64_t *deadline)
{
    uint64_t phase, slot, wait_qs, producer_qs;

    if (!rf_tx_timing_valid(timing) || !record->air_origin_valid ||
        record->air_origin_qs >= GSM_QS_PER_FRAME || tn >= GSM_SLOTS_PER_FRAME)
        return 0;

    /* Use the producer's immutable BTS clock origin. The base station
     * receives uplink TN three slots after the corresponding downlink TN. */
    producer_qs = record->host_cycle / timing->cycles_per_qs;
    phase = (producer_qs % GSM_QS_PER_FRAME + record->air_origin_qs) %
            GSM_QS_PER_FRAME;
    slot = ((uint64_t)tn * GSM_QS_PER_SLOT + GSM_UL_OFFSET_QS) %
           GSM_QS_PER_FRAME;
    wait_qs = (slot + GSM_QS_PER_FRAME - phase - 1u) % GSM_QS_PER_FRAME + 1u;
    if (producer_qs > UINT64_MAX / timing->cycles_per_qs - wait_qs)
        return 0;
    *deadline = (producer_qs + wait_qs) * timing->cycles_per_qs;
    return 1;
}

int rf_tx_deadline_from_local_stamp(
    const CobbaRfTxLaneRecord *record,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTiming *timing, uint64_t *deadline)
{
    uint64_t frame_base_qs;
    uint64_t target_qs;
    uint64_t local_cycle;
    uint64_t cursor_qs;
    uint64_t origin_qs;

    if (!record || !assignment || !timing || !deadline ||
        assignment->tn >= 8u || record->local_pos >= GSM_QS_PER_FRAME ||
        !record->air_origin_valid ||
        record->air_origin_qs >= GSM_QS_PER_FRAME ||
        record->local_frame > (UINT64_MAX - record->local_pos) /
                              GSM_QS_PER_FRAME)
        return 0;
    frame_base_qs = (uint64_t)record->local_frame * GSM_QS_PER_FRAME;
    if (frame_base_qs > UINT64_MAX - record->local_pos ||
        frame_base_qs + record->local_pos < record->local_qs ||
        frame_base_qs + record->local_pos - record->local_qs !=
            record->air_origin_qs ||
        !timing->cycles_per_qs ||
        record->local_qs > UINT64_MAX / timing->cycles_per_qs)
        return 0;
    cursor_qs = frame_base_qs + record->local_pos;
    origin_qs = record->air_origin_qs;
    local_cycle = record->local_qs * timing->cycles_per_qs;
    if (record->host_cycle < local_cycle ||
        record->host_cycle - local_cycle >= timing->cycles_per_qs)
        return 0;
    if (frame_base_qs > UINT64_MAX -
                       (uint64_t)assignment->tn * GSM_QS_PER_SLOT)
        return 0;
    target_qs = frame_base_qs +
                (uint64_t)assignment->tn * GSM_QS_PER_SLOT;
    if (target_qs <= cursor_qs) {
        if (target_qs > UINT64_MAX - GSM_QS_PER_FRAME)
            return 0;
        target_qs += GSM_QS_PER_FRAME;
    }
    if (target_qs < origin_qs ||
        target_qs - origin_qs > UINT64_MAX / timing->cycles_per_qs)
        return 0;
    *deadline = (target_qs - origin_qs) * timing->cycles_per_qs;
    return *deadline > timing->now_cycle &&
           (*deadline % timing->cycles_per_qs) == 0u;
}


static int rf_tx_schedule_reject_on(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, CobbaRfTxScheduler *scheduler,
    unsigned reason)
{
    uint64_t generation = record ? record->generation : 0u;
    unsigned lane = record ? record->lane : 0u;

    if (!scheduler)
        scheduler = &radio->scheduler;
    ++scheduler->stats.schedule_rejected;
    ++scheduler->stats.config_rejected;
    rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT, generation, lane,
                      reason, bts->clock.cycle, 0u);
    return 0;
}

int rf_tx_schedule_reject(GsmBtsState *bts, CobbaRadio *radio,
                          CobbaObserverState *obs,
                          const CobbaRfTxLaneRecord *record,
                          unsigned reason)
{
    return rf_tx_schedule_reject_on(bts, radio, obs, record,
                                    &radio->scheduler, reason);
}

static int rf_tx_pending_add_to(GsmBtsState *bts, CobbaRadio *radio,
                             CobbaObserverState *obs,
                             const CobbaRfTxLaneRecord *record,
                             uint64_t deadline,
                             const CobbaRfTxTiming *timing,
                             CobbaRfTxScheduler *scheduler)
{
    unsigned i;

    if (!scheduler)
        scheduler = &radio->scheduler;
    if (scheduler->count >= COBBA_RF_TX_RECORDS) {
        ++scheduler->stats.overflow;
        ++scheduler->stats.missed;
        (void)rf_tx_schedule_reject_on(bts, radio, obs, record, scheduler,
                                    COBBA_RF_TX_REASON_PENDING_OVERFLOW);
        return 0;
    }
    for (i = 0; i < scheduler->count; ++i) {
        if (scheduler->pending[i].deadline_cycle == deadline) {
            (void)rf_tx_schedule_reject_on(bts, radio, obs, record, scheduler,
                                        COBBA_RF_TX_REASON_DUPLICATE_DEADLINE);
            return 0;
        }
    }
    scheduler->pending[scheduler->count].record = *record;
    scheduler->pending[scheduler->count].deadline_cycle = deadline;
    scheduler->pending[scheduler->count].timing_generation =
        timing->timing_generation;
    scheduler->pending[scheduler->count].anchor_generation =
        timing->anchor_generation;
    scheduler->pending[scheduler->count].cycles_per_qs =
        timing->cycles_per_qs;
    ++scheduler->count;
    ++scheduler->stats.scheduled;
    ++scheduler->stats.schedule_accepted;
    scheduler->stats.last_deadline = deadline;
    scheduler->stats.last_source_seq =
        (record->generation << 3) | (uint64_t)record->lane;
    scheduler->stats.last_lane = record->lane;
    rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_ACCEPT,
                      record->generation, record->lane,
                      COBBA_RF_TX_REASON_NONE, bts->clock.cycle,
                      deadline);
    {
        CobbaRfTxScheduleTiming snap;
        snap.generation = record->generation;
        snap.lane = record->lane;
        snap.steal_mask = record->steal_mask;
        snap.now_cycle = timing->now_cycle;
        snap.deadline_cycle = deadline;
        snap.frame_next = timing->frame_next;
        snap.frame_phase_qs = timing->frame_phase_qs;
        snap.frame_period_cycles = timing->frame_period_cycles;
        snap.cycles_per_qs = timing->cycles_per_qs;
        snap.timing_generation = timing->timing_generation;
        snap.anchor_generation = timing->anchor_generation;
        rf_tx_trace_schedule_timing(&snap);
    }
    return 1;
}

static int rf_tx_pending_add(GsmBtsState *bts, CobbaRadio *radio,
                             CobbaObserverState *obs,
                             const CobbaRfTxLaneRecord *record,
                             uint64_t deadline,
                             const CobbaRfTxTiming *timing)
{
    return rf_tx_pending_add_to(bts, radio, obs, record, deadline, timing,
                                &radio->scheduler);
}

static int rf_tx_traffic_schedule_identity(CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record, int csd, CobbaRfTxLogicalBlock **out)
{
    CobbaRfTxLogicalBlock *block;
    unsigned limit;
    uint8_t expected_steal;

    if (!record || !out)
        return 0;
    if (!(record->phase & COBBA_RF_TX_PHASE_OVERLAP) &&
        record->phase != record->lane)
        return 0;
    if (csd && (record->steal_mask == 0u ||
                record->reserved == COBBA_RF_TX_SOURCE_CSD_PHYSICAL)) {
        /* Data diagonals are joined at the receiver by their actual air
         * frames. An intervening FACCH or missing lane cannot strand a
         * four-burst speech scheduling group. */
        *out = NULL;
        return record->generation && record->config_epoch &&
               record->lane == 0u && record->phase == 0u;
    }
    if (record->steal_mask == 0u) {
        block = &radio->speech_schedule;
        limit = COBBA_RF_TX_LANES;
        expected_steal = 0u;
    } else if (record->steal_mask == 3u) {
        block = &radio->traffic.schedule[COBBA_RF_TX_TRAFFIC_SACCH];
        limit = COBBA_RF_TX_LANES;
        expected_steal = 3u;
    } else {
        block = &radio->traffic.schedule[COBBA_RF_TX_TRAFFIC_FACCH];
        limit = COBBA_RF_TX_FACCH_BURSTS;
        expected_steal = record->lane < COBBA_RF_TX_LANES ? 2u : 1u;
    }
    if (!record->generation || !record->config_epoch ||
        record->lane >= limit || record->steal_mask != expected_steal)
        return 0;

    if (record->lane == 0u) {
        if (block->valid) {
            /* The collector admitted this only from a newer P39 plus a
             * fresh H_u edge.  Mirror that immutable supersession in the
             * scheduler instead of donating the old half-block's lanes. */
            if (record->steal_mask != 2u ||
                record->generation <= block->generation ||
                record->config_epoch != block->config_epoch)
                return 0;
            memset(block, 0, sizeof *block);
        }
    } else if (!block->valid || block->generation != record->generation ||
               block->config_epoch != record->config_epoch ||
               block->next_lane != record->lane) {
        return 0;
    }
    *out = block;
    return 1;
}

static int rf_tx_facch_overlap_schedule_valid(CobbaRfTxLogicalBlock *successor,
    const CobbaRfTxLaneRecord *record)
{
    uint64_t generation;
    unsigned lane;
    int overlap = rf_tx_overlap_identity(record, &generation, &lane);

    if (overlap <= 0)
        return overlap == 0;
    if (lane == 0u) {
        return !successor->valid;
    }
    return successor->valid && successor->generation == generation &&
           successor->config_epoch == record->config_epoch &&
           successor->next_lane == lane;
}

static int rf_tx_facch_overlap_schedule_commit(CobbaRfTxLogicalBlock *successor,
    CobbaRfTxLogicalBlock *predecessor,
    const CobbaRfTxLaneRecord *record)
{
    uint64_t generation;
    unsigned lane;
    int overlap = rf_tx_overlap_identity(record, &generation, &lane);

    if (overlap <= 0)
        return overlap == 0;
    if (lane == 0u) {
        memset(successor, 0, sizeof *successor);
        successor->generation = generation;
        successor->config_epoch = record->config_epoch;
        successor->valid = 1u;
    }
    successor->next_lane = (uint8_t)(lane + 1u);
    if (!predecessor->valid) {
        if (!successor->valid || successor->next_lane != 4u)
            return 0;
        *predecessor = *successor;
        memset(successor, 0, sizeof *successor);
    }
    return 1;
}

static void rf_tx_traffic_schedule_commit(CobbaRfTxLogicalBlock *block,
                                          const CobbaRfTxLaneRecord *record)
{
    unsigned limit;

    if (!block || !record)
        return;
    limit = record->steal_mask == 0u || record->steal_mask == 3u
              ? COBBA_RF_TX_LANES : COBBA_RF_TX_FACCH_BURSTS;
    if (record->lane == 0u) {
        memset(block, 0, sizeof *block);
        block->generation = record->generation;
        block->config_epoch = record->config_epoch;
        block->valid = 1u;
    }
    block->next_lane = (uint8_t)(record->lane + 1u);
    if (block->next_lane >= limit)
        block->valid = 0u;
}

static int rf_tx_schedule_target_record(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel)
{
    CobbaRfTxScheduler *scheduler = &radio->target.scheduler;
    CobbaRfTxLogicalBlock *block;
    GsmBtsRxAssignment target;
    unsigned reason = COBBA_RF_TX_REASON_NONE;
    uint64_t deadline;

    if (!rf_tx_target_record_assignment(bts, radio, record, &target,
                                        &reason)) {
        return rf_tx_schedule_reject_on(bts, radio, obs, record, scheduler,
                                        reason);
    }
    if (record->p39_words != 12u ||
        !rf_tx_target_schedule_identity(radio, record, &block)) {
        return rf_tx_schedule_reject_on(
            bts, radio, obs, record, scheduler,
            COBBA_RF_TX_REASON_BAD_GENERATION);
    }
    if (!rf_tx_deadline_from_local_stamp(record, &target, timing, &deadline) ||
        (scheduler->have_generation &&
         record->lane == 0u && record->generation <= scheduler->last_generation) ||
        (scheduler->have_generation && record->lane != 0u &&
         record->generation != scheduler->last_generation) ||
        (scheduler->have_generation && deadline <= scheduler->last_deadline))
        return rf_tx_schedule_reject_on(bts, radio, obs, record, scheduler,
                                        COBBA_RF_TX_REASON_BAD_TIMING);

    scheduler->have_generation = 1u;
    scheduler->last_generation = record->generation;
    if (deadline <= timing->now_cycle) {
        ++scheduler->stats.missed;
        ++scheduler->stats.schedule_rejected;
        scheduler->last_deadline = deadline;
        scheduler->last_lane = record->lane;
        rf_tx_trace_event(radio, obs, COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                          record->generation, record->lane,
                          COBBA_RF_TX_REASON_LATE, timing->now_cycle,
                          deadline);
        rf_tx_target_schedule_commit(block, record);
        return 1;
    }
    if (!rf_tx_pending_add_to(bts, radio, obs, record, deadline, timing,
                              scheduler))
        return 0;
    scheduler->last_deadline = deadline;
    scheduler->last_lane = record->lane;
    (void)monitor;
    (void)channel;
    rf_tx_target_schedule_commit(block, record);
    return 1;
}

static int rf_tx_schedule_traffic_record(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, const CobbaRfTxTiming *timing,
    const GsmBtsRxAssignment *assignment,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel)
{
    CobbaRfTxLogicalBlock *block;
    CobbaRfTxPending observed;
    uint64_t deadline;
    int csd = gsm_bts_traffic_is_csd(&bts->traffic_assignment.pub,
                                     assignment->generation);

    if (assignment->channel_type != 1u)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH);
    if (record->air_origin_valid &&
        (record->source_channel_type != 1u || record->p39_words != 12u ||
         (record->reserved != 0u &&
          !(csd && record->reserved == COBBA_RF_TX_SOURCE_CSD_PHYSICAL)) ||
         record->stream != 0u))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_LANE_INVALID);
    if (!rf_tx_traffic_schedule_identity(radio, record, csd, &block))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_GENERATION);
    if (!rf_tx_facch_overlap_schedule_valid(&radio->facch_overlap_schedule, record))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_GENERATION);
    if (!(csd ? rf_tx_csd_deadline(timing, record, assignment->tn, &deadline)
              : rf_tx_deadline_after_cycle(timing, assignment->tn,
                                            record->host_cycle, &deadline)) ||
        (radio->scheduler.have_generation &&
         deadline <= radio->scheduler.last_deadline))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_TIMING);

    radio->scheduler.have_generation = 1u;
    radio->scheduler.last_generation = record->generation;
    if (deadline <= timing->now_cycle) {
        if (record->steal_mask == 0u) {
            /* A non-stolen TCH lane becomes immutable only at the following
             * exact lane boundary (or P39 arm), after its RF slot has ended.
             * Preserve that historical slot as an already-observed air event
             * for the separate BTS service; never retime it into the future. */
            memset(&observed, 0, sizeof observed);
            observed.record = *record;
            observed.deadline_cycle = deadline;
            observed.timing_generation = timing->timing_generation;
            observed.anchor_generation = timing->anchor_generation;
            observed.cycles_per_qs = timing->cycles_per_qs;
            ++radio->scheduler.stats.scheduled;
            ++radio->scheduler.stats.schedule_accepted;
            radio->scheduler.stats.last_source_seq =
                (record->generation << 3) | (uint64_t)record->lane;
            rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_ACCEPT,
                              record->generation, record->lane,
                              COBBA_RF_TX_REASON_NONE, timing->now_cycle,
                              deadline);
            if ((monitor
                     ? rf_tx_air_enqueue_with_monitor(
                           bts, radio, obs, &observed, monitor, channel)
                     : rf_tx_air_enqueue(bts, radio, obs, &observed)) == 0)
                return 0;
            rf_tx_traffic_schedule_commit(block, record);
            if (!rf_tx_facch_overlap_schedule_commit(&radio->facch_overlap_schedule, block, record))
                return rf_tx_schedule_reject(bts, radio, obs, record,
                                             COBBA_RF_TX_REASON_BAD_GENERATION);
            radio->scheduler.last_deadline = deadline;
            radio->scheduler.last_lane = record->lane;
            return 1;
        }
        ++radio->scheduler.stats.missed;
        ++radio->scheduler.stats.schedule_rejected;
        radio->scheduler.last_deadline = deadline;
        radio->scheduler.last_lane = record->lane;
        rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                          record->generation, record->lane,
                          COBBA_RF_TX_REASON_LATE, timing->now_cycle,
                          deadline);
        rf_tx_traffic_schedule_commit(block, record);
        if (!rf_tx_facch_overlap_schedule_commit(&radio->facch_overlap_schedule, block, record))
            return rf_tx_schedule_reject(bts, radio, obs, record,
                                         COBBA_RF_TX_REASON_BAD_GENERATION);
        return 1;
    }
    if (!rf_tx_pending_add(bts, radio, obs, record, deadline, timing))
        return 0;
    rf_tx_traffic_schedule_commit(block, record);
    if (!rf_tx_facch_overlap_schedule_commit(&radio->facch_overlap_schedule, block, record))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_GENERATION);
    radio->scheduler.last_deadline = deadline;
    radio->scheduler.last_lane = record->lane;
    return 1;
}

static int rf_tx_schedule_record_impl(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel, int diagnostic_xcch)
{
    uint64_t deadline;
    uint64_t source_generation;
    unsigned burst_count;
    int traffic;
    int coded_native;
    const GsmBtsRxAssignment *assignment;

    if (!record || !timing)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_TIMING);
    if (record->stream)
        return rf_tx_schedule_target_record(
            bts, radio, obs, record, timing, monitor, channel);
    assignment = rf_tx_sched_active_assignment(bts, radio);
    if (!assignment)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_NO_CONFIG);
    if (record->config_epoch != assignment->generation)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_GENERATION);
    traffic = assignment->channel_type == 1u;
    if (record->air_origin_valid &&
        (!record->source_channel_type ||
         record->source_channel_type != assignment->channel_type))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH);
    coded_native = !diagnostic_xcch &&
        record->p39_words == 0u &&
        record->reserved == COBBA_RF_TX_SOURCE_CODED_XCCH;
    if (traffic)
        return rf_tx_schedule_traffic_record(
            bts, radio, obs, record, timing, assignment, monitor, channel);
    if (record->steal_mask == 3u) {
        burst_count = COBBA_RF_TX_LANES;
    } else {
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_LANE_INVALID);
    }
    if ((!diagnostic_xcch && record->p39_words != 12u &&
         !(record->p39_words == 0u &&
           record->reserved == COBBA_RF_TX_SOURCE_CODED_XCCH)) ||
        (diagnostic_xcch &&
         (record->p39_words != 0u ||
          record->reserved != COBBA_RF_TX_SOURCE_CODED_XCCH)) ||
        record->lane >= burst_count)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_LANE_INVALID);
    if (record->reserved == COBBA_RF_TX_SOURCE_CODED_XCCH &&
        (record->assignment_generation != assignment->generation ||
         record->assignment_config_epoch != assignment->config_epoch ||
         record->native_config_epoch != assignment->native_config_epoch))
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH);
    if (record->generation == 0u)
        return rf_tx_schedule_reject(bts, radio, obs, record,
                                     COBBA_RF_TX_REASON_BAD_GENERATION);
    source_generation = record->generation;
    if (!radio->scheduler.have_generation ||
        source_generation != radio->scheduler.last_generation) {
        if (record->lane != 0u ||
            !((record->air_origin_valid || coded_native)
                  ? rf_tx_deadline_from_local_stamp(
                        record, assignment, timing, &deadline)
                  : rf_tx_first_deadline(timing, assignment->tn,
                                         &deadline))) {
            return rf_tx_schedule_reject(bts, radio, obs, record,
                                         record->lane != 0u
                                             ? COBBA_RF_TX_REASON_BAD_GENERATION
                                             : COBBA_RF_TX_REASON_BAD_TIMING);
        }
        radio->scheduler.have_generation = 1;
        radio->scheduler.last_generation = source_generation;
        if (traffic && deadline <= timing->now_cycle) {
            ++radio->scheduler.stats.missed;
            ++radio->scheduler.stats.schedule_rejected;
            radio->scheduler.last_deadline = deadline;
            radio->scheduler.last_lane = record->lane;
            rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                              record->generation, record->lane,
                              COBBA_RF_TX_REASON_LATE, timing->now_cycle,
                              deadline);
            return 1;
        }
    } else {
        if (record->lane != (uint8_t)(radio->scheduler.last_lane + 1u))
            return rf_tx_schedule_reject(bts, radio, obs, record,
                                         COBBA_RF_TX_REASON_BAD_GENERATION);
        if (record->air_origin_valid || coded_native) {
            if (radio->scheduler.last_deadline > UINT64_MAX -
                                               GSM_QS_PER_FRAME *
                                                   timing->cycles_per_qs)
                return rf_tx_schedule_reject(bts, radio, obs, record,
                                             COBBA_RF_TX_REASON_BAD_TIMING);
            deadline = radio->scheduler.last_deadline +
                       GSM_QS_PER_FRAME * timing->cycles_per_qs;
            if (deadline <= timing->now_cycle) {
                ++radio->scheduler.stats.missed;
                ++radio->scheduler.stats.schedule_rejected;
                radio->scheduler.last_deadline = deadline;
                radio->scheduler.last_lane = record->lane;
                rf_tx_trace_event(radio, obs,
                                  COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                                  record->generation, record->lane,
                                  COBBA_RF_TX_REASON_LATE,
                                  timing->now_cycle, deadline);
                return 1;
            }
            /* Typed P39 lanes advance from the immutable local-air stamp. */
        } else if (traffic) {
            /* The native traffic producer publishes each physical burst in
             * its own RF window.  This is true for both the eight-burst
             * FACCH diagonal and the four SACCH bursts spread across the
             * 104-frame traffic multiframe.  Recompute only the next
             * assigned-TN deadline from that publication's immutable host
             * timestamp; requiring it to increase prevents duplicate or
             * host-time relabelling. */
            if (!rf_tx_deadline_after_cycle(timing, assignment->tn,
                                            record->host_cycle, &deadline) ||
                deadline <= radio->scheduler.last_deadline)
                return rf_tx_schedule_reject(bts, radio, obs, record,
                                             COBBA_RF_TX_REASON_BAD_TIMING);
            if (deadline <= timing->now_cycle) {
                ++radio->scheduler.stats.missed;
                ++radio->scheduler.stats.schedule_rejected;
                radio->scheduler.last_deadline = deadline;
                radio->scheduler.last_lane = record->lane;
                rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                                  record->generation, record->lane,
                                  COBBA_RF_TX_REASON_LATE, timing->now_cycle,
                                  deadline);
                return 1;
            }
        } else {
            if (timing->frame_period_cycles >
                UINT64_MAX - radio->scheduler.last_deadline)
                return rf_tx_schedule_reject(bts, radio, obs, record,
                                             COBBA_RF_TX_REASON_BAD_TIMING);
            deadline = radio->scheduler.last_deadline +
                       timing->frame_period_cycles;
            /* A later xCCH lane which arrives after its fixed same-slot
             * deadline is an explicit miss.  It is never re-anchored to host
             * ``now``. */
            if (deadline <= timing->now_cycle) {
                ++radio->scheduler.stats.missed;
                ++radio->scheduler.stats.schedule_rejected;
                radio->scheduler.last_deadline = deadline;
                radio->scheduler.last_lane = record->lane;
                rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
                                  record->generation, record->lane,
                                  COBBA_RF_TX_REASON_LATE, timing->now_cycle,
                                  deadline);
                return 1;
            }
        }
    }
    if (!rf_tx_pending_add(bts, radio, obs, record, deadline, timing))
        return 0;
    radio->scheduler.last_deadline = deadline;
    radio->scheduler.last_lane = record->lane;
    return 1;
}

int rf_tx_schedule_diagnostic_xcch(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const uint8_t lanes[4][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint64_t host_cycle, const CobbaRfTxTiming *timing)
{
    const GsmBtsRxAssignment *assignment;
    uint64_t first_deadline;
    unsigned i;
    uint64_t schedule_generation;
    CobbaRfTxLaneRecord record;

    if (!bts || !radio || !obs || !lanes || !timing || !generation)
        return -1;
    for (i = 0u; i < 4u; ++i)
        for (unsigned bit = 0u; bit < 114u; ++bit)
            if (lanes[i][bit] > 1u)
                return -1;
    assignment = rf_tx_sched_active_assignment(bts, radio);
    if (!assignment || assignment->channel_type == 1u ||
        assignment->generation != assignment_generation ||
        assignment->config_epoch != assignment_config_epoch ||
        !rf_tx_timing_valid(timing) ||
        !rf_tx_first_deadline(timing, assignment->tn, &first_deadline))
        return 0;
    if (radio->scheduler.count > COBBA_RF_TX_RECORDS - 4u ||
        radio->air_count > COBBA_RF_TX_AIR_EVENTS - 4u ||
        timing->frame_period_cycles > UINT64_MAX / 3u ||
        radio->scheduler.stats.last_deadline > UINT64_MAX -
            3u * timing->frame_period_cycles ||
        first_deadline > UINT64_MAX - 3u * timing->frame_period_cycles)
        return 0;
    for (i = 0u; i < 4u; ++i) {
        uint64_t deadline = first_deadline +
                            (uint64_t)i * timing->frame_period_cycles;
        if (deadline <= timing->now_cycle ||
            (i && deadline <= first_deadline +
                              (uint64_t)(i - 1u) *
                                  timing->frame_period_cycles) ||
            (radio->scheduler.have_generation &&
             deadline <= radio->scheduler.last_deadline))
            return 0;
        for (unsigned p = 0u; p < radio->scheduler.count; ++p)
            if (radio->scheduler.pending[p].deadline_cycle == deadline)
                return 0;
    }
    if (radio->scheduler.have_generation) {
        if (radio->scheduler.last_generation == UINT64_MAX)
            return 0;
        schedule_generation = radio->scheduler.last_generation + 1u;
    } else {
        schedule_generation = generation;
    }
    if (!schedule_generation)
        return 0;

    /* Compatibility entry point for old host fixtures.  The production DSP
     * path publishes at the data-write seam; this adapter deliberately feeds
     * those same typed records through the ordinary FIFO and scheduler. */
    {
        CobbaRfOwner owner = {0};
        owner.bts = bts;
        owner.radio = radio;
        owner.observer = obs;
        if (!cobba_rf_tx_lanes_publish_coded_xcch(
            &owner, lanes, schedule_generation,
            assignment_generation, assignment_config_epoch,
            assignment->native_config_epoch, host_cycle))
            return 0;
    }
    for (i = 0u; i < 4u; ++i) {
        if (cobba_rf_tx_lanes_pop(radio, obs, &record) != 1 ||
            !rf_tx_schedule_record_impl(bts, radio, obs, &record, timing,
                                         NULL, NULL, 1))
            return 0;
    }
    return 1;
}

int rf_tx_schedule_record(GsmBtsState *bts, CobbaRadio *radio,
                          CobbaObserverState *obs,
                          const CobbaRfTxLaneRecord *record,
                          const CobbaRfTxTiming *timing)
{
    return rf_tx_schedule_record_impl(
        bts, radio, obs, record, timing, NULL, NULL, 0);
}

int rf_tx_schedule_record_with_monitor(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTxLaneRecord *record, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel)
{
    return rf_tx_schedule_record_impl(
        bts, radio, obs, record, timing, monitor, channel, 0);
}
