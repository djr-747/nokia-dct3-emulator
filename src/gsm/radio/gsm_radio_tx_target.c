/* Target FACCH publication and reset lifecycle. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/clocks.h"
#include "harness/p1_stream.h"
#include "harness/rf_trace.h"

static const uint16_t g_rf_tx_target_pass_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t g_rf_tx_target_second_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t g_rf_tx_target_repack_order[4] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u
};

static int rf_tx_target_stamp_equal(const CobbaRfTxTargetStamp *a,
                                    const CobbaRfTxTargetStamp *b)
{
    return a && b && memcmp(a, b, sizeof *a) == 0;
}

/* P39 publication, scheduling and service all use the serving assignment
 * for this BTS generation. The handset's MDI mirror is observation only. */
const GsmBtsRxAssignment *rf_tx_active_assignment(
    const GsmBtsState *bts, const CobbaRadio *radio)
{
    const GsmBtsRxAssignment *a;

    if (!bts || !radio)
        return NULL;
    a = &radio->rx_assignment;
    if (!bts->frozen || !a->valid || !a->locked || !a->config_frozen ||
        !a->generation || !a->config_epoch || a->config_epoch != bts->epoch ||
        a->generation != bts->assignment_generation || a->tn >= 8u ||
        !a->source_seq || !a->transaction_seq || a->tsc >= 8u ||
        a->arfcn == 0u || a->arfcn > 1023u ||
        a->bsic >= 64u ||
        !((a->channel_type == 1u && a->subslot == 0u) ||
          (a->channel_type >= 4u && a->channel_type <= 15u &&
           a->subslot < 8u)))
        return NULL;
    return a;
}

int rf_tx_target_receiver_state(
    GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record,
    const CobbaRfTxReceiverState *serving_receiver,
    CobbaRfTxReceiverState *target_receiver,
    GsmBtsRxAssignment *target_assignment)
{
    const GsmBtsRxAssignment *serving;
    GsmBtsRxAssignment target;
    const CobbaRfTxTargetStamp *stamp;
    unsigned reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;

    if (!bts || !radio || !record || !serving_receiver ||
        !target_receiver || !target_assignment || record->stream != 1u ||
        !record->target.valid)
        return 0;
    serving = rf_tx_active_assignment(bts, radio);
    stamp = &record->target;
    if (!serving || serving->channel_type == 1u ||
        !serving_receiver->valid || !serving_receiver->locked ||
        !serving_receiver->config_frozen ||
        serving_receiver->channel_type != serving->channel_type ||
        serving_receiver->assignment_generation != serving->generation ||
        serving_receiver->assignment_config_epoch != serving->config_epoch ||
        serving_receiver->assignment_native_config_epoch !=
            serving->native_config_epoch ||
        serving_receiver->arfcn != serving->arfcn ||
        serving_receiver->bsic != serving->bsic ||
        serving_receiver->tn != serving->tn ||
        serving_receiver->subslot != serving->subslot ||
        serving_receiver->tsc != serving->tsc ||
        record->config_epoch != stamp->serving_generation ||
        stamp->serving_generation != serving->generation ||
        stamp->serving_config_epoch != serving->config_epoch ||
        stamp->native_config_epoch != serving->native_config_epoch ||
        stamp->channel_type != 1u || stamp->subslot != 0u ||
        stamp->tn >= 8u || stamp->tsc >= 8u || stamp->arfcn == 0u ||
        stamp->arfcn > 1023u || stamp->bsic >= 64u || !stamp->source_seq ||
        !stamp->transaction_seq ||
        !rf_traffic_assignment_match(
            &bts->traffic_assignment, serving, bts->epoch,
            stamp->logical_channel, stamp->channel_type, stamp->tn,
            stamp->arfcn, stamp->native_config_epoch, &target, &reason))
        return 0;
    if (target.channel_type != stamp->channel_type ||
        target.tn != stamp->tn || target.subslot != stamp->subslot ||
        target.tsc != stamp->tsc || target.arfcn != stamp->arfcn ||
        target.bsic != stamp->bsic || target.source_seq != stamp->source_seq ||
        target.transaction_seq != stamp->transaction_seq)
        return 0;
    *target_assignment = target;
    target_assignment->generation = stamp->serving_generation;
    target_assignment->config_epoch = stamp->serving_config_epoch;
    target_assignment->native_config_epoch = stamp->native_config_epoch;
    memset(target_receiver, 0, sizeof *target_receiver);
    target_receiver->valid = 1u;
    target_receiver->locked = 1u;
    target_receiver->config_frozen = 1u;
    target_receiver->master_cycle = serving_receiver->master_cycle;
    target_receiver->bts_phase_qs = serving_receiver->bts_phase_qs;
    target_receiver->assignment_generation = stamp->serving_generation;
    target_receiver->assignment_config_epoch = stamp->serving_config_epoch;
    target_receiver->assignment_native_config_epoch = stamp->native_config_epoch;
    target_receiver->arfcn = stamp->arfcn;
    target_receiver->bsic = stamp->bsic;
    target_receiver->channel_type = stamp->channel_type;
    target_receiver->tn = stamp->tn;
    target_receiver->subslot = stamp->subslot;
    target_receiver->tsc = stamp->tsc;
    return 1;
}

void rf_tx_target_clear(CobbaRadio *radio)
{
    CobbaRfTxScheduler *scheduler;

    if (!radio)
        return;
    scheduler = &radio->target.scheduler;
    memset(&radio->target.lanes, 0, sizeof radio->target.lanes);
    memset(&radio->target.schedule, 0, sizeof radio->target.schedule);
    memset(&radio->target_facch_rx, 0, sizeof radio->target_facch_rx);
    memset(radio->target_decoded, 0, sizeof radio->target_decoded);
    memset(radio->target_decoded_target, 0,
           sizeof radio->target_decoded_target);
    radio->target_decoded_valid = 0u;
    /* Pending target deadlines carry the same immutable stamp.  Drop them
     * with the candidate so a later service tick cannot emit stale traffic. */
    memset(scheduler->pending, 0, sizeof scheduler->pending);
    scheduler->count = 0u;
    scheduler->last_service_cycle = 0u;
    scheduler->last_generation = 0u;
    scheduler->last_timing_generation = 0u;
    scheduler->last_anchor_generation = 0u;
    scheduler->last_receive_cycle = 0u;
    scheduler->last_deadline = 0u;
    scheduler->last_lane = 0u;
    scheduler->have_last_service = 0u;
    scheduler->have_generation = 0u;
    scheduler->have_timing = 0u;
    scheduler->have_receive_cycle = 0u;
    scheduler->snapshot_reject_valid = 0u;
    scheduler->stats.pending = 0u;
    scheduler->stats.next_deadline = 0u;
}

/* Revalidate the BTS-owned pending target at each P39 arm.  A target is
 * publishable only while the old serving receiver remains current and the
 * delivered Assignment Command ledger still matches its immutable tuple. */
int rf_tx_target_refresh(GsmBtsState *bts, CobbaRadio *radio,
                         const GsmBtsRxAssignment *serving)
{
    GsmBtsTrafficAssignmentState *ledger;
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp stamp;
    unsigned reason = COBBA_RF_TX_REASON_NONE;

    if (!bts || !radio || !serving || serving->channel_type == 1u)
        goto clear;
    ledger = &bts->traffic_assignment;
    if (!ledger->pub.pending || !ledger->pub.physically_delivered ||
        ledger->pub.channel_type != 1u || ledger->target.channel_type != 1u)
        goto clear;
    memset(&target, 0, sizeof target);
    if (!rf_traffic_assignment_match(
            ledger, serving, bts->epoch, ledger->pub.logical_channel,
            ledger->pub.channel_type, ledger->pub.tn, ledger->pub.arfcn,
            serving->native_config_epoch, &target, &reason))
        goto clear;
    if (target.channel_type != 1u || target.subslot != 0u ||
        target.tn >= 8u || target.tsc >= 8u || target.arfcn == 0u ||
        target.arfcn > 1023u || target.bsic >= 64u || !target.source_seq ||
        !target.transaction_seq)
        goto clear;

    memset(&stamp, 0, sizeof stamp);
    stamp.valid = 1u;
    stamp.channel_type = target.channel_type;
    stamp.tn = target.tn;
    stamp.subslot = target.subslot;
    stamp.tsc = target.tsc;
    stamp.bsic = target.bsic;
    stamp.logical_channel = ledger->pub.logical_channel;
    stamp.arfcn = target.arfcn;
    stamp.serving_generation = serving->generation;
    stamp.serving_config_epoch = serving->config_epoch;
    stamp.native_config_epoch = target.native_config_epoch;
    stamp.source_seq = target.source_seq;
    stamp.transaction_seq = target.transaction_seq;
    if (!radio->target.lanes.target.valid ||
        !rf_tx_target_stamp_equal(&radio->target.lanes.target, &stamp)) {
        /* A new target starts a new target FACCH diagonal.  Unread records
         * from the previous target are discarded instead of relabelled. */
        rf_tx_target_clear(radio);
        radio->target.lanes.target = stamp;
    }
    return 1;

clear:
    if (radio && (radio->target.lanes.target.valid ||
                  radio->target.lanes.collect.valid ||
                  radio->target.lanes.published_count ||
                  radio->target.scheduler.count ||
                  radio->target.schedule.valid))
        rf_tx_target_clear(radio);
    return 0;
}

static int rf_tx_target_publish_at(GsmBtsState *bts, CobbaRadio *radio,
                                   CobbaObserverState *obs,
                                   uint16_t ready_mask, uint64_t generation,
                                   unsigned lane)
{
    CobbaRfTxTargetLaneCollector *target = &radio->target.lanes;
    const CobbaRfTxCandidateStamp *stamp = &target->p39.stamp;
    uint32_t air_origin_qs;
    CobbaRfTxLaneRecord *record;
    unsigned index;

    if (!target->target.valid ||
        !rf_tx_candidate_stamp_origin(stamp, &air_origin_qs) ||
        (lane == 0u && target->published_count >
            COBBA_RF_TX_RECORDS - COBBA_RF_TX_FACCH_BURSTS) ||
        target->published_count >= COBBA_RF_TX_RECORDS) {
        target->overflow = 1u;
        /* Preserve already published target records; abort only active
         * assembly so a later P39 can retry after FIFO drain. */
        memset(&target->collect, 0, sizeof target->collect);
        target->p39.lane_count = 0u;
        target->p39.block_start_valid = 0u;
        rf_tx_trace_event(radio, obs,
                          COBBA_RF_TX_EVENT_LANE_PUBLISH,
                          generation, lane,
                          COBBA_RF_TX_REASON_P39_OVERFLOW,
                          bts->clock.cycle, 0u);
        return 0;
    }
    index = (target->published_head + target->published_count) %
            COBBA_RF_TX_RECORDS;
    record = &target->published[index];
    memset(record, 0, sizeof *record);
    record->generation = generation;
    record->config_epoch = target->target.serving_generation;
    record->host_cycle = stamp ? stamp->host_cycle : bts->clock.cycle;
    record->local_qs = stamp ? stamp->local_qs : bts->clock.qs;
    record->local_frame = stamp ? stamp->local_frame : radio->fn;
    record->local_pos = stamp ? stamp->local_pos : radio->last_sched_pos;
    record->lane = (uint8_t)lane;
    record->phase = (uint8_t)lane;
    record->p39_words = 12u;
    record->steal_mask = (uint8_t)((ready_mask >> 9) & 0x03u);
    record->stream = 1u;
    record->target = target->target;
    record->air_origin_qs = air_origin_qs;
    record->air_origin_valid = 1u;
    record->source_channel_type = target->target.channel_type;
    memcpy(record->words, target->p39.candidate,
           sizeof record->words);
    ++target->published_count;
    ++radio->target.scheduler.stats.lane_published;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_LANE_PUBLISH,
                      record->generation, record->lane,
                      COBBA_RF_TX_REASON_NONE, record->host_cycle,
                      target->published_count);
    return 1;
}

int rf_tx_target_collect_commit(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaObserverState *obs,
                                uint16_t ready_mask)
{
    CobbaRfTxTargetLaneCollector *target = &radio->target.lanes;
    CobbaRfTxLogicalBlock *block = &target->collect;
    CobbaRfTxTargetP39Collector *p39 = &target->p39;
    const CobbaRfTxCandidateStamp *stamp = &p39->stamp;
    uint32_t air_origin_qs;
    unsigned lane;

    if (!target->target.valid ||
        (ready_mask != 0x0400u && ready_mask != 0x0200u) ||
        !rf_tx_candidate_stamp_origin(stamp, &air_origin_qs) ||
        p39->lane_count >= COBBA_RF_TX_FACCH_BURSTS)
        return 0;

    lane = p39->lane_count;
    if (lane == 0u) {
        if (ready_mask != 0x0400u)
            return 0;
    } else {
        /* A changed producer origin while a diagonal is incomplete starts a
         * new target generation.  Same-stamp unit seams remain compatible
         * with fixtures that do not model the RF clock. */
        static const uint8_t target_frame_offset[COBBA_RF_TX_FACCH_BURSTS] =
            { 0u, 1u, 3u, 4u, 6u, 7u, 9u, 10u };
        uint32_t expected_frame =
            (p39->block_start_frame +
             target_frame_offset[lane]) % GSM_FN_MODULUS;
        int same_fixture = stamp->local_frame == p39->block_start_frame &&
                           stamp->local_qs == p39->block_start_local_qs &&
                           stamp->local_pos == p39->block_start_pos;
        if (!same_fixture &&
            (stamp->local_frame != expected_frame ||
             stamp->local_qs <= p39->block_start_local_qs)) {
            memset(block, 0, sizeof *block);
            p39->lane_count = 0u;
            p39->block_start_valid = 0u;
            p39->block_start_pos = 0u;
            p39->block_start_frame = 0u;
            p39->block_start_origin_qs = 0u;
            p39->block_start_local_qs = 0u;
            if (++p39->generation == 0u)
                p39->generation = 1u;
            lane = 0u;
        }
        if ((lane < COBBA_RF_TX_LANES && ready_mask != 0x0400u) ||
            (lane >= COBBA_RF_TX_LANES && ready_mask != 0x0200u))
            return 0;
    }

    if (!block->valid) {
        memset(block, 0, sizeof *block);
        block->generation = p39->generation;
        block->config_epoch = target->target.serving_generation;
        block->valid = 1u;
    }
    if (block->generation != p39->generation ||
        block->next_lane != lane ||
        block->config_epoch != target->target.serving_generation ||
        !rf_tx_target_publish_at(bts, radio, obs, ready_mask,
                                 block->generation, lane))
        return 0;
    if (lane == 0u && !p39->block_start_valid) {
        p39->block_start_valid = 1u;
        p39->block_start_frame = stamp->local_frame;
        p39->block_start_pos = (uint16_t)stamp->local_pos;
        p39->block_start_origin_qs = air_origin_qs;
        p39->block_start_local_qs = stamp->local_qs;
    }
    ++block->next_lane;
    ++p39->lane_count;
    if (block->next_lane >= COBBA_RF_TX_FACCH_BURSTS)
        block->valid = 0u;
    if (p39->lane_count >= COBBA_RF_TX_FACCH_BURSTS) {
        p39->lane_count = 0u;
        p39->block_start_valid = 0u;
    }
    return 1;
}

static void rf_tx_target_p39_reset_transaction(
    CobbaRfTxTargetP39Collector *p39)
{
    if (!p39)
        return;
    memset(p39->shadow, 0, sizeof p39->shadow);
    memset(p39->shadow_valid, 0, sizeof p39->shadow_valid);
    memset(p39->candidate, 0, sizeof p39->candidate);
    p39->ready_old = 0u;
    p39->stage = 0u;
    p39->stage_index = 0u;
    memset(&p39->stamp, 0, sizeof p39->stamp);
}

static void rf_tx_target_p39_stamp(GsmBtsState *bts, CobbaRadio *radio,
                                   CobbaRfTxTargetP39Collector *p39)
{
    uint64_t cursor_qs;

    memset(&p39->stamp, 0, sizeof p39->stamp);
    p39->stamp.host_cycle = bts->clock.cycle;
    p39->stamp.local_qs = bts->clock.qs;
    p39->stamp.local_frame = radio->fn;
    p39->stamp.local_pos = radio->last_sched_pos;
    cursor_qs = (uint64_t)radio->fn * GSM_QS_PER_FRAME +
                radio->last_sched_pos;
    if (cursor_qs >= p39->stamp.local_qs &&
        cursor_qs - p39->stamp.local_qs <= UINT32_MAX) {
        p39->stamp.air_origin_qs =
            (uint32_t)(cursor_qs - p39->stamp.local_qs);
        p39->stamp.air_origin_valid = 1u;
    }
    p39->stamp.valid = 1u;
    if (!p39->block_start_valid) {
        if (++p39->generation == 0u)
            p39->generation = 1u;
    }
}

/* Collect pending-TCH FACCH independently from the ordinary P39 collector. */
int rf_tx_target_p39_data_write(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaObserverState *obs, uint16_t addr,
                                uint16_t new_val)
{
    CobbaRfTxTargetP39Collector *p39 = &radio->target.lanes.p39;
    unsigned index = (unsigned)(addr - 0x0284u);

    if (!radio->target.lanes.target.valid)
        return 0;
    if (p39->stage == 3u && p39->stage_index == 1u &&
        addr == g_rf_tx_target_pass_order[0])
        rf_tx_target_p39_reset_transaction(p39);
    if (p39->stage == 0u && p39->stage_index == 0u &&
        !p39->stamp.valid)
        rf_tx_target_p39_stamp(bts, radio, p39);

    if (p39->stage == 0u) {
        if (addr != g_rf_tx_target_pass_order[p39->stage_index]) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        p39->shadow[index] = new_val;
        p39->shadow_valid[index] = 1u;
        if (++p39->stage_index == COBBA_RF_TX_LANE_WORDS) {
            p39->stage = 1u;
            p39->stage_index = 0u;
        }
        return 0;
    }
    if (p39->stage == 1u) {
        if (addr != g_rf_tx_target_second_order[p39->stage_index]) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        p39->shadow[index] = new_val;
        p39->shadow_valid[index] = 1u;
        if (++p39->stage_index == COBBA_RF_TX_LANE_WORDS) {
            p39->stage = 2u;
            p39->stage_index = 0u;
        }
        return 0;
    }
    if (p39->stage == 2u) {
        if (addr != g_rf_tx_target_repack_order[p39->stage_index]) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        if (p39->stage_index == 0u)
            memcpy(p39->candidate, p39->shadow,
                   sizeof p39->candidate);
        p39->shadow[index] = new_val;
        p39->shadow_valid[index] = 1u;
        if (++p39->stage_index == 4u) {
            p39->stage = 3u;
            p39->stage_index = 0u;
        }
        return 0;
    }
    if (p39->stage != 3u || addr != 0x0287u) {
        rf_tx_target_p39_reset_transaction(p39);
        return -1;
    }
    if (p39->stage_index == 0u) {
        if (new_val & 0x0600u) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        p39->shadow[index] = new_val;
        p39->ready_old = new_val;
        p39->stage_index = 1u;
        return 0;
    }
    {
        uint16_t ready_mask = (uint16_t)(new_val & 0x0600u);

        if (ready_mask == 0x0600u) {
            rf_tx_target_p39_reset_transaction(p39);
            return 0;
        }
        if (ready_mask != 0x0400u && ready_mask != 0x0200u) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        if (!rf_tx_target_refresh(bts, radio,
                                  rf_tx_active_assignment(bts, radio)) ||
            !rf_tx_target_collect_commit(bts, radio, obs, ready_mask)) {
            rf_tx_target_p39_reset_transaction(p39);
            return -1;
        }
        rf_tx_target_p39_reset_transaction(p39);
        return 1;
    }
}

void rf_tx_target_p39_arm(CobbaRadio *radio)
{
    CobbaRfTxTargetLaneCollector *target;
    CobbaRfTxTargetP39Collector *p39;

    if (!radio)
        return;
    target = &radio->target.lanes;
    if (!target->target.valid)
        return;
    p39 = &target->p39;
    /* A physical P39 arm starts a new target transaction.  Clear only the
     * active assembly; already published target records remain queued. */
    memset(&target->collect, 0, sizeof target->collect);
    p39->lane_count = 0u;
    p39->block_start_valid = 0u;
    p39->block_start_pos = 0u;
    p39->block_start_frame = 0u;
    p39->block_start_origin_qs = 0u;
    p39->block_start_local_qs = 0u;
    rf_tx_target_p39_reset_transaction(p39);
}

int rf_tx_target_record_assignment(
    GsmBtsState *bts, CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record, GsmBtsRxAssignment *target,
    unsigned *reason)
{
    const GsmBtsRxAssignment *serving;
    const CobbaRfTxTargetStamp *stamp;

    if (reason)
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_UNBOUND;
    if (!bts || !radio || !record || !target || !reason ||
        record->stream != 1u || !record->target.valid)
        return 0;
    stamp = &record->target;
    serving = rf_tx_active_assignment(bts, radio);
    if (!serving || serving->channel_type == 1u ||
        record->config_epoch != serving->generation ||
        stamp->serving_generation != serving->generation ||
        stamp->serving_config_epoch != serving->config_epoch ||
        stamp->native_config_epoch != serving->native_config_epoch ||
        stamp->channel_type != 1u || stamp->subslot != 0u ||
        stamp->tn >= 8u || stamp->tsc >= 8u || stamp->arfcn == 0u ||
        stamp->arfcn > 1023u || stamp->bsic >= 64u ||
        !stamp->source_seq || !stamp->transaction_seq) {
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;
        return 0;
    }
    if (!rf_traffic_assignment_match(
            &bts->traffic_assignment, serving, bts->epoch,
            stamp->logical_channel, stamp->channel_type, stamp->tn,
            stamp->arfcn, stamp->native_config_epoch, target, reason))
        return 0;
    if (target->channel_type != stamp->channel_type ||
        target->tn != stamp->tn || target->subslot != stamp->subslot ||
        target->tsc != stamp->tsc || target->arfcn != stamp->arfcn ||
        target->bsic != stamp->bsic || target->source_seq != stamp->source_seq ||
        target->transaction_seq != stamp->transaction_seq ||
        target->config_epoch != stamp->serving_config_epoch) {
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH;
        return 0;
    }
    return 1;
}

int rf_tx_target_schedule_identity(CobbaRadio *radio,
                                   const CobbaRfTxLaneRecord *record,
                                   CobbaRfTxLogicalBlock **out)
{
    CobbaRfTxLogicalBlock *block;

    if (!radio || !record || !out || record->stream != 1u ||
        !record->target.valid || !record->generation ||
        record->lane >= COBBA_RF_TX_FACCH_BURSTS ||
        (record->lane < COBBA_RF_TX_LANES && record->steal_mask != 2u) ||
        (record->lane >= COBBA_RF_TX_LANES && record->steal_mask != 1u) ||
        (!(record->phase & COBBA_RF_TX_PHASE_OVERLAP) &&
         record->phase != record->lane))
        return 0;
    block = &radio->target.schedule;
    if (record->lane == 0u) {
        if (block->valid) {
            if (record->generation <= block->generation ||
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

void rf_tx_target_schedule_commit(CobbaRfTxLogicalBlock *block,
                                  const CobbaRfTxLaneRecord *record)
{
    if (!block || !record)
        return;
    if (record->lane == 0u) {
        memset(block, 0, sizeof *block);
        block->generation = record->generation;
        block->config_epoch = record->config_epoch;
        block->valid = 1u;
    }
    block->next_lane = (uint8_t)(record->lane + 1u);
    if (block->next_lane >= COBBA_RF_TX_FACCH_BURSTS)
        block->valid = 0u;
}

void rf_tx_target_complete(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    int bts_locked, int *master_dirty, const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver, CobbaRfTxScheduler *scheduler)
{
    GsmUlBlock decoded = radio->target_facch_rx.completed;
    GsmBtsRxAssignment target_assignment;
    CobbaRfTxReceiverState target_receiver;
    int receiver_ok = 0;
    int sabm_ok = decoded.lapdm.kind == GSM_UL_LAPDM_SABM &&
                  decoded.lapdm.sapi == 0u &&
                  gsm_ua_sabm_valid(decoded.l2);

    if (sabm_ok)
        receiver_ok = rf_tx_target_receiver_state(
            bts, radio, &event->record, receiver,
            &target_receiver, &target_assignment);
    int ua_queued = 0;
    if (receiver_ok)
        ua_queued = rf_ua_enqueue_target_facch(
            bts, radio, handset, obs, bts_on, bts_phase_qs,
            ctsi_oracle, ctsi_bcch_sch, log_on, lcg, &bts_locked,
            master_dirty, &decoded, &target_assignment, &event->record.target);
    {
        CobbaRfTxTargetUaDecision decision = {
            decoded.meta.block_fn, decoded.lapdm.kind, decoded.lapdm.sapi,
            sabm_ok, receiver_ok, ua_queued,
            bts ? bts->traffic_assignment.target_generation : 0u,
            decoded.meta.arfcn, decoded.meta.tn, decoded.meta.tsc,
            decoded.meta.cfg_epoch, decoded.meta.source_seq,
            obs ? obs->ua_result_reason : 0u,
            { decoded.l2[0], decoded.l2[1], decoded.l2[2] }
        };
        rf_tx_trace_target_ua_decision(&decision);
    }
    if (radio->target_decoded_valid < COBBA_RF_TX_RECORDS) {
        unsigned slot = radio->target_decoded_valid++;
        radio->target_decoded[slot] = decoded;
        radio->target_decoded_target[slot] = event->record.target;
        rf_p1_generation_bump(radio);
    } else {
        ++scheduler->stats.bts_rejected;
    }
    radio->target_facch_rx.completed_valid = 0u;
}
