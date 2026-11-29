/* Radio TX lane data path (refactor Phase 9.11d).
 * Lane clear/poison/invalidate/publish, traffic collect/commit, data_write,
 * ready/pop/overflow. Receiver reset lives with TX receive/service. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/clocks.h"

/* Trace emitters live in harness/diagnostics/tx_trace.c (Phase 9.8w). */
void rf_tx_trace_event(CobbaRadio *radio, CobbaObserverState *obs,
                       unsigned event, uint64_t generation,
                       unsigned lane, unsigned reason,
                       uint64_t cycle, uint64_t value);
void rf_tx_trace_collector(CobbaRadio *radio, GsmBtsState *bts,
                           CobbaObserverState *obs,
                           unsigned event, unsigned reason,
                           uint16_t addr, unsigned stage,
                           uint64_t generation);
void rf_tx_trace_collector_write(CobbaRadio *radio, GsmBtsState *bts,
                                 CobbaObserverState *obs,
                                 uint16_t addr, uint16_t old_val,
                                 uint16_t new_val);

void rf_tx_speech_transient_reset(GsmBtsState *bts, CobbaRadio *radio)
{
    memset(&radio->candidate_stamp, 0,
           sizeof radio->candidate_stamp);
    memset(&radio->speech_collect, 0,
           sizeof radio->speech_collect);
    memset(&radio->speech_schedule, 0,
           sizeof radio->speech_schedule);
    memset(&radio->tch_fs_rx_previous, 0,
           sizeof radio->tch_fs_rx_previous);
    memset(&radio->tch_fs_rx_current, 0,
           sizeof radio->tch_fs_rx_current);
    memset(&bts->tch_fs_ul, 0, sizeof bts->tch_fs_ul);
    radio->speech_generation = 0u;
}

static const uint16_t g_rf_tx_lane_pass_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

/* The second 57-bit pass starts by rewriting 0x028B as well.  Omitting that
 * first write is tempting because the old implementation already has a
 * resident 0x028B value, but the native 7A51 sequence does perform it.  It
 * is part of the transaction boundary: accepting 0x028A first can turn a
 * truncated/overlapped write stream into a false lane. */
static const uint16_t g_rf_tx_lane_second_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t g_rf_tx_lane_repack_order[4] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u
};

#define RF_TX_SHARED_SWEEP_COMPLETE 0x028Cu
#define RF_TX_SHARED_MASK_PASS      0x8000u
#define RF_TX_STAGE_CIPHER_WRITEBACK 4u
#define RF_TX_STAGE_CIPHER_SHORT_FACCH 5u

static uint16_t rf_tx_data_repack_word(const uint16_t words[COBBA_RF_TX_LANE_WORDS],
                                       unsigned index)
{
    if (index == 3u)
        return (uint16_t)(((words[index] & 0xfe00u) << 2) | (words[index] & 0x01ffu));
    return (uint16_t)((words[index] << 2) | (words[index - 1u] >> 14));
}

/* Compatibility collector: a memory-backed callback supplies a lane stream
 * and this state machine publishes it to the emulator BTS scheduler. The
 * external peripheral transfer contract is unproven; these words are not
 * evidence of a physical TX egress. */

/* The completed native P3C/P39 transaction is the boundary at which a TX
 * lane block acquires its BTS assignment identity.  The assignment is only
 * usable after its IA has been activated into rx_assignment; never infer an
 * uplink channel from the MDI/native op02 mirror. */
static void rf_tx_lanes_clear_active(CobbaRfTxLaneCollector *lanes,
                                       CobbaRfTxCandidateStamp *stamp)
{
    memset(lanes->shadow, 0, sizeof lanes->shadow);
    memset(lanes->shadow_valid, 0,
           sizeof lanes->shadow_valid);
    memset(lanes->candidate, 0, sizeof lanes->candidate);
    lanes->ready_old = 0;
    lanes->stage = 0;
    lanes->stage_index = 0;
    lanes->format = COBBA_RF_TX_FORMAT_UNKNOWN;
    lanes->lane_count = 0;
    lanes->p39_block_start_valid = 0u;
    lanes->p39_block_channel_type = 0u;
    lanes->p39_block_start_pos = 0u;
    lanes->p39_block_start_frame = 0u;
    lanes->p39_block_start_origin_qs = 0u;
    lanes->p39_block_start_local_qs = 0u;
    lanes->p39_block_assignment_generation = 0u;
    lanes->p39_block_assignment_config_epoch = 0u;
    lanes->p39_block_native_config_epoch = 0u;
    lanes->poisoned = 0;
    lanes->loose = 0u;
    lanes->loose_prev_host = 0u;
    lanes->shared_rx_next = 0u;
    memset(stamp, 0,
           sizeof *stamp);
}

static void rf_tx_lanes_poison(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaObserverState *obs,
                               uint16_t addr, unsigned reason)
{
    unsigned stage = radio->lanes.stage;

    if (!radio->lanes.poisoned) {
        ++radio->scheduler.stats.collector_poisoned;
        rf_tx_trace_collector(radio, bts, obs,
                              COBBA_RF_TX_EVENT_COLLECTOR_POISON, reason,
                              addr, stage, radio->lanes.generation);
    }
    radio->lanes.poisoned = 1;
    radio->lanes.loose = 0u;
    radio->lanes.loose_prev_host = 0u;
    radio->lanes.shared_rx_next = 0u;
    radio->lanes.stage = 0;
    radio->lanes.stage_index = 0;
    memset(radio->traffic.collect, 0,
           sizeof radio->traffic.collect);
    memset(&radio->facch_overlap_collect, 0,
           sizeof radio->facch_overlap_collect);
    radio->traffic.pending_valid = 0u;
    memset(&radio->candidate_stamp, 0,
           sizeof radio->candidate_stamp);
    /* Ordinary P39 poison is local to the legacy collector.  The pending-TCH
     * FACCH stream has its own transaction and must survive an unrelated
     * malformed ordinary write.  Assignment/rephase invalidation remains
     * responsible for clearing the target collector explicitly. */
    memset(&radio->speech_collect, 0,
           sizeof radio->speech_collect);
}

void rf_tx_lanes_invalidate(GsmBtsState *bts, CobbaRadio *radio,
                            CobbaObserverState *obs, unsigned reason)
{
    uint64_t generation = radio->lanes.generation;

    /* Rephase/config replacement invalidates both unread publications and
     * any in-flight address transaction.  Keep the generation counter so a
     * subsequent native p39 arm remains monotonically identifiable. */
    memset(radio->lanes.shadow, 0, sizeof radio->lanes.shadow);
    memset(radio->lanes.shadow_valid, 0,
           sizeof radio->lanes.shadow_valid);
    memset(radio->lanes.candidate, 0, sizeof radio->lanes.candidate);
    memset(radio->lanes.published, 0, sizeof radio->lanes.published);
    radio->lanes.ready_old = 0;
    radio->lanes.stage = 0;
    radio->lanes.stage_index = 0;
    radio->lanes.format = COBBA_RF_TX_FORMAT_UNKNOWN;
    radio->lanes.lane_count = 0;
    radio->lanes.p39_block_start_valid = 0u;
    radio->lanes.p39_block_channel_type = 0u;
    radio->lanes.p39_block_start_pos = 0u;
    radio->lanes.p39_block_start_frame = 0u;
    radio->lanes.p39_block_start_origin_qs = 0u;
    radio->lanes.p39_block_start_local_qs = 0u;
    radio->lanes.p39_block_assignment_generation = 0u;
    radio->lanes.p39_block_assignment_config_epoch = 0u;
    radio->lanes.p39_block_native_config_epoch = 0u;
    radio->lanes.published_head = 0;
    radio->lanes.published_count = 0;
    radio->lanes.overflow = 0;
    radio->lanes.armed = 0;
    radio->lanes.poisoned = 1;
    radio->lanes.loose = 0u;
    radio->lanes.loose_prev_host = 0u;
    memset(&radio->traffic, 0, sizeof radio->traffic);
    rf_tx_target_clear(radio);
    memset(&radio->target.scheduler, 0, sizeof radio->target.scheduler);
    memset(&radio->facch_overlap_collect, 0,
           sizeof radio->facch_overlap_collect);
    memset(&radio->facch_overlap_schedule, 0,
           sizeof radio->facch_overlap_schedule);
    memset(&radio->facch_overlap_rx, 0, sizeof radio->facch_overlap_rx);
    memset(&radio->candidate_stamp, 0,
           sizeof radio->candidate_stamp);
    memset(&radio->speech_collect, 0,
           sizeof radio->speech_collect);
    memset(&radio->speech_schedule, 0,
           sizeof radio->speech_schedule);
    ++radio->scheduler.stats.collector_resets;
    rf_tx_trace_collector(radio, bts, obs,
                          COBBA_RF_TX_EVENT_COLLECTOR_RESET, reason,
                          0u, 0u, generation);
}

static int rf_tx_lanes_publish_at(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs,
    uint16_t ready_mask, uint64_t generation, unsigned lane,
    const CobbaRfTxCandidateStamp *stamp)
{
    uint32_t air_origin_qs = 0u;
    const GsmBtsRxAssignment *assignment = NULL;
    unsigned index;
    CobbaRfTxLaneRecord *record;

    /* A non-NULL stamp means the producer supplied a typed first-write
     * origin.  Invalid provenance must not silently become a live-clock
     * record; NULL remains the explicit legacy fixture seam. */
    if (stamp) {
        assignment = rf_tx_active_assignment(bts, radio);
        if (!rf_tx_candidate_stamp_origin(stamp, &air_origin_qs) ||
            (assignment && radio->lanes.config_epoch !=
                               assignment->generation))
            return 0;
    }
    if (radio->lanes.published_count >= COBBA_RF_TX_RECORDS) {
        /* Never overwrite an unread lane.  Keep the existing queue intact,
         * but expose the loss through the sticky overflow flag. */
        radio->lanes.overflow = 1;
        rf_tx_lanes_poison(bts, radio, obs, 0u, COBBA_RF_TX_REASON_P39_OVERFLOW);
        rf_tx_trace_event(radio, obs,
                          COBBA_RF_TX_EVENT_LANE_PUBLISH,
                          generation, lane,
                          COBBA_RF_TX_REASON_P39_OVERFLOW,
                          bts->clock.cycle, radio->lanes.published_count);
        return 0;
    }
    index = (radio->lanes.published_head +
             radio->lanes.published_count) % COBBA_RF_TX_RECORDS;
    record = &radio->lanes.published[index];
    memset(record, 0, sizeof *record);
    record->generation = generation;
    record->config_epoch = radio->lanes.config_epoch;
    record->host_cycle = stamp ? stamp->host_cycle : bts->clock.cycle;
    record->local_qs = stamp ? stamp->local_qs : bts->clock.qs;
    record->local_frame = stamp ? stamp->local_frame : radio->fn;
    record->local_pos = stamp ? stamp->local_pos : radio->last_sched_pos;
    if (stamp) {
        record->air_origin_qs = air_origin_qs;
        record->air_origin_valid = 1u;
        record->source_channel_type = assignment ? assignment->channel_type : 0u;
    }
    record->lane = (uint8_t)lane;
    record->phase = (uint8_t)lane;
    record->p39_words = 12u;
    record->steal_mask = (uint8_t)((ready_mask >> 9) & 0x03u);
    memcpy(record->words, radio->lanes.candidate,
           sizeof record->words);
    radio->lanes.published_count++;
    ++radio->scheduler.stats.lane_published;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_LANE_PUBLISH,
                      record->generation, record->lane,
                      COBBA_RF_TX_REASON_NONE, record->host_cycle,
                      radio->lanes.published_count);
    return 1;
}

static int rf_tx_p39_stamp_lane(CobbaRfTxLaneCollector *lanes,
                                const CobbaRfTxCandidateStamp *stamp,
                                int legacy_aperture)
{
    uint32_t frame_delta;
    if (!lanes || !stamp || !stamp->air_origin_valid ||
        lanes->lane_count >= COBBA_RF_TX_LANES)
        return 0;
    if (!lanes->p39_block_start_valid) {
        if (lanes->lane_count != 0u)
            return 0;
        lanes->p39_block_start_valid = 1u;
        lanes->p39_block_start_frame = stamp->local_frame;
        lanes->p39_block_start_pos = (uint16_t)stamp->local_pos;
        lanes->p39_block_start_origin_qs = stamp->air_origin_qs;
        lanes->p39_block_start_local_qs = stamp->local_qs;
        return 1;
    }
    frame_delta = (stamp->local_frame + GSM_FN_MODULUS -
                   lanes->p39_block_start_frame) % GSM_FN_MODULUS;
    if (stamp->local_qs <= lanes->p39_block_start_local_qs)
        return 0;
    if (frame_delta == lanes->lane_count)
        return 1;
    if (legacy_aperture) {
        /* An interleaver write can finish on either side of the frame
         * boundary. Use its cadence for block membership in that case.
         * The scheduler still owns the burst's air timestamp. */
        uint64_t elapsed = stamp->local_qs - lanes->p39_block_start_local_qs;
        uint64_t expected = lanes->lane_count * GSM_QS_PER_FRAME;

        return elapsed > expected - GSM_QS_PER_SLOT &&
               elapsed < expected + GSM_QS_PER_SLOT;
    }
    return 0;
}

static int rf_tx_lanes_publish(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaObserverState *obs,
                               uint16_t ready_mask, uint64_t generation,
                               unsigned lane)
{
    return rf_tx_lanes_publish_at(bts, radio, obs, ready_mask, generation,
                                  lane, &radio->candidate_stamp);
}

static void rf_tx_lanes_finalize_unstolen(GsmBtsState *bts, CobbaRadio *radio,
                                          CobbaObserverState *obs)
{
    CobbaRfTxLogicalBlock *block = &radio->speech_collect;
    int repacked_speech = radio->lanes.stage == 3u && radio->lanes.stage_index == 1u;
    int repacked_data = radio->lanes.stage == 0u && radio->lanes.stage_index == 5u &&
                        radio->lanes.shared_rx_next == RF_TX_SHARED_SWEEP_COMPLETE;

    const GsmBtsRxAssignment *assignment =
        rf_tx_active_assignment(bts, radio);

    if (!radio->candidate_stamp.valid || !radio->lanes.armed ||
        radio->lanes.poisoned || !(repacked_speech || repacked_data) || !assignment ||
        assignment->channel_type != 1u ||
        radio->lanes.config_epoch != assignment->generation)
        return;
    int csd = gsm_bts_traffic_is_csd(&bts->traffic_assignment.pub,
                                     assignment->generation);
    if (!block->valid || csd) {
        if (++radio->speech_generation == 0u)
            radio->speech_generation = 1u;
        memset(block, 0, sizeof *block);
        block->generation = radio->speech_generation;
        block->config_epoch = radio->lanes.config_epoch;
        block->valid = 1u;
    }
    if (block->config_epoch != radio->lanes.config_epoch ||
        block->next_lane >= COBBA_RF_TX_LANES ||
        !rf_tx_lanes_publish_at(bts, radio, obs, 0u, block->generation,
                                block->next_lane,
                                &radio->candidate_stamp)) {
        rf_tx_lanes_poison(bts, radio, obs, 0x028Bu,
                           COBBA_RF_TX_REASON_COLLECTOR_POISON);
        return;
    }
    block->next_lane++;
    if (csd || block->next_lane == COBBA_RF_TX_LANES)
        block->valid = 0u;
    memset(&radio->candidate_stamp, 0,
           sizeof radio->candidate_stamp);
    radio->lanes.stage = 0u;
    radio->lanes.stage_index = 0u;
    radio->lanes.ready_old = 0u;
    radio->lanes.shared_rx_next = 0u;
}

void cobba_rf_tx_lanes_reset(GsmBtsState *bts, CobbaRadio *radio,
                             CobbaObserverState *obs)
{
    memset(&radio->lanes, 0, sizeof radio->lanes);
    rf_tx_target_clear(radio);
    memset(&radio->target.scheduler, 0, sizeof radio->target.scheduler);
    memset(&radio->traffic, 0, sizeof radio->traffic);
    memset(&radio->facch_overlap_collect, 0,
           sizeof radio->facch_overlap_collect);
    memset(&radio->facch_overlap_schedule, 0,
           sizeof radio->facch_overlap_schedule);
    memset(&radio->facch_overlap_rx, 0, sizeof radio->facch_overlap_rx);
    memset(&radio->candidate_stamp, 0,
           sizeof radio->candidate_stamp);
    memset(&radio->speech_collect, 0,
           sizeof radio->speech_collect);
    memset(&radio->speech_schedule, 0,
           sizeof radio->speech_schedule);
    radio->speech_generation = 0u;
    rf_tx_scheduler_reset(bts, radio, obs, 1);
}

void cobba_rf_tx_lanes_begin_block(GsmBtsState *bts, CobbaRadio *radio,
                                   CobbaObserverState *obs)
{
    uint64_t next_generation = radio->lanes.generation + 1u;
    const GsmBtsRxAssignment *assignment =
        rf_tx_active_assignment(bts, radio);
    int traffic = assignment && assignment->channel_type == 1u;

    rf_tx_lanes_finalize_unstolen(bts, radio, obs);
    if (next_generation == 0u)
        next_generation = 1u;
    rf_tx_lanes_clear_active(&radio->lanes, &radio->candidate_stamp);
    radio->lanes.generation = next_generation;
    /* `config_epoch` carries the BTS assignment generation for TX records; sampling it at the real complete P39 commit prevents a later IA from relabelling a block whose port transaction began earlier. */
    radio->lanes.config_epoch = assignment ? assignment->generation : 0u;
    radio->lanes.p39_block_channel_type = assignment ? assignment->channel_type : 0u;
    radio->lanes.p39_block_assignment_generation = assignment ? assignment->generation : 0u;
    radio->lanes.p39_block_assignment_config_epoch = assignment ? assignment->config_epoch : 0u;
    radio->lanes.p39_block_native_config_epoch = assignment ? assignment->native_config_epoch : 0u;
    (void)rf_tx_target_refresh(bts, radio, assignment);
    if (traffic) {
        /* Replacing an unobserved P39 block matches single-stream supersession; completed stealing edges, not payload inspection, bind the newest P39 identity to FACCH or SACCH. */
        radio->traffic.pending_generation = next_generation;
        radio->traffic.pending_config_epoch =
            radio->lanes.config_epoch;
        radio->traffic.pending_valid = 1u;
    }
    radio->lanes.armed = 1;
    ++radio->scheduler.stats.p39_arms;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_P39_ARM,
                      radio->lanes.generation, 0u,
                      COBBA_RF_TX_REASON_NONE, bts->clock.cycle,
                      radio->lanes.config_epoch);
}

void cobba_rf_tx_lanes_p39_arm(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaObserverState *obs)
{
    const GsmBtsRxAssignment *assignment;
    int assignment_match;

    if (!bts || !radio || !obs)
        return;
    assignment = rf_tx_active_assignment(bts, radio);
    assignment_match = assignment
        ? radio->lanes.p39_block_assignment_generation == assignment->generation &&
          radio->lanes.p39_block_assignment_config_epoch == assignment->config_epoch &&
          radio->lanes.p39_block_native_config_epoch == assignment->native_config_epoch &&
          radio->lanes.p39_block_channel_type == assignment->channel_type
        : radio->lanes.p39_block_assignment_generation == 0u &&
          radio->lanes.p39_block_assignment_config_epoch == 0u &&
          radio->lanes.p39_block_native_config_epoch == 0u &&
          radio->lanes.p39_block_channel_type == 0u;
    /* A P39 callback is the start of a new native transaction.  The four
     * DARAM commits belonging to the current arm arrive independently at the
     * lane cadence; a later P39 must supersede an incomplete block rather
     * than being mistaken for another lane. */
    if (radio->lanes.armed && assignment &&
        radio->lanes.lane_count != 0u && !assignment_match)
        rf_tx_lanes_invalidate(bts, radio, obs,
                               COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH);
    /* Every subsequent native P39 is a new producer transaction.  Starting
     * a block clears only active assembly; published/scheduled FIFO records
     * survive.  Assignment mismatch above still invalidates the old block. */
    cobba_rf_tx_lanes_begin_block(bts, radio, obs);
    rf_tx_target_p39_arm(radio);
}

static void cobba_rf_tx_lanes_data_write_impl(GsmBtsState *bts,
    CobbaRadio *radio, CobbaObserverState *obs, uint16_t addr,
    uint16_t old_val, uint16_t new_val, int shared_rx_aperture,
    int cipher_read)
{
    unsigned index;
    uint16_t ready_mask;
    int traffic;
    int target;
    int short_facch_pass = 0;
    int target_commit = 0;
    const GsmBtsRxAssignment *assignment;

    ++radio->scheduler.stats.data_write_callbacks;
    if (!obs->tx_callback_seen) {
        obs->tx_callback_seen = 1;
        obs->tx_first_callback_addr = addr;
        obs->tx_first_callback_stage = radio->lanes.stage;
        obs->tx_first_callback_generation = radio->lanes.generation;
        rf_tx_trace_collector(radio, bts, obs,
                              COBBA_RF_TX_EVENT_DATA_CALLBACK,
                              COBBA_RF_TX_REASON_NONE, addr,
                              radio->lanes.stage,
                              radio->lanes.generation);
        if (obs->tx_trace_init)
            obs->tx_callback_reported = 1;
    }

    if (addr < 0x0284u || addr > 0x028Bu)
        return;
    rf_tx_trace_collector_write(radio, bts, obs,
                                addr, old_val, new_val);
    assignment = rf_tx_active_assignment(bts, radio);
    traffic = assignment &&
              assignment->generation == radio->lanes.config_epoch &&
              assignment->channel_type == 1u;
    const GsmBtsTrafficAssignment *traffic_ledger = &bts->traffic_assignment.pub;
    int data_traffic = traffic &&
        gsm_bts_traffic_is_csd(traffic_ledger, assignment->generation);
    int ascending_aperture = shared_rx_aperture || data_traffic;
    int loose_pass_allowed = traffic && !data_traffic;
    target = !traffic && radio->target.lanes.target.valid;
    if (target)
        target_commit = rf_tx_target_p39_data_write(
            bts, radio, obs, addr, new_val);
    if (!radio->lanes.armed || radio->lanes.poisoned ||
        (!traffic && !target &&
         radio->lanes.lane_count >= COBBA_RF_TX_LANES))
        return;

    index = (unsigned)(addr - 0x0284u);
    if (traffic && !data_traffic && cipher_read && addr == 0x0284u &&
        radio->lanes.stage == 3u && radio->lanes.stage_index == 1u) {
        /* Speech has no stealing-bit OR. Its ascending cipher writeback
         * can follow the repack tail directly. */
        radio->lanes.stage = RF_TX_STAGE_CIPHER_WRITEBACK;
        radio->lanes.stage_index = 0u;
    }
    if (radio->lanes.stage == RF_TX_STAGE_CIPHER_WRITEBACK ||
        radio->lanes.stage == RF_TX_STAGE_CIPHER_SHORT_FACCH) {
        /* The transmitter XORs a full ascending lane after inserting
         * the stealing flags. Check the ordered writes and carry only the
         * two payload fields into the scheduler. */
        if (index != radio->lanes.stage_index ||
            old_val != radio->lanes.shadow[index] ||
            (index == 3u && ((old_val ^ new_val) & 0x0600u))) {
            rf_tx_lanes_poison(bts, radio, obs, addr,
                               COBBA_RF_TX_REASON_COLLECTOR_POISON);
            return;
        }
        radio->lanes.shadow[index] = new_val;
        if (++radio->lanes.stage_index != COBBA_RF_TX_LANE_WORDS)
            return;
        if (shared_rx_aperture && !traffic) {
            CobbaRfTxCandidateStamp *stamp = &radio->candidate_stamp;
            uint64_t writeback_qs = bts->clock.qs + stamp->air_origin_qs;

            /* The ROM6 interleaver can start before the frame boundary.
             * Its complete writeback marks the burst on the same air
             * timeline captured when the interleaver started. */
            stamp->host_cycle = bts->clock.cycle;
            stamp->local_qs = bts->clock.qs;
            stamp->local_frame = (uint32_t)(writeback_qs / GSM_QS_PER_FRAME);
            stamp->local_pos = (uint32_t)(writeback_qs % GSM_QS_PER_FRAME);
            if (!rf_tx_p39_stamp_lane(&radio->lanes, stamp, 0)) {
                rf_tx_lanes_poison(bts, radio, obs, addr,
                                   COBBA_RF_TX_REASON_BAD_TIMING);
                return;
            }
        }
        memset(radio->lanes.candidate, 0, sizeof radio->lanes.candidate);
        for (unsigned bit = 0; bit < 114u; ++bit) {
            unsigned wire_bit = bit + (bit >= 57u ? 2u : 0u);
            unsigned value = (radio->lanes.shadow[wire_bit / 16u] >>
                              (wire_bit % 16u)) & 1u;
            radio->lanes.candidate[bit / 16u] |= (uint16_t)(value << (bit % 16u));
        }
        if (traffic) {
            /* The stealing flags remain in the same repacked word. Feed
             * the final ciphertext through the normal traffic lane commit. */
            index = 0x0287u - 0x0284u;
            new_val = radio->lanes.shadow[index];
            ready_mask = (uint16_t)(new_val & 0x0600u);
            short_facch_pass = radio->lanes.stage == RF_TX_STAGE_CIPHER_SHORT_FACCH;
            if (!ready_mask) {
                radio->lanes.stage = 3u;
                radio->lanes.stage_index = 1u;
                rf_tx_lanes_finalize_unstolen(bts, radio, obs);
                return;
            }
            goto commit_ready;
        }
        if (!rf_tx_lanes_publish_at(bts, radio, obs, 0x0600u,
                radio->lanes.generation, radio->lanes.lane_count,
                &radio->candidate_stamp))
            return;
        ++radio->lanes.lane_count;
        memset(&radio->candidate_stamp, 0, sizeof radio->candidate_stamp);
        radio->lanes.stage = 0u;
        radio->lanes.stage_index = 0u;
        return;
    }
    /* ROM6 shares the aperture with its receive-sample worker, and CSD
     * uses ascending payload and mask passes on both ROM generations.
     * The ordinary TX first pass starts at 0x028B and descends. Consume only a complete
     * physical shape while the TX machine is idle, keeping the shadow in
     * step with DARAM so the following genuine TX old-values still prove
     * continuity.  A broken/reordered sweep falls through to the ordinary
     * fail-closed transaction checks. */
    /* A bare repack without a verified data copy has no lane to publish. */
    if (data_traffic && addr == 0x0284u &&
        radio->lanes.stage == 0u && radio->lanes.stage_index == 5u) {
        memset(&radio->candidate_stamp, 0, sizeof radio->candidate_stamp);
        radio->lanes.stage_index = 0u;
    }
    if (ascending_aperture && !radio->lanes.loose &&
        radio->lanes.stage == 0u && radio->lanes.stage_index == 0u) {
        /* The CSD producer fills the first position of each 19-symbol
         * column after the ascending copy. They land three bits apart
         * in successive 16-bit words. Keep these data bits in the shadow
         * until the descending repack proves the lane boundary. */
        uint16_t next = radio->lanes.shared_rx_next;
        if (next == RF_TX_SHARED_SWEEP_COMPLETE &&
            index < 6u && new_val != old_val &&
            radio->lanes.shadow[index] == old_val &&
            new_val == (old_val | (uint16_t)(1u << (3u * index)))) {
            radio->lanes.shadow[index] = new_val;
            return;
        }
        if (next == RF_TX_SHARED_SWEEP_COMPLETE && addr == 0x028Bu) {
            memcpy(radio->lanes.candidate, radio->lanes.shadow,
                   sizeof radio->lanes.candidate);
        } else if (next) {
            uint16_t mask_pass = next & RF_TX_SHARED_MASK_PASS;
            if (addr == (uint16_t)(next & ~RF_TX_SHARED_MASK_PASS)) {
                radio->lanes.shadow[index] = new_val;
                radio->lanes.shadow_valid[index] = 1u;
                radio->lanes.shared_rx_next = addr != 0x028Bu || data_traffic
                    ? (uint16_t)((addr + 1u) | mask_pass) : 0u;
                return;
            }
            radio->lanes.shared_rx_next = 0u;
        }
        if (addr == 0x0284u) {
            radio->lanes.shadow[index] = new_val;
            radio->lanes.shadow_valid[index] = 1u;
            /* Two consecutive ascending sweeps are the data copy and
             * FACCH mask. The second is followed by the eight-word merge. */
            radio->lanes.shared_rx_next = 0x0285u |
                (next == RF_TX_SHARED_SWEEP_COMPLETE ? RF_TX_SHARED_MASK_PASS : 0u);
            return;
        }
    }
    /* ROM6 loose-pass publish (BTS-side tolerance, traffic-gated): with the
     * strict ritual frozen, a fresh 0x028B boundary carrying a full
     * eight-word bag is the physical proof the prior pass completed.
     * Publish it as one FACCH-stealing lane; the DSP's own repetition
     * cadence delimits blocks.  Never overwrites an unread lane: the cap
     * below fail-closes until the next P39 arm epoch. */
    if (loose_pass_allowed && radio->lanes.loose && addr == 0x028Bu) {
        unsigned slot;
        int full = 1;
        for (slot = 0u; slot < COBBA_RF_TX_LANE_WORDS; slot++) {
            if (!radio->lanes.shadow_valid[slot]) {
                full = 0;
                break;
            }
        }
        if (full && radio->lanes.lane_count < COBBA_RF_TX_LANES) {
            memcpy(radio->lanes.candidate, radio->lanes.shadow,
                   sizeof radio->lanes.candidate);
            if (radio->lanes.format == COBBA_RF_TX_FORMAT_UNKNOWN)
                radio->lanes.format = COBBA_RF_TX_FORMAT_XCCH4;
            /* Seed the serializer with the first lane's host cycle so
             * restamped successors advance past its air deadline. */
            if (!radio->lanes.loose_prev_host)
                radio->lanes.loose_prev_host =
                    radio->candidate_stamp.host_cycle;
            if (rf_tx_lanes_publish_at(bts, radio, obs, 0x0600u,
                                       radio->lanes.generation,
                                       radio->lanes.lane_count,
                                       &radio->candidate_stamp)) {
                radio->lanes.lane_count++;
                /* Each lane must carry its own pass timing or the
                 * scheduler rejects same-host-cycle successors as
                 * bad-timing.  Drop the stamp so the next 0x028B
                 * boundary restamps fresh below. */
                memset(&radio->candidate_stamp, 0,
                       sizeof radio->candidate_stamp);
            }
            memset(radio->lanes.shadow_valid, 0,
                   sizeof radio->lanes.shadow_valid);
        }
    }
    /* Loose steady-state (BTS-side, traffic-gated): the 0x028B boundary is
     * always the next pass delimiter; any other write carrying no new
     * information (rewrite of the last-known value, or a value-identical
     * rewrite) is bagged without advancing or poisoning.  The valid gate
     * is deliberately absent: a boundary publish clears validity but
     * retains values, and the current pass legitimately rewrites them.
     * Genuine novelty falls through to the strict ritual below. */
    if (loose_pass_allowed && radio->lanes.loose &&
        (addr == 0x028Bu || old_val == new_val ||
         old_val == radio->lanes.shadow[index])) {
        radio->lanes.shadow[index] = new_val;
        radio->lanes.shadow_valid[index] = 1u;
        /* Per-pass restamp: mirrors the first-write stamp above so each
         * boundary-published lane carries its own pass timing.  Host
         * cycles advance by whole frames: the DSP dumps consecutive
         * passes within one frame, but the traffic scheduler maps each
         * host cycle to an air slot and rejects non-increasing
         * deadlines.  One frame of spacing provably suffices: each
         * deadline lands strictly inside (host, host+frame], so the
         * next lane's slot is strictly past the previous lane's
         * (see rf_tx_deadline_after_cycle). */
        if (addr == 0x028Bu && !radio->candidate_stamp.valid) {
            uint64_t cursor_qs =
                (uint64_t)radio->fn * GSM_QS_PER_FRAME +
                radio->last_sched_pos;
            uint64_t frame_cycles =
                (uint64_t)GSM_QS_PER_FRAME * 12u;
            uint64_t host = bts->clock.cycle;
            uint64_t floor = radio->lanes.loose_prev_host;
            if (floor > UINT64_MAX - frame_cycles)
                floor = 0u;
            else
                floor += frame_cycles;
            if (host < floor)
                host = floor;
            radio->lanes.loose_prev_host = host;
            radio->candidate_stamp.host_cycle = host;
            radio->candidate_stamp.local_qs = bts->clock.qs;
            radio->candidate_stamp.local_frame = radio->fn;
            radio->candidate_stamp.local_pos = radio->last_sched_pos;
            if (cursor_qs >= radio->candidate_stamp.local_qs &&
                cursor_qs - radio->candidate_stamp.local_qs <
                    GSM_QS_PER_FRAME) {
                radio->candidate_stamp.air_origin_qs =
                    (uint32_t)(cursor_qs -
                               radio->candidate_stamp.local_qs);
                radio->candidate_stamp.air_origin_valid = 1u;
            }
            radio->candidate_stamp.valid = 1u;
        }
        return;
    }
    /* On TCH/F, an ordinary traffic burst executes the full two-pass/repack
     * transaction and the 0x0287 tail write, but has no stealing-bit commit
     * OR.  The next exact 0x028B first-pass boundary is therefore the
     * physical proof that the prior transaction was traffic.  Discard only
     * that candidate and process the new boundary normally; retain the p39
     * generation and collected SACCH/FACCH lane ordinal. */
    if (traffic && radio->lanes.stage == 3u &&
        radio->lanes.stage_index == 1u &&
        addr == g_rf_tx_lane_pass_order[0]) {
        rf_tx_lanes_finalize_unstolen(bts, radio, obs);
    }
    /* Pre-AC target window: the handset already transmits TCH bursts while
     * the BTS serving receiver is still SDCCH.  A fresh 0x028B boundary in
     * the tail phase proves the DSP abandoned the staged assembly (a TCH
     * burst with no SDCCH commit OR).  It cannot complete an SDCCH lane, so
     * discard only that staged candidate and process the new boundary
     * normally; retain the p39 generation, lane ordinals, published queues
     * and both stream collectors.  Pure SDCCH (no delivered target) keeps
     * fail-closed poison below, where an abort means a missed write. */
    if (target && radio->lanes.stage == 3u &&
        addr == g_rf_tx_lane_pass_order[0]) {
        memset(&radio->candidate_stamp, 0,
               sizeof radio->candidate_stamp);
        radio->lanes.stage = 0u;
        radio->lanes.stage_index = 0u;
        radio->lanes.ready_old = 0u;
    }
    /* Once a word has been observed, an old-value mismatch means that a
     * write was missed or an unrelated producer overlapped this transaction.
     * Fail closed until the next native p39 block commit. */
    if (radio->lanes.shadow_valid[index] &&
        radio->lanes.shadow[index] != old_val) {
        rf_tx_lanes_poison(bts, radio, obs, addr,
                           COBBA_RF_TX_REASON_COLLECTOR_POISON);
        return;
    }

    if (radio->lanes.stage == 0u) {
        if (addr != g_rf_tx_lane_pass_order[radio->lanes.stage_index]) {
            /* Loose-pass entry (BTS-side, traffic-gated): a write carrying
             * no new information is a ritual deviation, not corruption.
             * Freeze the strict machine and bag by address instead. */
            if (loose_pass_allowed && (old_val == new_val ||
                            (radio->lanes.shadow_valid[index] &&
                             old_val == radio->lanes.shadow[index]))) {
                radio->lanes.shadow[index] = new_val;
                radio->lanes.shadow_valid[index] = 1u;
                radio->lanes.loose = 1u;
                return;
            }
            rf_tx_lanes_poison(bts, radio, obs, addr,
                               COBBA_RF_TX_REASON_COLLECTOR_POISON);
            return;
        }
        /* Stamp the P39 candidate at its first data write.  Later repack and
         * ready writes may occur in another master QS, but cannot retime the
         * immutable producer transaction. */
        if (radio->lanes.stage_index == 0u &&
            !radio->candidate_stamp.valid) {
            uint64_t cursor_qs;

            radio->candidate_stamp.host_cycle = bts->clock.cycle;
            radio->candidate_stamp.local_qs = bts->clock.qs;
            radio->candidate_stamp.local_frame = radio->fn;
            radio->candidate_stamp.local_pos = radio->last_sched_pos;
            cursor_qs = (uint64_t)radio->fn * GSM_QS_PER_FRAME +
                        radio->last_sched_pos;
            if (cursor_qs >= radio->candidate_stamp.local_qs &&
                cursor_qs - radio->candidate_stamp.local_qs <
                    GSM_QS_PER_FRAME) {
                radio->candidate_stamp.air_origin_qs =
                    (uint32_t)(cursor_qs - radio->candidate_stamp.local_qs);
                radio->candidate_stamp.air_origin_valid = 1u;
            }
            radio->candidate_stamp.valid = 1u;
            if (!traffic && !target && !(shared_rx_aperture && cipher_read) &&
                !rf_tx_p39_stamp_lane(&radio->lanes,
                                      &radio->candidate_stamp,
                                      !shared_rx_aperture)) {
                rf_tx_lanes_poison(bts, radio, obs, addr,
                                   COBBA_RF_TX_REASON_BAD_TIMING);
                return;
            }
        }
        if (radio->lanes.shared_rx_next == RF_TX_SHARED_SWEEP_COMPLETE &&
            (index < 3u || new_val != rf_tx_data_repack_word(radio->lanes.candidate, index)))
            radio->lanes.shared_rx_next = 0u;
        radio->lanes.shadow[index] = new_val;
        radio->lanes.shadow_valid[index] = 1;
        radio->lanes.stage_index++;
        if (radio->lanes.stage_index == 5u &&
            radio->lanes.shared_rx_next == RF_TX_SHARED_SWEEP_COMPLETE) {
            if (cipher_read) {
                radio->lanes.stage = RF_TX_STAGE_CIPHER_WRITEBACK;
                radio->lanes.stage_index = 0u;
                radio->lanes.shared_rx_next = 0u;
                return;
            }
            rf_tx_lanes_finalize_unstolen(bts, radio, obs);
            return;
        }
        if (radio->lanes.stage_index == COBBA_RF_TX_LANE_WORDS) {
            radio->lanes.stage = 1u;
            radio->lanes.stage_index = 0;
            radio->lanes.shared_rx_next = 0u;
        }
        return;
    }

    /* CSD FACCH packs only the stolen half. A five-write repack followed
     * by the single stealing-bit OR distinguishes it from a second pass. */
    if (data_traffic && radio->lanes.stage == 1u &&
        radio->lanes.stage_index == 5u && addr == 0x0287u &&
        !(old_val & 0x0600u) &&
        ((old_val ^ new_val) == 0x0400u || (old_val ^ new_val) == 0x0200u)) {
        radio->lanes.stage = 3u;
        radio->lanes.stage_index = 1u;
        radio->lanes.ready_old = old_val;
        short_facch_pass = 1;
    }
    if (radio->lanes.stage == 1u) {
        if (radio->lanes.stage_index >=
                sizeof g_rf_tx_lane_second_order / sizeof g_rf_tx_lane_second_order[0] ||
            addr != g_rf_tx_lane_second_order[radio->lanes.stage_index]) {
            if (loose_pass_allowed && (old_val == new_val ||
                            (radio->lanes.shadow_valid[index] &&
                             old_val == radio->lanes.shadow[index]))) {
                radio->lanes.shadow[index] = new_val;
                radio->lanes.shadow_valid[index] = 1u;
                radio->lanes.loose = 1u;
                return;
            }
            rf_tx_lanes_poison(bts, radio, obs, addr,
                               COBBA_RF_TX_REASON_COLLECTOR_POISON);
            return;
        }
        if (data_traffic && radio->lanes.stage_index == 0u)
            memcpy(radio->lanes.candidate, radio->lanes.shadow,
                   sizeof radio->lanes.candidate);
        radio->lanes.shadow[index] = new_val;
        radio->lanes.shadow_valid[index] = 1;
        radio->lanes.stage_index++;
        if (radio->lanes.stage_index ==
                sizeof g_rf_tx_lane_second_order / sizeof g_rf_tx_lane_second_order[0]) {
            radio->lanes.stage = 2u;
            radio->lanes.stage_index = 0;
        }
        return;
    }

    if (radio->lanes.stage == 2u) {
        if (addr != g_rf_tx_lane_repack_order[radio->lanes.stage_index]) {
            if (loose_pass_allowed && (old_val == new_val ||
                            (radio->lanes.shadow_valid[index] &&
                             old_val == radio->lanes.shadow[index]))) {
                radio->lanes.shadow[index] = new_val;
                radio->lanes.shadow_valid[index] = 1u;
                radio->lanes.loose = 1u;
                return;
            }
            rf_tx_lanes_poison(bts, radio, obs, addr,
                               COBBA_RF_TX_REASON_COLLECTOR_POISON);
            return;
        }
        /* The first repack write is the start of 0x7A75's in-place
         * transformation.  Snapshot every raw word before that write. */
        if (radio->lanes.stage_index == 0u)
            memcpy(radio->lanes.candidate, radio->lanes.shadow,
                   sizeof radio->lanes.candidate);
        radio->lanes.shadow[index] = new_val;
        radio->lanes.shadow_valid[index] = 1;
        radio->lanes.stage_index++;
        if (radio->lanes.stage_index ==
                sizeof g_rf_tx_lane_repack_order / sizeof g_rf_tx_lane_repack_order[0]) {
            /* The four-word prefix is followed by a distinct 0x0287 tail
             * write.  Keep that write separate from the final ready OR so a
             * truncated/reordered repack cannot manufacture a publication. */
            radio->lanes.stage = 3u;
            radio->lanes.stage_index = 0;
        }
        return;
    }

    if (radio->lanes.stage == 3u) {
        if (addr != 0x0287u) {
            rf_tx_lanes_poison(bts, radio, obs, addr,
                               COBBA_RF_TX_REASON_COLLECTOR_POISON);
            return;
        }
        if (radio->lanes.stage_index == 0u) {
            /* 7A8A's first 0x0287 write completes the in-place repack.  It
             * must consume the current resident word and leave the ready
             * bits clear; the following 7B03 write is the commit OR. */
            if (old_val != radio->lanes.shadow[3] ||
                (new_val & 0x0600u) != 0u) {
                rf_tx_lanes_poison(bts, radio, obs, addr,
                                   COBBA_RF_TX_REASON_COLLECTOR_POISON);
                return;
            }
            radio->lanes.shadow[index] = new_val;
            radio->lanes.shadow_valid[index] = 1;
            radio->lanes.ready_old = new_val;
            radio->lanes.stage_index = 1u;
            return;
        }

        /* The final write is a literal stealing-bit OR: no data bit may
         * change, and the old value must be the just-repacked 0x0287 word.
         * The immutable edge itself selects the transaction shape.  Both
         * halves (0x0600) identify a four-burst xCCH block; on a TCH/F
         * assignment that is SACCH.  H_u (0x0400) on the first lane selects
         * the real eight-burst FACCH diagonal, followed by H_l (0x0200).
         * No DSP descriptor, RAM value, or call stage participates. */
        {
            if (old_val != radio->lanes.ready_old ||
                (old_val & 0x0600u) != 0u ||
                (new_val & (uint16_t)~0x0600u) != old_val) {
                rf_tx_lanes_poison(bts, radio, obs, addr,
                                   COBBA_RF_TX_REASON_COLLECTOR_POISON);
                return;
            }
            ready_mask = (uint16_t)(new_val & 0x0600u);
            if (!traffic && target && ready_mask != 0x0600u) {
                if (target_commit > 0) {
                    radio->lanes.shadow[index] = new_val;
                    radio->lanes.shadow_valid[index] = 1;
                    memset(&radio->candidate_stamp, 0,
                           sizeof radio->candidate_stamp);
                    radio->lanes.stage = 0u;
                    radio->lanes.stage_index = 0u;
                    return;
                }
                /* Target collection owns its own reject/reset state.  Never
                 * turn a target-local failure into ordinary collector poison. */
                if (target_commit < 0) {
                    radio->lanes.shadow[index] = new_val;
                    radio->lanes.shadow_valid[index] = 1;
                    memset(&radio->candidate_stamp, 0,
                           sizeof radio->candidate_stamp);
                    radio->lanes.stage = 0u;
                    radio->lanes.stage_index = 0u;
                    return;
                }
                assignment = rf_tx_active_assignment(bts, radio);
                if (!assignment ||
                    !rf_tx_target_refresh(bts, radio, assignment) ||
                    !rf_tx_target_collect_commit(bts, radio, obs,
                                                 ready_mask)) {
                    rf_tx_lanes_poison(bts, radio, obs, addr,
                                       COBBA_RF_TX_REASON_COLLECTOR_POISON);
                    return;
                }
                radio->lanes.shadow[index] = new_val;
                radio->lanes.shadow_valid[index] = 1;
                memset(&radio->candidate_stamp, 0,
                       sizeof radio->candidate_stamp);
                radio->lanes.stage = 0u;
                radio->lanes.stage_index = 0u;
                return;
            }
            if (cipher_read && traffic) {
                radio->lanes.shadow[index] = new_val;
                radio->lanes.stage = short_facch_pass
                    ? RF_TX_STAGE_CIPHER_SHORT_FACCH : RF_TX_STAGE_CIPHER_WRITEBACK;
                radio->lanes.stage_index = 0u;
                return;
            }
commit_ready:
            if (traffic) {
                CobbaRfTxLogicalBlock *block;
                unsigned lane;
                unsigned limit;

                if (ready_mask == 0x0400u &&
                    rf_tx_traffic_collect_supersede(&radio->traffic, &radio->facch_overlap_collect,&block, &lane)) {
                    radio->lanes.format = COBBA_RF_TX_FORMAT_FACCH8;
                    if (!rf_tx_lanes_publish(bts, radio, obs, ready_mask,
                                             block->generation, lane))
                        return;
                    rf_tx_traffic_collect_commit(
                        block, COBBA_RF_TX_FACCH_BURSTS);
                    radio->lanes.lane_count = block->next_lane;
                    radio->lanes.shadow[index] = new_val;
                    radio->lanes.shadow_valid[index] = 1;
                    memset(&radio->candidate_stamp, 0,
                           sizeof radio->candidate_stamp);
                    radio->lanes.stage = 0u;
                    radio->lanes.stage_index = 0u;
                    return;
                }

                if (ready_mask == 0x0600u) {
                    unsigned generation_delta;
                    int overlap = rf_tx_traffic_collect_overlap(radio,
                        &block, &lane, &generation_delta);

                    if (overlap < 0) {
                        rf_tx_lanes_poison(bts, radio, obs, addr,
                                           COBBA_RF_TX_REASON_COLLECTOR_POISON);
                        return;
                    }
                    if (overlap > 0) {
                        unsigned index;
                        CobbaRfTxLaneRecord *record;

                        /* Publish one physical burst, selecting the older
                         * H_l half as its primary identity.  phase's high bit
                         * marks the simultaneous successor H_u half; its low
                         * seven bits retain the exact P39 generation delta. */
                        if (!rf_tx_lanes_publish(bts, radio, obs, 0x0200u,
                                                 block->generation, lane))
                            return;
                        index = (radio->lanes.published_head +
                                 radio->lanes.published_count - 1u) %
                                COBBA_RF_TX_RECORDS;
                        record = &radio->lanes.published[index];
                        record->phase = (uint8_t)(
                            COBBA_RF_TX_PHASE_OVERLAP | generation_delta);
                        rf_tx_traffic_collect_commit(
                            block, COBBA_RF_TX_FACCH_BURSTS);
                        ++radio->facch_overlap_collect.next_lane;
                        if (!block->valid) {
                            if (!radio->facch_overlap_collect.valid ||
                                radio->facch_overlap_collect.next_lane != 4u) {
                                rf_tx_lanes_poison(bts, radio, obs, addr,
                                    COBBA_RF_TX_REASON_COLLECTOR_POISON);
                                return;
                            }
                            *block = radio->facch_overlap_collect;
                            memset(&radio->facch_overlap_collect, 0,
                                   sizeof radio->facch_overlap_collect);
                        }
                        radio->lanes.format =
                            COBBA_RF_TX_FORMAT_FACCH8;
                        radio->lanes.lane_count = block->next_lane;
                        index = (unsigned)(addr - 0x0284u);
                        radio->lanes.shadow[index] = new_val;
                        radio->lanes.shadow_valid[index] = 1;
                        memset(&radio->candidate_stamp, 0,
                               sizeof radio->candidate_stamp);
                        radio->lanes.stage = 0u;
                        radio->lanes.stage_index = 0u;
                        return;
                    }
                }

                block = rf_tx_traffic_collect_block(radio, ready_mask, &lane,
                                                     short_facch_pass);
                if (!block && short_facch_pass) {
                    /* The DSP completed this burst and marked its stolen
                     * half. Preserve the air bits for data reception even
                     * if an incomplete FACCH diagonal cannot use it. */
                    if (!rf_tx_lanes_publish(bts, radio, obs, ready_mask,
                                             radio->lanes.generation, 0u))
                        return;
                    unsigned slot = (radio->lanes.published_head +
                        radio->lanes.published_count - 1u) % COBBA_RF_TX_RECORDS;
                    radio->lanes.published[slot].reserved = COBBA_RF_TX_SOURCE_CSD_PHYSICAL;
                    radio->lanes.shadow[index] = new_val;
                    memset(&radio->candidate_stamp, 0, sizeof radio->candidate_stamp);
                    radio->lanes.stage = 0u;
                    radio->lanes.stage_index = 0u;
                    return;
                }
                if (!block) {
                    rf_tx_trace_event(radio, obs,
                        COBBA_RF_TX_EVENT_COLLECTOR_POISON,
                        radio->lanes.generation, 0u,
                        COBBA_RF_TX_REASON_COLLECTOR_POISON,
                        bts->clock.cycle, ready_mask);
                    rf_tx_lanes_poison(bts, radio, obs, addr,
                                       COBBA_RF_TX_REASON_COLLECTOR_POISON);
                    return;
                }
                limit = ready_mask == 0x0600u
                          ? COBBA_RF_TX_LANES
                          : COBBA_RF_TX_FACCH_BURSTS;
                radio->lanes.format = ready_mask == 0x0600u
                                         ? COBBA_RF_TX_FORMAT_XCCH4
                                         : COBBA_RF_TX_FORMAT_FACCH8;
                if (!rf_tx_lanes_publish(bts, radio, obs, ready_mask,
                                         block->generation, lane))
                    return;
                rf_tx_traffic_collect_commit(block, limit);
                radio->lanes.lane_count = block->next_lane;
            } else {
                if (radio->lanes.format == COBBA_RF_TX_FORMAT_UNKNOWN) {
                    if (ready_mask == 0x0600u) {
                        radio->lanes.format = COBBA_RF_TX_FORMAT_XCCH4;
                    } else {
                        rf_tx_lanes_poison(bts, radio, obs, addr,
                                           COBBA_RF_TX_REASON_COLLECTOR_POISON);
                        return;
                    }
                }
                if (radio->lanes.format != COBBA_RF_TX_FORMAT_XCCH4 ||
                    radio->lanes.lane_count >= COBBA_RF_TX_LANES ||
                    ready_mask != 0x0600u) {
                    rf_tx_lanes_poison(bts, radio, obs, addr,
                                       COBBA_RF_TX_REASON_COLLECTOR_POISON);
                    return;
                }
                if (cipher_read) {
                    radio->lanes.shadow[index] = new_val;
                    radio->lanes.stage = RF_TX_STAGE_CIPHER_WRITEBACK;
                    radio->lanes.stage_index = 0u;
                    return;
                }
                if (!rf_tx_lanes_publish_at(
                        bts, radio, obs, ready_mask,
                        radio->lanes.generation, radio->lanes.lane_count,
                        &radio->candidate_stamp))
                    return;
                radio->lanes.lane_count++;
            }
            radio->lanes.shadow[index] = new_val;
            radio->lanes.shadow_valid[index] = 1;
            memset(&radio->candidate_stamp, 0,
                   sizeof radio->candidate_stamp);
        }
        radio->lanes.stage = 0;
        radio->lanes.stage_index = 0;
        return;
    }

    /* All supported stages return after handling their write. */
    if (radio->lanes.stage > 3u) {
        rf_tx_lanes_poison(bts, radio, obs, addr,
                           COBBA_RF_TX_REASON_COLLECTOR_POISON);
    }
}

void cobba_rf_tx_lanes_data_write(GsmBtsState *bts, CobbaRadio *radio,
                                  CobbaObserverState *obs,
                                  uint16_t addr, uint16_t old_val,
                                  uint16_t new_val)
{
    cobba_rf_tx_lanes_data_write_impl(bts, radio, obs, addr, old_val,
                                      new_val, 0, 0);
}

void cobba_rf_tx_lanes_cipher_data_write(GsmBtsState *bts, CobbaRadio *radio,
                                         CobbaObserverState *obs, uint16_t addr,
                                         uint16_t old_val, uint16_t new_val,
                                         int shared_rx_aperture)
{
    cobba_rf_tx_lanes_data_write_impl(bts, radio, obs, addr, old_val,
                                      new_val, shared_rx_aperture, 1);
}

void cobba_rf_tx_lanes_shared_data_write(GsmBtsState *bts,
                                         CobbaRadio *radio,
                                         CobbaObserverState *obs,
                                         uint16_t addr,
                                         uint16_t old_val,
                                         uint16_t new_val)
{
    cobba_rf_tx_lanes_data_write_impl(bts, radio, obs, addr, old_val,
                                      new_val, 1, 0);
}

int cobba_rf_tx_lanes_ready(CobbaRadio *radio, uint16_t words[COBBA_RF_TX_LANE_WORDS])
{
    if (!radio->lanes.published_count)
        return 0;
    if (words)
        memcpy(words,
               radio->lanes.published[radio->lanes.published_head].words,
               sizeof radio->lanes.published[radio->lanes.published_head].words);
    return 1;
}

int cobba_rf_tx_lanes_pop(CobbaRadio *radio, CobbaObserverState *obs,
                          CobbaRfTxLaneRecord *record)
{
    if (!record)
        return -1;
    if (!radio->lanes.published_count)
        return 0;
    *record = radio->lanes.published[radio->lanes.published_head];
    radio->lanes.published_head =
        (radio->lanes.published_head + 1u) % COBBA_RF_TX_RECORDS;
    radio->lanes.published_count--;
    ++radio->scheduler.stats.lane_popped;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_LANE_POP,
                      record->generation, record->lane,
                      COBBA_RF_TX_REASON_NONE, record->host_cycle,
                      radio->lanes.published_count);
    return 1;
}

int cobba_rf_tx_lanes_overflow(CobbaRadio *radio)
{
    return radio->lanes.overflow ? 1 : 0;
}
