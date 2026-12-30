/* Typed coded-burst publication and immutable stamp validation. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/clocks.h"
#include "harness/rf_trace.h"

static void describe_drop(CobbaRfOwner *owner,
                          CobbaRfTxCodedDrop *drop,
                          const GsmBtsRxAssignment *a,
                          unsigned kind, unsigned reason,
                          uint64_t generation,
                          uint32_t assignment_generation,
                          uint32_t assignment_config_epoch,
                          uint32_t native_config_epoch,
                          const CobbaRfTxCandidateStamp *stamp)
{
    memset(drop, 0, sizeof *drop);
    drop->kind = kind;
    drop->reason = reason;
    drop->generation = generation;
    drop->requested_assignment_generation = assignment_generation;
    drop->requested_config_epoch = assignment_config_epoch;
    drop->requested_native_config_epoch = native_config_epoch;
    drop->assignment_generation = a ? a->generation : 0u;
    drop->assignment_config_epoch = a ? a->config_epoch : 0u;
    drop->assignment_native_config_epoch = a ? a->native_config_epoch : 0u;
    drop->bts_epoch = owner && owner->bts ? owner->bts->epoch : 0u;
    drop->bts_frozen = owner && owner->bts && owner->bts->frozen ? 1u : 0u;
    drop->assignment_valid = a && a->valid ? 1u : 0u;
    drop->assignment_locked = a && a->locked ? 1u : 0u;
    drop->assignment_config_frozen = a && a->config_frozen ? 1u : 0u;
    drop->assignment_channel_type = a ? a->channel_type : 0u;
    drop->stamp_valid = stamp && stamp->valid ? 1u : 0u;
    drop->stamp_air_origin_valid = stamp && stamp->air_origin_valid ? 1u : 0u;
    drop->air_origin_qs = stamp ? stamp->air_origin_qs : 0u;
    drop->cycle = stamp ? stamp->host_cycle
                        : (owner && owner->bts ? owner->bts->clock.cycle : 0u);
    drop->published_count = owner && owner->radio
                                ? owner->radio->lanes.published_count : 0u;
}

static void rf_tx_coded_drop_base(CobbaRfOwner *owner,
                                  CobbaRfTxCodedDrop *drop,
                                  unsigned kind, unsigned reason,
                                  uint64_t generation,
                                  uint32_t assignment_generation,
                                  uint32_t assignment_config_epoch,
                                  uint32_t native_config_epoch,
                                  const CobbaRfTxCandidateStamp *stamp)
{
    const GsmBtsRxAssignment *a = owner && owner->radio
                                      ? &owner->radio->rx_assignment : NULL;
    describe_drop(owner, drop, a, kind, reason, generation,
                  assignment_generation, assignment_config_epoch,
                  native_config_epoch, stamp);
}

/* A producer can reject a block before queue admission. Report the
 * assignment it sampled, even if the radio has since advanced. */
void cobba_rf_reject_coded_block(CobbaRfOwner *owner, const GsmBtsRxAssignment *a,
                                 const CobbaRfTxCandidateStamp *stamp, uint32_t generation,
                                 unsigned kind, unsigned reason, unsigned peek_status)
{
    CobbaRfTxCodedDrop drop;
    describe_drop(owner, &drop, a, kind, reason, generation, a->generation,
                  a->config_epoch, a->native_config_epoch, stamp);
    drop.peek_status = peek_status;
    rf_tx_trace_coded_drop(owner->radio, owner->observer, &drop);
}

unsigned cobba_rf_coded_assignment_issue(const GsmBtsRxAssignment *a)
{
    if (!a) return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_MISSING;
    if (!a->valid) return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID;
    if (!a->locked) return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_UNLOCKED;
    if (!a->config_frozen)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_UNFROZEN;
    if (!a->generation)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION_ZERO;
    if (!a->config_epoch)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_ZERO;
    return 0;
}

static unsigned rf_tx_coded_assignment_reason(const GsmBtsState *bts,
                                              const GsmBtsRxAssignment *a,
                                              uint32_t requested_generation,
                                              uint32_t requested_config_epoch,
                                              uint32_t requested_native_epoch,
                                              int traffic,
                                              unsigned queue_full)
{
    if (!bts || !bts->frozen) return COBBA_RF_TX_CODED_DROP_BTS_UNFROZEN;
    const unsigned issue = cobba_rf_coded_assignment_issue(a);
    if (issue) return issue;
    if (a->config_epoch != bts->epoch ||
        a->generation != bts->assignment_generation ||
        a->generation != requested_generation ||
        a->config_epoch != requested_config_epoch ||
        a->native_config_epoch != requested_native_epoch)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_EPOCH;
    if ((a->channel_type == 1u) != traffic)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_TYPE;
    if (queue_full) return COBBA_RF_TX_CODED_DROP_QUEUE_FULL;
    return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID;
}

int rf_tx_candidate_stamp_origin(
    const CobbaRfTxCandidateStamp *stamp, uint32_t *origin)
{
    uint64_t cursor_qs;

    if (!stamp || !stamp->valid || !stamp->air_origin_valid || !origin ||
        stamp->local_pos >= GSM_QS_PER_FRAME ||
        stamp->local_frame > (UINT64_MAX - stamp->local_pos) /
                             GSM_QS_PER_FRAME)
        return 0;
    cursor_qs = (uint64_t)stamp->local_frame * GSM_QS_PER_FRAME +
                stamp->local_pos;
    if (stamp->local_qs > UINT64_MAX - stamp->air_origin_qs ||
        cursor_qs != stamp->local_qs + (uint64_t)stamp->air_origin_qs)
        return 0;
    *origin = stamp->air_origin_qs;
    return 1;
}

static int rf_tx_publish_coded_lanes(
    CobbaRfOwner *owner,
    const uint8_t (*lanes)[114], unsigned first_lane, unsigned lane_count,
    int traffic, uint8_t source, uint8_t steal_mask, uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp)
{
    GsmBtsState *bts;
    CobbaRadio *radio;
    CobbaObserverState *obs;
    const GsmBtsRxAssignment *assignment;
    uint32_t air_origin_qs;
    unsigned base;
    CobbaRfTxCodedDrop drop;
    const unsigned limit = (steal_mask == 3u || !steal_mask) ? COBBA_RF_TX_LANES :
                                               COBBA_RF_TX_FACCH_BURSTS;

    if (!owner) {
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              COBBA_RF_TX_CODED_DROP_OWNER, generation,
                              assignment_generation, assignment_config_epoch,
                              native_config_epoch, stamp);
        rf_tx_trace_coded_drop(NULL, NULL, &drop);
        return 0;
    }
    if (!lanes || first_lane >= limit || !generation || !assignment_generation ||
        !assignment_config_epoch || !stamp || !stamp->valid ||
        !stamp->air_origin_valid ||
        !rf_tx_candidate_stamp_origin(stamp, &air_origin_qs)) {
        unsigned reason = !lanes || first_lane >= limit ? COBBA_RF_TX_CODED_DROP_LANES :
                         !generation ? COBBA_RF_TX_CODED_DROP_GENERATION :
                         !assignment_generation
                             ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION :
                         !assignment_config_epoch
                             ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG :
                         !stamp || !stamp->valid
                             ? COBBA_RF_TX_CODED_DROP_STAMP :
                         COBBA_RF_TX_CODED_DROP_AIR_ORIGIN;
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              reason, generation, assignment_generation,
                              assignment_config_epoch, native_config_epoch,
                              stamp);
        rf_tx_trace_coded_drop(NULL, owner->observer, &drop);
        return 0;
    }
    bts = owner->bts;
    radio = owner->radio;
    obs = owner->observer;
    if (!bts || !radio || !obs) {
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              COBBA_RF_TX_CODED_DROP_OWNER, generation,
                              assignment_generation, assignment_config_epoch,
                              native_config_epoch, stamp);
        rf_tx_trace_coded_drop(radio, obs, &drop);
        return 0;
    }
    assignment = rf_tx_active_assignment(bts, radio);
    if (!assignment || ((assignment->channel_type == 1u) != traffic) ||
        assignment->generation != assignment_generation ||
        assignment->config_epoch != assignment_config_epoch ||
        assignment->native_config_epoch != native_config_epoch ||
        radio->lanes.published_count > COBBA_RF_TX_RECORDS - lane_count) {
        unsigned reason = rf_tx_coded_assignment_reason(
            bts, &radio->rx_assignment, assignment_generation,
            assignment_config_epoch, native_config_epoch, traffic,
            radio->lanes.published_count >
                COBBA_RF_TX_RECORDS - lane_count);
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              reason, generation, assignment_generation,
                              assignment_config_epoch, native_config_epoch,
                              stamp);
        rf_tx_trace_coded_drop(radio, obs, &drop);
        return 0;
    }
    for (unsigned queued = 0u; queued < radio->lanes.published_count;
         ++queued) {
        unsigned index = (radio->lanes.published_head + queued) %
                         COBBA_RF_TX_RECORDS;
        const CobbaRfTxLaneRecord *existing = &radio->lanes.published[index];
        if (existing->reserved == source &&
            existing->generation == generation &&
            existing->assignment_generation == assignment_generation &&
            existing->assignment_config_epoch == assignment_config_epoch &&
            existing->native_config_epoch == native_config_epoch &&
            existing->lane >= first_lane && existing->lane < first_lane + lane_count) {
            rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                                  COBBA_RF_TX_CODED_DROP_DUPLICATE, generation,
                                  assignment_generation, assignment_config_epoch,
                                  native_config_epoch, stamp);
            rf_tx_trace_coded_drop(radio, obs, &drop);
            return 0;
        }
    }
    for (unsigned lane = 0u; lane < lane_count; ++lane)
        for (unsigned bit = 0u; bit < 114u; ++bit)
            if (lanes[lane][bit] > 1u) {
                rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                                      COBBA_RF_TX_CODED_DROP_LANE_BIT,
                                      generation, assignment_generation,
                                      assignment_config_epoch,
                                      native_config_epoch, stamp);
                rf_tx_trace_coded_drop(radio, obs, &drop);
                return 0;
            }

    /* Commit this publication only after every validation above succeeds. */
    base = (radio->lanes.published_head + radio->lanes.published_count) %
           COBBA_RF_TX_RECORDS;
    for (unsigned lane = 0u; lane < lane_count; ++lane) {
        CobbaRfTxLaneRecord *record =
            &radio->lanes.published[(base + lane) % COBBA_RF_TX_RECORDS];
        memset(record, 0, sizeof *record);
        record->generation = generation;
        record->config_epoch = assignment_generation;
        record->assignment_generation = assignment_generation;
        record->assignment_config_epoch = assignment_config_epoch;
        record->native_config_epoch = native_config_epoch;
        record->host_cycle = stamp->host_cycle;
        record->local_qs = stamp->local_qs;
        record->local_frame = stamp->local_frame;
        record->local_pos = stamp->local_pos;
        record->air_origin_qs = air_origin_qs;
        record->air_origin_valid = 1u;
        record->source_channel_type = assignment->channel_type;
        record->lane = (uint8_t)(first_lane + lane);
        record->phase = record->lane;
        record->p39_words = 0u;
        record->steal_mask = steal_mask;
        record->stream = 0u;
        record->reserved = source;
        for (unsigned bit = 0u; bit < 114u; ++bit)
            record->words[bit / 16u] |=
                (uint16_t)((lanes[lane][bit] & 1u) << (bit % 16u));
    }
    radio->lanes.published_count += lane_count;
    ++radio->scheduler.stats.lane_published;
    rf_tx_trace_event(radio, obs, COBBA_RF_TX_EVENT_LANE_PUBLISH,
                      generation, first_lane, COBBA_RF_TX_REASON_NONE,
                      stamp->host_cycle, radio->lanes.published_count);
    return 1;
}

int cobba_rf_tx_lanes_publish_coded_xcch_stamped(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp)
{
    return rf_tx_publish_coded_lanes(owner, lanes, 0u, COBBA_RF_TX_LANES, 0,
        COBBA_RF_TX_SOURCE_CODED_XCCH, 3u, generation,
        assignment_generation, assignment_config_epoch, native_config_epoch, stamp);
}

int cobba_rf_tx_publish_traffic_control_lane(
    CobbaRfOwner *owner, unsigned lane, uint8_t steal_mask, const uint8_t (*bits)[114],
    uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp)
{
    const uint8_t facch_steal = lane < COBBA_RF_TX_LANES ? 2u : 1u;
    if (!native_config_epoch || (steal_mask != 3u && steal_mask != facch_steal))
        return 0;
    return rf_tx_publish_coded_lanes(owner, bits, lane, 1u, 1,
        COBBA_RF_TX_SOURCE_CODED_XCCH, steal_mask,
        generation, assignment_generation, assignment_config_epoch,
        native_config_epoch, stamp);
}

int cobba_rf_tx_publish_traffic_speech_lane(
    CobbaRfOwner *owner, unsigned lane, uint8_t steal_mask, const uint8_t (*bits)[114],
    uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp)
{
    const uint8_t facch_steal = lane < COBBA_RF_TX_LANES ? 2u : 1u;
    if (!native_config_epoch || (steal_mask && steal_mask != facch_steal))
        return 0;
    return rf_tx_publish_coded_lanes(owner, bits, lane, 1u, 1,
        COBBA_RF_TX_SOURCE_CODED_TCH, steal_mask,
        generation, assignment_generation, assignment_config_epoch,
        native_config_epoch, stamp);
}

int cobba_rf_tx_publish_traffic_f96_lane(
    CobbaRfOwner *owner, const uint8_t (*bits)[114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp)
{
    if (!owner || !owner->bts || !native_config_epoch ||
        !gsm_bts_traffic_is_csd(&owner->bts->traffic_assignment.pub,
                                assignment_generation))
        return 0;
    return rf_tx_publish_coded_lanes(owner, bits, 0u, 1u, 1,
        COBBA_RF_TX_SOURCE_CODED_F96, 0u, generation,
        assignment_generation, assignment_config_epoch, native_config_epoch, stamp);
}

int cobba_rf_tx_lanes_publish_coded_xcch(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, uint64_t host_cycle)
{
    CobbaRfTxCandidateStamp stamp;
    uint64_t cursor_qs;

    if (!owner || !owner->bts || !owner->radio) {
        CobbaRfTxCodedDrop drop;
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              COBBA_RF_TX_CODED_DROP_OWNER, generation,
                              assignment_generation, assignment_config_epoch,
                              native_config_epoch, NULL);
        rf_tx_trace_coded_drop(owner ? owner->radio : NULL,
                               owner ? owner->observer : NULL, &drop);
        return 0;
    }
    memset(&stamp, 0, sizeof stamp);
    stamp.host_cycle = host_cycle;
    stamp.local_qs = owner->bts->clock.qs;
    stamp.local_frame = owner->radio->fn;
    stamp.local_pos = owner->radio->last_sched_pos;
    if (stamp.local_frame > (UINT64_MAX - stamp.local_pos) /
                            GSM_QS_PER_FRAME) {
        CobbaRfTxCodedDrop drop;
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              COBBA_RF_TX_CODED_DROP_AIR_ORIGIN, generation,
                              assignment_generation, assignment_config_epoch,
                              native_config_epoch, &stamp);
        rf_tx_trace_coded_drop(owner->radio, owner->observer, &drop);
        return 0;
    }
    cursor_qs = (uint64_t)stamp.local_frame * GSM_QS_PER_FRAME +
                stamp.local_pos;
    if (cursor_qs < stamp.local_qs ||
        cursor_qs - stamp.local_qs > UINT32_MAX) {
        CobbaRfTxCodedDrop drop;
        rf_tx_coded_drop_base(owner, &drop, COBBA_RF_TX_CODED_DROP_PUBLISH,
                              COBBA_RF_TX_CODED_DROP_AIR_ORIGIN, generation,
                              assignment_generation, assignment_config_epoch,
                              native_config_epoch, &stamp);
        rf_tx_trace_coded_drop(owner->radio, owner->observer, &drop);
        return 0;
    }
    stamp.air_origin_qs = (uint32_t)(cursor_qs - stamp.local_qs);
    stamp.air_origin_valid = 1u;
    stamp.valid = 1u;
    return cobba_rf_tx_lanes_publish_coded_xcch_stamped(
        owner, lanes, generation, assignment_generation,
        assignment_config_epoch, native_config_epoch, &stamp);
}
