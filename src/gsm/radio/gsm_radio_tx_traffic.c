/* Collect and schedule dedicated lanes and assemble uplink speech. */

#include <stdbool.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"

int rf_tx_p39_stamp_lane(CobbaRfTxLaneCollector *lanes,
                         const CobbaRfTxCandidateStamp *stamp,
                         int allow_frame_boundary)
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
    if (allow_frame_boundary) {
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

CobbaRfTxLogicalBlock *rf_tx_traffic_collect_block(CobbaRadio *radio,
    uint16_t ready_mask, unsigned *lane, int short_facch_pass)
{
    CobbaRfTxLogicalBlock *block;
    unsigned stream;
    unsigned limit;

    if (!lane)
        return NULL;
    if (ready_mask == 0x0600u) {
        stream = COBBA_RF_TX_TRAFFIC_SACCH;
        limit = COBBA_RF_TX_LANES;
    } else if (ready_mask == 0x0400u || ready_mask == 0x0200u) {
        stream = COBBA_RF_TX_TRAFFIC_FACCH;
        limit = COBBA_RF_TX_FACCH_BURSTS;
    } else {
        return NULL;
    }
    block = &radio->traffic.collect[stream];

    if (!block->valid) {
        const CobbaRfTxLogicalBlock *sacch =
            &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
        /* The ROM6 data producer can start both diagonals from one
         * P39 arm. A confirmed short H_u commit can share that arm with
         * the SACCH it started, once per FACCH generation. */
        int share_sacch_arm = short_facch_pass && ready_mask == 0x0400u &&
            !radio->traffic.pending_valid && sacch->valid &&
            sacch->generation == radio->lanes.generation &&
            sacch->config_epoch == radio->lanes.config_epoch &&
            block->generation != sacch->generation;
        /* H_l is necessarily the second half of an already active FACCH
         * diagonal.  A first SACCH or H_u edge binds the newest unmatched
         * complete P39 transaction to that physical stream. */
        if (ready_mask == 0x0200u ||
            (!radio->traffic.pending_valid && !share_sacch_arm))
            return NULL;
        memset(block, 0, sizeof *block);
        block->generation = share_sacch_arm ? sacch->generation :
                            radio->traffic.pending_generation;
        block->config_epoch = share_sacch_arm ? sacch->config_epoch :
                              radio->traffic.pending_config_epoch;
        block->valid = 1u;
        radio->traffic.pending_valid = 0u;
    }

    if (!block->generation || !block->config_epoch ||
        block->next_lane >= limit)
        return NULL;
    if ((stream == COBBA_RF_TX_TRAFFIC_FACCH &&
         ((block->next_lane < COBBA_RF_TX_LANES &&
           ready_mask != 0x0400u) ||
          (block->next_lane >= COBBA_RF_TX_LANES &&
           ready_mask != 0x0200u))) ||
        (stream == COBBA_RF_TX_TRAFFIC_SACCH && ready_mask != 0x0600u))
        return NULL;

    *lane = block->next_lane;
    return block;
}

/* A both-stolen traffic burst is normally SACCH.  The one distinct physical
 * case is a live FACCH diagonal already awaiting H_l while a newer complete
 * P39 transaction awaits H_u: that burst carries one half of each FACCH.
 * An already-active SACCH block wins first, preserving sparse SACCH/F
 * interleaving between ordinary FACCH halves. */
int rf_tx_traffic_collect_overlap(CobbaRadio *radio, int csd,
                                         CobbaRfTxLogicalBlock **predecessor,
                                         unsigned *predecessor_lane,
                                         unsigned *generation_delta)
{
    CobbaRfTxLogicalBlock *facch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_FACCH];
    CobbaRfTxLogicalBlock *sacch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
    CobbaRfTxLogicalBlock *successor = &radio->facch_overlap_collect;
    uint64_t delta;

    if (!predecessor || !predecessor_lane || !generation_delta ||
        sacch->valid ||
        /* A completed SACCH context owns the next 0x0600 cadence.  Do not
         * reinterpret that first both-stolen burst as FACCH overlap merely
         * because an older FACCH is waiting at H_l lane four. */
        (!sacch->valid && sacch->generation && sacch->next_lane ==
             COBBA_RF_TX_LANES) ||
        !facch->valid || facch->next_lane < 4u ||
        facch->next_lane >= COBBA_RF_TX_FACCH_BURSTS)
        return 0;
    if (!successor->valid) {
        if (!radio->traffic.pending_valid ||
            radio->traffic.pending_config_epoch != facch->config_epoch ||
            radio->traffic.pending_generation <= facch->generation)
            return 0;
        /* A retune clears the SACCH collector. Its first burst can land
         * between the two halves of a FACCH, with both stealing bits set
         * and a fresh P39 arm. The SACCH/F position (TS 45.002 table 1)
         * cannot start another FACCH diagonal. The first write can come
         * just before the frame containing the assigned slot. */
        const GsmBtsRxAssignment *a = &radio->rx_assignment;
        const CobbaRfTxCandidateStamp *stamp = &radio->candidate_stamp;
        if (a->valid && a->channel_type == 1u && a->tn < GSM_SLOTS_PER_FRAME &&
            a->generation == facch->config_epoch && stamp->valid &&
            stamp->air_origin_valid &&
            gsm_tchf_next_sacch_lane(stamp->local_frame, stamp->local_pos, a->tn,
                                     csd ? GSM_UL_OFFSET_QS : 0u) >= 0)
            return 0;
        delta = radio->traffic.pending_generation - facch->generation;
        if (!delta || delta > COBBA_RF_TX_PHASE_DELTA_MASK)
            return -1;
        memset(successor, 0, sizeof *successor);
        successor->generation = radio->traffic.pending_generation;
        successor->config_epoch = radio->traffic.pending_config_epoch;
        successor->valid = 1u;
        radio->traffic.pending_valid = 0u;
    }
    if (successor->config_epoch != facch->config_epoch ||
        successor->generation <= facch->generation ||
        successor->next_lane >= 4u ||
        facch->next_lane != successor->next_lane + 4u)
        return -1;
    delta = successor->generation - facch->generation;
    if (!delta || delta > COBBA_RF_TX_PHASE_DELTA_MASK)
        return -1;
    *predecessor = facch;
    *predecessor_lane = facch->next_lane;
    *generation_delta = (unsigned)delta;
    return 1;
}

/* A newer P39 transaction followed by a fresh H_u edge is an explicit
 * physical FACCH boundary.  NSE-1 uses it during release to abandon an
 * incomplete supervisory RR block and transmit DISC immediately.  The
 * superseded half-block is not decoded or completed by host policy. */
int rf_tx_traffic_collect_supersede(CobbaRfTxTrafficControl *traffic,
                                           CobbaRfTxLogicalBlock *overlap_collect,
                                           CobbaRfTxLogicalBlock **block,
                                           unsigned *lane)
{
    CobbaRfTxLogicalBlock *facch =
        &traffic->collect[COBBA_RF_TX_TRAFFIC_FACCH];

    if (!block || !lane || !facch->valid ||
        !traffic->pending_valid ||
        traffic->pending_config_epoch != facch->config_epoch ||
        traffic->pending_generation <= facch->generation)
        return 0;
    memset(facch, 0, sizeof *facch);
    facch->generation = traffic->pending_generation;
    facch->config_epoch = traffic->pending_config_epoch;
    facch->valid = 1u;
    traffic->pending_valid = 0u;
    memset(overlap_collect, 0,
           sizeof *overlap_collect);
    *block = facch;
    *lane = 0u;
    return 1;
}

void rf_tx_traffic_collect_commit(CobbaRfTxLogicalBlock *block,
                                         unsigned limit)
{
    if (!block || !block->valid)
        return;
    block->next_lane++;
    if (block->next_lane >= limit)
        block->valid = 0u;
}

int rf_tx_traffic_schedule_identity(CobbaRadio *radio,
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
        if (record->reserved == COBBA_RF_TX_SOURCE_CODED_TCH) {
            /* FACCH can own either half of a physical speech lane. The BTS
             * assembles these diagonals by air frame, even across a steal. */
            *out = NULL;
            return record->generation && record->config_epoch &&
                   record->lane < COBBA_RF_TX_LANES;
        }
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

static int rf_tch_fs_group_identity_equal(const CobbaRfTchFsRxGroup *a,
                                          const CobbaRfTchFsRxGroup *b)
{
    return a && b && a->valid && b->valid &&
           a->coded_traffic == b->coded_traffic &&
           a->config_epoch == b->config_epoch &&
           a->native_config_epoch == b->native_config_epoch &&
           a->assignment_generation == b->assignment_generation &&
           a->arfcn == b->arfcn && a->bsic == b->bsic &&
           a->tn == b->tn && a->subslot == b->subslot && a->tsc == b->tsc;
}

int rf_tx_receive_traffic_speech(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs,
    const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver, uint32_t burst_fn,
    const uint8_t *data_bits)
{
    const CobbaRfTxLaneRecord *record = &event->record;
    CobbaRfTchFsRxGroup *group = &radio->tch_fs_rx_current;
    const int burst = gsm_tchf_burst_index(burst_fn);
    if (burst < 0 || record->steal_mask == 3u)
        return -105;

    /* FACCH has its own eight-burst lane cursor. Speech always follows
     * the four-burst air groups, including unstolen halves of FACCH. */
    const unsigned lane = (unsigned)burst % COBBA_RF_TX_LANES;
    const uint64_t generation = (unsigned)burst / COBBA_RF_TX_LANES + 1u;
    const uint8_t coded = record->reserved == COBBA_RF_TX_SOURCE_CODED_TCH;
    if (lane == 0u) {
        memset(group, 0, sizeof *group);
        group->valid = 1u;
        group->generation = generation;
        group->coded_traffic = coded;
        group->config_epoch = record->config_epoch;
        group->assignment_generation = receiver->assignment_generation;
        group->native_config_epoch = coded ? record->native_config_epoch : 0u;
        group->arfcn = receiver->arfcn;
        group->bsic = receiver->bsic;
        group->tn = receiver->tn;
        group->subslot = receiver->subslot;
        group->tsc = receiver->tsc;
    } else if (!group->valid ||
               group->generation != generation || group->coded_traffic != coded ||
               group->config_epoch != record->config_epoch ||
               (coded && group->native_config_epoch != record->native_config_epoch) ||
               group->assignment_generation !=
                   receiver->assignment_generation ||
               group->arfcn != receiver->arfcn ||
               group->bsic != receiver->bsic || group->tn != receiver->tn ||
               group->subslot != receiver->subslot ||
               group->tsc != receiver->tsc ||
               group->burst_mask != (uint8_t)((1u << lane) - 1u)) {
        memset(group, 0, sizeof *group);
        return -104;
    }
    group->burst_fn[lane] = burst_fn;
    memcpy(group->bits[lane], data_bits, GSM_TCH_FS_BURST_BITS);
    group->stolen_halves |= (uint8_t)(record->steal_mask << (2u * lane));
    group->burst_mask |= (uint8_t)(1u << lane);
    if (lane + 1u < COBBA_RF_TX_LANES)
        return GSM_UL_SUBMIT_ACCEPTED;

    const CobbaRfTchFsRxGroup *previous = &radio->tch_fs_rx_previous;
    /* A four-burst group from the previous SID period cannot supply
     * the earlier half of a new frame. Native generations advance on
     * publication, so use the physical frames to detect omitted groups. */
    const uint32_t previous_last = previous->burst_fn[COBBA_RF_TX_LANES - 1u];
    const uint32_t following = previous_last + 1u;
    const bool adjacent = group->burst_fn[0] == following ||
        (gsm_tchf_burst_index(following) < 0 &&
         group->burst_fn[0] == following + 1u);
    const bool complete_diagonal = adjacent &&
        generation == previous->generation + 1u &&
        !(previous->stolen_halves & 0xaau) && !(group->stolen_halves & 0x55u);
    if (complete_diagonal && rf_tch_fs_group_identity_equal(previous, group)) {
        uint8_t diagonal[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
        GsmBtsTchFsUlFrame frame;
        unsigned slot;
        int result;

        memset(diagonal, 0, sizeof diagonal);
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            memcpy(diagonal[phase],
                   radio->tch_fs_rx_previous.bits[phase],
                   GSM_TCH_FS_BURST_BITS);
            memcpy(diagonal[phase + COBBA_RF_TX_LANES],
                   group->bits[phase], GSM_TCH_FS_BURST_BITS);
        }
        memset(&frame, 0, sizeof frame);
        result = gsm_tch_fs_decode(diagonal, frame.codec, &frame.decode);
        if (result != GSM_TCH_FS_DECODE_OK) {
            rf_tx_trace_tch_fs_reject(radio, obs,
                                      &radio->tch_fs_rx_previous, group,
                                      result, &frame.decode,
                                      event->end_cycle);
            radio->tch_fs_rx_previous = *group;
            memset(group, 0, sizeof *group);
            return GSM_UL_SUBMIT_DECODE_REJECT;
        }
        frame.seq = ++bts->tch_fs_ul.next_seq;
        if (frame.seq == 0u)
            frame.seq = ++bts->tch_fs_ul.next_seq;
        frame.source_generation = radio->tch_fs_rx_previous.generation;
        /* The decoded-frame identity belongs to the frozen BTS receiver.
         * group->config_epoch is a source-lane stamp (the target path uses
         * its serving generation there), not the BTS configuration epoch. */
        frame.config_epoch = receiver->assignment_config_epoch;
        frame.assignment_generation = group->assignment_generation;
        frame.native_config_epoch = group->native_config_epoch;
        frame.arfcn = group->arfcn;
        frame.bsic = group->bsic;
        frame.tn = group->tn;
        frame.subslot = group->subslot;
        frame.tsc = group->tsc;
        memcpy(frame.burst_fn, radio->tch_fs_rx_previous.burst_fn,
               sizeof radio->tch_fs_rx_previous.burst_fn);
        memcpy(frame.burst_fn + COBBA_RF_TX_LANES, group->burst_fn,
               sizeof group->burst_fn);
        if (bts->tch_fs_ul.count >= GSM_BTS_TCH_FS_UL_QUEUE) {
            /* This is an observer ring, not part of the BTS decoder.  A slow
             * observer may lose its oldest frame, but it must never turn a
             * physically valid continuing bearer into an RF rejection. */
            bts->tch_fs_ul.overflow = 1u;
            bts->tch_fs_ul.head =
                (bts->tch_fs_ul.head + 1u) % GSM_BTS_TCH_FS_UL_QUEUE;
            --bts->tch_fs_ul.count;
        }
        slot = (bts->tch_fs_ul.head + bts->tch_fs_ul.count) %
               GSM_BTS_TCH_FS_UL_QUEUE;
        bts->tch_fs_ul.frames[slot] = frame;
        ++bts->tch_fs_ul.count;
        /* Production publication port: one push per decoded frame at this
         * decoder boundary.  Never a second drain: the observer ring above
         * is untouched.  The port is an explicit composition-owner binding
         * (NULL when unbound); one predictable branch per speech frame,
         * and nothing runs per MCU instruction or DSP tick. */
        if (bts->link_port)
            gsm_link_ul_publish(bts->link_port, &frame);
        rf_tx_trace_tch_fs_frame(radio, obs,
                                 &frame, event->end_cycle);
        radio->tch_fs_rx_previous = *group;
        memset(group, 0, sizeof *group);
        return COBBA_RF_TCH_FS_SUBMIT_COMPLETE;
    }

    radio->tch_fs_rx_previous = *group;
    memset(group, 0, sizeof *group);
    return GSM_UL_SUBMIT_ACCEPTED;
}
