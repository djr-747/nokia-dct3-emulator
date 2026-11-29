/* TX reception: receiver snapshots, TCH/FACCH/SACCH decode and publication.
 * Scheduling ports and diagnostic hooks are declared in the included
 * radio, P1-stream and RF-trace headers. */

#include <stdint.h>
#include <string.h>
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "harness/p1_stream.h"
#include "harness/rf_trace.h"

/* Scheduling and service helpers come from the included radio ports/P1 headers. */
int rf_tx_receiver_snapshot(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, CobbaRfTxReceiverState *out) {
    const GsmBtsRxAssignment *assignment;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    ++radio->scheduler.stats.receiver_snapshot_attempts;
    if (!out)
        return 0;
    if (!*bts_on || !bts->frozen ||
        !radio->rx_assignment.valid || !radio->rx_assignment.locked ||
        !radio->rx_assignment.config_frozen) {
        unsigned context_detail = 0u;
        if (*bts_on)
            context_detail |= COBBA_RF_TX_RECEIVER_CONTEXT_BTS_ON;
        if (bts->frozen)
            context_detail |= COBBA_RF_TX_RECEIVER_CONTEXT_BTS_FROZEN;
        if (radio->rx_assignment.valid)
            context_detail |= COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_VALID;
        if (radio->rx_assignment.locked)
            context_detail |= COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_LOCKED;
        if (radio->rx_assignment.config_frozen)
            context_detail |=
                COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_CONFIG_FROZEN;
        rf_tx_trace_snapshot_reject(radio, obs,
                                     COBBA_RF_TX_REASON_RECEIVER_CONTEXT,
                                     radio->rx_assignment.generation,
                                     bts->clock.cycle, context_detail);
        return 0;
    }
    assignment = rf_tx_active_assignment(bts, radio);
    if (!assignment) {
        rf_tx_trace_snapshot_reject(radio, obs,
                                     COBBA_RF_TX_REASON_ASSIGNMENT_STALE,
                                     radio->rx_assignment.generation,
                                     bts->clock.cycle,
                                     radio->rx_assignment.config_epoch);
        return 0;
    }
    memset(out, 0, sizeof *out);
    out->valid = 1;
    /* This is the BTS-owned assignment lock, not handset acquisition. */
    out->locked = assignment->locked;
    out->config_frozen = 1;
    out->master_cycle = bts->clock.cycle;
    out->bts_phase_qs = *bts_phase_qs;
    out->assignment_generation = radio->rx_assignment.generation;
    out->assignment_config_epoch = radio->rx_assignment.config_epoch;
    /* The snapshot mirrors the live serving era so the target receive gate
     * can reject genuinely stale caller receivers instead of this fresh one. */
    out->assignment_native_config_epoch =
        radio->rx_assignment.native_config_epoch;
    out->arfcn = assignment->arfcn;
    out->bsic = assignment->bsic;
    out->channel_type = assignment->channel_type;
    out->tn = assignment->tn;
    out->subslot = assignment->subslot;
    out->tsc = assignment->tsc;
    return 1;
}

static void rf_tx_air_remove(CobbaRfTxAirEvent *air, unsigned *count,
                         unsigned index)
{
    if (index + 1u < *count)
        memmove(&air[index], &air[index + 1u],
                (*count - index - 1u) * sizeof air[0]);
    --*count;
}

static void rf_tx_sacch_lapdm_copy(
    const uint8_t raw[GSM_UL_L2_BYTES],
    uint8_t lapdm[GSM_UL_L2_BYTES])
{
    /* SACCH's 184 information bits contain a two-octet L1 header and 21 LAPDm octets; preserve the raw block for physical provenance and pad an adapter copy for existing LAPDm/L3 consumers. */
    memcpy(lapdm, raw + 2u, GSM_UL_L2_BYTES - 2u);
    lapdm[GSM_UL_L2_BYTES - 2u] = 0x2Bu;
    lapdm[GSM_UL_L2_BYTES - 1u] = 0x2Bu;
}

enum { COBBA_RF_TCH_FS_SUBMIT_COMPLETE = 4 };

static int rf_tch_fs_group_identity_equal(const CobbaRfTchFsRxGroup *a,
                                          const CobbaRfTchFsRxGroup *b)
{
    return a && b && a->valid && b->valid &&
           a->config_epoch == b->config_epoch &&
           a->assignment_generation == b->assignment_generation &&
           a->arfcn == b->arfcn && a->bsic == b->bsic &&
           a->tn == b->tn && a->subslot == b->subslot && a->tsc == b->tsc;
}

static int rf_tx_receive_traffic_speech(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs,
    const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver, uint32_t burst_fn,
    const uint8_t data_bits[GSM_TCH_FS_BURST_BITS])
{
    const CobbaRfTxLaneRecord *record = &event->record;
    CobbaRfTchFsRxGroup *group = &radio->tch_fs_rx_current;
    unsigned lane = record->lane;

    if (record->steal_mask != 0u || lane >= COBBA_RF_TX_LANES)
        return -105;
    if (lane == 0u) {
        memset(group, 0, sizeof *group);
        group->valid = 1u;
        group->generation = record->generation;
        group->config_epoch = record->config_epoch;
        group->assignment_generation = receiver->assignment_generation;
        group->native_config_epoch = 0u;
        group->arfcn = receiver->arfcn;
        group->bsic = receiver->bsic;
        group->tn = receiver->tn;
        group->subslot = receiver->subslot;
        group->tsc = receiver->tsc;
    } else if (!group->valid ||
               group->generation != record->generation ||
               group->config_epoch != record->config_epoch ||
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
    group->burst_mask |= (uint8_t)(1u << lane);
    if (lane + 1u < COBBA_RF_TX_LANES)
        return GSM_UL_SUBMIT_ACCEPTED;

    if (rf_tch_fs_group_identity_equal(&radio->tch_fs_rx_previous, group)) {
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

static int rf_tx_receive_traffic_control_one(
    const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver,
    uint32_t burst_fn,
    const uint8_t data_bits[GSM_UL_LANE_BITS],
    CobbaRfFacchRxState *state)
{
    const CobbaRfTxLaneRecord *record = &event->record;
    GsmUlFacchBlock facch;
    GsmUlBlock sacch;
    uint8_t expected_steal;
    unsigned burst_count;
    unsigned lane = record->lane;
    int result;

    if (lane >= GSM_UL_FACCH_BURSTS)
        return -101;

    if (lane == 0u) {
        /* Only a new native P39 generation permits traffic-control replacement; the first immutable stealing edge selects four-burst SACCH (both halves) or eight-burst FACCH (H_u first), and an incomplete older transaction cannot donate bursts. */
        if (record->steal_mask != 3u && record->steal_mask != 2u)
            return -105;
        memset(state, 0, sizeof *state);
        state->valid = 1u;
        state->steal_mask = record->steal_mask;
        state->source_generation = record->generation;
        state->anchor_generation = event->anchor_generation;
        state->assignment_generation = receiver->assignment_generation;
        state->assignment_config_epoch = receiver->assignment_config_epoch;
        state->assignment_native_config_epoch = 0u;
        state->cycles_per_qs = event->cycles_per_qs;
        state->meta.block_fn = burst_fn;
        state->meta.cfg_epoch = record->config_epoch;
        state->meta.source_seq = record->generation;
        state->meta.arfcn = receiver->arfcn;
        state->meta.bsic = receiver->bsic;
        state->meta.tn = receiver->tn;
        state->meta.subslot = receiver->subslot;
        state->meta.tsc = receiver->tsc;
    } else if (!state->valid ||
               state->burst_mask != (uint8_t)((1u << lane) - 1u) ||
               state->source_generation != record->generation ||
               state->anchor_generation != event->anchor_generation ||
               state->assignment_generation != receiver->assignment_generation ||
               state->assignment_config_epoch !=
                   receiver->assignment_config_epoch ||
               state->cycles_per_qs != event->cycles_per_qs ||
               state->meta.cfg_epoch != record->config_epoch ||
               state->meta.arfcn != receiver->arfcn ||
               state->meta.bsic != receiver->bsic ||
               state->meta.tn != receiver->tn ||
               state->meta.subslot != receiver->subslot ||
               state->meta.tsc != receiver->tsc) {
        state->valid = 0u;
        return -104;
    }

    burst_count = state->steal_mask == 3u
                    ? GSM_UL_LANES : GSM_UL_FACCH_BURSTS;
    expected_steal = state->steal_mask == 3u
                       ? 3u : (lane < GSM_UL_LANES ? 2u : 1u);
    if (lane >= burst_count || record->steal_mask != expected_steal)
        return -105;

    state->burst_fn[lane] = burst_fn;
    memcpy(state->bits[lane], data_bits, GSM_UL_LANE_BITS);
    state->burst_mask |= (uint8_t)(1u << lane);
    if (lane + 1u < burst_count)
        return GSM_UL_SUBMIT_ACCEPTED;

    if (state->steal_mask == 3u) {
        int8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS];
        uint8_t lapdm[GSM_UL_L2_BYTES];

        for (unsigned b = 0; b < GSM_UL_LANES; ++b) {
            for (unsigned i = 0; i < GSM_UL_LANE_BITS; ++i)
                soft[b][i] = state->bits[b][i] ? -127 : 127;
        }
        result = gsm_ul_decode_lanes(soft, &sacch);
        state->valid = 0u;
        if (result != GSM_UL_DECODE_OK) {
            state->completed_valid = 0u;
            return GSM_UL_SUBMIT_DECODE_REJECT;
        }
        sacch.meta = state->meta;
        sacch.lane_mask = 0x0Fu;
        memcpy(sacch.burst_fn, state->burst_fn,
               sizeof sacch.burst_fn);
        rf_tx_sacch_lapdm_copy(sacch.l2, lapdm);
        if (gsm_ul_classify_l2(lapdm, &sacch.lapdm) < 0) {
            sacch.lapdm.kind = GSM_UL_LAPDM_UNKNOWN;
            sacch.lapdm.sapi = 0u;
            sacch.lapdm.info_len = 0u;
        }
        state->completed = sacch;
        state->completed_valid = 1u;
        return GSM_UL_SUBMIT_COMPLETE;
    }

    result = gsm_ul_decode_facch_bits(state->bits, &facch);
    state->valid = 0u;
    if (result != GSM_UL_DECODE_OK) {
        state->completed_valid = 0u;
        return GSM_UL_SUBMIT_DECODE_REJECT;
    }

    memset(&state->completed, 0, sizeof state->completed);
    state->completed.meta = state->meta;
    /* GsmUlBlock is the decoded-LAPDm adapter: its four burst_fn slots cannot represent a FACCH diagonal, so retain all eight physical FNs above and copy four here; lane_mask=0xFF makes normalization explicit to observers and protocol consumers. */
    state->completed.lane_mask = 0xFFu;
    for (unsigned i = 0; i < GSM_UL_LANES; ++i)
        state->completed.burst_fn[i] = state->burst_fn[i];
    memcpy(state->completed.l2, facch.l2, sizeof state->completed.l2);
    state->completed.bit_errors = facch.bit_errors;
    state->completed.tail_errors = facch.tail_errors;
    state->completed.fire_errors = facch.fire_errors;
    state->completed.decode_result = facch.decode_result;
    state->completed.lapdm = facch.lapdm;
    state->completed_valid = 1u;
    return GSM_UL_SUBMIT_COMPLETE;
}

static void rf_tx_facch_overlap_rx_promote(CobbaRfFacchRxState *rx,
                                       CobbaRfFacchRxState *overlap)
{
    if (!rx->valid && !rx->completed_valid &&
        overlap->valid &&
        overlap->burst_mask == 0x0fu) {
        *rx = *overlap;
        memset(overlap, 0, sizeof *overlap);
    }
}

static int rf_tx_receive_traffic_control(CobbaRadio *radio,
    const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver,
    uint32_t burst_fn,
    const uint8_t data_bits[GSM_UL_LANE_BITS])
{
    CobbaRfTxAirEvent companion;
    CobbaRfFacchRxState *primary_state;
    uint64_t successor_generation;
    unsigned successor_lane;
    int overlap;
    int primary_result;
    int companion_result;

    primary_state = event->record.steal_mask == 3u
                      ? &radio->sacch_rx : &radio->facch_rx;
    if (event->record.steal_mask == 2u && event->record.lane == 0u &&
        !(event->record.phase & COBBA_RF_TX_PHASE_OVERLAP))
        memset(&radio->facch_overlap_rx, 0,
               sizeof radio->facch_overlap_rx);
    primary_result = rf_tx_receive_traffic_control_one(
        event, receiver, burst_fn, data_bits, primary_state);
    if (primary_result < 0)
        return primary_result;

    overlap = rf_tx_overlap_identity(&event->record,
                                     &successor_generation,
                                     &successor_lane);
    if (overlap < 0)
        return -105;
    if (!overlap)
        return primary_result;

    companion = *event;
    companion.record.generation = successor_generation;
    companion.record.lane = (uint8_t)successor_lane;
    companion.record.phase = (uint8_t)successor_lane;
    companion.record.steal_mask = 2u;
    companion_result = rf_tx_receive_traffic_control_one(
        &companion, receiver, burst_fn, data_bits, &radio->facch_overlap_rx);
    if (companion_result != GSM_UL_SUBMIT_ACCEPTED)
        return companion_result < 0 ? companion_result : -105;

    /* On a rejected predecessor there is no completion for the outer service
     * to publish, so the already-received successor half can advance now.
     * A successful predecessor is promoted immediately after its immutable
     * decoded record has been copied out below. */
    if (primary_result == GSM_UL_SUBMIT_DECODE_REJECT)
        rf_tx_facch_overlap_rx_promote(&radio->facch_rx, &radio->facch_overlap_rx);
    return primary_result;
}

static int rf_tx_receive_air_event(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, const CobbaRfTxAirEvent *event, const CobbaRfTxReceiverState *receiver, const int *bts_locked, int *master_dirty, GsmRadioTxWave *wave_out, const GsmRadioTxIqObserver *tx_iq_observer) {
    uint64_t air_qs, burst_qs;
    uint32_t burst_fn;
    uint32_t block_fn;
    uint8_t burst[148];
    uint8_t data_bits[GSM_UL_LANE_BITS];
    GsmUlLaneMeta meta;
    int submit_rc;
    unsigned burst_count;
    int traffic;
    int target_stream;
    int csd;
    uint32_t air_origin_qs;
    CobbaRfTxReceiverState target_receiver;
    GsmBtsRxAssignment target_assignment;
    const CobbaRfTxLaneRecord *record;
    const GsmBtsRxAssignment *assignment =
        rf_tx_active_assignment(bts, radio);

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);

    target_stream = event && event->record.stream == 1u;
    if (target_stream) {
        if (!rf_tx_target_receiver_state(bts, radio, &event->record,
                                          receiver, &target_receiver,
                                          &target_assignment))
            return -104;
        receiver = &target_receiver;
        assignment = &target_assignment;
    }
    traffic = receiver && receiver->channel_type == 1u;
    burst_count = event &&
                  (event->record.steal_mask == 0u ||
                   event->record.steal_mask == 3u)
                    ? GSM_UL_LANES
                    : (traffic ? GSM_UL_FACCH_BURSTS : GSM_UL_LANES);
    if (!event || !receiver || !receiver->valid || !receiver->locked ||
        !receiver->config_frozen || !assignment ||
        !receiver->assignment_generation ||
        !receiver->assignment_config_epoch ||
        event->record.config_epoch != assignment->generation ||
        receiver->assignment_generation != assignment->generation ||
        receiver->assignment_config_epoch != assignment->config_epoch ||
        event->anchor_generation == 0u || event->timing_generation == 0u ||
        event->cycles_per_qs == 0u ||
        event->record.config_epoch == 0u ||
        event->record.lane >= burst_count ||
        receiver->channel_type != assignment->channel_type ||
        receiver->tn != assignment->tn ||
        receiver->subslot != assignment->subslot ||
        receiver->tsc >= 8u)
        return -100;
    if (receiver->tsc != assignment->tsc ||
        receiver->arfcn != assignment->arfcn ||
        receiver->bsic != assignment->bsic)
        return -104;
    record = &event->record;
    if (record->air_origin_valid) {
        if (record->air_origin_qs >= 5000u ||
            record->source_channel_type != assignment->channel_type)
            return -101;
        air_origin_qs = record->air_origin_qs;
    } else if (record->reserved == COBBA_RF_TX_SOURCE_CODED_XCCH) {
        /* Coded records are always typed; a missing origin is not eligible
         * for the legacy live-phase fallback. */
        return -101;
    } else {
        air_origin_qs = receiver->bts_phase_qs;
    }
    if (event->start_cycle % event->cycles_per_qs != 0u ||
        event->end_cycle <= event->start_cycle ||
        record->lane >= burst_count || air_origin_qs >= 5000u ||
        receiver->tn >= 8u)
        return -101;

    air_qs = event->start_cycle / event->cycles_per_qs;
    if (air_qs > UINT64_MAX - air_origin_qs)
        return -103;
    air_qs += air_origin_qs;
    csd = traffic && !target_stream && gsm_bts_traffic_is_csd(
        &bts->traffic_assignment.pub, receiver->assignment_generation);
    burst_qs = air_qs;
    if (csd) {
        if (!record->air_origin_valid || air_qs < GSM_UL_OFFSET_QS)
            return -101;
        burst_qs -= GSM_UL_OFFSET_QS;
        if (burst_qs % GSM_QS_PER_FRAME != receiver->tn * GSM_QS_PER_SLOT)
            return -101;
    }
    burst_fn = (uint32_t)(burst_qs / GSM_QS_PER_FRAME);
    /* Treat the accepted lane as a physical transmission: frame it with the
     * assignment-owned TSC, modulate it at this event's absolute QS origin,
     * then recover the burst bits from that local IQ block.  Keep the IQ
     * object in the caller's air-event scope so a later observer tap can read
     * the same samples even if L2 interpretation rejects the burst. */
    if (!wave_out)
        return -105;
    if (gsm_radio_tx_wave_build(record, receiver->tsc, air_qs,
                                wave_out) != 0 ||
        gsm_radio_tx_wave_demodulate(wave_out, burst) != 0)
        return -105;
    /* This value tap follows the BTS's physical IQ consumption and precedes
     * all traffic/L2 interpretation.  A failed collector decode therefore
     * remains visible as real consumed RF. */
    if (tx_iq_observer && tx_iq_observer->observe) {
        GsmRadioTxIqBlock iq_block = {
            air_qs, record->generation, burst_fn, receiver->arfcn,
            GSM_RADIO_TX_WAVE_ACTIVE_QS, receiver->tn,
            GSM_RADIO_TX_IQ_SOURCE_P39, record->lane
        };

        tx_iq_observer->observe(tx_iq_observer->context, wave_out,
                                &iq_block);
    }
    uint64_t cipher_frame = burst_qs / GSM_QS_PER_FRAME;
    const uint8_t *kc = gsm_bts_cipher_key(bts, receiver->assignment_generation,
                                           cipher_frame, 1);
    if (kc) {
        rf_tx_trace_event(radio, obs, COBBA_RF_TX_EVENT_CIPHER_RX,
                          record->generation, record->lane,
                          COBBA_RF_TX_REASON_NONE, event->start_cycle,
                          cipher_frame);
        gsm_a5_1_normal_burst(burst, kc, (uint32_t)(cipher_frame % GSM_FN_MODULUS),
                               GSM_A5_UPLINK);
    }
    for (unsigned i = 0; i < 57u; ++i) {
        data_bits[i] = burst[3u + i];
        data_bits[57u + i] = burst[88u + i];
    }

    if (csd) {
        if (radio->tch_f96_generation != receiver->assignment_generation ||
            radio->tch_f96_anchor != event->anchor_generation) {
            memset(&radio->tch_f96_rx, 0, sizeof radio->tch_f96_rx);
            radio->tch_f96_generation = receiver->assignment_generation;
            radio->tch_f96_anchor = event->anchor_generation;
            radio->tch_f96_frame_end = 0u;
        }
        uint64_t air_frame = burst_qs / GSM_QS_PER_FRAME;
        if (gsm_tch_f96_rx_burst(&radio->tch_f96_rx, air_frame, data_bits,
                                record->steal_mask, radio->tch_f96_frame)) {
            radio->tch_f96_frame_end = air_frame;
            rf_tx_trace_tch_f96_frame(radio, obs);
        }
        if (record->steal_mask == 0u || record->reserved == COBBA_RF_TX_SOURCE_CSD_PHYSICAL)
            return GSM_UL_SUBMIT_ACCEPTED;
    }
    if (traffic && record->steal_mask == 0u)
        return rf_tx_receive_traffic_speech(bts, radio,
                                            obs, event, receiver,
                                            burst_fn, data_bits);
    if (target_stream)
        return rf_tx_receive_traffic_control_one(
            event, receiver, burst_fn, data_bits, &radio->target_facch_rx);
    if (traffic)
        return rf_tx_receive_traffic_control(radio, event, receiver,
                                             burst_fn, data_bits);

    if (record->steal_mask != 3u)
        return -105;

    if (burst_fn >= record->lane)
        block_fn = burst_fn - record->lane;
    else
        block_fn = (burst_fn + 2715648u - record->lane) % 2715648u;

    memset(&meta, 0, sizeof meta);
    meta.block.block_fn = block_fn;
    meta.block.cfg_epoch = record->config_epoch;
    /* Each producer numbers its own physical blocks. All four lanes use
     * the same source and generation. */
    meta.block.source_seq = record->generation;
    meta.block.source = record->reserved == COBBA_RF_TX_SOURCE_CODED_XCCH
                      ? GSM_UL_SOURCE_CODED_XCCH : GSM_UL_SOURCE_NATIVE;
    meta.block.arfcn = receiver->arfcn;
    meta.block.bsic = receiver->bsic;
    meta.block.tn = receiver->tn;
    meta.block.subslot = receiver->subslot;
    meta.block.tsc = receiver->tsc;
    meta.burst_fn = burst_fn;
    meta.lane = record->lane;
    if (!radio->ul_initialized) {
        gsm_ul_collector_init(&radio->ul);
        radio->ul_initialized = 1;
    }
    /* Preserve the decoder's positive completion/duplicate/reject result for
     * the BTS ledger.  Collapsing every non-negative result to zero makes a
     * physically consumed final lane indistinguishable from a partial lane. */
    submit_rc = gsm_ul_submit_bits(&radio->ul, &meta, data_bits);
    return submit_rc;
}

static unsigned rf_tx_receiver_reason(int rc)
{
    switch (rc) {
    case -102: return COBBA_RF_TX_REASON_RECEIVER_TIMING;
    case -104: return COBBA_RF_TX_REASON_RECEIVER_ASSIGNMENT;
    case -105: return COBBA_RF_TX_REASON_RECEIVER_DECODE;
    case -100: return COBBA_RF_TX_REASON_RECEIVER_CONTEXT;
    case -101:
    case -103: return COBBA_RF_TX_REASON_RECEIVER_TIMING;
    default:   return COBBA_RF_TX_REASON_RECEIVER_DECODE;
    }
}

/* Preserve the receive cursor's deadline semantics without materializing a
 * receiver snapshot when there is no physical air event.  A caller-supplied
 * receiver is already an explicit BTS-owned time source.  With a NULL
 * receiver, only a current BTS assignment may advance the cursor; invalid or
 * stale state stays quiet until a physical event exists. */
static void rf_tx_receive_idle_cursor(GsmBtsState *bts, CobbaRadio *radio,
    int bts_on,
    const CobbaRfTxReceiverState *receiver_arg)
{
    if (!receiver_arg && (!bts_on || !rf_tx_active_assignment(bts, radio)))
        return;
    uint64_t now = receiver_arg ? receiver_arg->master_cycle : bts->clock.cycle;

    if (radio->scheduler.have_receive_cycle &&
        now < radio->scheduler.last_receive_cycle) {
        radio->scheduler.have_receive_cycle = 0;
        ++radio->scheduler.stats.timing_rejected;
        return;
    }
    radio->scheduler.last_receive_cycle = now;
    radio->scheduler.have_receive_cycle = 1;
}

static void rf_tx_bts_receive_service(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked, int *master_dirty, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg, const GsmRadioTxIqObserver *tx_iq_observer, CobbaRfOwner *owner) {
    CobbaRfTxReceiverState snapshot;
    const CobbaRfTxReceiverState *receiver = receiver_arg;
    GsmUlBlock stale_completion;
    uint64_t now, previous;

    /* Snapshots made before protocol dispatch owned the completion FIFO may
     * contain already-dispatched observer copies.  Retire them before new air
     * work so a restored queue cannot preserve the old backpressure bug. */
    while (radio->ul_initialized &&
           gsm_ul_take_block(&radio->ul, &stale_completion) == 1) {
    }
    if (!timing || !timing->cycles_per_qs || !timing->unified_valid)
        return;
    /* There is no receiver work to do when no physical event is queued.  In
     * particular, do not ask for a receiver snapshot merely because the
     * scheduler is still waiting for a native IA/op02 bind; that would create
     * a diagnostic storm before the first actual air event exists. */
    if (!radio->air_count) {
        rf_tx_receive_idle_cursor(bts, radio,
                                  *bts_on, receiver_arg);
        return;
    }
    if (!receiver) {
        if (!rf_tx_receiver_snapshot(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, &snapshot))
            return;
        receiver = &snapshot;
    }
    now = receiver->master_cycle;
    if (radio->scheduler.have_receive_cycle &&
        now < radio->scheduler.last_receive_cycle) {
        rf_tx_air_reset(radio);
        radio->scheduler.have_receive_cycle = 0;
        ++radio->scheduler.stats.timing_rejected;
        return;
    }
    previous = radio->scheduler.have_receive_cycle
             ? radio->scheduler.last_receive_cycle : now;
    while (radio->air_count) {
        CobbaRfTxAirEvent event = radio->air[0];
        GsmUlBlock decoded;
        CobbaRfTxScheduler *event_scheduler = event.record.stream
            ? &radio->target.scheduler : &radio->scheduler;
        /* Outlives the decoder call so a later observer hook can inspect the
         * same physical samples even when L2 interpretation rejects them. */
        GsmRadioTxWave receive_wave;
        int rc;

        /* Periodic frame rolls advance timing_generation but do not change
         * the handset-local phase.  Only an anchor/rephase mismatch makes a
         * queued physical event stale; retain the original timing generation
         * in the event for provenance. */
        if (event.cycles_per_qs != timing->cycles_per_qs ||
            event.timing_generation > timing->timing_generation ||
            event.anchor_generation != timing->anchor_generation) {
            ++event_scheduler->stats.timing_rejected;
            ++event_scheduler->stats.bts_rejected;
            rf_tx_trace_event(radio, obs,
                              COBBA_RF_TX_EVENT_BTS_REJECT,
                              event.record.generation, event.record.lane,
                              COBBA_RF_TX_REASON_RECEIVER_TIMING,
                              event.start_cycle, event.timing_generation);
            rf_tx_air_remove(radio->air, &radio->air_count, 0);
            continue;
        }
        if (event.end_cycle <= previous && event.record.steal_mask != 0u) {
            ++event_scheduler->stats.missed;
            ++event_scheduler->stats.bts_rejected;
            rf_tx_trace_event(radio, obs,
                              COBBA_RF_TX_EVENT_BTS_REJECT,
                              event.record.generation, event.record.lane,
                              COBBA_RF_TX_REASON_RECEIVER_MISSED,
                              event.end_cycle, previous);
            rf_tx_air_remove(radio->air, &radio->air_count, 0);
            continue;
        }
        if (event.end_cycle > now)
            break;
        rc = rf_tx_receive_air_event(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, &event, receiver, &bts_locked, master_dirty, &receive_wave, tx_iq_observer);
        if (event.record.stream) {
            event_scheduler->stats.last_result = rc;
            if (rc < 0) {
                ++event_scheduler->stats.receiver_rejected;
                ++event_scheduler->stats.bts_rejected;
                rf_tx_trace_event(radio, obs,
                                  COBBA_RF_TX_EVENT_BTS_REJECT,
                                  event.record.generation, event.record.lane,
                                  rf_tx_receiver_reason(rc), event.end_cycle,
                                  (uint64_t)(unsigned)(-rc));
            } else {
                ++event_scheduler->stats.air_received;
                if (rc == GSM_UL_SUBMIT_DECODE_REJECT) {
                    ++event_scheduler->stats.bts_rejected;
                    rf_tx_trace_event(radio, obs,
                                      COBBA_RF_TX_EVENT_BTS_REJECT,
                                      event.record.generation, event.record.lane,
                                      COBBA_RF_TX_REASON_RECEIVER_DECODE,
                                      event.end_cycle, (uint64_t)(unsigned)rc);
                } else {
                    ++event_scheduler->stats.bts_consumed;
                    rf_tx_trace_event(radio, obs,
                                      COBBA_RF_TX_EVENT_BTS_CONSUME,
                                      event.record.generation, event.record.lane,
                                      COBBA_RF_TX_REASON_NONE, event.end_cycle,
                                      (uint64_t)(unsigned)rc);
                }
                if (rc == GSM_UL_SUBMIT_COMPLETE) {
                    ++event_scheduler->stats.bts_decoded;
                    if (radio->target_facch_rx.completed_valid)
                        rf_tx_target_complete(
                            bts, radio, handset, obs, bts_on, bts_phase_qs,
                            ctsi_oracle, ctsi_bcch_sch, log_on, lcg,
                            bts_locked, master_dirty, &event, receiver,
                            event_scheduler);
                }
            }
            rf_tx_air_remove(radio->air, &radio->air_count, 0);
            continue;
        }
        radio->scheduler.stats.last_result = rc;
        if (rc < 0) {
            ++radio->scheduler.stats.receiver_rejected;
            ++radio->scheduler.stats.bts_rejected;
            rf_tx_trace_event(radio, obs,
                              COBBA_RF_TX_EVENT_BTS_REJECT,
                              event.record.generation, event.record.lane,
                              rf_tx_receiver_reason(rc), event.end_cycle,
                              (uint64_t)(unsigned)(-rc));
        } else {
            ++radio->scheduler.stats.air_received;
            if (rc == GSM_UL_SUBMIT_DECODE_REJECT) {
                ++radio->scheduler.stats.bts_rejected;
                rf_tx_trace_event(radio, obs,
                                  COBBA_RF_TX_EVENT_BTS_REJECT,
                                  event.record.generation, event.record.lane,
                                  COBBA_RF_TX_REASON_RECEIVER_DECODE,
                                  event.end_cycle, (uint64_t)(unsigned)rc);
            } else {
                ++radio->scheduler.stats.bts_consumed;
                rf_tx_trace_event(radio, obs,
                                  COBBA_RF_TX_EVENT_BTS_CONSUME,
                                  event.record.generation, event.record.lane,
                                  COBBA_RF_TX_REASON_NONE, event.end_cycle,
                                  (uint64_t)(unsigned)rc);
            }
            if (rc == COBBA_RF_TCH_FS_SUBMIT_COMPLETE)
                ++radio->scheduler.stats.bts_decoded;
            if (rc == GSM_UL_SUBMIT_COMPLETE) {
                CobbaRfFacchRxState *traffic_completion =
                    event.record.steal_mask == 3u
                      ? &radio->sacch_rx : &radio->facch_rx;
                int have_decoded = 0;

                ++radio->scheduler.stats.bts_decoded;
                radio->scheduler.stats.last_result = rc;
                /* Protocol dispatch is the completion FIFO's owner.  Drain
                 * the exact block before publishing its immutable P1 copy so
                 * a diagnostic queue can never stop later physical uplinks. */
                if (traffic_completion->completed_valid) {
                    decoded = traffic_completion->completed;
                    traffic_completion->completed_valid = 0u;
                    have_decoded = 1;
                    if (receiver->channel_type == 1u &&
                        event.record.steal_mask != 3u)
                        rf_tx_facch_overlap_rx_promote(&radio->facch_rx, &radio->facch_overlap_rx);
                } else if (gsm_ul_take_block(&radio->ul, &decoded) == 1) {
                    have_decoded = 1;
                }
                if (have_decoded) {
                    uint8_t sacch_lapdm[GSM_UL_L2_BYTES];
                    const uint8_t *protocol_l2 = decoded.l2;

                    if (receiver->channel_type == 1u &&
                        event.record.steal_mask == 3u) {
                        rf_tx_sacch_lapdm_copy(decoded.l2, sacch_lapdm);
                        protocol_l2 = sacch_lapdm;
                    }
                    obs->ul_observer_block = decoded;
                    obs->ul_observer_pending = 1;
                    rf_tx_trace_decoded_block(radio, obs,
                                              &decoded, event.record.lane,
                                              event.end_cycle);
                    if (receiver->channel_type >= 8u &&
                        receiver->channel_type <= 15u)
                        rf_service_cipher_uplink(bts, receiver->assignment_generation,
                                                  &decoded, receive_wave.start_absolute_qs,
                                                  *bts_phase_qs);
                    /* Publish every independently decoded SAPI-0/SAPI-3 block to
                     * the consumer-only P1 stream.  Admission snapshots the
                     * receiver assignment so later rephase/reassignment
                     * cannot relabel an old block. */
                    (void)rf_p1_ul_enqueue(radio, &decoded, &radio->rx_assignment);
                    if (gsm_ul_lapdm_measurement_report(protocol_l2)) {
                        GsmUlMeasurementReport measurement;
                        ++radio->scheduler.stats.measurement_reports;
                        if (gsm_ul_decode_measurement_report(protocol_l2,
                                                             &measurement)) {
                            radio->scheduler.stats.last_measurement_rxlev_full =
                                measurement.rxlev_full;
                            radio->scheduler.stats.last_measurement_rxlev_sub =
                                measurement.rxlev_sub;
                            radio->scheduler.stats.last_measurement_rxqual_full =
                                measurement.rxqual_full;
                            radio->scheduler.stats.last_measurement_rxqual_sub =
                                measurement.rxqual_sub;
                            radio->scheduler.stats.last_measurement_valid =
                                measurement.valid;
                        }
                        if (obs->tx_trace_init && obs->tx_trace_on &&
                            obs->tx_trace_left) {
                            rf_trace_tx_sacch_measurement(decoded.meta.block_fn,
                                                            (unsigned long long)event.end_cycle);
                            --obs->tx_trace_left;
                            ++radio->scheduler.stats.trace_events;
                        }
                    }
                    /* This is the BTS protocol boundary: only the completed
                     * decoded LAPDm block may create a response transaction.
                     * The UA builder itself copies the received contention
                     * bytes; no native/DSP transport state is consulted. */
                    if (decoded.lapdm.kind == GSM_UL_LAPDM_SABM &&
                        decoded.lapdm.sapi == 0u &&
                        gsm_ua_sabm_valid(decoded.l2)) {
                        int traffic_ua =
                            radio->rx_assignment.channel_type == 1u;
                        uint64_t ua_seq_before = traffic_ua
                            ? bts->facch_dl.pub.seq : bts->ua.seq;
                        unsigned ua_pending_before = traffic_ua
                            ? (bts->facch_dl.pub.pending ||
                               bts->facch_dl.pub.air_pending)
                            : (bts->ua.pending || bts->ua.air_pending);
                        int ua_queued = rf_ua_enqueue(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, &bts_locked, master_dirty, &decoded);
                        if (rf_ua_trace_take(obs)) {
                            const GsmBtsRxAssignment *a = &radio->rx_assignment;
                            uint64_t ua_seq_after = traffic_ua
                                ? bts->facch_dl.pub.seq : bts->ua.seq;
                            unsigned ua_pending_after = traffic_ua
                                ? (bts->facch_dl.pub.pending ||
                                   bts->facch_dl.pub.air_pending)
                                : (bts->ua.pending || bts->ua.air_pending);
                            uint64_t target_qs = ua_queued
                                ? (traffic_ua
                                       ? bts->facch_dl.pub.block_start_qs
                                       : bts->ua.block_start_qs)
                                : 0u;
                            rf_trace_ua_enqueue(traffic_ua ? "FACCH" : "SDCCH",
                                                  rf_ua_result_name(obs->ua_result_reason),
                                                  ua_queued,
                                                  (ua_seq_before != ua_seq_after) ||
                                                      (ua_pending_before != ua_pending_after),
                                                  (unsigned long long)decoded.meta.source_seq,
                                                  (unsigned long long)cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs),
                                                  (unsigned long long)target_qs,
                                                  decoded.meta.block_fn, a->tn,
                                                  a->subslot, a->tsc, a->arfcn,
                                                  a->generation, bts->epoch,
                                                  0u);
                        }
                        /* A LU Accept is a distinct BTS-owned downlink
                         * transaction.  It is admitted only for the exact
                         * decoded MM request and only after its UA has been
                         * queued successfully; no DSP/MCU state participates
                         * in either decision. */
                        if (ua_queued && gsm_ua_lu_request_valid(decoded.l2)) {
                            if (bts->registration_auth.enabled)
                                (void)rf_registration_auth_begin(owner, &decoded);
                            else
                                (void)rf_lu_accept_enqueue(bts, radio, handset, obs, *bts_on, *bts_phase_qs, &decoded);
                        }
                    }
                    if (bts->registration_auth.enabled)
                        (void)rf_registration_auth_uplink(owner, &decoded);
                    /* The first native SAPI-0 RR ACK is the only uplink
                     * event which advances the completed LU transaction to a
                     * BTS-owned Channel Release.  The strict pure predicate
                     * rejects filler, wrong N(R)/N(S), other SAPIs and
                     * malformed blocks before this lifecycle edge. */
                    if (decoded.lapdm.sapi == 0u &&
                        ((decoded.lapdm.kind == GSM_UL_LAPDM_RR &&
                          !rf_release_enqueue(owner, &decoded)) ||
                         (decoded.lapdm.kind == GSM_UL_LAPDM_I &&
                          bts->release.delivered))) {
                        (void)rf_release_ack_admit(bts, radio, obs,
                                                   *bts_on, &decoded);
                    }
                    /* The native handset closes the SAPI-0 transaction with
                     * the exact DISC form 01 53 01 + fill.  This is a
                     * receive-side protocol edge only: it arms the separate
                     * BTS-owned UA response and never mutates handset state. */
                    if (decoded.lapdm.kind == GSM_UL_LAPDM_DISC &&
                        decoded.lapdm.sapi == 0u &&
                        gsm_ua_disc_valid(decoded.l2))
                        (void)rf_disc_enqueue(bts, radio, handset, obs,
                                              *bts_on, *bts_phase_qs,
                                              &decoded);
                } else
                    rf_tx_trace_event(radio, obs,
                                      COBBA_RF_TX_EVENT_BTS_DECODE,
                                      event.record.generation,
                                      event.record.lane,
                                      COBBA_RF_TX_REASON_NONE,
                                      event.end_cycle,
                                      (uint64_t)(unsigned)rc);
            }
        }
        rf_tx_air_remove(radio->air, &radio->air_count, 0);
    }
    radio->scheduler.last_receive_cycle = now;
    radio->scheduler.have_receive_cycle = 1;
    rf_tx_stats_refresh_pending(radio);
}

int cobba_rf_tx_ul_take_block(CobbaRadio *radio, CobbaObserverState *obs,
                              GsmUlBlock *out)
{
    if (!out)
        return -1;
    if (!radio->ul_initialized) {
        gsm_ul_collector_init(&radio->ul);
        radio->ul_initialized = 1;
    }
    if (!obs->ul_observer_pending)
        return 0;
    *out = obs->ul_observer_block;
    obs->ul_observer_pending = 0;
    return 1;
}

int cobba_rf_tx_target_take_block(CobbaRadio *radio, GsmUlBlock *out,
                                  CobbaRfTxTargetStamp *target)
{
    if (!radio || !out)
        return -1;
    if (!radio->target_decoded_valid)
        return 0;
    *out = radio->target_decoded[0];
    if (target)
        *target = radio->target_decoded_target[0];
    --radio->target_decoded_valid;
    if (radio->target_decoded_valid) {
        memmove(radio->target_decoded, radio->target_decoded + 1u,
                radio->target_decoded_valid * sizeof radio->target_decoded[0]);
        memmove(radio->target_decoded_target,
                radio->target_decoded_target + 1u,
                radio->target_decoded_valid *
                    sizeof radio->target_decoded_target[0]);
    }
    return 1;
}

int cobba_rf_tx_ul_take_tch_fs(GsmBtsState *bts, GsmBtsTchFsUlFrame *out)
{
    if (!out)
        return -1;
    if (!bts->tch_fs_ul.count)
        return 0;
    *out = bts->tch_fs_ul.frames[bts->tch_fs_ul.head];
    bts->tch_fs_ul.head =
        (bts->tch_fs_ul.head + 1u) % GSM_BTS_TCH_FS_UL_QUEUE;
    --bts->tch_fs_ul.count;
    return 1;
}

void cobba_rf_tx_bts_receive_service_after_master(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    cobba_owner.bts_locked = &(bts_locked);
    cobba_owner.rf_master_service_dirty = master_dirty;
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(&cobba_owner, timing,
        receiver_arg, NULL);
}

int cobba_rf_tx_receive_idle_after_master(CobbaRfOwner *o, const CobbaRfTxTiming *timing)
{
    GsmBtsState *bts;
    CobbaRadio *radio;

    if (!o || !o->bts || !o->radio || !o->bts_on)
        return 0;
    bts = o->bts;
    radio = o->radio;
    /* The service retires stale completions before anything else. */
    if (radio->ul_initialized && radio->ul.completed_count)
        return 0;
    /* After the drain, an invalid timing view ends the service. */
    if (!timing || !timing->cycles_per_qs || !timing->unified_valid)
        return 1;
    if (radio->air_count)
        return 0;
    /* With no air event the service only maintains the idle receive
     * cursor, and only when a native receiver assignment is live. */
    if (!*o->bts_on || !rf_tx_active_assignment(bts, radio))
        return 1;
    /* The cursor store is idempotent only when it already holds the
     * current master cycle (a stale cursor owns a reset side effect). */
    return radio->scheduler.have_receive_cycle &&
           radio->scheduler.last_receive_cycle == bts->clock.cycle;
}

void cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg, const GsmRadioTxIqObserver *tx_iq_observer)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    /* Handle the cursor directly when there is no receive or completion
     * work. The cursor helper validates the live assignment once and
     * preserves same-cycle and clock-regression behavior. */
    if (!receiver_arg && !(radio->ul_initialized && radio->ul.completed_count)) {
        if (!timing || !timing->cycles_per_qs || !timing->unified_valid)
            return;
        if (!radio->air_count) {
            rf_tx_receive_idle_cursor(bts, radio, *o->bts_on, NULL);
            return;
        }
    }
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    /* The bridge calls this after cobba_rf_master_cycle(), which owns RF
     * initialization for the active host tick. */
    rf_tx_bts_receive_service(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty, timing,
        receiver_arg, tx_iq_observer, o);
}

void cobba_rf_tx_bts_receive_service(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    cobba_owner.bts_locked = &(bts_locked);
    cobba_owner.rf_master_service_dirty = master_dirty;
    cobba_rf_tx_bts_receive_service_with_iq_observer(&cobba_owner, timing,
        receiver_arg, NULL);
}

void cobba_rf_tx_bts_receive_service_with_iq_observer(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg, const GsmRadioTxIqObserver *tx_iq_observer)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
            ctsi_bcch_sch, log_on, lcg);
    rf_tx_bts_receive_service(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty, timing,
        receiver_arg, tx_iq_observer, o);
}

void cobba_rf_tx_bridge_reset(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int bts_on = *o->bts_on;
    int bts_locked = *o->bts_locked;
    uint64_t emit_qs = *o->bts_emit_qs;
    int sync_pending = *o->ctsi_sync_pending;
    int release_resync = *o->ctsi_release_resync;
    uint64_t invalidated_generation;

    memset(&radio->lanes, 0, sizeof radio->lanes);
    rf_tx_target_clear(radio);
    rf_capture_block_phase_reset(radio);
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.observer = obs;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_rf_p1_stream_trace_reset(&cobba_owner);
    cobba_rf_p1_stream_reset(radio);
    rf_ua_invalidate(bts, radio, obs, 1u);
    invalidated_generation = rf_bts_assignment_invalidate_state(bts, radio, handset, obs, bts_on, bts_locked, emit_qs, sync_pending, release_resync);
    rf_tx_scheduler_reset(bts, radio, obs, 1);
    if (invalidated_generation) {
        rf_tx_trace_event(radio, obs,
                          COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE,
                          invalidated_generation, 0u,
                          COBBA_RF_TX_REASON_COLLECTOR_RESET,
                          bts->clock.cycle, 0u);
    }
}

void cobba_rf_tx_bridge_stats(const CobbaRadio *radio, CobbaRfTxBridgeStats *out)
{
    if (out)
        *out = radio->scheduler.stats;
}

void rf_tx_air_reset(CobbaRadio *radio)
{
    memset(radio->air, 0, sizeof radio->air);
    radio->air_count = 0;
}

void rf_tx_scheduler_reset(GsmBtsState *bts, CobbaRadio *radio,
                           CobbaObserverState *obs, int invalidate_config)
{
    memset(&radio->scheduler, 0, sizeof radio->scheduler);
    rf_tx_air_reset(radio);
    if (!radio->ul_initialized) {
        gsm_ul_collector_init(&radio->ul);
        radio->ul_initialized = 1;
    } else {
        gsm_ul_collector_reset(&radio->ul);
    }
    memset(&radio->facch_rx, 0, sizeof radio->facch_rx);
    memset(&radio->facch_overlap_rx, 0, sizeof radio->facch_overlap_rx);
    memset(&radio->sacch_rx, 0, sizeof radio->sacch_rx);
    memset(&radio->tch_fs_rx_previous, 0,
           sizeof radio->tch_fs_rx_previous);
    memset(&radio->tch_fs_rx_current, 0,
           sizeof radio->tch_fs_rx_current);
    radio->tch_f96_generation = 0u;
    radio->tch_f96_frame_end = 0u;
    memset(&bts->tch_fs_ul, 0, sizeof bts->tch_fs_ul);
    memset(radio->traffic.schedule, 0,
           sizeof radio->traffic.schedule);
    memset(&radio->facch_overlap_schedule, 0,
           sizeof radio->facch_overlap_schedule);
    memset(&radio->speech_schedule, 0,
           sizeof radio->speech_schedule);
    obs->ul_observer_pending = 0;
    memset(&obs->ul_observer_block, 0, sizeof obs->ul_observer_block);
    if (invalidate_config) {
        ++radio->native_channel.generation;
        if (radio->native_channel.generation == 0)
            radio->native_channel.generation = 1;
        radio->native_channel.valid = 0;
        radio->native_channel.channel_type = 0;
        radio->native_channel.tn = 0;
        radio->native_channel.subslot = 0;
        radio->native_channel.tsc_valid = 0;
        radio->native_channel.arfcn_valid = 0;
        memset(&radio->native_channel_ext, 0,
               sizeof radio->native_channel_ext);
    }
}
