/* COBBA TX trace emitters (refactor Phase 9.8w).
 * Event names, TX event/trace emission, decoded-block, TCH-FS frame/reject,
 * snapshot-reject, collector, and collector-write — folded verbatim from
 * cobba.c. Lane/scheduler owners stay in cobba_tx_service.c and
 * gsm_radio_tx_sched.c;
 * observer-side narrowing is a later slice with its own tests. */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio_ports.h"
const char *rf_tx_event_name(unsigned event)
{
    switch (event) {
    case COBBA_RF_TX_EVENT_P39_ARM:          return "p39-arm";
    case COBBA_RF_TX_EVENT_LANE_PUBLISH:     return "lane-publish";
    case COBBA_RF_TX_EVENT_LANE_POP:         return "lane-pop";
    case COBBA_RF_TX_EVENT_SCHEDULE_ACCEPT: return "schedule-accept";
    case COBBA_RF_TX_EVENT_SCHEDULE_REJECT: return "schedule-reject";
    case COBBA_RF_TX_EVENT_AIR_ENQUEUE:     return "air-enqueue";
    case COBBA_RF_TX_EVENT_BTS_CONSUME:     return "bts-consume";
    case COBBA_RF_TX_EVENT_BTS_REJECT:      return "bts-reject";
    case COBBA_RF_TX_EVENT_BTS_DECODE:      return "bts-decode";
    case COBBA_RF_TX_EVENT_CIPHER_RX:       return "cipher-rx";
    case COBBA_RF_TX_EVENT_DATA_CALLBACK:   return "data-callback";
    case COBBA_RF_TX_EVENT_COLLECTOR_POISON:return "collector-poison";
    case COBBA_RF_TX_EVENT_COLLECTOR_RESET: return "collector-reset";
    case COBBA_RF_TX_EVENT_ASSIGNMENT_ACTIVE:
                                             return "assignment-active";
    case COBBA_RF_TX_EVENT_ASSIGNMENT_BIND:
                                             return "assignment-bind";
    case COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE:
                                             return "assignment-invalidate";
    case COBBA_RF_TX_EVENT_ASSIGNMENT_SNAPSHOT_REJECT:
                                             return "assignment-snapshot-reject";
    default:                                return "none";
    }
}

/* Numeric scheduler reasons (e.g. BTS_REJECT reason=13) used to need a
 * header lookup; name them at the print site like every other drop path. */
static const char *rf_tx_reason_name(unsigned reason)
{
    switch (reason) {
    case COBBA_RF_TX_REASON_NONE: return "none";
    case COBBA_RF_TX_REASON_P39_OVERFLOW: return "p39-overflow";
    case COBBA_RF_TX_REASON_LANE_INVALID: return "lane-invalid";
    case COBBA_RF_TX_REASON_NO_CONFIG: return "no-config";
    case COBBA_RF_TX_REASON_BAD_GENERATION: return "bad-generation";
    case COBBA_RF_TX_REASON_BAD_TIMING: return "bad-timing";
    case COBBA_RF_TX_REASON_DUPLICATE_DEADLINE: return "duplicate-deadline";
    case COBBA_RF_TX_REASON_PENDING_OVERFLOW: return "pending-overflow";
    case COBBA_RF_TX_REASON_LATE: return "late";
    case COBBA_RF_TX_REASON_AIR_OVERFLOW: return "air-overflow";
    case COBBA_RF_TX_REASON_AIR_INVALID: return "air-invalid";
    case COBBA_RF_TX_REASON_RECEIVER_CONTEXT: return "receiver-context";
    case COBBA_RF_TX_REASON_RECEIVER_ASSIGNMENT: return "receiver-assignment";
    case COBBA_RF_TX_REASON_RECEIVER_TIMING: return "receiver-timing";
    case COBBA_RF_TX_REASON_RECEIVER_DECODE: return "receiver-decode";
    case COBBA_RF_TX_REASON_RECEIVER_MISSED: return "receiver-missed";
    case COBBA_RF_TX_REASON_COLLECTOR_POISON: return "collector-poison";
    case COBBA_RF_TX_REASON_COLLECTOR_RESET: return "collector-reset";
    case COBBA_RF_TX_REASON_STALE_ANCHOR: return "stale-anchor";
    case COBBA_RF_TX_REASON_ASSIGNMENT_UNBOUND: return "assignment-unbound";
    case COBBA_RF_TX_REASON_ASSIGNMENT_MALFORMED: return "assignment-malformed";
    case COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH: return "assignment-mismatch";
    case COBBA_RF_TX_REASON_ASSIGNMENT_ALREADY_BOUND:
        return "assignment-already-bound";
    case COBBA_RF_TX_REASON_ASSIGNMENT_STALE: return "assignment-stale";
    default: return "unknown";
    }
}

static const char *rf_tx_coded_drop_reason(unsigned reason)
{
    switch (reason) {
    case COBBA_RF_TX_CODED_DROP_OWNER: return "owner";
    case COBBA_RF_TX_CODED_DROP_LANES: return "lanes";
    case COBBA_RF_TX_CODED_DROP_GENERATION: return "generation";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION: return "assignment-generation";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG: return "assignment-config";
    case COBBA_RF_TX_CODED_DROP_STAMP: return "stamp";
    case COBBA_RF_TX_CODED_DROP_AIR_ORIGIN: return "air-origin";
    case COBBA_RF_TX_CODED_DROP_BTS_UNFROZEN: return "bts-unfrozen";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_MISSING: return "assignment-missing";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID: return "assignment-invalid";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_UNLOCKED: return "assignment-unlocked";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_UNFROZEN: return "config-unfrozen";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION_ZERO: return "assignment-generation-zero";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_ZERO: return "assignment-config-zero";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_EPOCH: return "assignment-epoch";
    case COBBA_RF_TX_CODED_DROP_ASSIGNMENT_TYPE: return "assignment-type";
    case COBBA_RF_TX_CODED_DROP_QUEUE_FULL: return "queue-full";
    case COBBA_RF_TX_CODED_DROP_DUPLICATE: return "duplicate";
    case COBBA_RF_TX_CODED_DROP_LANE_BIT: return "lane-bit";
    case COBBA_RF_TX_CODED_DROP_LANES_NOT_READY: return "lanes-not-ready";
    case COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT_FAILURE:
        return "post-publish-commit-failure";
    default: return "unknown";
    }
}

void rf_tx_trace_coded_drop(CobbaRadio *radio, CobbaObserverState *obs,
                            const CobbaRfTxCodedDrop *drop)
{
    const char *kind;

    if (!drop || !obs || !obs->tx_trace_init || !obs->tx_trace_on ||
        !obs->tx_trace_left)
        return;
    kind = drop->kind == COBBA_RF_TX_CODED_DROP_PUBLISH
               ? "coded-publish-drop"
           : drop->kind == COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT
               ? "coded-post-publish-commit-failure"
               : "coded-candidate-drop";
    fprintf(stderr,
            "[rf-tx] #%llu %s reason=%s gen=%llu "
            "as=%u/%u/%u/%u req=%u/%u/%u obs=%u/%u/%u "
            "chan=%u bts=%u epoch=%u "
            "stamp=%u/%u origin=%u peek=%u queued=%u cycle=%llu\n",
            (unsigned long long)++obs->tx_trace_seq, kind,
            rf_tx_coded_drop_reason(drop->reason),
            (unsigned long long)drop->generation,
            drop->assignment_valid, drop->assignment_locked,
            drop->assignment_config_frozen, drop->assignment_generation,
            drop->requested_assignment_generation,
            drop->requested_config_epoch,
            drop->requested_native_config_epoch,
            drop->assignment_config_epoch,
            drop->assignment_native_config_epoch,
            drop->assignment_generation,
            drop->assignment_channel_type, drop->bts_frozen, drop->bts_epoch,
            drop->stamp_valid,
            drop->stamp_air_origin_valid, drop->air_origin_qs,
            drop->peek_status, drop->published_count,
            (unsigned long long)drop->cycle);
    --obs->tx_trace_left;
    if (radio)
        ++radio->scheduler.stats.trace_events;
}

/* Phase 9.8w: TX trace emitters folded from cobba.c. */

/* Receive rows are emitted while the physical event is still at air[0].  Use
 * that immutable row when its identity matches the trace tuple, so the
 * diagnostic reports the actual stream rather than the currently pending
 * scheduler state.  Other TX rows have no record argument and remain
 * explicitly unknown. */
static const CobbaRfTxLaneRecord *rf_tx_trace_air_record(
    const CobbaRadio *radio, unsigned event, uint64_t generation,
    unsigned lane, unsigned reason)
{
    const CobbaRfTxLaneRecord *record;

    if (!radio || !radio->air_count ||
        (event == COBBA_RF_TX_EVENT_BTS_REJECT &&
         (reason < COBBA_RF_TX_REASON_RECEIVER_CONTEXT ||
          reason > COBBA_RF_TX_REASON_RECEIVER_MISSED)) ||
        (event != COBBA_RF_TX_EVENT_BTS_REJECT &&
         event != COBBA_RF_TX_EVENT_BTS_CONSUME &&
         event != COBBA_RF_TX_EVENT_BTS_DECODE))
        return NULL;
    record = &radio->air[0].record;
    if (record->generation != generation || record->lane != lane)
        return NULL;
    return record;
}

void rf_tx_trace_event(CobbaRadio *radio, CobbaObserverState *obs,
                      unsigned event, uint64_t generation,
                      unsigned lane, unsigned reason,
                      uint64_t cycle, uint64_t value)
{
    /* Any non-snapshot boundary consumes the previous rejection state.  This
     * lets a later rejection print again after assignment/bind/air progress,
     * while identical polling remains coalesced. */
    if (event != COBBA_RF_TX_EVENT_ASSIGNMENT_SNAPSHOT_REJECT)
        radio->scheduler.snapshot_reject_valid = 0;
    radio->scheduler.stats.last_event = (uint8_t)event;
    radio->scheduler.stats.last_reason = (uint8_t)reason;
    radio->scheduler.stats.last_generation = generation;
    radio->scheduler.stats.last_cycle = cycle;
    if (!obs->tx_trace_init || !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    {
        const CobbaRfTxLaneRecord *record = rf_tx_trace_air_record(
            radio, event, generation, lane, reason);
        const CobbaRfTxTargetStamp *target = record ? &record->target : NULL;
        int stream = record ? (record->stream ? 1 : 0) : -1;
        unsigned target_valid = target && target->valid ? 1u : 0u;

        fprintf(stderr,
            "[rf-tx] #%llu %s gen=%llu lane=%u reason=%s cycle=%llu "
            "value=%llu stream=%d target_valid=%u target_source_seq=%llu "
            "target_transaction_seq=%llu\n",
            (unsigned long long)++obs->tx_trace_seq,
            rf_tx_event_name(event), (unsigned long long)generation, lane,
            rf_tx_reason_name(reason),
            (unsigned long long)cycle, (unsigned long long)value,
            stream, target_valid,
            target_valid ? (unsigned long long)target->source_seq : 0ull,
            target_valid ? (unsigned long long)target->transaction_seq : 0ull);
    }
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

/* Keep the decision event at the physical target-completion boundary while
 * leaving MO_TCH_DIAG policy and formatting in the harness observer.  The
 * environment is sampled at the same call as the former GSM diagnostic, so
 * empty/unset values retain their exact off/on behavior. */
void rf_tx_trace_target_ua_decision(
    const CobbaRfTxTargetUaDecision *decision)
{
    if (!decision || !getenv("MO_TCH_DIAG"))
        return;
    fprintf(stderr,
            "[motch-ua] fn=%u kind=%u sapi=%u sabm_ok=%d rx_ok=%d ua=%d "
            "reason=%s tgt_gen=%u arfcn=%u tn=%u tsc=%u cfg_epoch=%u "
            "src_seq=%llu l2=%02X%02X%02X\n",
            decision->block_fn, decision->kind, decision->sapi,
            decision->sabm_ok, decision->receiver_ok, decision->ua_queued,
            rf_ua_result_name(decision->ua_result_reason),
            decision->target_generation, decision->arfcn, decision->tn,
            decision->tsc, decision->cfg_epoch,
            (unsigned long long)decision->source_seq,
            decision->l2[0], decision->l2[1], decision->l2[2]);
}

/* A completed GSM_UL block is the only RF trace point which owns decoded L2
 * bytes.  Keep this as one bounded line per completion so the existing cached
 * DSP54_RF_TX_TRACE quota cannot be consumed by the 23-byte payload itself. */
void rf_tx_trace_decoded_block(CobbaRadio *radio, CobbaObserverState *obs,
                                      const GsmUlBlock *block,
                                      unsigned lane, uint64_t cycle)
{
    if (!block)
        return;
    radio->scheduler.snapshot_reject_valid = 0;
    radio->scheduler.stats.last_event = COBBA_RF_TX_EVENT_BTS_DECODE;
    radio->scheduler.stats.last_reason = COBBA_RF_TX_REASON_NONE;
    radio->scheduler.stats.last_generation = block->meta.source_seq;
    radio->scheduler.stats.last_cycle = cycle;
    radio->scheduler.stats.last_lane = (uint8_t)lane;
    if (!obs->tx_trace_init || !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    fprintf(stderr,
            "[rf-tx] #%llu bts-decode gen=%llu lane=%u reason=0 cycle=%llu "
            "value=1 block_fn=%u tn=%u subslot=%u tsc=%u config=%u "
            "source_gen=%llu l2=",
            (unsigned long long)++obs->tx_trace_seq,
            (unsigned long long)block->meta.source_seq, lane,
            (unsigned long long)cycle, block->meta.block_fn,
            block->meta.tn, block->meta.subslot, block->meta.tsc,
            block->meta.cfg_epoch,
            (unsigned long long)block->meta.source_seq);
    for (unsigned i = 0; i < GSM_UL_L2_BYTES; ++i)
        fprintf(stderr, "%02X%s", block->l2[i],
                i + 1u == GSM_UL_L2_BYTES ? "" : " ");
    fputc('\n', stderr);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

void rf_tx_trace_tch_f96_frame(CobbaRadio *radio, CobbaObserverState *obs)
{
    if (!obs->tx_trace_init || !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    fprintf(stderr, "[rf-tx] #%llu tch-f96-decode assignment=%u end_fn=%llu data=",
            (unsigned long long)++obs->tx_trace_seq, radio->tch_f96_generation,
            (unsigned long long)radio->tch_f96_frame_end);
    for (unsigned i = 0; i < GSM_TCH_F96_INFO_BITS; i += 8u) {
        unsigned octet = 0u;
        for (unsigned bit = 0; bit < 8u; ++bit)
            octet |= (unsigned)radio->tch_f96_frame[i + bit] << bit;
        fprintf(stderr, "%02X", octet);
    }
    fputc('\n', stderr);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

void rf_tx_trace_tch_fs_frame(CobbaRadio *radio, CobbaObserverState *obs,
                                     const GsmBtsTchFsUlFrame *frame,
                                     uint64_t cycle)
{
    if (!frame || !obs->tx_trace_init || !obs->tx_trace_on ||
        !obs->tx_trace_left)
        return;
    fprintf(stderr,
            "[rf-tx] #%llu tch-fs-decode seq=%llu source_gen=%llu "
            "cycle=%llu config=%u native=%u assignment=%u "
            "arfcn=%u bsic=%u tn=%u tsc=%u errors=%u/%u/%u codec=",
            (unsigned long long)++obs->tx_trace_seq,
            (unsigned long long)frame->seq,
            (unsigned long long)frame->source_generation,
            (unsigned long long)cycle, frame->config_epoch,
            frame->native_config_epoch, frame->assignment_generation,
            frame->arfcn, frame->bsic, frame->tn, frame->tsc,
            frame->decode.bit_errors, frame->decode.tail_errors,
            frame->decode.crc_errors);
    for (unsigned i = 0; i < GSM_TCH_FS_CODEC_BYTES; ++i)
        fprintf(stderr, "%02X", frame->codec[i]);
    fputc('\n', stderr);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

void rf_tx_trace_tch_fs_reject(CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTchFsRxGroup *previous,
    const CobbaRfTchFsRxGroup *current, int result,
    const GsmTchFsDecodeStats *decode, uint64_t cycle)
{
    if (!previous || !current || !decode || !obs->tx_trace_init ||
        !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    fprintf(stderr,
            "[rf-tx] #%llu tch-fs-reject previous_gen=%llu "
            "current_gen=%llu cycle=%llu result=%d errors=%u/%u/%u\n",
            (unsigned long long)++obs->tx_trace_seq,
            (unsigned long long)previous->generation,
            (unsigned long long)current->generation,
            (unsigned long long)cycle, result, decode->bit_errors,
            decode->tail_errors, decode->crc_errors);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

/* Snapshot rejection is a real occurrence even when the same unbound/stale
 * state is observed repeatedly.  Count every occurrence in the public stats,
 * but spend one trace line only for the first occurrence or a changed
 * reason/configuration state. */
void rf_tx_trace_snapshot_reject(CobbaRadio *radio, CobbaObserverState *obs,
                                        unsigned reason,
                                        uint64_t generation,
                                        uint64_t cycle, uint64_t value)
{
    uint64_t config_generation = radio->native_channel.generation;
    int same = radio->scheduler.snapshot_reject_valid &&
               radio->scheduler.snapshot_reject_reason == reason &&
               radio->scheduler.snapshot_reject_generation == generation &&
               radio->scheduler.snapshot_reject_config_generation ==
                   config_generation &&
               radio->scheduler.snapshot_reject_value == value;

    ++radio->scheduler.stats.receiver_snapshot_rejects;
    radio->scheduler.stats.last_event =
        COBBA_RF_TX_EVENT_ASSIGNMENT_SNAPSHOT_REJECT;
    radio->scheduler.stats.last_reason = (uint8_t)reason;
    radio->scheduler.stats.last_generation = generation;
    radio->scheduler.stats.last_cycle = cycle;
    if (same) {
        ++radio->scheduler.stats.receiver_snapshot_coalesced;
        return;
    }

    radio->scheduler.snapshot_reject_valid = 1;
    radio->scheduler.snapshot_reject_reason = (uint8_t)reason;
    radio->scheduler.snapshot_reject_generation = generation;
    radio->scheduler.snapshot_reject_config_generation =
        config_generation;
    radio->scheduler.snapshot_reject_value = value;
    rf_tx_trace_event(radio,obs,COBBA_RF_TX_EVENT_ASSIGNMENT_SNAPSHOT_REJECT,
                      generation, 0u, reason, cycle, value);
}

/* Collector diagnostics carry the exact address and state-machine stage so a
 * missing callback, an interleaved producer, and a stale ready edge are
 * distinguishable without enabling per-write logging. */
void rf_tx_trace_collector(CobbaRadio *radio, GsmBtsState *bts,
                                  CobbaObserverState *obs,
                                  unsigned event, unsigned reason,
                                  uint16_t addr, unsigned stage,
                                  uint64_t generation)
{
    radio->scheduler.snapshot_reject_valid = 0;
    radio->scheduler.stats.last_event = (uint8_t)event;
    radio->scheduler.stats.last_reason = (uint8_t)reason;
    radio->scheduler.stats.last_generation = generation;
    radio->scheduler.stats.last_cycle = bts->clock.cycle;
    radio->scheduler.stats.last_address = addr;
    radio->scheduler.stats.last_stage = (uint8_t)stage;
    radio->scheduler.stats.collector_last_generation = generation;
    radio->scheduler.stats.collector_last_address = addr;
    radio->scheduler.stats.collector_last_stage = (uint8_t)stage;
    radio->scheduler.stats.collector_last_event = (uint8_t)event;
    radio->scheduler.stats.collector_last_reason = (uint8_t)reason;
    if (!obs->tx_trace_init || !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    fprintf(stderr,
            "[rf-tx] #%llu %s gen=%llu reason=%u addr=%04x stage=%u cycle=%llu\n",
            (unsigned long long)++obs->tx_trace_seq,
            rf_tx_event_name(event), (unsigned long long)generation, reason,
            addr, stage, (unsigned long long)bts->clock.cycle);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

/* Native DSP channel-80 lane collector.  The C54x observer supplies only
 * address/old/new words; this state machine is consequently independent of
 * the DSP PC, opcode, descriptor, payload, and BTS clock.  The resident ROM
 * emits two 57-bit passes, then repacks the lane with the fixed four-write
 * prefix 0x028B..0x0288, a 0x0287 tail write, and a separate 0x0287 OR
 * 0x0600 ready edge.  The collector snapshots the raw pre-repack lane from
 * the old-value shadow; only the final OR is a commit edge.  Every commit
 * publishes one immutable lane. */

/* Lane commit format ordinals now live in cobba.h (Phase 9.8d). */


/* TCH/F carries two independently coded control streams through the same
 * resident low-DARAM lane workspace.  SACCH bursts are sparse across the
 * 104-frame multiframe and may therefore occur between the H_u and H_l
 * halves of a FACCH diagonal.  A P39 commit starts one new coded block, but
 * must not discard an older block of the other stream which is still being
 * emitted physically.  Keep the address-level transaction state above and
 * the two logical block ordinals here as separate provenance domains. */



/* Logical successor state for the four shared bursts of back-to-back FACCH.
 * These are appended to the current snapshot schema below; changing the
 * v3-prefix CobbaRfTxLaneRecord would make accepted older snapshots
 * unreadable. */

/* Back-to-back FACCH successor ordinals now live in cobba.h (Phase 9.8d). */

int rf_tx_overlap_identity(const CobbaRfTxLaneRecord *record,
                                  uint64_t *successor_generation,
                                  unsigned *successor_lane)
{
    uint64_t delta;

    if (!record || !(record->phase & COBBA_RF_TX_PHASE_OVERLAP))
        return 0;
    delta = record->phase & COBBA_RF_TX_PHASE_DELTA_MASK;
    if (!delta || record->steal_mask != 1u || record->lane < 4u ||
        record->lane >= COBBA_RF_TX_FACCH_BURSTS ||
        record->generation > UINT64_MAX - delta)
        return -1;
    if (successor_generation)
        *successor_generation = record->generation + delta;
    if (successor_lane)
        *successor_lane = record->lane - 4u;
    return 1;
}

/* Ordinary TCH/F bursts have no stealing-bit OR, so their transaction is
 * immutable only when the next exact first-pass boundary (or a later native
 * P39 arm) proves the prior repack ended.  Keep that delayed publication
 * transient: restored snapshots must earn a fresh complete speech group. */

/* Address-level write diagnostics for the native TX collector.  This is
 * deliberately trace-only: it is inert until rf_lazy(&g_rf) has enabled the
 * existing DSP54_RF_TX_TRACE observer and consumes the same bounded quota as
 * every other RF-TX trace event.  Keeping the logical stream identities on
 * the line makes a stage-3 orphan edge distinguishable from a missing/late
 * P39 arm without introducing producer or timing policy. */
void rf_tx_trace_collector_write(CobbaRadio *radio, GsmBtsState *bts,
                                        CobbaObserverState *obs,
                                        uint16_t addr, uint16_t old_val,
                                        uint16_t new_val)
{
    const CobbaRfTxLogicalBlock *sacch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
    const CobbaRfTxLogicalBlock *facch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_FACCH];
    const CobbaRfTxLogicalBlock *overlap =
        &radio->facch_overlap_collect;

    if (!obs->tx_trace_init || !obs->tx_trace_on || !obs->tx_trace_left)
        return;
    /* TEMP-DIAG SABM content (revert with verdict): log every in-range
     * word so a published loose-pass bag can be reconstructed exactly.
     * Quota-gated to the TCH era; the boot keeps the old edge filter. */
    if (radio->lanes.generation < 30u && !bts->cipher.generation &&
        addr != 0x0287u &&
        !(addr == 0x028Bu && radio->lanes.stage == 0u))
        return;
    radio->scheduler.stats.last_event =
        COBBA_RF_TX_EVENT_COLLECTOR_WRITE;
    radio->scheduler.stats.last_reason = COBBA_RF_TX_REASON_NONE;
    radio->scheduler.stats.last_generation = radio->lanes.generation;
    radio->scheduler.stats.last_cycle = bts->clock.cycle;
    radio->scheduler.stats.last_address = addr;
    radio->scheduler.stats.last_stage = (uint8_t)radio->lanes.stage;
    radio->scheduler.stats.last_lane = (uint8_t)radio->lanes.stage_index;
    fprintf(stderr,
            "[rf-tx] #%llu collector-write addr=%04x old=%04x new=%04x "
            "gen=%llu stage=%u/%u armed=%u poisoned=%u traffic=%u "
            "pending=%u:%llu/%u sacch=%u:%llu/%u/%u "
            "facch=%u:%llu/%u/%u overlap=%u:%llu/%u/%u cycle=%llu\n",
            (unsigned long long)++obs->tx_trace_seq, addr, old_val, new_val,
            (unsigned long long)radio->lanes.generation,
            radio->lanes.stage, radio->lanes.stage_index,
            radio->lanes.armed, radio->lanes.poisoned,
            radio->native_channel.valid &&
                radio->native_channel.generation == radio->lanes.config_epoch &&
                radio->native_channel.channel_type == 1u,
            radio->traffic.pending_valid,
            (unsigned long long)radio->traffic.pending_generation,
            radio->traffic.pending_config_epoch,
            sacch->valid, (unsigned long long)sacch->generation,
            sacch->next_lane, sacch->config_epoch,
            facch->valid, (unsigned long long)facch->generation,
            facch->next_lane, facch->config_epoch,
            overlap->valid, (unsigned long long)overlap->generation,
            overlap->next_lane, overlap->config_epoch,
            (unsigned long long)bts->clock.cycle);
    --obs->tx_trace_left;
    ++radio->scheduler.stats.trace_events;
}

/* Phase 9.8y: env folded from cobba.c. */

/* The schedule-lattice snapshot is outside the budgeted TX event quota: it
 * is an opt-in DSP54_TX_TIMING_TRACE diagnostic that prints one bounded
 * line per accepted pending add. */
void rf_tx_trace_schedule_timing(
    const CobbaRfTxScheduleTiming *timing)
{
    if (!timing || !getenv("DSP54_TX_TIMING_TRACE"))
        return;
    fprintf(stderr,
            "[rf-timing] gen=%llu lane=%u steal=%u now=%llu deadline=%llu "
            "next=%llu phase=%u period=%llu cpqs=%u tgen=%llu agen=%llu\n",
            (unsigned long long)timing->generation, timing->lane,
            timing->steal_mask,
            (unsigned long long)timing->now_cycle,
            (unsigned long long)timing->deadline_cycle,
            (unsigned long long)timing->frame_next,
            timing->frame_phase_qs,
            (unsigned long long)timing->frame_period_cycles,
            timing->cycles_per_qs,
            (unsigned long long)timing->timing_generation,
            (unsigned long long)timing->anchor_generation);
}

/* Phase 9.8y: env folded from cobba.c. */

void rf_tx_trace_env_refresh(CobbaObserverState *ob)
{
    ob->tx_trace_init = 1;
    ob->tx_trace_on = ob->tx_trace_cfg.tx_on;
    ob->tx_trace_left = ob->tx_trace_on
                           ? (ob->tx_trace_cfg.tx_max_events
                                  ? ob->tx_trace_cfg.tx_max_events : 512u)
                           : 0u;
    ob->ua_trace_on = ob->tx_trace_cfg.ua_on;
    ob->ua_trace_left = ob->ua_trace_on ? 512u : 0u;
    ob->ua_vector_max_windows = 64u;
    ob->ua_vectortrace_on = ob->tx_trace_cfg.ua_vector_on;
    if (ob->tx_trace_cfg.ua_vector_max_windows_arg) {
        unsigned max = ob->tx_trace_cfg.ua_vector_max_windows_arg;
        if (max < ob->ua_trace_left)
            ob->ua_trace_left = max;
        ob->ua_vector_max_windows = max;
    }
}
