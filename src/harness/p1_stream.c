/* COBBA P1 stream (refactor Phase 9.8e).
 * Generation bump, stream reset/baseline, assignment field mapping,
 * physical-start computation, and stream pop — extracted verbatim from
 * cobba.c. UL-queue owners folded in (Phase 9.8s); port narrowing is a
 * later slice with its own tests. */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mad2/cobba.h"
#include "harness/p1_stream.h"

/* DIAG-PROBE MO_TCH_DIAG: cached presence gate for the target-RX pend
 * trace (arm / skip / emit / drop). Off by default; no behaviour change. */
static int mo_tch_diag_on(void)
{
    static int init = 0, on = 0;
    if (!init) {
        const char *e = getenv("MO_TCH_DIAG");
        init = 1;
        on = e && *e;
    }
    return on;
}

/* Folded UL-queue owners defined below their first use. */
void rf_p1_ul_queue_reset(CobbaRadio *radio);
int rf_p1_ul_identity_valid(CobbaRadio *radio, const GsmUlBlock *block,
                            const GsmBtsRxAssignment *a);

void rf_p1_generation_bump(CobbaRadio *radio)
{
    ++radio->p1_generation;
    /* Keep zero as the uninitialized value so a consumer can distinguish its
     * first poll after startup. */
    if (!radio->p1_generation)
        radio->p1_generation = 1u;
}

void cobba_rf_p1_stream_trace_reset(CobbaRfOwner *o)
{
    CobbaObserverState *obs = o->observer;
    const GsmBtsState *bts = o->bts;
    const CobbaRadio *radio = o->radio;
    const CobbaHandset *handset = o->handset;
    uint64_t prior_sequence;

    if (!obs || !radio || !obs->p1_stream_trace_left)
        return;
    prior_sequence = radio->p1_stream.emit_seq;
    if (!prior_sequence)
        return;

    --obs->p1_stream_trace_left;
    fprintf(stderr,
            "[rf] P1-STREAM-RESET prior_seq=%llu generation=%llu "
            "cycle=%llu qs=%llu assignment=%u/%u/%u/%u synth=%u\n",
            (unsigned long long)prior_sequence,
            (unsigned long long)radio->p1_generation,
            (unsigned long long)(bts ? bts->clock.cycle : 0u),
            (unsigned long long)(bts ? bts->clock.qs : 0u),
            radio->rx_assignment.valid ? 1u : 0u,
            radio->rx_assignment.generation,
            radio->rx_assignment.config_epoch,
            radio->rx_assignment.native_config_epoch,
            handset ? (unsigned)handset->synth_arfcn : 0u);
}

void cobba_rf_p1_stream_trace_stale(CobbaRfOwner *o, const CobbaRfP1Event *event, uint64_t peer_sequence)
{
    CobbaObserverState *obs = o->observer;
    const GsmBtsState *bts = o->bts;
    const CobbaRadio *radio = o->radio;
    const CobbaHandset *handset = o->handset;
    if (!obs || !radio || !event || !obs->p1_stream_trace_left)
        return;
    --obs->p1_stream_trace_left;
    fprintf(stderr,
            "[rf] P1-PEER-CURSOR decision=stale event_seq=%llu "
            "peer_seq=%llu producer_seq=%llu generation=%llu "
            "cycle=%llu qs=%llu type=%u valid=%u decoded=%u block_fn=%u "
            "event_gen=%u event_cfg=%u assignment=%u/%u/%u synth=%u\n",
            (unsigned long long)event->sequence,
            (unsigned long long)peer_sequence,
            (unsigned long long)radio->p1_stream.emit_seq,
            (unsigned long long)radio->p1_generation,
            (unsigned long long)(bts ? bts->clock.cycle : 0u),
            (unsigned long long)(bts ? bts->clock.qs : 0u),
            (unsigned)event->type, (unsigned)event->valid,
            (unsigned)event->decoded, event->block_fn,
            event->assignment_generation, event->config_epoch,
            radio->rx_assignment.valid ? 1u : 0u,
            radio->rx_assignment.generation,
            radio->rx_assignment.config_epoch,
            handset ? (unsigned)handset->synth_arfcn : 0u);
}

static int rf_p1_assignment_active(const GsmBtsState *bts,
                                  const GsmBtsRxAssignment *a)
{
    return bts && a && bts->frozen && bts->epoch != 0u &&
           a->valid && a->locked && a->config_frozen &&
           a->generation != 0u &&
           a->generation == bts->assignment_generation &&
           a->config_epoch == bts->epoch && a->source_seq != 0u &&
           a->transaction_seq != 0u && a->tn < 8u && a->tsc < 8u &&
           a->arfcn != 0u && a->arfcn <= 1023u && a->bsic < 64u &&
           ((a->channel_type == 1u && a->subslot == 0u) ||
            (a->channel_type >= 4u && a->channel_type <= 15u &&
             a->subslot < 8u));
}

uint64_t cobba_rf_p1_generation(CobbaRadio *radio)
{
    if (radio && radio->p1_stream.target_pending &&
        radio->p1_stream.target_generation_announced == 1u) {
        rf_p1_generation_bump(radio);
        radio->p1_stream.target_generation_announced = 2u;
    } else if (radio && !radio->p1_stream.target_pending &&
               radio->target_decoded_valid &&
               radio->p1_stream.target_generation_announced == 0u) {
        rf_p1_generation_bump(radio);
        radio->p1_stream.target_generation_announced = 1u;
    }
    return radio->p1_generation;
}

/* `target_generation_announced` is also the bounded target-link cursor.  The
 * values 0..2 are the existing queue publication states above; 3 means the
 * cookie-valid target SABM has already crossed P1.  Keep this in the existing
 * byte rather than adding another snapshot field. */
enum { RF_P1_TARGET_LINK_ESTABLISHED = 3u };

static void rf_p1_stream_trace_emit(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, const CobbaRfP1Event *e)
{
    const char *type;

    if (!e || !obs->p1_stream_trace_left)
        return;
    switch (e->type) {
    case COBBA_RF_P1_PAGE: type = "PAGE"; break;
    case COBBA_RF_P1_RACH: type = "RACH"; break;
    case COBBA_RF_P1_AGCH: type = "AGCH"; break;
    case COBBA_RF_P1_ASSIGNMENT: type = "ASSIGNMENT"; break;
    case COBBA_RF_P1_UL_BLOCK: type = "UL"; break;
    case COBBA_RF_P1_UA: type = "UA"; break;
    case COBBA_RF_P1_FACCH_DL: type = "FACCH-DL"; break;
    case COBBA_RF_P1_TRAFFIC_SVC: type = "TRAFFIC-SVC"; break;
    case COBBA_RF_P1_SACCH_DL: type = "SACCH-DL"; break;
    default: type = "UNKNOWN"; break;
    }
    --obs->p1_stream_trace_left;
    if (e->type == COBBA_RF_P1_ASSIGNMENT ||
        e->type == COBBA_RF_P1_UL_BLOCK) {
        fprintf(stderr,
                "[rf] P1-STREAM type=%s seq=%llu valid=%u decoded=%u "
                "block_fn=%u delivery_fn=%u qs=%llu page_cur=%llu rach_cur=%llu "
                "rach_decoded=%llu agch_cur=%llu ua_cur=%llu facch_ua_cur=%llu "
                "gen=%u cfg=%u native=%u arfcn=%u bsic=%u channel_type=%u "
                "tn=%u subslot=%u tsc=%u assignment_valid=%u config_valid=%u "
                "native_config_valid=%u arfcn_valid=%u bsic_valid=%u "
                "channel_type_valid=%u tn_valid=%u subslot_valid=%u tsc_valid=%u\n",
                type, (unsigned long long)e->sequence, e->valid, e->decoded,
                e->block_fn, e->delivery_fn, (unsigned long long)e->timing_qs,
                (unsigned long long)radio->p1_stream.page,
                (unsigned long long)radio->p1_stream.rach,
                (unsigned long long)bts->rach.decoded_seq,
                (unsigned long long)radio->p1_stream.agch,
                (unsigned long long)radio->p1_stream.ua,
                (unsigned long long)radio->p1_stream.facch_ua,
                e->assignment_generation, e->config_epoch,
                e->native_config_epoch, e->arfcn, e->bsic, e->channel_type,
                e->tn, e->subslot, e->tsc, e->assignment_valid,
                e->config_valid, e->native_config_valid, e->arfcn_valid,
                e->bsic_valid, e->channel_type_valid, e->tn_valid,
                e->subslot_valid, e->tsc_valid);
        if (e->type == COBBA_RF_P1_UL_BLOCK) {
            fprintf(stderr, "[rf] P1-UL-L2 seq=%llu l2=",
                    (unsigned long long)e->sequence);
            for (unsigned i = 0; i < sizeof e->ul.l2; ++i)
                fprintf(stderr, "%s%02X", i ? " " : "", e->ul.l2[i]);
            fputc('\n', stderr);
        }
    } else {
        fprintf(stderr,
                "[rf] P1-STREAM type=%s seq=%llu valid=%u decoded=%u "
                "block_fn=%u delivery_fn=%u qs=%llu page_cur=%llu rach_cur=%llu "
                "rach_decoded=%llu agch_cur=%llu ua_cur=%llu facch_ua_cur=%llu "
                "gen=%u cfg=%u native=%u\n",
                type, (unsigned long long)e->sequence, e->valid, e->decoded,
                e->block_fn, e->delivery_fn, (unsigned long long)e->timing_qs,
                (unsigned long long)radio->p1_stream.page,
                (unsigned long long)radio->p1_stream.rach,
                (unsigned long long)bts->rach.decoded_seq,
                (unsigned long long)radio->p1_stream.agch,
                (unsigned long long)radio->p1_stream.ua,
                (unsigned long long)radio->p1_stream.facch_ua,
                e->assignment_generation, e->config_epoch,
                e->native_config_epoch);
    }
}

void cobba_rf_p1_stream_reset(CobbaRadio *radio)
{
    uint64_t page = radio->p1_stream.page;
    uint64_t rach = radio->p1_stream.rach;
    uint64_t agch = radio->p1_stream.agch;
    uint64_t facch_ua = radio->p1_stream.facch_ua;
    uint64_t ua = radio->p1_stream.ua;
    uint64_t ul = radio->p1_stream.ul;
    uint64_t emit_seq = radio->p1_stream.emit_seq;
    uint64_t traffic_svc = radio->p1_stream.traffic_svc;
    uint64_t sacch_dl = radio->p1_stream.sacch_dl;
    uint64_t page_done_dropped_seen =
        radio->p1_stream.page_done_dropped_seen;
    uint64_t agch_done_dropped_seen =
        radio->p1_stream.agch_done_dropped_seen;
    uint64_t facch_done_dropped_seen =
        radio->p1_stream.facch_done_dropped_seen;

    memset(&radio->p1_stream, 0, sizeof radio->p1_stream);
    radio->p1_stream.page = page;
    radio->p1_stream.rach = rach;
    radio->p1_stream.agch = agch;
    radio->p1_stream.facch_ua = facch_ua;
    radio->p1_stream.ua = ua;
    radio->p1_stream.ul = ul;
    radio->p1_stream.emit_seq = emit_seq;
    radio->p1_stream.traffic_svc = traffic_svc;
    radio->p1_stream.sacch_dl = sacch_dl;
    radio->p1_stream.page_done_dropped_seen = page_done_dropped_seen;
    radio->p1_stream.agch_done_dropped_seen = agch_done_dropped_seen;
    radio->p1_stream.facch_done_dropped_seen = facch_done_dropped_seen;
    rf_p1_ul_queue_reset(radio);
    rf_p1_generation_bump(radio);
}

static void rf_p1_completion_queue_discard(unsigned *head, unsigned *count)
{
    *head = (*head + *count) % GSM_BTS_DONE_RING_CAPACITY;
    *count = 0u;
}

void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) {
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
    GsmBtsPage page;
    GsmBtsRach rach;
    GsmBtsAgch agch;
    GsmBtsUa ua;
    GsmBtsFacchDl facch;
    GsmBtsSacchDl sacch;
    GsmBtsRxAssignment assignment;

    /* This is deliberately a consumer-only barrier.  Read the immutable
     * ledger snapshots through their public accessors, then advance only the
     * stream's exactly-once cursors.  In particular, do not call any service
     * routine or alter the BTS/master cursor here. */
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
    cobba_rf_page_ledger(&cobba_owner, &page);
    CobbaRfOwner cobba_owner2 = *o;
    cobba_owner2.bts = bts;
    cobba_owner2.radio = radio;
    cobba_owner2.handset = handset;
    cobba_owner2.observer = obs;
    cobba_owner2.bts_on = bts_on;
    cobba_owner2.bts_phase_qs = bts_phase_qs;
    cobba_owner2.ctsi_oracle = ctsi_oracle;
    cobba_owner2.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner2.log_on = log_on;
    cobba_owner2.lcg = lcg;
    cobba_rf_rach_ledger(&cobba_owner2, &rach);
    CobbaRfOwner cobba_owner3 = *o;
    cobba_owner3.bts = bts;
    cobba_owner3.radio = radio;
    cobba_owner3.handset = handset;
    cobba_owner3.observer = obs;
    cobba_owner3.bts_on = bts_on;
    cobba_owner3.bts_phase_qs = bts_phase_qs;
    cobba_owner3.ctsi_oracle = ctsi_oracle;
    cobba_owner3.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner3.log_on = log_on;
    cobba_owner3.lcg = lcg;
    cobba_rf_agch_ledger(&cobba_owner3, &agch);
    CobbaRfOwner cobba_owner4 = *o;
    cobba_owner4.bts = bts;
    cobba_owner4.radio = radio;
    cobba_owner4.handset = handset;
    cobba_owner4.observer = obs;
    cobba_owner4.bts_on = bts_on;
    cobba_owner4.bts_phase_qs = bts_phase_qs;
    cobba_owner4.ctsi_oracle = ctsi_oracle;
    cobba_owner4.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner4.log_on = log_on;
    cobba_owner4.lcg = lcg;
    cobba_rf_ua_ledger(&cobba_owner4, &ua);
    CobbaRfOwner cobba_owner5 = *o;
    cobba_owner5.bts = bts;
    cobba_owner5.radio = radio;
    cobba_owner5.handset = handset;
    cobba_owner5.observer = obs;
    cobba_owner5.bts_on = bts_on;
    cobba_owner5.bts_phase_qs = bts_phase_qs;
    cobba_owner5.ctsi_oracle = ctsi_oracle;
    cobba_owner5.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner5.log_on = log_on;
    cobba_owner5.lcg = lcg;
    cobba_rf_facch_dl_ledger(&cobba_owner5, &facch);
    CobbaRfOwner cobba_owner6 = *o;
    cobba_owner6.bts = bts;
    cobba_owner6.radio = radio;
    cobba_owner6.handset = handset;
    cobba_owner6.observer = obs;
    cobba_owner6.bts_on = bts_on;
    cobba_owner6.bts_phase_qs = bts_phase_qs;
    cobba_owner6.ctsi_oracle = ctsi_oracle;
    cobba_owner6.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner6.log_on = log_on;
    cobba_owner6.lcg = lcg;
    cobba_owner6.bts_locked = &(bts_locked);
    cobba_rf_sacch_dl_ledger(&cobba_owner6, &sacch);
    CobbaRfOwner cobba_owner7 = *o;
    cobba_owner7.bts = bts;
    cobba_owner7.radio = radio;
    cobba_owner7.handset = handset;
    cobba_owner7.observer = obs;
    cobba_owner7.bts_on = bts_on;
    cobba_owner7.bts_phase_qs = bts_phase_qs;
    cobba_owner7.ctsi_oracle = ctsi_oracle;
    cobba_owner7.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner7.log_on = log_on;
    cobba_owner7.lcg = lcg;
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner7, &assignment);

    radio->p1_stream.page = page.seq;
    radio->p1_stream.rach = rach.decoded_seq;
    radio->p1_stream.agch = agch.seq;
    radio->p1_stream.ua = ua.seq;
    radio->p1_stream.facch_ua = facch.delivered;
    radio->p1_stream.sacch_dl = sacch.delivered;
    radio->p1_stream.assignment_generation =
        rf_p1_assignment_active(bts, &assignment)
            ? assignment.generation : 0u;
    radio->p1_stream.assignment_native_config_epoch = 0u;
    radio->p1_stream.target_pending = 0u;
    radio->p1_stream.target_generation_announced = 0u;
    memset(&radio->p1_stream.target_stamp, 0,
           sizeof radio->p1_stream.target_stamp);
    memset(&radio->p1_stream.target_block, 0,
           sizeof radio->p1_stream.target_block);
    /* A provisioning barrier deliberately drops physical UL records and
     * immutable completed blocks captured before the consumer became ready.
     * Acknowledge producer queue loss here so this explicit boundary is
     * recoverable without changing the ledger records themselves. */
    rf_p1_ul_queue_reset(radio);
    rf_p1_completion_queue_discard(&bts->page_done_head,
                                   &bts->page_done_count);
    rf_p1_completion_queue_discard(&bts->agch_done_head,
                                   &bts->agch_done_count);
    rf_p1_completion_queue_discard(&bts->facch_done_head,
                                   &bts->facch_done_count);
    radio->p1_stream.page_done_dropped_seen = bts->page_done_dropped;
    radio->p1_stream.agch_done_dropped_seen = bts->agch_done_dropped;
    radio->p1_stream.facch_done_dropped_seen = bts->facch_done_dropped;
    radio->p1_stream.poisoned = 0;
    rf_p1_generation_bump(radio);
}

static void p1_assignment_fields(CobbaRfP1Event *e,
                                  const GsmBtsRxAssignment *a)
{
    e->assignment_generation = a->generation;
    e->config_epoch = a->config_epoch;
    e->native_config_epoch = 0u;
    e->assignment_valid = a->valid; e->config_valid = a->config_frozen;
    e->native_config_valid = 0u;
    e->arfcn = a->arfcn; e->bsic = a->bsic; e->channel_type = a->channel_type;
    e->tn = a->tn; e->subslot = a->subslot; e->tsc = a->tsc;
    e->arfcn_valid = a->arfcn != 0u; e->bsic_valid = a->bsic < 64u;
    e->channel_type_valid = a->channel_type != 0u;
    e->tn_valid = a->tn < 8u; e->subslot_valid = a->subslot < 8u;
    e->tsc_valid = a->tsc < 8u;
}

/* Convert the immutable GSM block identity carried by a P1 event into the
 * physical quarter-symbol at which its first normal burst starts.  Keep this
 * conversion local to the event stream: `block_fn` is an absolute GSM frame
 * number and `tn` is the frozen tuple field, so neither the mutable host RF
 * cursor nor a diagnostic RPF override can retime the reported observation.
 * Invalid identities fail closed and leave the caller's zeroed timing field
 * untouched. */
static int p1_physical_start_qs(uint32_t block_fn, uint8_t tn,
                                uint64_t *timing_qs)
{
    const uint64_t frame_qs = 5000u;
    const uint64_t slot_qs = RF_SLOT_QS;
    uint64_t frame_start;

    if (!timing_qs || block_fn >= GSM_UA_FN_MODULUS || tn >= 8u)
        return 0;
    if ((uint64_t)block_fn > UINT64_MAX / frame_qs)
        return 0;
    frame_start = (uint64_t)block_fn * frame_qs;
    if ((uint64_t)tn > (UINT64_MAX - frame_start) / slot_qs)
        return 0;
    *timing_qs = frame_start + (uint64_t)tn * slot_qs;
    return 1;
}

static int rf_p1_target_stamp_valid(
    GsmBtsState *bts, const GsmBtsRxAssignment *serving,
    const CobbaRfTxTargetStamp *stamp, GsmBtsRxAssignment *target)
{
    unsigned reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;

    if (!bts || !target || !rf_p1_assignment_active(bts, serving) ||
        serving->channel_type == 1u || !stamp || !stamp->valid ||
        stamp->channel_type != 1u || stamp->subslot != 0u ||
        stamp->tn >= 8u || stamp->tsc >= 8u || !stamp->arfcn ||
        stamp->arfcn > 1023u || stamp->bsic >= 64u ||
        !stamp->logical_channel ||
        !stamp->serving_generation || !stamp->serving_config_epoch ||
        stamp->logical_channel != (uint8_t)(0xc0u | stamp->tn) ||
        stamp->serving_generation != serving->generation ||
        stamp->serving_config_epoch != serving->config_epoch ||
        stamp->native_config_epoch != serving->native_config_epoch ||
        !stamp->source_seq || !stamp->transaction_seq ||
        !rf_traffic_assignment_match(
            &bts->traffic_assignment, serving, bts->epoch,
            stamp->logical_channel, stamp->channel_type, stamp->tn,
            stamp->arfcn, stamp->native_config_epoch, target, &reason))
        return 0;
    return target->channel_type == stamp->channel_type &&
           target->tn == stamp->tn && target->subslot == stamp->subslot &&
           target->tsc == stamp->tsc && target->arfcn == stamp->arfcn &&
           target->bsic == stamp->bsic && target->source_seq == stamp->source_seq &&
           target->transaction_seq == stamp->transaction_seq;
}

static int rf_p1_target_stamp_equal(const CobbaRfTxTargetStamp *a,
                                    const CobbaRfTxTargetStamp *b)
{
    return a && b && a->valid == b->valid &&
           a->channel_type == b->channel_type && a->tn == b->tn &&
           a->subslot == b->subslot && a->tsc == b->tsc &&
           a->bsic == b->bsic && a->logical_channel == b->logical_channel &&
           a->arfcn == b->arfcn &&
           a->serving_generation == b->serving_generation &&
           a->serving_config_epoch == b->serving_config_epoch &&
           a->native_config_epoch == b->native_config_epoch &&
           a->source_seq == b->source_seq &&
           a->transaction_seq == b->transaction_seq;
}

static int rf_p1_target_block_identity_valid(
    GsmBtsState *bts, const GsmBtsRxAssignment *serving,
    const GsmUlBlock *block, const CobbaRfTxTargetStamp *stamp)
{
    GsmBtsRxAssignment target;

    return block && stamp && block->decode_result == GSM_UL_DECODE_OK &&
           block->meta.cfg_epoch == stamp->serving_generation &&
           block->meta.source_seq &&
           block->meta.arfcn == stamp->arfcn &&
           block->meta.bsic == stamp->bsic && block->meta.tn == stamp->tn &&
           block->meta.subslot == stamp->subslot &&
           block->meta.tsc == stamp->tsc && block->lane_mask == 0xFFu &&
           block->lapdm.sapi == 0u &&
           rf_p1_target_stamp_valid(bts, serving, stamp, &target);
}

static int rf_p1_target_block_valid(
    GsmBtsState *bts, const GsmBtsRxAssignment *serving,
    const GsmUlBlock *block, const CobbaRfTxTargetStamp *stamp,
    int link_established)
{
    if (!rf_p1_target_block_identity_valid(bts, serving, block, stamp))
        return 0;
    if (!link_established)
        return block->lapdm.kind == GSM_UL_LAPDM_SABM &&
               gsm_ua_sabm_valid(block->l2);
    /* Once the physical SABM crossed P1, preserve every decoded SAPI-0
     * LAPDm block under the same cookie.  The L3 adapter owns message-order
     * policy (in particular the exact Assignment Complete predicate). */
    return block->lapdm.kind != GSM_UL_LAPDM_UNKNOWN &&
           block->lapdm.kind != GSM_UL_LAPDM_FILL;
}

static int rf_p1_target_done_valid(
    GsmBtsState *bts, const GsmBtsRxAssignment *serving,
    const GsmBtsFacchDl *done, const CobbaRfTxTargetStamp *stamp)
{
    GsmBtsRxAssignment target;

    if (!bts || !done || !(done->provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) ||
        done->source != COBBA_RF_FACCH_DL_SOURCE_UA ||
        !bts->traffic_assignment.target_generation ||
        !rf_p1_target_stamp_valid(bts, serving, stamp, &target))
        return 0;
    return done->assignment_generation == stamp->serving_generation &&
           done->cfg_epoch == stamp->serving_config_epoch &&
           done->native_config_epoch == stamp->native_config_epoch &&
           done->arfcn == stamp->arfcn && done->bsic == stamp->bsic &&
           done->channel_type == stamp->channel_type &&
           done->tn == stamp->tn && done->subslot == stamp->subslot &&
           done->tsc == stamp->tsc && done->source_seq == stamp->source_seq &&
           done->transaction_seq == stamp->transaction_seq;
}

static void rf_p1_target_assignment_event(
    CobbaRfP1Event *out, const GsmUlBlock *block,
    const CobbaRfTxTargetStamp *stamp, uint32_t target_generation)
{
    out->type = COBBA_RF_P1_ASSIGNMENT;
    out->sequence = 0u;
    out->valid = 1u;
    out->assignment_generation = stamp->serving_generation;
    out->target_generation = target_generation;
    out->config_epoch = stamp->serving_config_epoch;
    out->native_config_epoch = stamp->native_config_epoch;
    out->assignment_valid = 1u;
    out->config_valid = 1u;
    out->native_config_valid = 0u;
    out->arfcn = stamp->arfcn;
    out->bsic = stamp->bsic;
    out->channel_type = stamp->channel_type;
    out->tn = stamp->tn;
    out->subslot = stamp->subslot;
    out->tsc = stamp->tsc;
    out->arfcn_valid = 1u;
    out->bsic_valid = 1u;
    out->channel_type_valid = 1u;
    out->tn_valid = 1u;
    out->subslot_valid = 1u;
    out->tsc_valid = 1u;
    out->source_seq = stamp->source_seq;
    out->transaction_seq = stamp->transaction_seq;
    out->block_fn = block->meta.block_fn;
    out->delivery_fn = block->meta.block_fn;
    (void)p1_physical_start_qs(out->block_fn, out->tn, &out->timing_qs);
}

static void rf_p1_target_ul_event(CobbaRfP1Event *out,
                                  const GsmUlBlock *block,
                                  const CobbaRfTxTargetStamp *stamp,
                                  uint32_t target_generation)
{
    out->type = COBBA_RF_P1_UL_BLOCK;
    out->sequence = 0u;
    out->valid = 1u;
    out->decoded = 1u;
    out->assignment_generation = stamp->serving_generation;
    out->target_generation = target_generation;
    out->config_epoch = stamp->serving_config_epoch;
    out->native_config_epoch = stamp->native_config_epoch;
    out->assignment_valid = 1u;
    out->config_valid = 1u;
    out->native_config_valid = 0u;
    out->arfcn = stamp->arfcn;
    out->bsic = stamp->bsic;
    out->channel_type = stamp->channel_type;
    out->tn = stamp->tn;
    out->subslot = stamp->subslot;
    out->tsc = stamp->tsc;
    out->arfcn_valid = 1u;
    out->bsic_valid = 1u;
    out->channel_type_valid = 1u;
    out->tn_valid = 1u;
    out->subslot_valid = 1u;
    out->tsc_valid = 1u;
    out->source_seq = stamp->source_seq;
    out->transaction_seq = stamp->transaction_seq;
    out->ul = *block;
    /* The target collector's physical generation identifies the P39 block;
     * the P1 contract uses the delivered BTS cookie for this target pair. */
    out->ul.meta.cfg_epoch = stamp->serving_generation;
    out->ul.meta.source_seq = stamp->source_seq;
    out->block_fn = out->ul.meta.block_fn;
    out->delivery_fn = out->ul.meta.block_fn;
    (void)p1_physical_start_qs(out->block_fn, out->tn, &out->timing_qs);
}

static int rf_p1_target_arm(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    int bts_locked)
{
    GsmUlBlock block;
    CobbaRfTxTargetStamp stamp;
    GsmBtsRxAssignment serving;
    GsmBtsRxAssignment target;
    unsigned reason;

    while (cobba_rf_tx_target_take_block(radio, &block, &stamp) == 1) {
        /* A producer-side clear can retire a target without reaching the P1
         * consumer.  Do not let the old SABM cursor classify the first block
         * of a different cookie as a post-link block. */
        if (radio->p1_stream.target_generation_announced ==
                RF_P1_TARGET_LINK_ESTABLISHED &&
            !rf_p1_target_stamp_equal(&radio->p1_stream.target_stamp,
                                      &stamp)) {
            radio->p1_stream.target_generation_announced = 0u;
            memset(&radio->p1_stream.target_stamp, 0,
                   sizeof radio->p1_stream.target_stamp);
        }
        int link_established =
            radio->p1_stream.target_generation_announced ==
            RF_P1_TARGET_LINK_ESTABLISHED;
        CobbaRfOwner cobba_owner = { 0 };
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
        if (cobba_rf_bts_rx_assignment_state(&cobba_owner, &serving) <= 0 ||
            !rf_p1_target_block_valid(bts, &serving, &block, &stamp,
                                      link_established)) {
            if (mo_tch_diag_on())
                fprintf(stderr,
                        "[motch-tgt] SKIP-valid fn=%u kind=%u link_est=%d "
                        "l2=%02X%02X%02X\n",
                        block.meta.block_fn, block.lapdm.kind,
                        link_established,
                        block.l2[0], block.l2[1], block.l2[2]);
            continue;
        }
        reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;
        if (!rf_traffic_assignment_match(
                &bts->traffic_assignment, &serving, bts->epoch,
                stamp.logical_channel, stamp.channel_type, stamp.tn,
                stamp.arfcn, stamp.native_config_epoch, &target, &reason) ||
            !rf_traffic_assignment_target_generation(
                &bts->traffic_assignment, &serving, &target,
                &bts->traffic_assignment.target_generation)) {
            if (mo_tch_diag_on())
                fprintf(stderr,
                        "[motch-tgt] SKIP-match fn=%u reason=%u arfcn=%u "
                        "tn=%u tsc=%u serv_gen=%u\n",
                        block.meta.block_fn, reason, stamp.arfcn,
                        stamp.tn, stamp.tsc, stamp.serving_generation);
            continue;
        }
        radio->p1_stream.target_block = block;
        radio->p1_stream.target_stamp = stamp;
        radio->p1_stream.target_pending = 1u;
        if (mo_tch_diag_on())
            fprintf(stderr,
                    "[motch-tgt] ARM fn=%u tgt_gen=%u kind=%u l2=%02X%02X%02X "
                    "arfcn=%u tn=%u tsc=%u serv_gen=%u cfg_epoch=%u "
                    "src=%llu txn=%llu link_est=%d\n",
                    block.meta.block_fn,
                    bts->traffic_assignment.target_generation,
                    block.lapdm.kind,
                    block.l2[0], block.l2[1], block.l2[2],
                    stamp.arfcn, stamp.tn, stamp.tsc,
                    stamp.serving_generation, stamp.serving_config_epoch,
                    (unsigned long long)stamp.source_seq,
                    (unsigned long long)stamp.transaction_seq,
                    link_established);
        return 1;
    }
    return 0;
}

static int rf_p1_target_pending_event(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    CobbaRfP1Event *out)
{
    GsmBtsRxAssignment serving;
    int link_established =
        radio->p1_stream.target_generation_announced ==
        RF_P1_TARGET_LINK_ESTABLISHED;

    CobbaRfOwner cobba_owner = { 0 };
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
    if (cobba_rf_bts_rx_assignment_state(&cobba_owner, &serving) <= 0 ||
        !rf_p1_target_block_valid(
            bts, &serving, &radio->p1_stream.target_block,
            &radio->p1_stream.target_stamp, link_established))
        return 0;
    rf_p1_target_ul_event(out, &radio->p1_stream.target_block,
                          &radio->p1_stream.target_stamp,
                          bts->traffic_assignment.target_generation);
    radio->p1_stream.target_pending = 0u;
    if (!link_established)
        radio->p1_stream.target_generation_announced =
            RF_P1_TARGET_LINK_ESTABLISHED;
    if (mo_tch_diag_on())
        fprintf(stderr,
                "[motch-tgt] EMIT-UL fn=%u tgt_gen=%u kind=%u "
                "l2=%02X%02X%02X\n",
                out->block_fn, bts->traffic_assignment.target_generation,
                out->ul.lapdm.kind,
                out->ul.l2[0], out->ul.l2[1], out->ul.l2[2]);
    return 1;
}

static __attribute__((noinline)) int
rf_p1_stream_pop_ready(CobbaRfOwner *o, CobbaRfP1Event *out,
                       const GsmBtsSacchDl *publication, int out_zeroed)
{
    /* Capture the post-service ledger before any other ledger calls. */
    const GsmBtsSacchDl sacch = *publication;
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
    GsmBtsRach rach;
    GsmBtsUa ua;
    GsmBtsFacchDl facch;
    GsmBtsRxAssignment assignment;
    int ua_assignment_match;
    int ua_assignment_seen;
    int ua_channel_valid;
    int facch_assignment_match;
    int facch_assignment_seen;
    int facch_channel_valid;
    /* First legacy emit below (entry memset used to cover all of these). */
    if (!out_zeroed) memset(out, 0, sizeof *out);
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
    cobba_rf_rach_ledger(&cobba_owner, &rach);
    CobbaRfOwner cobba_owner2 = *o;
    cobba_owner2.bts = bts;
    cobba_owner2.radio = radio;
    cobba_owner2.handset = handset;
    cobba_owner2.observer = obs;
    cobba_owner2.bts_on = bts_on;
    cobba_owner2.bts_phase_qs = bts_phase_qs;
    cobba_owner2.ctsi_oracle = ctsi_oracle;
    cobba_owner2.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner2.log_on = log_on;
    cobba_owner2.lcg = lcg;
    cobba_rf_ua_ledger(&cobba_owner2, &ua);
    CobbaRfOwner cobba_owner3 = *o;
    cobba_owner3.bts = bts;
    cobba_owner3.radio = radio;
    cobba_owner3.handset = handset;
    cobba_owner3.observer = obs;
    cobba_owner3.bts_on = bts_on;
    cobba_owner3.bts_phase_qs = bts_phase_qs;
    cobba_owner3.ctsi_oracle = ctsi_oracle;
    cobba_owner3.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner3.log_on = log_on;
    cobba_owner3.lcg = lcg;
    cobba_rf_facch_dl_ledger(&cobba_owner3, &facch);
    CobbaRfOwner cobba_owner5 = *o;
    cobba_owner5.bts = bts;
    cobba_owner5.radio = radio;
    cobba_owner5.handset = handset;
    cobba_owner5.observer = obs;
    cobba_owner5.bts_on = bts_on;
    cobba_owner5.bts_phase_qs = bts_phase_qs;
    cobba_owner5.ctsi_oracle = ctsi_oracle;
    cobba_owner5.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner5.log_on = log_on;
    cobba_owner5.lcg = lcg;
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner5, &assignment);
    /* Keep P1 class priority while reading completions from their own queues. */
    if (bts->page_done_count) {
        GsmBtsPage *done = &bts->page_done_ring[bts->page_done_head];
        radio->p1_stream.page = done->seq;
        bts->page_done_head = (bts->page_done_head + 1u) %
                              GSM_BTS_DONE_RING_CAPACITY;
        --bts->page_done_count;
        out->type = COBBA_RF_P1_PAGE;
        out->sequence = ++radio->p1_stream.emit_seq;
        out->valid = done->cfg_epoch != 0u;
        out->config_epoch = done->cfg_epoch;
        out->block_fn = done->block_fn;
        out->delivery_fn = done->block_fn;
        out->timing_qs = done->block_start_qs;
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (rach.decoded && rach.decoded_seq != radio->p1_stream.rach) {
        radio->p1_stream.rach = rach.decoded_seq; out->type = COBBA_RF_P1_RACH;
        out->sequence = ++radio->p1_stream.emit_seq; out->decoded = rach.decode_result == GSM_RACH_DECODE_OK;
        out->valid = out->decoded && rach.decoded_bsic == rach.serving_bsic;
        out->block_fn = rach.decoded_fn; out->timing_qs = rach.air_start_qs;
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (bts->agch_done_count) {
        GsmBtsAgch *done = &bts->agch_done_ring[bts->agch_done_head];
        radio->p1_stream.agch = done->seq;
        bts->agch_done_head = (bts->agch_done_head + 1u) %
                              GSM_BTS_DONE_RING_CAPACITY;
        --bts->agch_done_count;
        out->type = COBBA_RF_P1_AGCH;
        out->sequence = ++radio->p1_stream.emit_seq;
        out->valid = done->cfg_epoch != 0u;
        out->config_epoch = done->cfg_epoch;
        out->block_fn = done->block_fn;
        out->delivery_fn = done->delivery_fn;
        out->timing_qs = done->block_start_qs;
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (rf_p1_assignment_active(bts, &assignment) &&
        assignment.generation != radio->p1_stream.assignment_generation) {
        radio->p1_stream.assignment_generation = assignment.generation;
        radio->p1_stream.assignment_native_config_epoch = 0u;
        out->type = COBBA_RF_P1_ASSIGNMENT; out->sequence = ++radio->p1_stream.emit_seq;
        p1_assignment_fields(out, &assignment);
        out->valid = out->assignment_valid && out->config_valid &&
                     out->arfcn_valid && out->bsic_valid &&
                     out->channel_type_valid && out->tn_valid && out->subslot_valid && out->tsc_valid;
        out->block_fn = assignment.block_fn; out->delivery_fn = assignment.delivery_fn;
        (void)p1_physical_start_qs(out->block_fn, out->tn, &out->timing_qs);
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (radio->p1_ul_queue.count) {
        CobbaRfP1UlRecord *record = &radio->p1_ul_queue.records[radio->p1_ul_queue.head];
        /* Fail closed on an assignment epoch/rephase change.  Never expose a
         * block captured under a stale tuple, and poison the bounded stream
         * so repeated polling cannot reinterpret it. */
        if (!rf_p1_assignment_active(bts, &assignment) ||
            !rf_p1_ul_identity_valid(radio, &record->block, &assignment) ||
            record->assignment.generation != assignment.generation ||
            record->assignment.config_epoch != assignment.config_epoch ||
            record->assignment.source_seq != assignment.source_seq ||
            record->assignment.transaction_seq != assignment.transaction_seq) {
            rf_p1_ul_queue_reset(radio);
            radio->p1_ul_queue.poisoned = 1;
            return 0;
        }
        *out = (CobbaRfP1Event){0};
        out->type = COBBA_RF_P1_UL_BLOCK;
        out->sequence = ++radio->p1_stream.emit_seq;
        out->ul = record->block;
        out->decoded = 1;
        out->valid = 1;
        p1_assignment_fields(out, &record->assignment);
        out->block_fn = record->block.meta.block_fn;
        (void)p1_physical_start_qs(out->block_fn, out->tn, &out->timing_qs);
        radio->p1_ul_queue.head = (radio->p1_ul_queue.head + 1u) % COBBA_RF_P1_UL_QUEUE;
        --radio->p1_ul_queue.count;
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (bts->facch_done_count) {
        GsmBtsFacchDl *done =
            &bts->facch_done_ring[bts->facch_done_head];
        /* The target bit is reserved on FACCH-UA.  Legacy CALL provenance
         * values may use the high bit and remain on the old completion path. */
        int target_done =
            (done->provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u &&
            done->source == COBBA_RF_FACCH_DL_SOURCE_UA;
        bts->facch_done_head = (bts->facch_done_head + 1u) %
                               GSM_BTS_DONE_RING_CAPACITY;
        --bts->facch_done_count;
        if (target_done &&
            !rf_p1_target_done_valid(bts, &assignment, done,
                                     &radio->p1_stream.target_stamp))
            return 0;
        radio->p1_stream.facch_ua = done->delivered;
        out->type = done->source == COBBA_RF_FACCH_DL_SOURCE_CALL
                      ? COBBA_RF_P1_FACCH_DL : COBBA_RF_P1_UA;
        out->sequence = ++radio->p1_stream.emit_seq;
        out->target_generation = target_done
            ? bts->traffic_assignment.target_generation : 0u;
        out->assignment_generation = done->assignment_generation;
        out->config_epoch = done->cfg_epoch;
        out->native_config_epoch = done->native_config_epoch;
        out->assignment_valid = 1u; out->config_valid = 1u;
        out->native_config_valid = 1u;
        out->arfcn = done->arfcn; out->bsic = done->bsic;
        out->channel_type = done->channel_type; out->tn = done->tn;
        out->subslot = done->subslot; out->tsc = done->tsc;
        out->arfcn_valid = 1u; out->bsic_valid = 1u;
        out->channel_type_valid = 1u;
        out->tn_valid = 1u; out->subslot_valid = 1u; out->tsc_valid = 1u;
        out->valid = 1u;
        out->block_fn = done->block_fn;
        out->delivery_fn = done->delivery_fn;
        out->timing_qs = done->block_start_qs;
        /* The completion ring exists specifically so a rotated successor
         * cannot relabel its predecessor.  Publish the predecessor's full
         * immutable endpoint identity, not just its L2 bytes. */
        out->ul.meta.block_fn = done->uplink_block_fn;
        out->ul.meta.cfg_epoch = target_done ? done->assignment_generation
                                             : done->cfg_epoch;
        out->ul.meta.source_seq = done->source_seq;
        out->ul.meta.arfcn = done->arfcn;
        out->ul.meta.bsic = done->bsic;
        out->ul.meta.tn = done->tn;
        out->ul.meta.subslot = done->subslot;
        out->ul.meta.tsc = done->tsc;
        memcpy(out->ul.l2, done->l2, sizeof out->ul.l2);
        if (target_done) {
            out->source_seq = done->source_seq;
            out->transaction_seq = done->transaction_seq;
        }
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if ((facch.source == COBBA_RF_FACCH_DL_SOURCE_UA ||
         facch.source == COBBA_RF_FACCH_DL_SOURCE_CALL) &&
        facch.delivered != radio->p1_stream.facch_ua &&
        !facch.pending && !facch.air_pending) {
        radio->p1_stream.facch_ua = facch.delivered;
        out->type = facch.source == COBBA_RF_FACCH_DL_SOURCE_UA
                      ? COBBA_RF_P1_UA : COBBA_RF_P1_FACCH_DL;
        out->sequence = ++radio->p1_stream.emit_seq;
        facch_channel_valid = rf_p1_assignment_active(bts, &assignment) &&
                              assignment.channel_type == 1u &&
                              assignment.subslot == 0u &&
                              assignment.subslot == 0u;
        facch_assignment_match = facch_channel_valid &&
                                 facch.assignment_generation != 0u &&
                                 facch.cfg_epoch != 0u &&
                                 assignment.generation ==
                                     facch.assignment_generation &&
                                 assignment.config_epoch == facch.cfg_epoch &&
                                 facch.source_seq != 0u &&
                                 assignment.arfcn == facch.arfcn &&
                                 assignment.bsic == facch.bsic &&
                                 assignment.channel_type ==
                                     facch.channel_type &&
                                 assignment.tn == facch.tn &&
                                 assignment.subslot == facch.subslot &&
                                 assignment.tsc == facch.tsc;
        facch_assignment_seen = facch_assignment_match &&
                                assignment.generation ==
                                    radio->p1_stream.assignment_generation;
        out->assignment_generation = facch.assignment_generation;
        out->config_epoch = facch.cfg_epoch;
        out->native_config_epoch = 0u;
        out->assignment_valid = facch_assignment_match && assignment.valid;
        out->config_valid = facch_assignment_match &&
                            assignment.config_frozen;
        out->native_config_valid = 0u;
        out->arfcn = assignment.arfcn;
        out->bsic = assignment.bsic;
        out->channel_type = assignment.channel_type;
        out->tn = assignment.tn;
        out->subslot = assignment.subslot;
        out->tsc = assignment.tsc;
        out->arfcn_valid = facch_assignment_match;
        out->bsic_valid = facch_assignment_match;
        out->channel_type_valid = facch_assignment_match &&
                                  facch_channel_valid;
        out->tn_valid = facch_assignment_match && assignment.tn < 8u;
        out->subslot_valid = facch_assignment_match &&
                             assignment.subslot == 0u;
        out->tsc_valid = facch_assignment_match && assignment.tsc < 8u;
        out->valid = facch.cfg_epoch != 0u &&
                     facch.assignment_generation != 0u &&
                     facch_assignment_seen && out->assignment_valid &&
                     out->config_valid &&
                     out->arfcn_valid && out->bsic_valid &&
                     out->channel_type_valid && out->tn_valid &&
                     out->subslot_valid && out->tsc_valid;
        out->block_fn = facch.block_fn;
        out->delivery_fn = facch.delivery_fn;
        out->timing_qs = facch.block_start_qs;
        out->ul.meta.block_fn = facch.block_fn;
        out->ul.meta.cfg_epoch = facch.assignment_generation;
        out->ul.meta.source_seq = facch.source_seq;
        out->ul.meta.arfcn = facch.arfcn;
        out->ul.meta.bsic = facch.bsic;
        out->ul.meta.tn = facch.tn;
        out->ul.meta.subslot = facch.subslot;
        out->ul.meta.tsc = facch.tsc;
        memcpy(out->ul.l2, facch.l2, sizeof out->ul.l2);
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (ua.delivered && ua.seq != radio->p1_stream.ua) {
        radio->p1_stream.ua = ua.seq; out->type = COBBA_RF_P1_UA; out->sequence = ++radio->p1_stream.emit_seq;
        /* The UA ledger carries an immutable copy of the tuple, but it is
         * only reportable when the live frozen receiver assignment still
         * proves the same transaction/epochs.  Keep every identity gate
         * explicit: a stale UA must never be relabelled with a newer tuple. */
        ua_channel_valid = rf_p1_assignment_active(bts, &assignment) &&
                           assignment.channel_type >= 8u &&
                           assignment.channel_type <= 15u &&
                           assignment.subslot < 8u &&
                           assignment.channel_type ==
                               (uint8_t)(8u + assignment.subslot) &&
                           assignment.tn < 8u && assignment.tsc < 8u &&
                           assignment.arfcn != 0u &&
                           assignment.arfcn <= 1023u &&
                           assignment.bsic < 64u;
        ua_assignment_match = ua_channel_valid &&
                              assignment.generation != 0u &&
                              assignment.config_epoch != 0u &&
                              assignment.generation == ua.assignment_generation &&
                              assignment.config_epoch == ua.cfg_epoch &&
                              assignment.arfcn == ua.arfcn &&
                              assignment.bsic == ua.bsic &&
                              assignment.tn == ua.tn &&
                              assignment.subslot == ua.subslot &&
                              assignment.tsc == ua.tsc;
        ua_assignment_seen = ua_assignment_match &&
                              assignment.generation ==
                                  radio->p1_stream.assignment_generation;

        out->assignment_generation = ua.assignment_generation;
        out->config_epoch = ua.cfg_epoch;
        out->native_config_epoch = 0u;
        out->assignment_valid = ua_assignment_match && assignment.valid;
        out->config_valid = ua_assignment_match && assignment.config_frozen;
        out->native_config_valid = 0u;
        /* Report the actual frozen tuple, never a channel-type alias.  If the
         * assignment gate fails these values remain diagnostic-only and all
         * corresponding validity bits (and the event itself) fail closed. */
        out->arfcn = assignment.arfcn;
        out->bsic = assignment.bsic;
        out->channel_type = assignment.channel_type;
        out->tn = assignment.tn;
        out->subslot = assignment.subslot;
        out->tsc = assignment.tsc;
        out->arfcn_valid = ua_assignment_match;
        out->bsic_valid = ua_assignment_match;
        out->channel_type_valid = ua_assignment_match && ua_channel_valid;
        out->tn_valid = ua_assignment_match && assignment.tn < 8u;
        out->subslot_valid = ua_assignment_match && assignment.subslot < 8u;
        out->tsc_valid = ua_assignment_match && assignment.tsc < 8u;
        out->valid = ua.cfg_epoch != 0u && ua.assignment_generation != 0u &&
                     ua_assignment_seen &&
                     out->assignment_valid && out->config_valid &&
                     out->arfcn_valid &&
                     out->bsic_valid && out->channel_type_valid &&
                     out->tn_valid && out->subslot_valid && out->tsc_valid;
        /* Preserve the BTS-owned immutable timing exactly.  In particular,
         * block_start_qs may carry an absolute FN epoch that cannot be
         * reconstructed from the modulo block_fn alone. */
        out->block_fn = ua.block_fn;
        out->delivery_fn = ua.delivery_fn;
        out->timing_qs = ua.block_start_qs;
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    if (sacch.delivered != radio->p1_stream.sacch_dl &&
        !sacch.pending && !sacch.air_pending) {
        int same = rf_p1_assignment_active(bts, &assignment) &&
                   assignment.channel_type == 1u &&
                   assignment.subslot == 0u &&
                   assignment.generation == sacch.assignment_generation &&
                   assignment.config_epoch == sacch.cfg_epoch &&
                   assignment.arfcn == sacch.arfcn &&
                   assignment.bsic == sacch.bsic &&
                   assignment.tn == sacch.tn &&
                   assignment.tsc == sacch.tsc && sacch.source_seq != 0u;

        radio->p1_stream.sacch_dl = sacch.delivered;
        out->type = COBBA_RF_P1_SACCH_DL;
        out->sequence = ++radio->p1_stream.emit_seq;
        p1_assignment_fields(out, &assignment);
        out->valid = same && sacch.seq != 0u &&
                     out->assignment_valid && out->config_valid;
        out->block_fn = sacch.block_fn;
        out->delivery_fn =
            sacch.burst_fn[COBBA_RF_SACCH_DL_BURSTS - 1u];
        out->timing_qs = sacch.block_start_qs;
        out->ul.meta.block_fn = sacch.uplink_block_fn;
        out->ul.meta.cfg_epoch = sacch.assignment_generation;
        out->ul.meta.source_seq = sacch.source_seq;
        out->ul.meta.arfcn = sacch.arfcn;
        out->ul.meta.bsic = sacch.bsic;
        out->ul.meta.tn = sacch.tn;
        out->ul.meta.subslot = sacch.subslot;
        out->ul.meta.tsc = sacch.tsc;
        memcpy(out->ul.l2, sacch.l2, sizeof out->ul.l2);
        rf_p1_stream_trace_emit(bts, radio, obs, out);
        return 1;
    }
    /* Continuous service markers drain last so they can never delay a
     * discrete protocol event.  Each accepted note publishes exactly once;
     * the identity fields are the ledger's own note-time frozen tuple. */
    {
        GsmBtsTrafficSvc svc;
        CobbaRfOwner cobba_owner6 = *o;
        cobba_owner6.bts = bts;
        cobba_owner6.radio = radio;
        cobba_owner6.handset = handset;
        cobba_owner6.observer = obs;
        cobba_owner6.bts_on = bts_on;
        cobba_owner6.bts_phase_qs = bts_phase_qs;
        cobba_owner6.ctsi_oracle = ctsi_oracle;
        cobba_owner6.ctsi_bcch_sch = ctsi_bcch_sch;
        cobba_owner6.log_on = log_on;
        cobba_owner6.lcg = lcg;
        cobba_rf_traffic_svc_ledger(&cobba_owner6, &svc);
        if (svc.seq != radio->p1_stream.traffic_svc) {
            radio->p1_stream.traffic_svc = svc.seq;
            out->type = COBBA_RF_P1_TRAFFIC_SVC;
            out->sequence = ++radio->p1_stream.emit_seq;
            p1_assignment_fields(out, &assignment);
            out->assignment_generation = svc.assignment_generation;
            out->native_config_epoch = 0u;
            out->native_config_valid = 0u;
            out->valid = svc.seq != 0u &&
                         rf_p1_assignment_active(bts, &assignment) &&
                         svc.assignment_generation != 0u &&
                         svc.assignment_generation == assignment.generation &&
                         svc.arfcn == assignment.arfcn &&
                         svc.bsic == assignment.bsic &&
                         svc.channel_type == assignment.channel_type &&
                         svc.tn == assignment.tn &&
                         svc.subslot == assignment.subslot &&
                         svc.tsc == assignment.tsc &&
                         out->assignment_valid && out->config_valid;
            (void)p1_physical_start_qs(assignment.block_fn, out->tn,
                                       &out->timing_qs);
            rf_p1_stream_trace_emit(bts, radio, obs, out);
            return 1;
        }
    }
    return 0;
}

static int rf_p1_publication_advanced(const GsmBtsState *bts,
                                      const CobbaRadio *radio)
{
    const GsmBtsSacchDl *sacch = &bts->sacch_dl.pub;
    return bts->page_done_count || bts->agch_done_count ||
           bts->facch_done_count || radio->p1_ul_queue.count ||
           (bts->rach.decoded && bts->rach.decoded_seq != radio->p1_stream.rach) ||
           (bts->ua.delivered && bts->ua.seq != radio->p1_stream.ua) ||
           bts->facch_dl.pub.delivered != radio->p1_stream.facch_ua ||
           (sacch->delivered != radio->p1_stream.sacch_dl &&
            !sacch->pending && !sacch->air_pending) ||
           (radio->rx_assignment.generation != radio->p1_stream.assignment_generation &&
            rf_p1_assignment_active(bts, &radio->rx_assignment)) ||
           bts->traffic_svc.seq != radio->p1_stream.traffic_svc;
}

int cobba_rf_p1_has_work(const GsmBtsState *bts, const CobbaRadio *radio)
{
    if (radio->p1_stream.poisoned || radio->p1_ul_queue.poisoned)
        return 0;
    /* A pop owns target admission and overflow retirement even when it
     * returns no event. A false result must exclude these side effects. */
    return radio->p1_stream.page_done_dropped_seen != bts->page_done_dropped ||
           radio->p1_stream.agch_done_dropped_seen != bts->agch_done_dropped ||
           radio->p1_stream.facch_done_dropped_seen != bts->facch_done_dropped ||
           radio->p1_stream.target_pending || radio->target_decoded_valid ||
           (radio->p1_stream.target_generation_announced != 0u &&
            radio->p1_stream.target_generation_announced != RF_P1_TARGET_LINK_ESTABLISHED) ||
           rf_p1_publication_advanced(bts, radio);
}

int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *out) {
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
    if (!out) return -1;
    /* Lean: zero `out` lazily at the first emit site. Idle pops (common)
     * return 0 without touching `out`; callers ignore `out` on rc<=0 and
     * no return-0 path reads it, so the once-flag preserves exact bytes
     * (a later zero in a drop-then-emit call keeps the earlier write). */
    int out_zeroed = 0;
    if (radio->p1_stream.poisoned || radio->p1_ul_queue.poisoned) return 0;
    if (radio->p1_stream.page_done_dropped_seen != bts->page_done_dropped ||
        radio->p1_stream.agch_done_dropped_seen != bts->agch_done_dropped ||
        radio->p1_stream.facch_done_dropped_seen != bts->facch_done_dropped) {
        radio->p1_stream.poisoned = 1u;
        return 0;
    }
    if (radio->p1_stream.target_pending) {
        if (!out_zeroed) { memset(out, 0, sizeof *out); out_zeroed = 1; }
        if (rf_p1_target_pending_event(
                bts, radio, handset, obs, bts_on, bts_phase_qs,
                ctsi_oracle, ctsi_bcch_sch, log_on, lcg, out)) {
            out->sequence = ++radio->p1_stream.emit_seq;
            rf_p1_stream_trace_emit(bts, radio, obs, out);
            return 1;
        }
        if (mo_tch_diag_on())
            fprintf(stderr,
                    "[motch-tgt] DROP fn=%u kind=%u link_est=%d "
                    "l2=%02X%02X%02X\n",
                    radio->p1_stream.target_block.meta.block_fn,
                    radio->p1_stream.target_block.lapdm.kind,
                    radio->p1_stream.target_generation_announced ==
                        RF_P1_TARGET_LINK_ESTABLISHED,
                    radio->p1_stream.target_block.l2[0],
                    radio->p1_stream.target_block.l2[1],
                    radio->p1_stream.target_block.l2[2]);
        radio->p1_stream.target_pending = 0u;
        radio->p1_stream.target_generation_announced = 0u;
    }
    if (rf_p1_target_arm(bts, radio, handset, obs, bts_on, bts_phase_qs,
                         ctsi_oracle, ctsi_bcch_sch, log_on, lcg,
                         bts_locked)) {
        if (radio->p1_stream.target_generation_announced ==
            RF_P1_TARGET_LINK_ESTABLISHED) {
            if (!out_zeroed) { memset(out, 0, sizeof *out); out_zeroed = 1; }
            if (rf_p1_target_pending_event(
                    bts, radio, handset, obs, bts_on, bts_phase_qs,
                    ctsi_oracle, ctsi_bcch_sch, log_on, lcg, out)) {
                out->sequence = ++radio->p1_stream.emit_seq;
                rf_p1_stream_trace_emit(bts, radio, obs, out);
                return 1;
            }
            if (mo_tch_diag_on())
                fprintf(stderr,
                        "[motch-tgt] DROP fn=%u kind=%u link_est=3 "
                        "l2=%02X%02X%02X\n",
                        radio->p1_stream.target_block.meta.block_fn,
                        radio->p1_stream.target_block.lapdm.kind,
                        radio->p1_stream.target_block.l2[0],
                        radio->p1_stream.target_block.l2[1],
                        radio->p1_stream.target_block.l2[2]);
            radio->p1_stream.target_pending = 0u;
            radio->p1_stream.target_generation_announced = 0u;
        } else {
            if (!out_zeroed) { memset(out, 0, sizeof *out); out_zeroed = 1; }
            rf_p1_target_assignment_event(
                out, &radio->p1_stream.target_block,
                &radio->p1_stream.target_stamp,
                bts->traffic_assignment.target_generation);
            out->sequence = ++radio->p1_stream.emit_seq;
            rf_p1_stream_trace_emit(bts, radio, obs, out);
            return 1;
        }
    }
    if (radio->p1_stream.target_generation_announced !=
        RF_P1_TARGET_LINK_ESTABLISHED)
        radio->p1_stream.target_generation_announced = 0u;
    const GsmBtsSacchDl *sacch = &bts->sacch_dl.pub;
    if (!rf_p1_publication_advanced(bts, radio))
        return 0;
    return rf_p1_stream_pop_ready(o, out, sacch, out_zeroed);
}

/* Phase 9.8s: UL-queue owners folded from cobba.c. */

void rf_p1_ul_queue_reset(CobbaRadio *radio)
{
    int changed = radio->p1_ul_queue.count != 0u ||
                  radio->p1_ul_queue.overflow != 0u ||
                  radio->p1_ul_queue.poisoned != 0u;
    memset(&radio->p1_ul_queue, 0, sizeof radio->p1_ul_queue);
    if (changed)
        rf_p1_generation_bump(radio);
}

int rf_p1_ul_identity_valid(CobbaRadio *radio, const GsmUlBlock *block,
                                   const GsmBtsRxAssignment *a)
{
    if (!block || !a || block->decode_result != GSM_UL_DECODE_OK ||
        (block->lapdm.sapi != 0u && block->lapdm.sapi != 3u) ||
        block->meta.cfg_epoch == 0u ||
        block->meta.source_seq == 0u || !a->valid || !a->config_frozen ||
        !a->generation || !a->config_epoch || !a->source_seq ||
        !a->transaction_seq ||
        a->generation != radio->rx_assignment.generation ||
        a->config_epoch != radio->rx_assignment.config_epoch ||
        block->meta.cfg_epoch != a->generation ||
        block->meta.arfcn != a->arfcn || block->meta.bsic != a->bsic ||
        block->meta.tn != a->tn || block->meta.subslot != a->subslot ||
        block->meta.tsc != a->tsc)
        return 0;
    return 1;
}

int rf_p1_ul_enqueue(CobbaRadio *radio, const GsmUlBlock *block,
                            const GsmBtsRxAssignment *a)
{
    unsigned slot;
    if (!rf_p1_ul_identity_valid(radio, block, a))
        return 0;
    if (radio->p1_ul_queue.count >= COBBA_RF_P1_UL_QUEUE) {
        radio->p1_ul_queue.overflow = 1;
        radio->p1_ul_queue.poisoned = 1;
        return 0;
    }
    slot = (radio->p1_ul_queue.head + radio->p1_ul_queue.count) % COBBA_RF_P1_UL_QUEUE;
    radio->p1_ul_queue.records[slot].block = *block;
    radio->p1_ul_queue.records[slot].assignment = *a;
    ++radio->p1_ul_queue.count;
    rf_p1_generation_bump(radio);
    return 1;
}
