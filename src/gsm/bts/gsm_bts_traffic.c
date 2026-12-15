/* Radio traffic assignment (refactor Phase 9.11b).
 * Command parse, invalidate, queue, delivered, match, and bound —
 * extracted verbatim from the mad2 sources. Self-contained protocol
 * logic: no logging, no environment, no hardware access. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts_traffic_assignment.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/radio/radio.h"

/* Command parse is file-local below. */
int rf_parse_traffic_assignment_command(
    const uint8_t l2[COBBA_RF_SDCCH_DL_L2_BYTES], uint8_t bsic,
    GsmBtsRxAssignment *target)
{
    unsigned channel_type;
    unsigned tn;
    unsigned tsc;
    unsigned arfcn;

    if (!l2 || !target)
        return -1;
    if (l2[3] != 0x06u || l2[4] != 0x2Eu)
        return 0;
    channel_type = l2[5] >> 3;
    tn = l2[5] & 0x07u;
    tsc = l2[6] >> 5;
    arfcn = ((unsigned)(l2[6] & 0x03u) << 8) | l2[7];
    if (l2[0] != 0x03u || (l2[1] & 0x11u) != 0u ||
        l2[2] != 0x21u || channel_type != 1u || tn >= 8u ||
        (l2[6] & 0x1Cu) != 0u || tsc >= 8u ||
        arfcn == 0u || arfcn > 1023u || bsic >= 64u ||
        l2[9] != 0x63u || (l2[10] != 0x01u && l2[10] != 0x03u))
        return -1;
    for (unsigned i = 11u; i < COBBA_RF_SDCCH_DL_L2_BYTES; ++i) {
        if (l2[i] != 0x2Bu)
            return -1;
    }

    memset(target, 0, sizeof *target);
    target->valid = 1u;
    target->locked = 1u;
    target->config_frozen = 1u;
    target->channel_type = (uint8_t)channel_type;
    target->tn = (uint8_t)tn;
    target->subslot = 0u;
    target->tsc = (uint8_t)tsc;
    target->arfcn = (uint16_t)arfcn;
    target->bsic = bsic;
    return 1;
}

void rf_traffic_assignment_invalidate(GsmBtsTrafficAssignmentState *s)
{

    if (s->pub.pending) {
        ++s->pub.invalidated;
        s->pub.history_valid = 1u;
    }
    s->pub.pending = 0u;
    s->pub.physically_delivered = 0u;
    s->target_generation = 0u;
    memset(&s->target, 0, sizeof s->target);
}

static int rf_traffic_assignment_target_cookie_equal(
    const GsmBtsRxAssignment *a, const GsmBtsRxAssignment *b)
{
    return a && b && a->valid && b->valid &&
           a->config_epoch == b->config_epoch &&
           a->native_config_epoch == b->native_config_epoch &&
           a->channel_type == b->channel_type && a->tn == b->tn &&
           a->subslot == b->subslot && a->tsc == b->tsc &&
           a->arfcn == b->arfcn && a->bsic == b->bsic &&
           a->source_seq != 0u && a->source_seq == b->source_seq &&
           a->transaction_seq != 0u &&
           a->transaction_seq == b->transaction_seq;
}

int rf_traffic_assignment_target_generation(
    GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving,
    const GsmBtsRxAssignment *target,
    uint32_t *out_generation)
{
    uint32_t next;

    if (!s || !serving || !target || !out_generation ||
        !serving->valid || !serving->generation ||
        !s->pub.pending || !s->pub.physically_delivered ||
        s->pub.serving_assignment_generation != serving->generation ||
        s->pub.serving_native_config_epoch != serving->native_config_epoch ||
        !rf_traffic_assignment_target_cookie_equal(&s->target, target))
        return 0;

    /* A relabelled target can never inherit the old provisional identity. */
    if (s->target_generation) {
        if (s->target_generation == serving->generation ||
            s->target_generation > s->last_target_generation)
            return 0;
        *out_generation = s->target_generation;
        return 1;
    }

    next = s->last_target_generation > serving->generation
               ? s->last_target_generation + 1u
               : serving->generation + 1u;
    if (!next)
        return 0;
    if (next == serving->generation) {
        ++next;
        if (!next)
            return 0;
    }
    s->last_target_generation = next;
    s->target_generation = next;
    *out_generation = next;
    return 1;
}

int rf_traffic_assignment_queue(GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving,
    const CobbaRfSdcchDlRequest *request, uint64_t start_qs,
    uint64_t end_qs)
{
    GsmBtsRxAssignment target;
    GsmBtsTrafficAssignment counters;
    uint32_t last_target_generation;
    int parsed;

    parsed = request ? rf_parse_traffic_assignment_command(
                           request->l2, request->meta.bsic, &target) : -1;
    if (parsed == 0)
        return 0;
    if (parsed < 0) {
        ++s->pub.rejected;
        return 0;
    }

    /* Admission has already validated this request against the active SDCCH
     * receiver.  Repeat the causal identities here before publishing a
     * traffic target so this ledger can never outlive a relabelled request. */
    if (!serving->valid ||
        request->assignment_generation !=
            serving->generation ||
        request->native_config_epoch !=
            serving->native_config_epoch ||
        request->meta.cfg_epoch != serving->config_epoch ||
        target.arfcn != request->meta.arfcn ||
        target.bsic != request->meta.bsic) {
        ++s->pub.rejected;
        return 0;
    }

    counters = s->pub;
    last_target_generation = s->last_target_generation;
    if (counters.pending)
        ++counters.invalidated;
    memset(s, 0, sizeof *s);
    s->last_target_generation = last_target_generation;
    s->pub.queued = counters.queued + 1u;
    s->pub.delivered = counters.delivered;
    s->pub.bound = counters.bound;
    s->pub.rejected = counters.rejected;
    s->pub.invalidated = counters.invalidated;
    s->pub.pending = 1u;
    s->pub.source_seq = request->meta.source_seq;
    s->pub.block_fn = request->block_fn;
    s->pub.block_start_qs = start_qs;
    s->pub.block_end_qs = end_qs;
    s->pub.cfg_epoch = request->meta.cfg_epoch;
    s->pub.serving_assignment_generation = request->assignment_generation;
    s->pub.serving_native_config_epoch = request->native_config_epoch;
    s->pub.arfcn = target.arfcn;
    s->pub.bsic = target.bsic;
    s->pub.channel_type = target.channel_type;
    s->pub.tn = target.tn;
    s->pub.subslot = target.subslot;
    s->pub.tsc = target.tsc;
    s->pub.logical_channel = gsm_bts_traffic_logical_channel(request->l2[10], target.tn);
    s->pub.source = request->source;
    s->pub.provenance = request->provenance;
    memcpy(s->pub.l2, request->l2, sizeof s->pub.l2);

    target.config_epoch = request->meta.cfg_epoch;
    target.native_config_epoch = request->native_config_epoch;
    target.source_seq = request->meta.source_seq;
    target.transaction_seq = request->meta.source_seq;
    target.block_fn = request->block_fn;
    target.delivery_fn = (request->block_fn + 3u) % 2715648u;
    s->target = target;
    return 1;
}

void rf_traffic_assignment_delivered(GsmBtsTrafficAssignmentState *s,
    const GsmBtsSdcchDlState *downlink)
{

    if (!s->pub.pending || s->pub.physically_delivered || !downlink)
        return;
    if (!downlink->pub.history_valid || downlink->pub.pending ||
        downlink->pub.air_pending ||
        s->pub.source_seq != downlink->pub.source_seq ||
        s->pub.block_fn != downlink->pub.block_fn ||
        s->pub.block_start_qs != downlink->pub.block_start_qs ||
        s->pub.block_end_qs != downlink->pub.block_end_qs ||
        s->pub.cfg_epoch != downlink->pub.cfg_epoch ||
        s->pub.serving_assignment_generation !=
            downlink->pub.assignment_generation ||
        s->pub.serving_native_config_epoch !=
            downlink->pub.native_config_epoch ||
        memcmp(s->pub.l2, downlink->pub.l2, sizeof s->pub.l2) != 0) {
        ++s->pub.rejected;
        rf_traffic_assignment_invalidate(s);
        return;
    }
    s->pub.physically_delivered = 1u;
    ++s->pub.delivered;
    s->pub.history_valid = 1u;
}

int rf_traffic_assignment_match(GsmBtsTrafficAssignmentState *s,
                                       const GsmBtsRxAssignment *serving,
                                       uint32_t bts_epoch,
                                       uint8_t logical_channel,
                                       uint8_t channel_type, uint8_t tn,
                                       uint16_t arfcn,
                                       uint32_t native_config_epoch,
                                       GsmBtsRxAssignment *out,
                                       unsigned *reason)
{

    if (!out || !reason)
        return 0;
    if (!s->pub.pending || !s->pub.physically_delivered) {
        if (s->pub.pending)
            ++s->pub.rejected;
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_UNBOUND;
        return 0;
    }
    if (!serving->valid || !serving->locked || !serving->config_frozen ||
        s->pub.cfg_epoch == 0u || s->pub.cfg_epoch != bts_epoch ||
        s->pub.cfg_epoch != serving->config_epoch ||
        s->pub.serving_assignment_generation != serving->generation ||
        s->pub.serving_native_config_epoch != serving->native_config_epoch) {
        ++s->pub.rejected;
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;
        return 0;
    }
    if (logical_channel != s->pub.logical_channel ||
        channel_type != s->pub.channel_type || tn != s->pub.tn ||
        arfcn != s->pub.arfcn || s->target.channel_type != channel_type ||
        s->target.tn != tn || s->target.arfcn != arfcn) {
        ++s->pub.rejected;
        *reason = COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH;
        return 0;
    }

    *out = s->target;
    out->generation = 0u;
    out->native_config_epoch = native_config_epoch;
    return 1;
}

void rf_traffic_assignment_bound(GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving)
{
    if (!s->pub.pending || !s->pub.physically_delivered)
        return;
    s->pub.pending = 0u;
    s->pub.bound_assignment_generation =
        serving->generation;
    s->pub.bound_native_config_epoch =
        serving->native_config_epoch;
    ++s->pub.bound;
    s->pub.history_valid = 1u;
    s->target = *serving;
}
