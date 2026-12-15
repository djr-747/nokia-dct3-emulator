/* Radio native channel snapshots and BTS-owned RX assignment state, including
 * install from air-delivered Immediate Assignment and pending-AGCH activation.
 * Cross-file helpers arrive via gsm/radio/radio_ports.h. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
static int rf_bts_rx_assignment_store(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, 
    const GsmBtsRxAssignment *assignment, int bind_native_epoch);

int rf_native_channel_idle_configured(const CobbaRadio *radio)
{
    return radio && radio->native_channel.generation != 0u &&
           radio->native_channel_ext.arfcn_valid &&
           radio->native_channel_ext.logical_channel == 0x60u;
}

static void rf_native_channel_store(CobbaRadio *radio,
                                    const CobbaRfNativeChannelConfig *config)
{
    radio->native_channel.valid = 1u;
    radio->native_channel.channel_type = config->channel_type;
    radio->native_channel.tn = config->tn;
    radio->native_channel.subslot = config->subslot;
    radio->native_channel.arfcn_valid = 1u;
    radio->native_channel_ext.arfcn = config->arfcn;
    radio->native_channel_ext.logical_channel = config->logical_channel;
    radio->native_channel_ext.arfcn_valid = 1u;
}

int cobba_rf_native_channel_configure(CobbaRfOwner *o,
                                      const CobbaRfNativeChannelConfig *config)
{
    GsmBtsState *bts;
    CobbaRadio *radio;
    const GsmBtsRxAssignment *serving;
    CobbaRfNativeChannelConfig effective;
    GsmBtsRxAssignment traffic_assignment;
    unsigned reason = COBBA_RF_TX_REASON_NONE;
    uint32_t next_generation;
    int had_assignment;
    int bind_sdcch = 0;
    int bind_traffic = 0;
    int invalidated_assignment = 0;

    if (!o || !config || !o->bts || !o->radio || !config->arfcn ||
        config->arfcn > 1023u ||
        (config->logical_channel != 0x80u && config->logical_channel != 0x60u &&
         (config->logical_channel < 0xC0u || config->channel_type != 1u ||
          config->tn >= 8u || config->subslot != 0u ||
          config->tn != (uint8_t)(config->logical_channel & 0x07u))))
        return 0;
    bts = o->bts;
    radio = o->radio;
    if (config->logical_channel == 0x60u) {
        if (config->channel_type || config->tn || config->subslot)
            return 0;
        if (rf_native_channel_idle_configured(radio) &&
            radio->native_channel_ext.arfcn == config->arfcn)
            return 1;
        /* Handset receiver configuration and BTS allocation have independent
         * lifetimes. The network may still be running its release timer. */
        rf_native_channel_invalidate(radio);
        radio->native_channel.arfcn_valid = 1u;
        radio->native_channel_ext.arfcn_valid = 1u;
        radio->native_channel_ext.arfcn = config->arfcn;
        radio->native_channel_ext.logical_channel = 0x60u;
        return 1;
    }
    serving = &radio->rx_assignment;
    had_assignment = serving->valid != 0u;
    effective = *config;
    if (config->logical_channel == 0x80u) {
        /* The receiver and the grant must agree on the dedicated slot. */
        if (!had_assignment || !serving->locked ||
            !serving->config_frozen || serving->channel_type < 4u ||
            serving->channel_type > 15u || serving->tn >= 8u ||
            serving->subslot >= 8u)
            return 0;
        if (config->channel_type &&
            (config->channel_type != serving->channel_type ||
             config->tn != serving->tn || config->subslot != serving->subslot ||
             config->arfcn != serving->arfcn))
            return 0;
        effective.channel_type = serving->channel_type;
        effective.tn = serving->tn;
        effective.subslot = serving->subslot;
    }
    next_generation = radio->native_channel.generation + 1u;
    if (!next_generation)
        next_generation = 1u;

    /* An identical configuration preserves any downlink still in flight. */
    if (radio->native_channel.valid &&
        radio->native_channel.channel_type == effective.channel_type &&
        radio->native_channel.tn == effective.tn &&
        radio->native_channel.subslot == effective.subslot &&
        radio->native_channel.arfcn_valid &&
        radio->native_channel_ext.arfcn_valid &&
        radio->native_channel_ext.arfcn == effective.arfcn &&
        radio->native_channel_ext.logical_channel ==
            effective.logical_channel &&
        had_assignment && serving->locked && serving->config_frozen &&
        serving->native_config_epoch != 0u &&
        serving->native_config_epoch == radio->native_channel.generation)
        return 1;

    /* A typed SDCCH selection must refer to the active grant. */
    if (had_assignment && effective.logical_channel == 0x80u &&
        serving->native_config_epoch == 0u && serving->source_seq != 0u &&
        serving->transaction_seq != 0u && serving->generation != 0u &&
        serving->generation == bts->assignment_generation &&
        serving->config_epoch != 0u && serving->config_epoch == bts->epoch &&
        serving->arfcn == effective.arfcn)
        bind_sdcch = 1;

    if (had_assignment && effective.channel_type == 1u)
        bind_traffic = rf_traffic_assignment_match(
            &bts->traffic_assignment, serving, bts->epoch,
            effective.logical_channel, effective.channel_type, effective.tn,
            effective.arfcn, next_generation, &traffic_assignment, &reason);

    /* Changing channels starts a new receive epoch. Clear physical state
     * and queued uplink evidence before publishing the new identity. */
    rf_p1_ul_queue_reset(radio);
    rf_native_channel_invalidate(radio);
    /* The delivered Assignment Command still belongs to the SDCCH epoch.
     * Keep its delivery history visible when the handset programs TCH
     * before the service owner has polled that last SDCCH interval. */
    if (!bind_traffic || bts->sdcch_dl.pub.pending || bts->sdcch_dl.pub.air_pending)
        rf_sdcch_dl_invalidate(bts);

    rf_native_channel_store(radio, &effective);

    if (bind_traffic) {
        uint32_t serving_generation = serving->generation;
        traffic_assignment.native_config_epoch = next_generation;
        if (rf_bts_rx_assignment_store(bts, radio, o->handset, o->observer,
                                       &traffic_assignment, 1)) {
            gsm_bts_cipher_rebind(bts, serving_generation,
                                  radio->rx_assignment.generation);
            rf_traffic_assignment_bound(&bts->traffic_assignment,
                                        &radio->rx_assignment);
            /* Same-cell dedicated continuity: the intra-cell SDCCH->TCH
             * hop never loses the carrier, so inherit the intact anchor
             * (no fresh serving-cell SCH acquisition runs in dedicated
             * mode to rebuild it). */
            cobba_rf_dedicated_sync_inherit(o);
        } else if (o->observer) {
            radio->native_channel.valid = 0u;
            rf_tx_trace_event(radio, o->observer,
                              COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE,
                              radio->rx_assignment.generation, 0u,
                              COBBA_RF_TX_REASON_NONE, bts->clock.cycle, 1u);
        } else {
            radio->native_channel.valid = 0u;
        }
    } else if (bind_sdcch) {
        radio->rx_assignment.native_config_epoch = next_generation;
        rf_p1_generation_bump(radio);
    } else if (had_assignment && o->observer) {
        (void)rf_bts_assignment_invalidate_state(
            bts, radio, o->handset, o->observer,
            o->bts_on ? *o->bts_on : 0,
            o->bts_locked ? *o->bts_locked : 0,
            o->bts_emit_qs ? *o->bts_emit_qs : bts->clock.qs,
            o->ctsi_sync_pending ? *o->ctsi_sync_pending : 0,
            o->ctsi_release_resync ? *o->ctsi_release_resync : 0);
        invalidated_assignment = 1;
    }
    rf_ua_invalidate(bts, radio, o->observer, 1u);
    rf_tx_scheduler_reset(bts, radio, o->observer, 0);
    rf_tx_lanes_invalidate(bts, radio, o->observer,
                           COBBA_RF_TX_REASON_COLLECTOR_RESET);
    return (bind_sdcch || bind_traffic || !had_assignment) &&
           !invalidated_assignment;
}

/* Assignment generations are uint32 sequence numbers with zero reserved for
 * "allocate the next generation".  Serial-number comparison keeps the
 * ordering valid across UINT32_MAX -> 1 wrap and rejects ambiguous/old
 * snapshots by failing closed. */
static int rf_assignment_generation_older(uint32_t candidate,
                                          uint32_t current)
{
    if (candidate == 0u || current == 0u || candidate == current)
        return 0;
    return (uint32_t)(candidate - current) >= 0x80000000u;
}

/* Validate the immutable target identity before the promotion seam mutates
 * either receiver state or the BTS target ledger.  This deliberately avoids
 * rf_traffic_assignment_match(), whose reject accounting is a mutation. */
int cobba_rf_bts_rx_assignment_target_valid(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaRfTxTargetStamp *cookie, uint32_t target_generation)
{
    const GsmBtsRxAssignment *serving;
    const GsmBtsRxAssignment *target;
    const GsmBtsTrafficAssignmentState *ledger;
    const GsmBtsTrafficAssignment *pub;

    if (!bts || !radio || !cookie || !cookie->valid || !bts->frozen ||
        !bts->epoch || !target_generation)
        return 0;
    serving = &radio->rx_assignment;
    ledger = &bts->traffic_assignment;
    target = &ledger->target;
    pub = &ledger->pub;
    if (!serving->valid || !serving->locked || !serving->config_frozen ||
        !serving->generation || serving->generation != bts->assignment_generation ||
        !serving->config_epoch || serving->config_epoch != bts->epoch ||
        serving->channel_type == 1u || serving->tn >= 8u ||
        serving->subslot >= 8u || serving->tsc >= 8u ||
        !serving->arfcn || serving->arfcn > 1023u || serving->bsic >= 64u ||
        (serving->native_config_epoch &&
         radio->native_channel.generation != serving->native_config_epoch))
        return 0;
    if (!pub->pending || !pub->physically_delivered ||
        pub->cfg_epoch != serving->config_epoch ||
        pub->serving_assignment_generation != serving->generation ||
        pub->serving_native_config_epoch != serving->native_config_epoch ||
        pub->source_seq != cookie->source_seq || !pub->source_seq ||
        pub->channel_type != 1u || pub->subslot != 0u ||
        pub->tn != cookie->tn || pub->arfcn != cookie->arfcn ||
        pub->bsic != cookie->bsic ||
        pub->logical_channel != cookie->logical_channel)
        return 0;
    if (!target->valid || !target->locked || !target->config_frozen ||
        target->channel_type != 1u || target->subslot != 0u ||
        target->tn >= 8u || target->tn != cookie->tn ||
        target->tsc != cookie->tsc || target->arfcn != cookie->arfcn ||
        target->bsic != cookie->bsic ||
        target->config_epoch != cookie->serving_config_epoch ||
        target->native_config_epoch != cookie->native_config_epoch ||
        target->source_seq != cookie->source_seq ||
        target->transaction_seq != cookie->transaction_seq)
        return 0;
    if (cookie->channel_type != 1u || cookie->subslot != 0u ||
        cookie->tn >= 8u || cookie->tsc >= 8u || cookie->arfcn == 0u ||
        cookie->arfcn > 1023u || cookie->bsic >= 64u ||
        cookie->logical_channel != gsm_bts_traffic_logical_channel(pub->l2[10], cookie->tn) ||
        cookie->serving_generation != serving->generation ||
        cookie->serving_config_epoch != serving->config_epoch ||
        cookie->native_config_epoch != serving->native_config_epoch ||
        !cookie->source_seq || !cookie->transaction_seq ||
        cookie->source_seq != target->source_seq ||
        cookie->transaction_seq != target->transaction_seq ||
        ledger->target_generation != target_generation ||
        ledger->last_target_generation != target_generation ||
        target_generation == serving->generation ||
        rf_assignment_generation_older(target_generation,
                                       serving->generation))
        return 0;
    return 1;
}

static int rf_bts_rx_assignment_store_valid(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const GsmBtsRxAssignment *assignment, int bind_native_epoch)
{
    return bts && radio && assignment && assignment->valid &&
           assignment->locked && assignment->config_frozen &&
           assignment->tn < 8u &&
           ((assignment->channel_type == 1u && assignment->subslot == 0u) ||
            (assignment->channel_type >= 4u &&
             assignment->channel_type <= 15u && assignment->subslot < 8u)) &&
           assignment->tsc < 8u && assignment->arfcn != 0u &&
           assignment->arfcn <= 1023u &&
           (assignment->config_epoch == 0u || bts->epoch == 0u ||
            assignment->config_epoch == bts->epoch) &&
           !rf_assignment_generation_older(assignment->generation,
                                           bts->assignment_generation) &&
           (bind_native_epoch || assignment->native_config_epoch == 0u) &&
           (!bind_native_epoch || assignment->native_config_epoch == 0u ||
            assignment->native_config_epoch ==
                radio->native_channel.generation);
}

void rf_native_channel_invalidate(CobbaRadio *radio)
{
    uint32_t generation;

    if (!radio)
        return;
    generation = radio->native_channel.generation + 1u;
    if (!generation)
        generation = 1u;
    radio->native_channel.generation = generation;
    radio->native_channel.valid = 0;
    radio->native_channel.channel_type = 0;
    radio->native_channel.tn = 0;
    radio->native_channel.subslot = 0;
    radio->native_channel.tsc_valid = 0;
    radio->native_channel.arfcn_valid = 0;
    memset(&radio->native_channel_ext, 0,
           sizeof radio->native_channel_ext);
}

int rf_sdcch_assignment_ack(const GsmBtsTrafficAssignment *p,
                             const GsmUlBlock *block, uint32_t delivery_fn)
{
    /* The station may carry N(R) on its next in-sequence I-frame
     * instead of sending an empty RR. Neither proves TCH reception. */
    const int rr = block->lapdm.kind == GSM_UL_LAPDM_RR &&
        block->l2[0] == 0x03u && (block->l2[1] & 0x1fu) == 1u && block->l2[2] == 1u;
    const int data = block->lapdm.kind == GSM_UL_LAPDM_I &&
        block->l2[0] == 0x01u && !(block->l2[1] & 1u) &&
        ((block->l2[1] >> 1) & 7u) == (p->l2[1] >> 5) &&
        block->lapdm.info_len > 0u && block->lapdm.info_len <= 20u &&
        block->l2[2] == (block->lapdm.info_len << 2 | 1u);
    if ((!rr && !data) || block->lapdm.sapi ||
        (block->l2[1] >> 5) != (((p->l2[1] >> 1) + 1u) & 7u) ||
        block->meta.block_fn >= GSM_UA_FN_MODULUS || delivery_fn >= GSM_UA_FN_MODULUS)
        return 0;
    /* A delayed acknowledgement can have the same three-bit N(R). */
    const uint32_t elapsed = (block->meta.block_fn + GSM_UA_FN_MODULUS -
                              delivery_fn) % GSM_UA_FN_MODULUS;
    return elapsed && elapsed < GSM_UA_FN_MODULUS / 2u;
}

/* A grant reserves the SDCCH. The station's first valid SABM establishes
 * the link. Record its identity before publishing that block to consumers.
 * Return true only for the last SDCCH acknowledgement of this assignment. */
int rf_sdcch_uplink_received(const GsmBtsState *bts, CobbaRadio *radio,
                             const GsmUlBlock *block)
{
    GsmBtsRxAssignment *a = &radio->rx_assignment;
    const GsmBtsTrafficAssignment *p = &bts->traffic_assignment.pub;

    if (!a->valid || !a->locked || !a->config_frozen ||
        a->channel_type < 8u || a->channel_type > 15u ||
        !a->generation || a->generation != bts->assignment_generation ||
        !a->config_epoch || a->config_epoch != bts->epoch || !bts->frozen ||
        !a->source_seq || !a->transaction_seq || !block->meta.source_seq ||
        block->decode_result != GSM_UL_DECODE_OK || block->lapdm.sapi ||
        block->meta.cfg_epoch != a->generation || block->meta.arfcn != a->arfcn ||
        block->meta.bsic != a->bsic || block->meta.tn != a->tn ||
        block->meta.subslot != a->subslot || block->meta.tsc != a->tsc)
        return 0;

    if (!a->native_config_epoch) {
        if (block->lapdm.kind != GSM_UL_LAPDM_SABM || !gsm_ua_sabm_valid(block->l2))
            return 0;
        const CobbaRfNativeChannelConfig config = {
            .channel_type = a->channel_type, .tn = a->tn, .subslot = a->subslot,
            .arfcn = a->arfcn, .logical_channel = 0x80u,
        };
        rf_native_channel_invalidate(radio);
        rf_native_channel_store(radio, &config);
        a->native_config_epoch = radio->native_channel.generation;
        rf_p1_generation_bump(radio);
        return 0;
    }

    if (!p->physically_delivered || !p->history_valid ||
        !radio->native_channel.valid ||
        radio->native_channel.generation != a->native_config_epoch)
        return 0;
    const GsmBtsRxAssignment *target = gsm_bts_reserved_traffic(
        &bts->traffic_assignment, a, bts->epoch, bts->assignment_generation);
    return target && rf_sdcch_assignment_ack(p, block, target->delivery_fn);
}

void cobba_rf_native_channel_state(CobbaRadio *radio, CobbaRfNativeChannelState *out)
{
    if (!out)
        return;
    out->generation = radio->native_channel.generation;
    out->valid = radio->native_channel.valid;
    out->channel_type = radio->native_channel.channel_type;
    out->tn = radio->native_channel.tn;
    out->subslot = radio->native_channel.subslot;
    out->tsc_valid = radio->native_channel.tsc_valid;
    out->arfcn_valid = radio->native_channel.arfcn_valid;
    out->logical_channel = radio->native_channel_ext.logical_channel;
    out->reserved = 0u;
    out->arfcn = radio->native_channel_ext.arfcn;
}

static int rf_bts_rx_assignment_store(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, 
    const GsmBtsRxAssignment *assignment, int bind_native_epoch)
{
    uint32_t next_generation;

    if (!rf_bts_rx_assignment_store_valid(bts, radio, assignment,
                                          bind_native_epoch))
        return 0;

    radio->rx_assignment = *assignment;
    if (radio->rx_assignment.config_epoch == 0u)
        radio->rx_assignment.config_epoch = bts->epoch;
    if (bind_native_epoch)
        radio->rx_assignment.native_config_epoch =
            radio->native_channel.generation;
    if (radio->rx_assignment.generation == 0u) {
        next_generation = bts->assignment_generation + 1u;
        if (next_generation == 0u)
            next_generation = 1u;
        bts->assignment_generation = next_generation;
        radio->rx_assignment.generation = next_generation;
    } else if (radio->rx_assignment.generation !=
               bts->assignment_generation) {
        /* The serial comparison above established that this is forward;
         * assign directly so the counter also advances across wrap. */
        bts->assignment_generation = radio->rx_assignment.generation;
    }
    /* An air grant reserves the dedicated channel while the handset still
     * owns its open common-channel readout. Binding the handset's native
     * channel, or replacing a dedicated assignment, retires the old bank. */
    if (bind_native_epoch || !radio->capture_active ||
        radio->capture_token_assignment_generation) {
        radio->capture_valid = 0;
        radio->capture_active = 0;
        radio->capture_count = 0;
        radio->capture_cursor = 0;
        radio->capture_streaming = 0;
        handset->capture_shifted_drain = 0;
        radio->capture_epoch = 0;
        radio->capture_epoch_counter = 0;
        radio->capture_frame = 0u;
        radio->capture_armed_air_qs = 0u;
        radio->capture_armed_epoch = 0u;
        radio->capture_armed_valid = 0u;
        radio->capture_block_generation = 0;
        radio->capture_setup_arm_generation = 0;
        radio->capture_setup_pending = 0;
        radio->capture_token_valid = 0;
        radio->capture_replay = 0;
        rf_capture_pipeline_clear_previous(radio);
        rf_capture_block_phase_reset(radio);
        radio->capture_release_anchor = 0;
    }
    rf_p1_ul_queue_reset(radio);
    rf_ua_invalidate(bts, radio, obs, 1u);
    rf_tx_scheduler_reset(bts, radio, obs, 0);
    rf_tx_lanes_invalidate(bts, radio, obs,
                           COBBA_RF_TX_REASON_COLLECTOR_RESET);
    rf_p1_generation_bump(radio);
    return 1;
}

int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *cookie, uint32_t target_generation)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    GsmBtsRxAssignment promoted;
    uint32_t target_floor, serving_generation;

    if (!handset || !obs ||
        !cobba_rf_bts_rx_assignment_target_valid(bts, radio, cookie,
                                          target_generation))
        return 0;

    /* All checks above are read-only.  Copy the ledger target before retiring
     * it, then use the normal receiver-store reset so capture, UA, lanes,
     * scheduler, and the P1 generation cross one replacement boundary. */
    promoted = bts->traffic_assignment.target;
    promoted.generation = target_generation;
    promoted.config_epoch = cookie->serving_config_epoch;
    promoted.native_config_epoch = cookie->native_config_epoch;
    serving_generation = cookie->serving_generation;
    if (!rf_bts_rx_assignment_store_valid(bts, radio, &promoted, 1))
        return 0;
    target_floor = bts->traffic_assignment.last_target_generation;
    rf_sdcch_dl_invalidate(bts);
    rf_traffic_assignment_invalidate(&bts->traffic_assignment);
    bts->traffic_assignment.last_target_generation = target_floor;
    /* The exact store predicate was preflighted above; this call cannot
     * reject unless another writer mutates the shared state concurrently. */
    (void)rf_bts_rx_assignment_store(bts, radio, handset, obs, &promoted, 1);
    gsm_bts_cipher_rebind(bts, serving_generation, target_generation);
    /* The target P1 event has already supplied SABM/UA evidence; discard any
     * still-pending target observation while keeping the stream cursors. */
    radio->p1_stream.target_pending = 0u;
    radio->p1_stream.target_generation_announced = 0u;
    memset(&radio->p1_stream.target_stamp, 0,
           sizeof radio->p1_stream.target_stamp);
    memset(&radio->p1_stream.target_block, 0,
           sizeof radio->p1_stream.target_block);
    bts->traffic_assignment.last_target_generation = target_floor;
    return 1;
}

void cobba_rf_bts_rx_assignment_install(CobbaRfOwner *o, const GsmBtsRxAssignment *assignment) {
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
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!rf_bts_rx_assignment_store(bts, radio, handset, obs, assignment, 1)) {
        CobbaRfOwner cobba_owner = *o;
        cobba_owner.bts = bts;
        cobba_owner.radio = radio;
        cobba_owner.handset = handset;
        cobba_owner.observer = obs;
        cobba_owner.bts_on = bts_on;
        cobba_owner.bts_locked = &(bts_locked);
        cobba_owner.bts_emit_qs = &(bts_emit_qs);
        cobba_owner.ctsi_sync_pending = &(ctsi_sync_pending);
        cobba_owner.ctsi_release_resync = &(ctsi_release_resync);
        cobba_rf_bts_rx_assignment_clear(&cobba_owner);
    }
}

static int rf_bts_ia_channel_subslot(unsigned channel_type,
                                     unsigned *subslot)
{
    if (!subslot)
        return 0;
    /* The Channel Description encodes the SDCCH subchannel in the channel
     * type itself: 4..7 are SDCCH/4 and 8..15 are SDCCH/8. Keep the raw type
     * and derive its subslot from the BTS air-delivered IA. */
    if (channel_type >= 4u && channel_type <= 7u) {
        *subslot = channel_type - 4u;
        return 1;
    }
    if (channel_type >= 8u && channel_type <= 15u) {
        *subslot = channel_type - 8u;
        return 1;
    }
    return 0;
}

int rf_bts_parse_ia(GsmBtsState *bts, const uint8_t *l2, unsigned length, uint8_t bsic,
                           GsmBtsRxAssignment *assignment)
{
    unsigned channel_type;
    unsigned subslot;

    if (!assignment || !l2 || length < 7u || !bts->frozen ||
        bsic >= 64u ||
        l2[0] != 0x2Du || l2[1] != 0x06u || l2[2] != 0x3Fu ||
        !rf_bts_ia_channel_subslot(l2[4] >> 3, &subslot)) {
        return 0;
    }

    channel_type = l2[4] >> 3;
    memset(assignment, 0, sizeof *assignment);
    assignment->valid = 1;
    assignment->locked = 1;
    assignment->config_frozen = 1;
    assignment->config_epoch = bts->epoch;
    assignment->channel_type = (uint8_t)channel_type;
    assignment->tn = (uint8_t)(l2[4] & 0x07u);
    assignment->subslot = (uint8_t)subslot;
    assignment->tsc = (uint8_t)(l2[5] >> 5);
    assignment->arfcn = (uint16_t)(((uint16_t)(l2[5] & 0x1Fu) << 8) |
                                   l2[6]);
    assignment->bsic = bsic;
    if (assignment->tn >= 8u || assignment->tsc >= 8u ||
        assignment->arfcn == 0u || assignment->arfcn > 1023u)
        return 0;

    return 1;
}

/* Activate only the pending assignment which belongs to the exact native
 * AGCH transaction currently crossing the BTS air queue.  In particular,
 * this path does not call the public IA installer: that installer is the HLE
 * MDI receive seam and intentionally binds its caller's handset epoch.  A
 * native AGCH response is BTS-owned and has no handset provenance. */
int rf_agch_activate_pending_assignment(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs)
{
    GsmBtsRxAssignment parsed;
    const GsmBtsRxAssignment *pending =
        &bts->agch.staged_assignment;

    if (!bts->agch.staged_valid || !pending->valid ||
        pending->config_epoch != bts->epoch ||
        pending->source_seq != bts->agch.source_seq ||
        pending->transaction_seq != bts->agch.seq ||
        pending->block_fn != bts->agch.block_fn ||
        pending->delivery_fn != bts->agch.block_fn + 3u ||
        bts->agch.cfg_epoch != bts->epoch)
        goto reject;
    /* Re-parse the exact L2 bytes at the delivery boundary.  The parsed
     * fields must still agree with the queued snapshot; this prevents a
     * stale/mutated ledger from relabelling a different air block. */
    if (!rf_bts_parse_ia(bts, bts->agch.l2, GSM_AGCH_L2_BYTES,
                         bts->agch.bsic, &parsed) ||
        parsed.channel_type != pending->channel_type ||
        parsed.tn != pending->tn ||
        parsed.subslot != pending->subslot ||
        parsed.tsc != pending->tsc ||
        parsed.arfcn != pending->arfcn ||
        parsed.bsic != pending->bsic)
        goto reject;
    if (!rf_bts_rx_assignment_store(bts, radio, handset, obs, pending, 0))
        goto reject;
    rf_tx_trace_event(radio, obs,
                      COBBA_RF_TX_EVENT_ASSIGNMENT_ACTIVE,
                      radio->rx_assignment.generation, 0u,
                      COBBA_RF_TX_REASON_NONE, bts->clock.cycle,
                      radio->rx_assignment.block_fn);
    rf_agch_pending_assignment_clear(bts);
    return 1;

reject:
    rf_agch_pending_assignment_clear(bts);
    return 0;
}

int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *o, GsmBtsRxAssignment *out) {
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
    if (!out)
        return -1;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    *out = radio->rx_assignment;
    return out->valid ? 1 : 0;
}

void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o)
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
    uint64_t invalidated_generation =
        rf_bts_assignment_invalidate_state(bts, radio, handset, obs, bts_on, bts_locked, emit_qs, sync_pending, release_resync);
    /* An explicit receiver clear also invalidates an as-yet undelivered
     * native IA snapshot.  Leave the physical AGCH ledger itself to its
     * service/invalidation owner, but never allow that stale block to install
     * a new assignment after the caller has cleared the BTS receiver. */
    rf_agch_pending_assignment_clear(bts);
    bts->agch.assignment_pending = 0u;
    rf_ua_invalidate(bts, radio, obs, 1u);
    /* No receiver assignment means no dedicated channel: the native
     * dedicated-channel snapshot goes invalid with it (the DISC teardown
     * already pairs these two; the RR-only SMS release only called this
     * clear and left native valid, stalling the release verdict). */
    rf_native_channel_invalidate(radio);
    rf_tx_scheduler_reset(bts, radio, obs, 0);
    rf_tx_lanes_invalidate(bts, radio, obs,
                           COBBA_RF_TX_REASON_COLLECTOR_RESET);
    if (invalidated_generation) {
        rf_tx_trace_event(radio, obs,
                          COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE,
                          invalidated_generation, 0u,
                          COBBA_RF_TX_REASON_COLLECTOR_RESET,
                          bts->clock.cycle, 0u);
    }
}
