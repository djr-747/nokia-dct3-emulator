#include "mad2/cobba.h"
#include "harness/diagnostics/contract.h"
#include "harness/p1_stream.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static CobbaRfState rf;

static void configure_cell(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02u;
    cfg.plmn[1] = 0xF8u;
    cfg.plmn[2] = 0x10u;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_align_sch(&cobba_owner2);
    assert(rf.bts_locked);
}

static void init_fixture(void)
{
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    cobba_rf_state_init(&rf);
    configure_cell();
}

static void service_clock(uint64_t qs)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_master_cycle(&cobba_owner, qs * 12u, NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_rach_service(&cobba_owner2);
}

static GsmBtsAgch queue_agch(unsigned ordinal)
{
    CobbaRfContractState clock;
    GsmBtsAgch ledger;
    uint32_t rach_fn;
    uint64_t source_seq = 8001u + ordinal;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner, &clock);
    rach_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) / 5000u) %
                         GSM_UA_FN_MODULUS);
    assert(rf_agch_enqueue(&rf.bts, &rf.radio, &rf.handset, &rf.observer,
                           rf.bts_on, rf.bts_locked, rf.bts_phase_qs,
                           rf.bts_lock_fn, rf.bts_lock_read, source_seq,
                           (uint8_t)(ordinal & 0x3Fu), rach_fn, rach_fn,
                           5u) == 1);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_agch_ledger(&cobba_owner2, &ledger);
    assert(ledger.pending && !ledger.air_pending);
    assert(ledger.source_seq == source_seq);
    return ledger;
}

static GsmBtsAgch deliver_agch(const GsmBtsAgch *queued)
{
    GsmBtsAgch ledger;

    service_clock(queued->block_start_qs - 20u);
    service_clock(queued->block_start_qs + 20u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_agch_ledger(&cobba_owner, &ledger);
    assert(!ledger.pending && ledger.air_pending && ledger.emitted != 0u);
    assert(ledger.seq == queued->seq && ledger.block_fn == queued->block_fn);

    service_clock(queued->block_slot_end_qs + 20u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_agch_ledger(&cobba_owner2, &ledger);
    assert(!ledger.pending && !ledger.air_pending);
    assert(ledger.delivered == queued->delivered + 1u);
    return ledger;
}

static void expect_agch_identity(const GsmBtsAgch *actual,
                                 const GsmBtsAgch *expected)
{
    assert(actual->seq == expected->seq);
    assert(actual->source_seq == expected->source_seq);
    assert(actual->cfg_epoch == expected->cfg_epoch);
    assert(actual->rach_fn == expected->rach_fn);
    assert(actual->block_fn == expected->block_fn);
    assert(actual->delivery_fn == expected->delivery_fn);
    assert(actual->ra == expected->ra && actual->bsic == expected->bsic);
    assert(memcmp(actual->l2, expected->l2, sizeof actual->l2) == 0);
}

static int p1_pop(CobbaRfP1Event *event)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    return cobba_rf_p1_stream_pop(&cobba_owner, event);
}

static void reset_acquisition(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_reset_acquisition(&cobba_owner);
}

static void baseline_p1(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_p1_stream_baseline(&cobba_owner);
}

void test_p1_agch_done_queue(void)
{
    GsmBtsAgch expected[GSM_BTS_DONE_RING_CAPACITY];
    CobbaRfP1Event event;
    CobbaRfContractState before, after;

    /* First establish the queue-before-consume contract.  The second IA is
     * live in the mutable ledger while the first completed record stays put. */
    init_fixture();
    {
        GsmBtsAgch first = queue_agch(0u);
        expected[0] = deliver_agch(&first);
    }
    {
        GsmBtsAgch successor = queue_agch(1u);

        assert(rf.bts.agch_done_count == 1u);
        expect_agch_identity(&rf.bts.agch_done_ring[rf.bts.agch_done_head],
                             &expected[0]);
        assert(successor.seq > expected[0].seq && successor.pending);
        assert(p1_pop(&event) == 1);
        assert(event.type == COBBA_RF_P1_AGCH && event.valid);
        assert(event.sequence != 0u && event.block_fn == expected[0].block_fn);
        assert(event.delivery_fn == expected[0].delivery_fn);
        assert(p1_pop(&event) == 1);
        assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
        assert(event.config_epoch == expected[0].cfg_epoch &&
               event.assignment_generation != 0u);
        assert(event.channel_type_valid && event.channel_type == 8u &&
               event.block_fn == expected[0].block_fn &&
               event.delivery_fn == expected[0].delivery_fn);
        assert(p1_pop(&event) == 0); /* successor has not completed */
        expected[1] = deliver_agch(&successor);
        assert(p1_pop(&event) == 1);
        assert(event.type == COBBA_RF_P1_AGCH && event.valid);
        assert(event.block_fn == expected[1].block_fn);
        assert(p1_pop(&event) == 1);
        assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
        assert(event.config_epoch == expected[1].cfg_epoch &&
               event.assignment_generation != 0u);
        assert(event.block_fn == expected[1].block_fn &&
               event.delivery_fn == expected[1].delivery_fn);
        assert(p1_pop(&event) == 0);
    }

    /* Reinitialize the fixture so no earlier consumer pop reduces capacity. */
    init_fixture();
    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY + 1u; ++i) {
        GsmBtsAgch queued = queue_agch(i);
        GsmBtsAgch completed = deliver_agch(&queued);

        if (i < GSM_BTS_DONE_RING_CAPACITY)
            expected[i] = completed;
    }
    assert(rf.bts.agch_done_count == GSM_BTS_DONE_RING_CAPACITY);
    assert(rf.bts.agch_done_dropped == 1u);
    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY; ++i) {
        unsigned slot = (rf.bts.agch_done_head + i) %
                        GSM_BTS_DONE_RING_CAPACITY;

        expect_agch_identity(&rf.bts.agch_done_ring[slot], &expected[i]);
    }
    assert(p1_pop(&event) == 0);
    assert(rf.radio.p1_stream.poisoned);

    reset_acquisition();
    assert(p1_pop(&event) == 0);
    assert(rf.radio.p1_stream.poisoned);
    assert(rf.bts.agch_done_count == GSM_BTS_DONE_RING_CAPACITY);

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner, &before);
    baseline_p1();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner2, &after);
    assert(after.master_qs == before.master_qs);
    assert(rf.bts.agch_done_count == 0u);
    assert(rf.bts.agch_done_dropped == 1u);
    assert(rf.radio.p1_stream.agch_done_dropped_seen ==
           rf.bts.agch_done_dropped);
    assert(!rf.radio.p1_stream.poisoned);
}

static void check_assignment_ack(GsmUlBlock block)
{
    const GsmBtsRxAssignment *a = &rf.radio.rx_assignment;
    GsmBtsTrafficAssignmentState *s = &rf.bts.traffic_assignment;
    CobbaRfSdcchDlRequest req = {
        .assignment_generation = a->generation,
        .native_config_epoch = a->native_config_epoch,
        .block_fn = 150u,
        .meta = {.cfg_epoch = a->config_epoch, .source_seq = 21u,
                 .arfcn = a->arfcn, .bsic = a->bsic},
        .l2 = {0x03u, 0x64u, 0x21u, 0x06u, 0x2eu, 0x09u,
               0xa0u, 0x01u, 0u, 0x63u, 0x01u},
    };
    memset(req.l2 + 11, 0x2b, sizeof req.l2 - 11u);
    rf_traffic_assignment_queue(s, a, &req, 750000u, 765625u);
    assert(s->pub.pending && !s->pub.physically_delivered);
    block.lapdm.kind = GSM_UL_LAPDM_RR;
    block.l2[0] = 0x03u;
    block.l2[1] = 0x61u;
    block.meta.block_fn = 168u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    GsmBtsSdcchDlState sent = { .pub = {
        .history_valid = 1u, .source_seq = req.meta.source_seq,
        .block_fn = req.block_fn, .block_start_qs = 750000u, .block_end_qs = 765625u,
        .cfg_epoch = a->config_epoch, .assignment_generation = a->generation,
        .native_config_epoch = a->native_config_epoch,
    }};
    memcpy(sent.pub.l2, req.l2, sizeof sent.pub.l2);
    rf_traffic_assignment_delivered(s, &sent);
    assert(s->pub.physically_delivered);
    block.l2[1] = 0x41u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.l2[1] = 0x61u;
    block.meta.block_fn = 152u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.meta.block_fn = 168u;
    s->target.source_seq++;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    s->target.source_seq--;
    assert(rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    /* The caller retires the old collector only after consuming this block. */
    assert(!s->pub.bound && a->channel_type == 8u);
}

void test_p1_ul_bind_sdcch_era(void)
{
    GsmBtsAgch queued;
    GsmUlBlock block;
    CobbaRfNativeChannelConfig config = { .logical_channel = 0x80u, .arfcn = 1u };
    CobbaRfNativeChannelState native;
    uint32_t gen_before, gen_after;

    init_fixture();
    queued = queue_agch(0u);
    deliver_agch(&queued);
    /* AGCH activation installs an unbound SDCCH assignment. */
    assert(rf.radio.rx_assignment.channel_type == 8u);
    assert(rf.radio.rx_assignment.native_config_epoch == 0u);
    gen_before = rf.radio.native_channel.generation;

    /* IA delivery installs the assignment, but cannot mint a native era. */
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(!native.valid && native.generation == gen_before);

    memset(&block, 0, sizeof block);
    block.decode_result = GSM_UL_DECODE_OK;
    block.lapdm.sapi = 0u;
    block.meta.cfg_epoch = rf.radio.rx_assignment.generation;
    block.meta.source_seq = 1u;
    block.meta.arfcn = rf.radio.rx_assignment.arfcn;
    block.meta.bsic = rf.radio.rx_assignment.bsic;
    block.meta.tn = rf.radio.rx_assignment.tn;
    block.meta.subslot = rf.radio.rx_assignment.subslot;
    block.meta.tsc = rf.radio.rx_assignment.tsc;
    block.lapdm.kind = GSM_UL_LAPDM_SABM;
    block.l2[0] = 0x01u;
    block.l2[1] = 0x3fu;
    block.l2[2] = 0x01u;
    block.meta.cfg_epoch++;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.meta.cfg_epoch--;
    block.meta.tn ^= 1u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.meta.tn ^= 1u;
    block.decode_result = GSM_UL_DECODE_BAD_FIRE;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.decode_result = GSM_UL_DECODE_OK;
    block.lapdm.sapi = 3u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.lapdm.sapi = 0u;
    block.l2[2] = 0xffu;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    assert(!rf.radio.rx_assignment.native_config_epoch);
    assert(rf.radio.native_channel.generation == gen_before);

    block.l2[2] = 1u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    gen_after = gen_before + 1u;
    if (!gen_after)
        gen_after = 1u;
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid && native.generation == gen_after &&
           native.logical_channel == config.logical_channel &&
           native.arfcn == config.arfcn);
    assert(rf.radio.rx_assignment.native_config_epoch == gen_after);

    assert(rf_p1_ul_enqueue(&rf.radio, &block,
                            &rf.radio.rx_assignment) == 1);
    /* A retransmitted SABM preserves the binding and queued evidence. */
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    assert(rf.radio.native_channel.generation == gen_after);
    assert(rf.radio.rx_assignment.native_config_epoch == gen_after);
    /* Later ULs keep the accepted config stable. */
    assert(rf_p1_ul_enqueue(&rf.radio, &block,
                            &rf.radio.rx_assignment) == 1);
    assert(rf.radio.native_channel.generation == gen_after);
    assert(rf.radio.rx_assignment.native_config_epoch == gen_after);
    /* The BTS receiver snapshot mirrors the bound era so the target
     * receive gate admits fresh records (reason-12 regression). */
    {
        CobbaRfTxReceiverState receiver;

        rf.bts_on = 1;
        assert(rf_tx_receiver_snapshot(&rf.bts, &rf.radio, &rf.handset,
                                       &rf.observer, &rf.bts_on,
                                       &rf.bts_phase_qs, &rf.ctsi_oracle,
                                       &rf.ctsi_bcch_sch, &rf.log_on,
                                       &rf.lcg,
                                       &receiver) == 1);
        assert(receiver.assignment_native_config_epoch == gen_after);
    }

    check_assignment_ack(block);

    /* A stale/mismatched accepted config retires the era without binding. */
    config.arfcn++;
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_native_channel_configure(&owner, &config) == 0);
    }
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid && native.generation != gen_after &&
           rf.radio.rx_assignment.native_config_epoch == 0u &&
           !rf.radio.rx_assignment.valid);
}

static void check_sdcch_handoff(void)
{
    const GsmBtsRxAssignment prior = rf.radio.rx_assignment;
    GsmUlBlock block = {
        .decode_result = GSM_UL_DECODE_OK,
        .meta = {.cfg_epoch = prior.generation, .source_seq = 77u, .block_fn = 168u,
                 .arfcn = prior.arfcn, .bsic = prior.bsic, .tn = prior.tn,
                 .subslot = prior.subslot, .tsc = prior.tsc},
    };
    CobbaRfP1Event event;
    CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
    baseline_p1();
    block.l2[2] = 1u;
    check_assignment_ack(block);
    const GsmBtsTrafficAssignment *p = &rf.bts.traffic_assignment.pub;
    const CobbaRfNativeChannelConfig target = {
        .channel_type = p->channel_type, .tn = p->tn, .arfcn = p->arfcn,
        .logical_channel = p->logical_channel,
    };
    const uint8_t answer[] = {0x01u, 0x66u, 0x09u, 0x83u, 0x07u};
    memset(block.l2, 0x2b, sizeof block.l2);
    memcpy(block.l2, answer, sizeof answer);
    assert(!gsm_ul_classify_l2(block.l2, &block.lapdm));
    assert(rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.l2[1] = 0x46u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.l2[1] = 0x64u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.l2[1] = 0x66u;
    block.l2[2] |= 2u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.l2[2] = 9u;
    block.lapdm.sapi = 3u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.lapdm.sapi = 0u;
    block.meta.block_fn = 152u;
    assert(!rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    block.meta.block_fn = 168u;
    assert(rf_sdcch_uplink_received(&rf.bts, &rf.radio, &block));
    assert(rf_p1_ul_enqueue(&rf.radio, &block, &prior));
    assert(cobba_rf_native_channel_configure(&owner, &target));
    assert(!rf.radio.p1_ul_queue.count && p->bound);
    assert(!rf_p1_ul_enqueue(&rf.radio, &block, &prior));
    GsmBtsRxAssignment stale = prior;
    stale.native_config_epoch++;
    rf_p1_ul_handoff(&rf.bts, &rf.radio, &block, &stale);
    assert(!rf.radio.p1_ul_queue.count);
    rf_p1_ul_handoff(&rf.bts, &rf.radio, &block, &prior);
    assert(p1_pop(&event) && event.type == COBBA_RF_P1_UL_BLOCK);
    assert(event.assignment_generation == prior.generation && event.channel_type == 8u);
    assert(event.ul.meta.source_seq == 77u && !memcmp(event.ul.l2, block.l2, sizeof block.l2));
    assert(p1_pop(&event) && event.type == COBBA_RF_P1_ASSIGNMENT);
    assert(event.assignment_generation == p->bound_assignment_generation && event.channel_type == 1u);
    rf_p1_ul_handoff(&rf.bts, &rf.radio, &block, &prior);
    assert(!rf.radio.p1_ul_queue.count && !p1_pop(&event));
}

/* Repeating a high-level receiver selection must preserve the live link
 * and the queued downlink. */
void test_p1_ul_bind_sdcch_era_idempotent_repost(void)
{
    GsmBtsAgch queued;
    CobbaRfNativeChannelConfig config = { .logical_channel = 0x80u, .arfcn = 1u };
    CobbaRfNativeChannelState native;
    uint32_t gen_after, rx_gen, rx_epoch;

    init_fixture();
    queued = queue_agch(0u);
    deliver_agch(&queued);
    assert(rf.radio.rx_assignment.channel_type == 8u);
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_native_channel_configure(&owner, &config) == 1);
    }
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid);
    gen_after = native.generation;
    assert(rf.radio.rx_assignment.valid);
    assert(rf.radio.rx_assignment.native_config_epoch == gen_after);
    rx_gen = rf.radio.rx_assignment.generation;
    rx_epoch = rf.radio.rx_assignment.native_config_epoch;

    /* Identical typed selection. */
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_native_channel_configure(&owner, &config) == 1);
    }
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid && native.generation == gen_after);
    assert(rf.radio.rx_assignment.valid);
    assert(rf.radio.rx_assignment.generation == rx_gen);
    assert(rf.radio.rx_assignment.native_config_epoch == rx_epoch);
    check_sdcch_handoff();
}
