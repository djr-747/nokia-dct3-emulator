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

void test_p1_ul_bind_sdcch_era(void)
{
    GsmBtsAgch queued;
    GsmUlBlock block;
    const uint8_t op02[] = {
        0x04u, 0x05u, 0x05u, 0x00u, 0x02u, 0x71u, 0x01u, 0x80u,
        0x80u, 0x00u, 0x00u, 0x01u, 0x40u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u
    };
    CobbaRfNativeChannelConfig config;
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

    assert(cobba_rf_native_channel_parse(op02, sizeof op02, &config) == 1);
    assert(config.logical_channel == 0x80u && config.arfcn == 1u &&
           config.channel_type == 0u);
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_native_channel_configure(&owner, &config) == 1);
    }
    gen_after = gen_before + 1u;
    if (!gen_after)
        gen_after = 1u;
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid && native.generation == gen_after &&
           native.logical_channel == config.logical_channel &&
           native.arfcn == config.arfcn);
    assert(rf.radio.rx_assignment.native_config_epoch == gen_after);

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
    assert(rf_p1_ul_enqueue(&rf.radio, &block,
                            &rf.radio.rx_assignment) == 1);
    /* A phone UL preserves the config-bound native era; it cannot create one. */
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

/* An identical op-02 re-post (the MCU's TCH-cfg/SDCCH-confirm retry when no
 * DL has arrived yet) is an idempotent success: it must not mint a new
 * native era, must not unbind the live assignment, and must not disturb the
 * queued SDCCH DL the retry is waiting for.  The pre-fix code treats every
 * accepted op-02 as a fresh epoch (P1 UL queue reset, SDCCH-DL invalidate,
 * UA invalidate, generation bump), so a retry destroys the very DL state it
 * waits on and flaps every epoch-gated observer. */
void test_p1_ul_bind_sdcch_era_idempotent_repost(void)
{
    GsmBtsAgch queued;
    const uint8_t op02[] = {
        0x04u, 0x05u, 0x05u, 0x00u, 0x02u, 0x71u, 0x01u, 0x80u,
        0x80u, 0x00u, 0x00u, 0x01u, 0x40u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u
    };
    CobbaRfNativeChannelConfig config;
    CobbaRfNativeChannelState native;
    uint32_t gen_after, rx_gen, rx_epoch;

    init_fixture();
    queued = queue_agch(0u);
    deliver_agch(&queued);
    assert(rf.radio.rx_assignment.channel_type == 8u);
    assert(cobba_rf_native_channel_parse(op02, sizeof op02, &config) == 1);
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

    /* Identical retry: same payload, same config. */
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_native_channel_configure(&owner, &config) == 1);
    }
    cobba_rf_native_channel_state(&rf.radio, &native);
    assert(native.valid && native.generation == gen_after);
    assert(rf.radio.rx_assignment.valid);
    assert(rf.radio.rx_assignment.generation == rx_gen);
    assert(rf.radio.rx_assignment.native_config_epoch == rx_epoch);
}
