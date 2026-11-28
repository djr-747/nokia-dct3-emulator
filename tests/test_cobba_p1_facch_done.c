#include "mad2/cobba.h"
#include "harness/diagnostics/contract.h"
#include "harness/p1_stream.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static CobbaRfState rf;
static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

static void master_cycle_qs(uint64_t qs)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_master_cycle(&cobba_owner, qs * 12u, NULL);
}

static void configure_facch_receiver(void)
{
    CobbaRfBtsConfig cfg;
    GsmBtsRxAssignment assignment;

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
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_align_sch(&cobba_owner3);
    assert(rf.bts_locked);

    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = 1u;
    assignment.tn = 1u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    assignment.config_epoch = rf.bts.epoch;
    assignment.generation = rf.bts.assignment_generation + 1u;
    if (assignment.generation == 0u)
        assignment.generation = 1u;
    rf.bts.assignment_generation = assignment.generation;
    rf.radio.rx_assignment = assignment;
    rf.handset.synth_arfcn = assignment.arfcn;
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

static void capture_facch(const GsmBtsFacchDl *ledger)
{
    for (unsigned burst = 0u; burst < GSM_BTS_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)ledger->burst_fn[burst] * 5000u +
                              (uint64_t)ledger->tn * 625u + 625u + 32u;

        master_cycle_qs(capture_qs);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
        cobba_rf_latch_frame_capture(&cobba_owner, ledger->arfcn, legacy_capture_geometry);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_capture_peek_fn(&cobba_owner2, 64u) == ledger->burst_fn[burst]);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_capture_peek_burst(&cobba_owner3, 64u) == 'D');
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&rf);
        cobba_rf_fifo_flush_capture(&cobba_owner4);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner5, 64u) == 1);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&rf);
        cobba_rf_clock_block(&cobba_owner6, ledger->arfcn, 1u);
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&rf);
        (void)cobba_rf_sample(&cobba_owner7, ledger->arfcn);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&rf);

        /* Hold-in-flight conformance: retire the readout so the next burst
         * latches onto an idle bank and publishes directly. */
        if (rf.radio.capture_active &&
            rf.radio.capture_cursor < rf.radio.capture_count)
            cobba_rf_clock_block(&cobba_owner8, ledger->arfcn,
                rf.radio.capture_count - rf.radio.capture_cursor);
    }
}

static GsmBtsFacchDl complete_facch(unsigned ordinal)
{
    CobbaRfContractState clock;
    CobbaRfFacchDlRequest request;
    GsmBtsFacchDl ledger;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner, &clock);
    memset(&request, 0, sizeof request);
    for (unsigned i = 0u; i < sizeof request.l2; ++i)
        request.l2[i] = (uint8_t)(0x20u + ordinal + i);
    request.meta.block_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) /
                                       5000u) % GSM_UA_FN_MODULUS);
    request.meta.cfg_epoch = rf.radio.rx_assignment.config_epoch;
    request.meta.source_seq = 7001u + ordinal;
    request.meta.arfcn = rf.radio.rx_assignment.arfcn;
    request.meta.bsic = rf.radio.rx_assignment.bsic;
    request.meta.tn = rf.radio.rx_assignment.tn;
    request.meta.subslot = rf.radio.rx_assignment.subslot;
    request.meta.tsc = rf.radio.rx_assignment.tsc;
    request.assignment_generation = rf.radio.rx_assignment.generation;
    request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    request.provenance = 0x4Bu;
    request.externally_validated = 1u;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);

    {
        uint64_t uplink_frame =
            (clock.master_qs + clock.bts_phase_qs) / 5000u;
        uint64_t delta = (request.block_fn + GSM_UA_FN_MODULUS -
                          request.meta.block_fn) % GSM_UA_FN_MODULUS;
        uint64_t start_qs = (uplink_frame + delta) * 5000u +
                            (uint64_t)request.meta.tn * 625u;

        master_cycle_qs(start_qs + 21u);
    }
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner2, &request) == 1);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_facch_dl_ledger(&cobba_owner3, &ledger);
    assert(ledger.pending && !ledger.air_pending);
    capture_facch(&ledger);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_facch_dl_ledger(&cobba_owner4, &ledger);
    master_cycle_qs(ledger.capture_deadline_qs + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_facch_dl_ledger(&cobba_owner5, &ledger);
    assert(!ledger.pending && !ledger.air_pending);
    assert(ledger.delivered == ordinal + 1u);
    return ledger;
}

void test_p1_facch_done_queue(void)
{
    GsmBtsFacchDl expected[GSM_BTS_DONE_RING_CAPACITY];
    CobbaRfP1Event event;
    CobbaRfContractState before, after;

    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    cobba_rf_state_init(&rf);
    configure_facch_receiver();

    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY + 1u; ++i) {
        GsmBtsFacchDl completed = complete_facch(i);

        if (i < GSM_BTS_DONE_RING_CAPACITY)
            expected[i] = completed;
    }

    assert(rf.bts.facch_done_count == GSM_BTS_DONE_RING_CAPACITY);
    assert(rf.bts.facch_done_dropped == 1u);
    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY; ++i) {
        unsigned slot = (rf.bts.facch_done_head + i) %
                        GSM_BTS_DONE_RING_CAPACITY;
        const GsmBtsFacchDl *saved = &rf.bts.facch_done_ring[slot];

        assert(saved->source_seq == expected[i].source_seq);
        assert(saved->uplink_block_fn == expected[i].uplink_block_fn);
        assert(saved->block_fn == expected[i].block_fn);
        assert(saved->delivery_fn == expected[i].delivery_fn);
        assert(memcmp(saved->l2, expected[i].l2, sizeof saved->l2) == 0);
    }

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 0);
    assert(rf.radio.p1_stream.poisoned);

    reset_acquisition();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    assert(cobba_rf_p1_stream_pop(&cobba_owner2, &event) == 0);
    assert(rf.radio.p1_stream.poisoned);
    assert(rf.bts.facch_done_count == GSM_BTS_DONE_RING_CAPACITY);

    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner3, &before);
    baseline_p1();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&rf);
    cobba_rf_contract_state(&cobba_owner4, &after);
    assert(after.master_qs == before.master_qs);
    assert(rf.bts.facch_done_count == 0u);
    assert(rf.bts.facch_done_dropped == 1u);
    assert(rf.radio.p1_stream.facch_done_dropped_seen ==
           rf.bts.facch_done_dropped);
    assert(!rf.radio.p1_stream.poisoned);
}
