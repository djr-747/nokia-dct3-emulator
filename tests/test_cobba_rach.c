#include "mad2/cobba.h"
#include "gsm/radio/clocks.h"
#include "harness/p1_stream.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "dsp/c54x/dsp54_rf_edge_contract.h"
#include "test_cobba_rach_source_windows.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Test-owned RF fixture (refactor Phase 6 flip 3/3): replaces the
 * removed process-global g_rf. Initialized in main() exactly like the
 * legacy static initializer via cobba_rf_state_init(). */
static CobbaRfState g_test_rf_state;

/* The DISC teardown seam is intentionally not part of the gsm-bts public
 * include exports; this fixture invokes the production boundary directly. */
void rf_disc_complete_teardown(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaObserverState *obs, int bts_on,
                               int bts_locked, uint64_t now_s);

static int p1_test_pop(CobbaRfP1Event *event)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    return cobba_rf_p1_stream_pop(&cobba_owner, event);
}

static void p1_test_master_cycle(uint64_t cycle)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, cycle, NULL);
}

static void p1_test_rach_service(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner);
}

static void p1_test_reset_acquisition(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner);
}

static void p1_test_align_sch(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner);
}

static const uint8_t expected_rach_extended_tail[GSM_RACH_EXT_TAIL_BITS] = {
    0,0,1,1,1,0,1,0,
};

 static void test_p27_iq_timing_and_guard(void)
{
    uint8_t burst[GSM_RACH_BURST_BITS];
    uint8_t received[GSM_RACH_BURST_BITS];
    uint8_t decoded = 0u;
    unsigned sync_errors = 99u, bit_errors = 99u;

    gsm_rach_encode(0x17u, 5u, burst);
    for (unsigned parity = 0u; parity < 2u; ++parity) {
        GsmRadioTxWave wave;
        uint64_t start_qs = 1000u + parity;
        uint64_t first_sample_qs = start_qs + parity;
        uint64_t first_guard_qs = start_qs + 4u * GSM_RACH_ACTIVE_BITS;
        int16_t iq[2];

        assert(gsm_radio_tx_wave_build_bits(
                   burst, GSM_RACH_ACTIVE_BITS, start_qs, &wave) == 0);
        assert(wave.start_absolute_qs == start_qs);
        assert(wave.sample_offset_qs == parity);
        assert(gsm_radio_tx_wave_sample_at(
                   &wave, first_sample_qs, iq) == 0);
        assert(iq[0] != 0 || iq[1] != 0);
        assert(gsm_radio_tx_wave_sample_at(
                   &wave, first_sample_qs +
                              2u * (2u * GSM_RACH_ACTIVE_BITS - 1u),
                   iq) == 0);
        assert(iq[0] != 0 || iq[1] != 0);

        /* Only 88 symbols are modulated. The remainder of the timed block and
         * every even-QS sample up to the 625-QS slot boundary are silent. */
        for (unsigned i = 2u * GSM_RACH_ACTIVE_BITS;
             i < GSM_RADIO_TX_WAVE_ACTIVE_SAMPLES; ++i)
            assert(wave.iq[i][0] == 0 && wave.iq[i][1] == 0);
        if (first_guard_qs & 1u)
            ++first_guard_qs;
        for (uint64_t qs = first_guard_qs;
             qs < start_qs + GSM_RADIO_TX_WAVE_SLOT_QS; qs += 2u) {
            assert(gsm_radio_tx_wave_sample_at(&wave, qs, iq) == 0);
            assert(iq[0] == 0 && iq[1] == 0);
        }
        assert(gsm_radio_tx_wave_sample_at(
                   &wave, parity ? start_qs : start_qs + 1u, iq) == -1);

        memset(received, 0, sizeof received);
        assert(gsm_radio_tx_wave_demodulate_bits(
                   &wave, GSM_RACH_ACTIVE_BITS, received) == 0);
        assert(gsm_rach_decode(received, 5u, &decoded,
                               &sync_errors, &bit_errors) ==
               GSM_RACH_DECODE_OK);
        assert(decoded == 0x17u && sync_errors == 0u && bit_errors == 0u);
    }
}

static void sample_words_at(uint64_t qs, uint16_t out[64])
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, qs * 12u, NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner2, 1u, 64u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (unsigned i = 0; i < 64u; i++)
        out[i] = cobba_rf_sample(&cobba_owner3, 1u);
}

static void test_epoch_extension(void)
{
    assert(cobba_rf_rach_next_fn(0x00000000u, 0x0000u) == 0x00010000u);
    assert(cobba_rf_rach_next_fn(0x00000001u, 0x0005u) == 0x00000005u);
    assert(cobba_rf_rach_next_fn(0x0001FFFEu, 0xFFFFu) == 0x0001FFFFu);
    assert(cobba_rf_rach_next_fn(0x0001FFFFu, 0x0000u) == 0x00020000u);
}

static void test_native_edge_schedule_and_decode(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    CobbaRfContractState before, after;
    GsmBtsRach ledger;
    GsmBtsAgch agch;
    GsmBtsRxAssignment receiver_assignment;
    CobbaRfTxReceiverState receiver;
    CobbaRfTxBridgeStats tx_stats;
    GsmUlBlock tx_block;
    uint8_t air_before[GSM_RACH_BURST_BITS];
    uint16_t agch_samples[64];
    uint16_t paging_samples[64];
    uint8_t decoded = 0;
    unsigned sync_errors = 99, bit_errors = 99;
    unsigned epoch_before;
    uint64_t block_start;
    uint32_t native_base_frame = 0u;
    uint32_t native_base_pos = 0u;
    uint64_t native_base_qs = 0u;
    uint32_t native_expected_block_fn = 0u;
    unsigned second_duplicate_before = 0u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    /* The BTS-owned assignment comes from the delivered IA. MDI records are
     * diagnostic and do not install or bind RF state. */
    /* Config admission is itself frozen: an in-range but noncanonical
     * allocation must not change the serving snapshot or its epoch. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    unsigned cfg_epoch = cobba_rf_rach_epoch(&cobba_owner2);
    CobbaRfBtsConfig bad_cfg = cfg;
    bad_cfg.agch_tn = 2u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner3, &bad_cfg);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner4) == cfg_epoch);
    bad_cfg = cfg; bad_cfg.agch_subslot = 1u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner5, &bad_cfg);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner6) == cfg_epoch);
    bad_cfg = cfg; bad_cfg.agch_tsc = 4u;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner7, &bad_cfg);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner8) == cfg_epoch);
    bad_cfg = cfg; bad_cfg.agch_arfcn = 2u;
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner9, &bad_cfg);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner10) == cfg_epoch);
    bad_cfg = cfg; bad_cfg.agch_assignment_valid = 0u;
    bad_cfg.agch_arfcn = 2u;
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner11, &bad_cfg);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner12) == cfg_epoch);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner13, 0, NULL);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner14, &before);
    assert(before.bts_timeline && !before.bts_locked);
    assert(before.bts_phase_qs == 17u);

    /* W0=0 is not a command edge, and a 0x0400 request before the serving
     * timeline is locked is rejected without creating a pending event. */
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner15, 0x0000u, 0x0000u, 5u, 0x1DF0u) == 0);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner16, 0x0400u, 0x0000u, 5u, 0x1DF0u) == 0);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner17, &ledger);
    assert(!ledger.pending && ledger.invalid_lock_count == 1u);

    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner18);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner19, &after);
    assert(after.bts_locked && after.serving_bsic_valid);
    assert(after.serving_bsic == 5u);

    /* The request is a snapshot only: current immutable timeline values and
     * the RF emission cursor must be unchanged by accepting the edge. */
    before = after;
    /* Snapshot the canonical native tuple: RA=00, delta=2, base=1DF3
     * produces the next target low word 1DF5. */
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner20, 0x0400u, 0x0000u, 0x0002u, 0x1DF3u) == 1);
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner21, &after);
    assert(after.master_cycle == before.master_cycle);
    assert(after.master_qs == before.master_qs);
    assert(after.emitted_qs == before.emitted_qs);
    assert(after.frame == before.frame && after.pos == before.pos);

    /* A held command level cannot duplicate a pending request. */
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner22, 0x0400u, 0x00FFu, 0x1234u, 0x5678u) == 0);
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner23, &ledger);
    assert(ledger.pending && ledger.request_count == 1u);
    assert(ledger.duplicate_count == 1u);
    assert(ledger.request_ra_word == 0x0000u);
    assert(ledger.request_delta_word == 0x0002u);
    assert(ledger.request_base_word == 0x1DF3u);
    assert(ledger.target_low16 == 0x1DF5u);
    assert(ledger.target_fn == 0x1DF5u);

    /* Establish a previous scheduled-air sample before the target, then jump
     * across TS0 without ever servicing at position zero.  The producer must
     * timestamp the exact target edge rather than require fn/pos == target/0. */
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner24);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner25, (uint64_t)ledger.target_fn * 5000u * 12u - 20u * 12u, NULL);
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner26, &after);
    assert((uint64_t)after.master_qs + after.bts_phase_qs <
           (uint64_t)ledger.target_fn * 5000u);
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner27);
    CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner28, (uint64_t)ledger.target_fn * 5000u * 12u + 20u * 12u, NULL);
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner29, &after);
    assert((uint64_t)after.master_qs + after.bts_phase_qs >
           (uint64_t)ledger.target_fn * 5000u);
    CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner30);
    CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner31, &ledger);
    assert(!ledger.pending && ledger.air_pending);
    assert(ledger.emitted == 1u && ledger.air_emitted == 1u);
    assert(ledger.decoded == 0u && ledger.air_consumed == 0u);
    assert(ledger.emitted_fn == 0x1DF5u);
    assert(ledger.air_start_qs == (uint64_t)0x1DF5u * 5000u);
    assert(ledger.air_active_end_qs == ledger.air_start_qs + 352u);
    assert(ledger.air_slot_end_qs == ledger.air_start_qs + 625u);
    assert(ledger.air_end_qs == ledger.air_slot_end_qs);
    assert(ledger.emitted_ts == 0u);
    assert(ledger.emitted_ra == 0u && ledger.decoded_ra == 0u);
    assert(ledger.emitted_bsic == 5u);
    assert(ledger.active_bits == GSM_RACH_ACTIVE_BITS);
    assert(ledger.guard_bits == GSM_RACH_BURST_BITS - GSM_RACH_ACTIVE_BITS);
    assert(ledger.decode_result == GSM_RACH_DECODE_BAD_ARGUMENT);
    assert(ledger.sync_errors == 0u && ledger.bit_errors == 0u);
    for (unsigned i = GSM_RACH_ACTIVE_BITS; i < GSM_RACH_BURST_BITS; i++)
        assert(ledger.burst_bits[i] == 0u);
    assert(!memcmp(ledger.burst_bits, expected_rach_extended_tail,
                   GSM_RACH_EXT_TAIL_BITS));
    assert(memcmp(ledger.burst_bits, ledger.air_bits,
                  GSM_RACH_BURST_BITS) == 0);

    /* An already-emitted physical-air record is still queued for the BTS;
     * another request must not replace it or create a second pending tuple. */
    memcpy(air_before, ledger.air_bits, sizeof air_before);
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner32, 0x0400u, 0x00A5u, 1u, 0x1E20u) == 0);
    CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner33, &ledger);
    assert(!ledger.pending && ledger.air_pending);
    assert(ledger.request_count == 1u && ledger.duplicate_count == 2u);
    assert(ledger.emitted_fn == 0x1DF5u && ledger.air_fn == 0x1DF5u);
    assert(memcmp(air_before, ledger.air_bits, sizeof air_before) == 0);

    /* The BTS-side assertion is a later decode of the physical-air queue,
     * never a direct RA handoff or same-stack encoder result. */
    CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner34, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
    CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner35);
    CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner36, &ledger);
    assert(!ledger.air_pending && ledger.air_consumed == 1u);
    assert(ledger.decoded == 1u && ledger.decoded_fn == 0x1DF5u);
    assert(ledger.decoded_bsic == 5u && ledger.decoded_ra == 0u);
    assert(ledger.decode_result == GSM_RACH_DECODE_OK);
    assert(ledger.sync_errors == 0u && ledger.bit_errors == 0u);
    assert(gsm_rach_decode(ledger.burst_bits, 5u, &decoded,
                           &sync_errors, &bit_errors) == GSM_RACH_DECODE_OK);
    assert(decoded == 0u && sync_errors == 0u && bit_errors == 0u);

    /* The successful physical decode creates one BTS-owned IA transaction.
     * It is queued for the next strictly-future C block (T3=22), with the
     * frozen assignment and request reference taken from the RACH FN. */
    CobbaRfOwner cobba_owner37 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner37, &agch);
    assert(agch.pending && !agch.air_pending);
    assert(agch.seq == 1u && agch.source_seq == 1u);
    CobbaRfOwner cobba_owner38 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(agch.cfg_epoch == cobba_rf_rach_epoch(&cobba_owner38));
    assert(agch.rach_fn == 0x1DF5u && agch.block_fn == 0x1DF8u);
    assert(agch.ra == 0u && agch.bsic == 5u && agch.ts == 0u);
    assert(agch.assignment_tn == 1u && agch.assignment_subslot == 0u);
    assert(agch.assignment_tsc == 5u && agch.assignment_arfcn == 1u);
    assert(agch.l2[0] == 0x2Du && agch.l2[4] == 0x41u);
    assert(agch.l2[5] == 0xA0u && agch.l2[6] == 0x01u);
    assert(agch.l2[7] == 0x00u && agch.l2[8] == 0x2Au &&
           agch.l2[9] == 0x79u);
    assert(agch.l2[10] == 0u && agch.l2[11] == 0u);
    for (unsigned i = 12; i < GSM_AGCH_L2_BYTES; i++)
        assert(agch.l2[i] == 0x2Bu);
    /* Queueing the exact IA is not receiver activation.  Until the complete
     * four-burst AGCH air record is delivered, the BTS has no dedicated
     * assignment to validate uplink traffic against. */
    CobbaRfOwner cobba_owner39 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner39, &receiver_assignment) == 0);

    /* The four-burst waveform is emitted by a scheduled-coordinate crossing;
     * no exact-pos-0 poll is required. */
    block_start = agch.block_start_qs;
    CobbaRfOwner cobba_owner40 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner40, (block_start - 20u) * 12u, NULL);
    CobbaRfOwner cobba_owner41 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner41);
    CobbaRfOwner cobba_owner42 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner42, (block_start + 20u) * 12u, NULL);
    CobbaRfOwner cobba_owner43 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner43);
    CobbaRfOwner cobba_owner44 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner44, &agch);
    assert(!agch.pending && agch.air_pending && agch.emitted == 1u);
    assert(agch.assignment_pending == 1u);
    CobbaRfOwner cobba_owner45 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner45, &receiver_assignment) == 0);
    assert(agch.block_start_qs == block_start);
    assert(agch.block_active_end_qs == block_start + 3u * 5000u + RF_GMSK_WAVE_QS);
    assert(agch.block_slot_end_qs == agch.block_active_end_qs);

    /* Sample generation substitutes the IA only in that block; the ledger
     * remains air-pending until the independent timeline crosses its report
     * end.  A capture can therefore backfill the retained history later. */
    CobbaRfOwner cobba_owner46 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner46, (block_start + 88u) * 12u, NULL);
    CobbaRfOwner cobba_owner47 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner47, 1u, 64u);
    unsigned agch_nonzero = 0;
    for (unsigned i = 0; i < 64u; i++) {
        CobbaRfOwner cobba_owner48 = cobba_rf_owner_from_state(&g_test_rf_state);
        agch_samples[i] = cobba_rf_sample(&cobba_owner48, 1u);
        agch_nonzero |= ((int16_t)agch_samples[i] != 0);
    }
    assert(agch_nonzero);
    test_cobba_rach_assert_agch_source_window(&g_test_rf_state,
                                              agch.block_fn, 0, 0);
    test_cobba_rach_assert_agch_source_window(&g_test_rf_state,
                                              agch.block_fn, 0, 1);
    /* The end is an absolute BTS source coordinate, whereas master_cycle
     * takes RTC cycles. Preserve this fixture's configured source phase. */
    CobbaRfContractState agch_clock;
    cobba_rf_contract_state(&cobba_owner45, &agch_clock);
    assert(agch.block_slot_end_qs > agch_clock.bts_phase_qs);
    uint64_t agch_end_cycle =
        (agch.block_slot_end_qs - agch_clock.bts_phase_qs) * 12u;
    p1_test_master_cycle(agch_end_cycle - 12u);
    p1_test_rach_service();
    cobba_rf_contract_state(&cobba_owner45, &agch_clock);
    assert(agch_clock.master_qs + agch_clock.bts_phase_qs ==
           agch.block_slot_end_qs - 1u);
    cobba_rf_agch_ledger(&cobba_owner45, &agch);
    assert(agch.air_pending && agch.delivered == 0u);
    const GsmRadioCaptureGeometry common_geometry = { 64u, 64u, 0u };
    const uint64_t grant_slot = block_start + 3u * GSM_QS_PER_FRAME;
    assert(cobba_rf_latch_streaming_capture(&cobba_owner45, 1u,
                                            common_geometry, grant_slot) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner45, 64u));
    const unsigned grant_capture_epoch = g_test_rf_state.radio.capture_epoch;
    CobbaRfOwner cobba_owner49 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner49, agch_end_cycle, NULL);
    CobbaRfOwner cobba_owner50 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner50);
    CobbaRfOwner cobba_owner51 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner51, &agch);
    assert(!agch.pending && !agch.air_pending && agch.emitted == 1u &&
           agch.delivered == 1u);
    assert(!agch.assignment_pending && agch.assignment_activated == 1u);
    assert(g_test_rf_state.radio.capture_active);
    assert(g_test_rf_state.radio.capture_streaming);
    assert(g_test_rf_state.radio.capture_cursor == 64u);
    assert(g_test_rf_state.radio.capture_epoch == grant_capture_epoch);
    cobba_rf_contract_state(&cobba_owner51, &agch_clock);
    assert(agch_clock.master_qs + agch_clock.bts_phase_qs ==
           agch.block_slot_end_qs);
    cobba_rf_rach_service(&cobba_owner51);
    cobba_rf_agch_ledger(&cobba_owner51, &agch);
    assert(agch.emitted == 1u && agch.delivered == 1u &&
           !agch.pending && !agch.air_pending);
    test_cobba_rach_assert_agch_source_window(&g_test_rf_state,
                                              agch.block_fn, 1, 0);
    test_cobba_rach_assert_agch_source_window(&g_test_rf_state,
                                              agch.block_fn, 1, 1);
    CobbaRfOwner cobba_owner52 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner52, &receiver_assignment) == 1);
    assert(receiver_assignment.valid && receiver_assignment.locked &&
           receiver_assignment.config_frozen);
    assert(receiver_assignment.channel_type == 8u &&
           receiver_assignment.subslot == 0u && receiver_assignment.tn == 1u);
    assert(receiver_assignment.tsc == 5u && receiver_assignment.arfcn == 1u &&
           receiver_assignment.bsic == 5u);
    assert(receiver_assignment.config_epoch == agch.cfg_epoch);
    assert(receiver_assignment.native_config_epoch == 0u);
    assert(receiver_assignment.source_seq == agch.source_seq &&
           receiver_assignment.transaction_seq == agch.seq &&
           receiver_assignment.block_fn == agch.block_fn &&
           receiver_assignment.delivery_fn == agch.delivery_fn);
    /* An IA reserves the receiver. It does not prove that the handset
     * has established a dedicated link. */
    CobbaRfNativeChannelState native_state;
    cobba_rf_native_channel_state(&g_test_rf_state.radio, &native_state);
    assert(native_state.valid == 0u);
    CobbaRfOwner cobba_owner53 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner53, &receiver_assignment) == 1);
    assert(receiver_assignment.native_config_epoch == 0u);
    assert(receiver_assignment.source_seq == agch.source_seq &&
           receiver_assignment.transaction_seq == agch.seq &&
           receiver_assignment.block_fn == agch.block_fn &&
           receiver_assignment.delivery_fn == agch.delivery_fn);

    /* Production seam: the BTS observes the active receiver assignment at
     * the start, the native lane collector queues four physical bursts, and
     * only a later BTS-clock crossing consumes them.  No same-call decoder or
     * direct RA handoff is involved. */
    memset(&receiver, 0, sizeof receiver);
    receiver.valid = 1u;
    receiver.locked = 1u;
    receiver.config_frozen = 1u;
    receiver.assignment_generation = receiver_assignment.generation;
    receiver.assignment_config_epoch = receiver_assignment.config_epoch;
    receiver.assignment_native_config_epoch = 0u;
    receiver.channel_type = receiver_assignment.channel_type;
    receiver.tn = receiver_assignment.tn;
    receiver.subslot = receiver_assignment.subslot;
    receiver.tsc = receiver_assignment.tsc;
    receiver.arfcn = receiver_assignment.arfcn;
    receiver.bsic = receiver_assignment.bsic;
    native_base_frame = g_test_rf_state.radio.fn;
    native_base_pos = g_test_rf_state.radio.last_sched_pos;
    native_base_qs = g_test_rf_state.bts.clock.qs;
    native_expected_block_fn = native_base_frame;
    if (native_base_pos >= receiver.tn * 625u)
        native_expected_block_fn =
            (native_expected_block_fn + 1u) % GSM_FN_MODULUS;
    CobbaRfTxTiming tx_timing = test_cobba_rach_native_timing(
        native_base_qs * GSM_QS_PER_MCU_CYCLE, native_base_frame);
    CobbaRfOwner cobba_owner54 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner54, &tx_timing, &receiver);
    test_cobba_rach_native_publish_lanes(&g_test_rf_state);
    CobbaRfOwner cobba_owner55 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner55, &tx_timing);
    tx_timing.now_cycle = native_base_qs * GSM_QS_PER_MCU_CYCLE +
                          (625u + 4u * 5000u) * 12u;
    CobbaRfOwner cobba_owner56 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner56, &tx_timing);
    /* Establish the receive cursor before the queued bursts have completed;
     * an initial poll at their end is intentionally classified as missed. */
    receiver.master_cycle = native_base_qs * GSM_QS_PER_MCU_CYCLE + 1u;
    CobbaRfOwner cobba_owner57 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner57, &tx_timing, &receiver);
    receiver.master_cycle = native_base_qs * GSM_QS_PER_MCU_CYCLE +
                            ((625u + 4u * 5000u) + 592u) * 12u;
    CobbaRfOwner cobba_owner58 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner58, &tx_timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &tx_block) == 1);
    assert(tx_block.decode_result == GSM_UL_DECODE_OK &&
           tx_block.lane_mask == 0x0Fu);
    assert(tx_block.meta.block_fn == native_expected_block_fn &&
           tx_block.meta.tn == 1u &&
           tx_block.meta.subslot == 0u && tx_block.meta.tsc == 5u &&
           tx_block.meta.arfcn == 1u && tx_block.meta.bsic == 5u);
    assert(tx_block.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(!memcmp(tx_block.l2, (const uint8_t[]){
                       0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
                       0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
                       0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
                   }, 23u));
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &tx_stats);
    assert(tx_stats.bts_consumed == 4u && tx_stats.bts_decoded == 1u &&
           tx_stats.bts_rejected == 0u);

    /* The first valid on-air SABM binds the reserved SDCCH. A rejected
     * second RACH must preserve that exact channel and assignment. */
    const uint32_t sabm_epoch =
        test_cobba_rach_assert_sabm_link(&g_test_rf_state, &receiver_assignment);

    /* The lane fixture advances the shared producer cursor to stamp four
     * absolute frames.  Restore the pre-fixture cursor before continuing with
     * the independent RACH succession below; published TX records retain
     * their immutable stamps and the native result above is already consumed. */
    g_test_rf_state.radio.fn = native_base_frame;
    g_test_rf_state.radio.last_sched_pos = native_base_pos;
    g_test_rf_state.bts.clock.qs = native_base_qs;
    g_test_rf_state.bts.clock.cycle =
        native_base_qs * GSM_QS_PER_MCU_CYCLE;

    /* The next C block is still the immutable Paging Fill.  It must produce a
     * real CCCH waveform, but never reuse the completed IA's four-burst data. */
    sample_words_at(block_start + 4u * 5000u + 88u, paging_samples);
    unsigned paging_nonzero = 0;
    for (unsigned i = 0; i < 64u; i++)
        paging_nonzero |= ((int16_t)paging_samples[i] != 0);
    assert(paging_nonzero);
    assert(memcmp(agch_samples, paging_samples, sizeof agch_samples) != 0);

    /* A second physical RACH is decoded, but the dedicated link prevents
     * a second assignment. */
    CobbaRfContractState second_now;
    CobbaRfOwner cobba_owner59 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner59, &second_now);
    CobbaRfOwner cobba_owner59b = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_agch_ledger(&cobba_owner59b, &agch);
    second_duplicate_before = agch.duplicate_count;
    CobbaRfOwner cobba_owner60 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner60);
    CobbaRfOwner cobba_owner61 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner61, 0x0400u, 0x0001u, 2u,
                                 (uint16_t)second_now.frame) == 1);
    CobbaRfOwner cobba_owner62 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner62, &ledger);
    uint32_t second_target = ledger.target_fn;
    CobbaRfOwner cobba_owner63 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner63);
    CobbaRfOwner cobba_owner64 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner64, (uint64_t)second_target * 5000u * 12u - 20u * 12u, NULL);
    CobbaRfOwner cobba_owner65 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner65);
    CobbaRfOwner cobba_owner66 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner66, (uint64_t)second_target * 5000u * 12u + 20u * 12u, NULL);
    CobbaRfOwner cobba_owner67 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner67);
    CobbaRfOwner cobba_owner68 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner68, &ledger);
    assert(ledger.pending == 0u && ledger.air_pending == 1u);
    assert(ledger.emitted == 2u && ledger.emitted_ra == 1u);
    CobbaRfOwner cobba_owner69 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner69, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
    CobbaRfOwner cobba_owner70 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner70);
    CobbaRfOwner cobba_owner71 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner71, &ledger);
    assert(!ledger.air_pending && ledger.air_consumed == 2u);
    assert(ledger.decoded == 2u && ledger.decoded_ra == 1u);
    CobbaRfOwner cobba_owner72 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner72, &agch);
    /* Once the native SABM has activated the dedicated link, a later RACH
     * cannot queue a second AGCH/IA transaction. */
    assert(agch.seq == 1u && !agch.pending && !agch.air_pending);
    assert(agch.request_count == 1u &&
           agch.duplicate_count == second_duplicate_before + 1u);
    assert(!agch.assignment_pending && !agch.staged_valid);

    /* No second physical IA exists after the dedicated-link rejection; the
     * first delivered assignment remains the active BTS identity. */
    CobbaRfOwner cobba_owner74 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner74, &agch);
    assert(!agch.pending && !agch.air_pending && agch.delivered == 1u);
    assert(receiver_assignment.transaction_seq == 1u);
    assert(test_cobba_rach_assert_sabm_link(&g_test_rf_state, &receiver_assignment)
           == sabm_epoch);

    /* The second RACH was already rejected because the dedicated link is
     * active.  Model the real physical release boundary here as an already
     * delivered DISC, rather than mutating the fixture's assignment fields. */
    const unsigned agch_requests_before_teardown = agch.request_count;
    const unsigned agch_duplicates_before_teardown = agch.duplicate_count;
    const unsigned agch_delivered_before_teardown = agch.delivered;
    const unsigned assignment_generation_before_teardown =
        g_test_rf_state.bts.assignment_generation;
    rf_disc_complete_teardown(&g_test_rf_state.bts, &g_test_rf_state.radio,
                              &g_test_rf_state.observer,
                              g_test_rf_state.bts_on,
                              g_test_rf_state.bts_locked,
                              g_test_rf_state.bts.clock.qs);
    assert(!g_test_rf_state.radio.rx_assignment.valid);
    assert(!rf_dedicated_link_established(&g_test_rf_state.bts,
                                          &g_test_rf_state.radio));
    assert(g_test_rf_state.bts.assignment_generation !=
           assignment_generation_before_teardown);
    /* DISC releases the BTS grant independently of the last observed
     * handset tuning. Neither a second SABM nor a retune occurred. */
    cobba_rf_native_channel_state(&g_test_rf_state.radio, &native_state);
    assert(native_state.valid && native_state.generation == sabm_epoch);
    assert(g_test_rf_state.radio.rx_assignment.native_config_epoch == 0u);
    CobbaRfOwner cobba_owner_teardown =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner_teardown, &agch);
    assert(agch.request_count == agch_requests_before_teardown &&
           agch.duplicate_count == agch_duplicates_before_teardown &&
           agch.delivered == agch_delivered_before_teardown);

    /* Leave a fresh IA queued so the following BTS reconfiguration still
     * proves that pending physical assignment state is dropped atomically. */
    CobbaRfContractState third_now;
    CobbaRfOwner cobba_owner82 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner82, &third_now);
    CobbaRfOwner cobba_owner83 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner83);
    CobbaRfOwner cobba_owner84 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner84, 0x0400u, 0x0002u, 2u,
                                 (uint16_t)third_now.frame) == 1);
    CobbaRfOwner cobba_owner85 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner85, &ledger);
    assert(ledger.pending == 1u);

    /* Complete a third assignment to verify successive BTS-owned generations. */
    uint32_t third_target = ledger.target_fn;
    CobbaRfOwner cobba_owner86 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner86);
    CobbaRfOwner cobba_owner87 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner87, (uint64_t)third_target * 5000u * 12u - 20u * 12u, NULL);
    CobbaRfOwner cobba_owner88 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner88);
    CobbaRfOwner cobba_owner89 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner89, (uint64_t)third_target * 5000u * 12u + 20u * 12u, NULL);
    CobbaRfOwner cobba_owner90 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner90);
    CobbaRfOwner cobba_owner91 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner91, &ledger);
    assert(!ledger.pending && ledger.air_pending);
    CobbaRfOwner cobba_owner92 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner92, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
    CobbaRfOwner cobba_owner93 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner93);
    CobbaRfOwner cobba_owner94 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner94, &ledger);
    assert(!ledger.air_pending && ledger.decoded == 3u);
    CobbaRfOwner cobba_owner95 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner95, &agch);
    assert(agch.seq == 2u && agch.pending);
    uint64_t third_block_start = agch.block_start_qs;
    CobbaRfOwner cobba_owner96 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner96, (third_block_start - 20u) * 12u, NULL);
    CobbaRfOwner cobba_owner97 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner97);
    CobbaRfOwner cobba_owner98 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner98, (third_block_start + 20u) * 12u, NULL);
    CobbaRfOwner cobba_owner99 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner99);
    CobbaRfOwner cobba_owner100 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner100, (agch.block_slot_end_qs + 20u) * 12u, NULL);
    CobbaRfOwner cobba_owner101 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner101);
    CobbaRfOwner cobba_owner102 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner102, &agch);
    assert(!agch.pending && !agch.air_pending && agch.delivered == 2u);
    CobbaRfOwner cobba_owner103 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner103, &receiver_assignment) == 1);
    assert(receiver_assignment.native_config_epoch == 0u &&
           receiver_assignment.transaction_seq == 2u);
    /* The old SABM cannot bind a new grant on the same timeslot. */
    assert(receiver_assignment.generation != tx_block.meta.cfg_epoch);
    rf_sdcch_uplink_received(&g_test_rf_state.bts, &g_test_rf_state.radio, &tx_block);
    assert(g_test_rf_state.radio.rx_assignment.native_config_epoch == 0u);
    assert(!rf_dedicated_link_established(&g_test_rf_state.bts, &g_test_rf_state.radio));

    /* Leave a fourth IA queued so the following BTS reconfiguration still
     * proves that pending physical assignment state is dropped atomically. */
    CobbaRfContractState fourth_now;
    CobbaRfOwner cobba_owner104 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner104, &fourth_now);
    CobbaRfOwner cobba_owner105 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner105);
    CobbaRfOwner cobba_owner106 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner106, 0x0400u, 0x0003u, 2u,
                                 (uint16_t)fourth_now.frame) == 1);
    CobbaRfOwner cobba_owner107 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner107, &ledger);
    assert(ledger.pending == 1u);

    /* Reconfiguration drops the queued physical IA and the previously
     * active receiver tuple together; a stale block cannot activate after
     * the BTS epoch changes. */
    cfg.cid = 2u;
    CobbaRfOwner cobba_owner108 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner108, &cfg);
    CobbaRfOwner cobba_owner109 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner109, &agch);
    assert(!agch.pending && !agch.air_pending &&
           !agch.assignment_pending);
    CobbaRfOwner cobba_owner110 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner110, &receiver_assignment) == 0);

    /* A new RF lifetime has no prior BTS service boundary. Acquisition
     * reset alone deliberately preserves that network history, so it cannot
     * establish this separate first-observation/late-target fixture. */
    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner late_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&late_owner, &cfg);
    cobba_rf_master_cycle(&late_owner, 0u, NULL);
    CobbaRfContractState now;
    CobbaRfOwner cobba_owner111 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner111);
    CobbaRfOwner cobba_owner112 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner112);
    CobbaRfOwner cobba_owner113 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner113, &now);
    uint16_t late_base = (uint16_t)((now.frame + 1u) & 0xffffu);
    CobbaRfOwner cobba_owner114 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner114, 0x0400u, 0x00A5u, 1u, late_base) == 1);
    CobbaRfOwner cobba_owner115 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner115, &ledger);
    uint32_t late_target = ledger.target_fn;
    CobbaRfOwner cobba_owner116 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner116, (uint64_t)(late_target + 300u) * 5000u * 12u, NULL);
    CobbaRfOwner cobba_owner117 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner117);
    CobbaRfOwner cobba_owner118 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner118);
    CobbaRfOwner cobba_owner119 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner119, &ledger);
    assert(!ledger.pending && ledger.emitted == 0u);
    assert(ledger.missed_count == 1u);

    /* A serving-cell reconfiguration invalidates a pending edge before it can
     * use the old BSIC/config epoch. */
    CobbaRfOwner cobba_owner120 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner120, 0x0400u, 0x0001u, 1u, 0x1E10u) == 1);
    cfg.bsic = 6;
    CobbaRfOwner cobba_owner121 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner121, &cfg);
    CobbaRfOwner cobba_owner122 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner122, &ledger);
    assert(!ledger.pending && ledger.config_invalidated_count == 1u);

    /* Losing the serving lock before a later event cancels it; reset also
     * advances the edge epoch so a warm reset on the same DSP pointer starts a
     * fresh clear->set baseline. */
    CobbaRfOwner cobba_owner123 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner123, 0x0400u, 0x00A5u, 1u, 0x1E20u) == 1);
    CobbaRfOwner cobba_owner124 = cobba_rf_owner_from_state(&(g_test_rf_state));
    epoch_before = cobba_rf_rach_epoch(&cobba_owner124);
    CobbaRfOwner cobba_owner125 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner125, &ledger);
    assert(ledger.pending);
    CobbaRfOwner cobba_owner126 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner126);
    CobbaRfOwner cobba_owner127 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_epoch(&cobba_owner127) != epoch_before);
    CobbaRfOwner cobba_owner128 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner128);
    CobbaRfOwner cobba_owner129 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner129, &ledger);
    assert(!ledger.pending && ledger.emitted == 0u);
    assert(ledger.missed_lock_count == 1u);
    CobbaRfOwner cobba_owner130 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner130, &receiver_assignment) == 0);

    /* The production native boundary is now the physical P21/P27
     * transaction, not the private DSP schedule tuple exercised above.  A
     * normal 15-word TX packet is ignored; the exact RA=17 packet preserves
     * a request timestamp one frame before its release timestamp and reaches
     * the independent BTS decoder only after its finite air interval. */
    cfg.bsic = 5u;
    cfg.cid = 3u;
    CobbaRfOwner cobba_owner131 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner131, &cfg);
    CobbaRfOwner cobba_owner132 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner132);
    CobbaRfOwner cobba_owner133 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner133);
    CobbaRfOwner cobba_owner134 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner134);
    CobbaRfOwner cobba_owner135 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner135, &ledger);
    {
        unsigned emitted_before = ledger.emitted;
        unsigned decoded_before = ledger.decoded;
        unsigned requests_before = ledger.request_count;
        CobbaRfContractState seam;
        uint64_t request_cycle;

        CobbaRfOwner cobba_owner136 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_contract_state(&cobba_owner136, &seam);
        assert(seam.frame > 0u && seam.master_cycle > 5000u * 12u);
        request_cycle = seam.master_cycle - 5000u * 12u;
        CobbaRfOwner cobba_owner137 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner137, test_cobba_rach_native_p27_normal,
                                      request_cycle,
                                      seam.master_cycle,
                                      seam.master_cycle) == 0);
        CobbaRfOwner cobba_owner138 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner138, &ledger);
        assert(ledger.emitted == emitted_before &&
               ledger.request_count == requests_before);

        CobbaRfOwner cobba_owner139 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner139, test_cobba_rach_native_p27_rach17,
                                      request_cycle,
                                      seam.master_cycle,
                                      seam.master_cycle) == 1);
        CobbaRfOwner cobba_owner140 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner140, &ledger);
        assert(!ledger.pending && ledger.air_pending);
        assert(ledger.request_w1838 == 0u &&
               ledger.request_delta_word == 0u &&
               ledger.request_base_word == 0u);
        assert(ledger.request_ra_word == 0x17u &&
               ledger.emitted_ra == 0x17u);
        /* The P0F release is after the downlink rollover and before the
         * uplink rollover. The BTS still receives the preceding uplink FN. */
        assert((seam.master_qs + seam.bts_phase_qs) % GSM_QS_PER_FRAME <
               GSM_UL_OFFSET_QS);
        assert(ledger.request_now_fn == seam.frame - 1u &&
               ledger.target_fn == seam.frame - 1u &&
               ledger.air_fn == seam.frame - 1u);
        assert(ledger.air_start_qs == seam.master_qs + seam.bts_phase_qs);
        assert(ledger.air_active_end_qs == ledger.air_start_qs + 352u);
        assert(ledger.air_slot_end_qs == ledger.air_start_qs + 625u);
        assert(ledger.emitted == emitted_before + 1u &&
               ledger.request_count == requests_before + 1u);
        assert(ledger.decoded == decoded_before);

        CobbaRfOwner cobba_owner141 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner141, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
        CobbaRfOwner cobba_owner142 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner142);
        CobbaRfOwner cobba_owner143 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner143, &ledger);
        assert(!ledger.air_pending && ledger.air_consumed != 0u);
        assert(ledger.decoded == decoded_before + 1u &&
               ledger.decoded_ra == 0x17u &&
               ledger.decoded_fn == seam.frame - 1u);
        assert(ledger.decode_result == GSM_RACH_DECODE_OK &&
               ledger.sync_errors == 0u && ledger.bit_errors == 0u);
        CobbaRfOwner cobba_owner144 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_agch_ledger(&cobba_owner144, &agch);
        assert(agch.pending && agch.rach_fn == seam.frame - 1u &&
               agch.ra == 0x17u && agch.bsic == 5u);

        emitted_before = ledger.emitted;
        requests_before = ledger.request_count;
        CobbaRfOwner cobba_owner145 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner145, test_cobba_rach_native_p27_rach17,
                                      seam.master_cycle + 12u,
                                      seam.master_cycle,
                                      seam.master_cycle) == 0);
        CobbaRfOwner cobba_owner146 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner146, test_cobba_rach_native_p27_rach17,
                                      seam.master_cycle - 5000u * 12u - 12u,
                                      seam.master_cycle,
                                      seam.master_cycle) == 0);
        CobbaRfOwner cobba_owner147 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner147, &ledger);
        assert(ledger.emitted == emitted_before &&
               ledger.request_count == requests_before);
    }
}

static void test_unlocked_shifted_rach_tx(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    CobbaRfContractState seam;
    GsmBtsRach ledger;
    GsmBtsAgch agch;
    uint64_t request_cycle;
    static const uint16_t *live_vec[2] = {
        test_cobba_rach_live_nse5_p27_rach10, test_cobba_rach_live_nse5_p27_rach11,
    };
    static const uint8_t live_ra[2] = { 0x10u, 0x11u };

    for (unsigned round = 0; round < 2u; round++) {
        /* Fresh fixture per vector: a measurement excursion clears the
         * serving lock, and the camped handset still transmits.  TX and
         * the IA grant must not require the RX lock. */
        cobba_rf_state_init(&g_test_rf_state);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_reset_acquisition(&cobba_owner2);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_align_sch(&cobba_owner3);
        assert(g_test_rf_state.bts_locked);
        g_test_rf_state.bts_locked = 0;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner4, 5000u * 12u * 10u, NULL);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner5);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_contract_state(&cobba_owner6, &seam);
        assert(seam.frame > 0u && seam.master_cycle > 5000u * 12u);
        request_cycle = seam.master_cycle - 5000u * 12u;
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner7, live_vec[round],
                                      request_cycle,
                                      seam.master_cycle,
                                      seam.master_cycle) == 1);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner8, &ledger);
        assert(!ledger.pending && ledger.air_pending);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner9, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner10);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner11, &ledger);
        assert(!ledger.air_pending && ledger.air_consumed != 0u);
        assert(ledger.decode_result == GSM_RACH_DECODE_OK &&
               ledger.sync_errors == 0u && ledger.bit_errors == 0u);
        assert(ledger.decoded_ra == live_ra[round]);
        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_agch_ledger(&cobba_owner12, &agch);
        assert(agch.pending && agch.ra == live_ra[round] && agch.bsic == 5u);
    }
}

static void test_single_bit_framing_6150(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    CobbaRfContractState seam;
    GsmBtsRach ledger;
    GsmBtsAgch agch;
    uint64_t request_cycle;
    static const uint16_t *live_vec[2] = {
        test_cobba_rach_live_6150_p27_rach06, test_cobba_rach_live_3210_p27_rach09,
    };
    static const uint8_t live_ra[2] = { 0x06u, 0x09u };

    for (unsigned round = 0; round < 2u; round++) {
        /* Same unlocked-TX preamble as the NSE-5 shifted test: the serving
         * lock is cleared by a measurement excursion, TX must still pass. */
        cobba_rf_state_init(&g_test_rf_state);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_reset_acquisition(&cobba_owner2);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_align_sch(&cobba_owner3);
        assert(g_test_rf_state.bts_locked);
        g_test_rf_state.bts_locked = 0;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner4, 5000u * 12u * 10u, NULL);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner5);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_contract_state(&cobba_owner6, &seam);
        assert(seam.frame > 0u && seam.master_cycle > 5000u * 12u);
        request_cycle = seam.master_cycle - 5000u * 12u;
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&cobba_owner7, live_vec[round],
                                      request_cycle,
                                      seam.master_cycle,
                                      seam.master_cycle) == 1);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner8, &ledger);
        assert(!ledger.pending && ledger.air_pending);
        assert(ledger.request_ra_word == live_ra[round] &&
               ledger.emitted_ra == live_ra[round]);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner9, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner10);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner11, &ledger);
        assert(!ledger.air_pending && ledger.air_consumed != 0u);
        assert(ledger.decode_result == GSM_RACH_DECODE_OK &&
               ledger.sync_errors == 0u && ledger.bit_errors == 0u);
        assert(ledger.decoded_ra == live_ra[round]);
        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_agch_ledger(&cobba_owner12, &agch);
        assert(agch.pending && agch.ra == live_ra[round] && agch.bsic == 5u);
    }
}

/* 6190 NSB-3 v6.13 capture (/tmp/rach6190_p27.log): the first RACH admits
 * (ra=00, NSE-5 2-bit framing) while the seven immediate retries carry no
 * valid burst under any bit-preserving framing and must keep rejecting —
 * here they pin the P27DECODE path (no emission, no air, one rejection
 * each) so a future unpack change cannot false-admit them. */
static void test_nsb3_p27_capture_admit_and_rejects(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    CobbaRfContractState seam;
    GsmBtsRach ledger;
    GsmBtsAgch agch;
    uint64_t request_cycle;

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_test_rf_state.bts_locked);
    g_test_rf_state.bts_locked = 0;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, 5000u * 12u * 10u, NULL);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner5);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &seam);
    assert(seam.frame > 0u && seam.master_cycle > 5000u * 12u);
    request_cycle = seam.master_cycle - 5000u * 12u;
    CobbaRfOwner base_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&base_owner, &ledger);
    unsigned rejected_base = ledger.rejected_count;

    /* The seven retry images reject on the decode path only. */
    for (unsigned round = 0; round < 7u; round++) {
        CobbaRfOwner tx_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_p27_tx_at(&tx_owner,
                                      test_cobba_rach_live_6190_p27_reject[round],
                                      request_cycle,
                                      seam.master_cycle,
                                      seam.master_cycle) == 0);
        CobbaRfOwner ledger_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&ledger_owner, &ledger);
        assert(!ledger.pending && !ledger.air_pending);
        assert(ledger.emitted == 0u && ledger.request_count == 0u);
        /* P27DECODE rejects return 0 without touching the counters the
         * gate/pending paths bump, which also proves these images reach
         * the decode stage rather than failing earlier. */
        assert(ledger.rejected_count == rejected_base);
    }

    /* The first-attempt image admits and consumes exactly like the NSE-5
     * live vectors (2-bit framing, ra=00). */
    CobbaRfOwner emit_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_p27_tx_at(&emit_owner,
                                  test_cobba_rach_live_6190_p27_rach00,
                                  request_cycle,
                                  seam.master_cycle,
                                  seam.master_cycle) == 1);
    CobbaRfOwner emit_ledger_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&emit_ledger_owner, &ledger);
    assert(!ledger.pending && ledger.air_pending);
    assert(ledger.request_ra_word == 0x00u && ledger.emitted_ra == 0x00u);
    CobbaRfOwner consume_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&consume_owner, (ledger.air_slot_end_qs + 1u) * 12u, NULL);
    CobbaRfOwner service_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&service_owner);
    CobbaRfOwner done_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&done_owner, &ledger);
    assert(!ledger.air_pending && ledger.air_consumed != 0u);
    assert(ledger.decode_result == GSM_RACH_DECODE_OK &&
           ledger.sync_errors == 0u && ledger.bit_errors == 0u);
    assert(ledger.decoded_ra == 0x00u);
    CobbaRfOwner agch_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&agch_owner, &agch);
    assert(agch.pending && agch.ra == 0x00u && agch.bsic == 5u);
}

static CobbaRfP1Event p1_test_emit_6150_rach(void)
{
    const uint64_t frame_cycles = 5000u * 12u;
    CobbaRfContractState clock;
    GsmBtsRach rach;
    CobbaRfP1Event event;
    uint64_t request_cycle;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner, &clock);
    p1_test_master_cycle(clock.master_cycle + 10u * frame_cycles);
    p1_test_rach_service();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner2, &clock);
    assert(clock.master_cycle > frame_cycles);
    request_cycle = clock.master_cycle - frame_cycles;

    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_p27_tx_at(&cobba_owner3,
               test_cobba_rach_live_6150_p27_rach06, request_cycle, clock.master_cycle,
               clock.master_cycle) == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner4, &rach);
    assert(!rach.pending && rach.air_pending);

    p1_test_master_cycle((rach.air_slot_end_qs + 1u) * 12u);
    p1_test_rach_service();
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner5, &rach);
    assert(!rach.air_pending && rach.decode_result == GSM_RACH_DECODE_OK);
    assert(p1_test_pop(&event) == 1);
    assert(event.type == COBBA_RF_P1_RACH && event.valid && event.decoded);
    assert(event.block_fn == rach.decoded_fn && event.sequence != 0u);
    return event;
}

static void test_p1_sequence_survives_acquisition_reset(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    CobbaRfContractState before_reset, after_reset;
    GsmBtsRach old_rach, retained_rach;
    CobbaRfP1Event first, replay, fresh;

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_test_rf_state.bts_locked);
    g_test_rf_state.bts_locked = 0;

    first = p1_test_emit_6150_rach();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner4, &old_rach);
    assert(old_rach.decoded_seq != 0u && old_rach.decoded_fn == first.block_fn);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner5, &before_reset);

    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner6);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner7, &after_reset);
    assert(before_reset.master_cycle == after_reset.master_cycle);
    assert(before_reset.master_qs == after_reset.master_qs);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner8, &retained_rach);
    assert(retained_rach.decoded_seq == old_rach.decoded_seq);
    assert(retained_rach.decoded_fn == old_rach.decoded_fn);
    assert(p1_test_pop(&replay) == 0);

    /* The network reply now correctly survives the receiver reset. Retire
     * that transaction at a real network boundary before this sequence-only
     * fixture emits another request; delivery is checked separately below. */
    GsmBtsAgch preserved_agch;
    cobba_rf_agch_ledger(&cobba_owner8, &preserved_agch);
    assert(preserved_agch.pending && preserved_agch.staged_valid);
    ++cfg.cid;
    cobba_rf_reconfigure_bts(&cobba_owner8, &cfg);
    cobba_rf_agch_ledger(&cobba_owner8, &preserved_agch);
    assert(!preserved_agch.pending && !preserved_agch.air_pending);

    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner9);
    assert(g_test_rf_state.bts_locked);
    g_test_rf_state.bts_locked = 0;
    fresh = p1_test_emit_6150_rach();
    assert(fresh.type == COBBA_RF_P1_RACH && fresh.valid && fresh.decoded);
    assert(fresh.block_fn > first.block_fn);
    assert(fresh.sequence > first.sequence);
    assert(p1_test_pop(&replay) == 0);
}

static GsmBtsPage p1_test_queue_page(void)
{
    GsmBtsPage page;

    assert(cobba_rf_bts_queue_page(
               &g_test_rf_state.bts, &g_test_rf_state.radio,
               &g_test_rf_state.handset, g_test_rf_state.bts_on,
               g_test_rf_state.bts_locked, g_test_rf_state.bts_phase_qs,
               "262014123456789") == 1);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner, &page);
    assert(page.pending && !page.air_pending);
    return page;
}

static void p1_test_complete_page(const GsmBtsPage *page)
{
    GsmBtsPage current;
    CobbaRfP1Event event;

    assert(page && page->block_start_qs > 20u);
    p1_test_master_cycle((page->block_start_qs - 20u) * 12u);
    p1_test_rach_service();
    p1_test_master_cycle((page->block_start_qs + 20u) * 12u);
    p1_test_rach_service();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner, &current);
    assert(!current.pending && current.air_pending);
    assert(current.emitted == page->emitted + 1u);
    assert(p1_test_pop(&event) == 0);

    p1_test_master_cycle((page->block_slot_end_qs + 20u) * 12u);
    p1_test_rach_service();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner2, &current);
    assert(!current.pending && !current.air_pending);
    assert(current.delivered == page->delivered + 1u);
}

static void test_p1_page_completion_survives_reset_and_cancellation(void)
{
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    GsmBtsPage delivered, successor, current;
    CobbaRfP1Event event;

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    p1_test_reset_acquisition();
    p1_test_align_sch();
    assert(g_test_rf_state.bts_locked);

    delivered = p1_test_queue_page();
    test_cobba_rach_assert_page_source_window(&g_test_rf_state, &delivered);
    assert(p1_test_pop(&event) == 0);
    p1_test_complete_page(&delivered);

    /* A later pending transaction mutates the live page ledger while the
     * completed record remains unread in the immutable done queue. */
    successor = p1_test_queue_page();
    assert(successor.seq > delivered.seq);
    assert(successor.block_fn > delivered.block_fn);

    /* Reset removes the lock before this future page crosses P1.  It cancels
     * the successor, but must preserve the earlier physical completion. */
    p1_test_reset_acquisition();
    p1_test_master_cycle((successor.block_start_qs + 20u) * 12u);
    p1_test_rach_service();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner2, &current);
    assert(!current.pending && !current.air_pending);
    assert(current.delivered == delivered.delivered + 1u);
    assert(current.invalid_count == successor.invalid_count + 1u);

    assert(p1_test_pop(&event) == 1);
    assert(event.type == COBBA_RF_P1_PAGE && event.valid);
    assert(event.config_epoch == delivered.cfg_epoch);
    assert(event.block_fn == delivered.block_fn);
    assert(event.delivery_fn == delivered.block_fn);
    assert(event.timing_qs == delivered.block_start_qs);
    assert(event.sequence != 0u);
    assert(p1_test_pop(&event) == 0);
}

static void test_missed_crossing_tolerance(void)
{
    /* Doorbell-less silence gap between RACH request and service: the first
     * service after the gap lands past the target with no previous sample,
     * so the follow-up service observes a crossed target.  A real BTS
     * answers the late-but-valid RACH (60fn, inside the T200-scale window);
     * only a far-late target (300fn, beyond the window) still drops. */
    static const uint32_t late_fn[2] = { 60u, 300u };

    for (unsigned round = 0; round < 2u; round++) {
        CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
        CobbaRfContractState seam;
        GsmBtsRach ledger;
        GsmBtsAgch agch;
        uint32_t target_fn;

        cobba_rf_state_init(&g_test_rf_state);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_install_bts_config(&cobba_owner, &cfg);
        p1_test_master_cycle(0);
        p1_test_align_sch();
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_rach_request(&cobba_owner2, 0x0400u, 0x0000u, 0x0002u, 0x1DF3u) == 1);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner3, &ledger);
        assert(ledger.pending && ledger.target_fn == 0x1DF5u);
        target_fn = ledger.target_fn;
        /* Gap: jump past the target without servicing. */
        p1_test_master_cycle((uint64_t)(target_fn + late_fn[round]) * 5000u * 12u);
        p1_test_rach_service();
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner4, &ledger);
        assert(ledger.pending && ledger.emitted == 0u);
        p1_test_rach_service();
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_ledger(&cobba_owner5, &ledger);
        if (round == 0u) {
            assert(!ledger.pending && ledger.air_pending);
            assert(ledger.emitted == 1u && ledger.missed_count == 0u);
            assert(ledger.emitted_fn == target_fn);
            assert(ledger.air_start_qs == (uint64_t)target_fn * 5000u);
            assert(ledger.air_slot_end_qs == ledger.air_start_qs + 625u);
            /* Late air still consumes at the next boundary and queues IA. */
            CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_contract_state(&cobba_owner6, &seam);
            p1_test_master_cycle(seam.master_cycle + 5000u * 12u);
            p1_test_rach_service();
            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_rach_ledger(&cobba_owner7, &ledger);
            assert(!ledger.air_pending && ledger.air_consumed == 1u);
            assert(ledger.decoded == 1u && ledger.decoded_fn == target_fn);
            assert(ledger.decoded_ra == 0u);
            assert(ledger.decode_result == GSM_RACH_DECODE_OK);
            CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_agch_ledger(&cobba_owner8, &agch);
            assert(agch.pending && agch.ra == 0u && agch.rach_fn == target_fn);
        } else {
            assert(!ledger.pending && !ledger.air_pending);
            assert(ledger.emitted == 0u && ledger.missed_count == 1u);
        }
    }
}

/* Captured ROM6 RA16: combined-release-50m.WuYUrX. */
static const uint16_t captured_rom6_rach16[15] = {
    0xB9FF, 0xFA4B, 0x33FD, 0x0AB3, 0x7078,
    0x1E27, 0x4DE3, 0x03C4, 0xFFFE, 0x1FFF,
    0xFFFF, 0x1FFF, 0xFFFF, 0xFFFF, 0xFFFF
};

/* Exercise the public retune and network boundaries at the recorded
 * request/release RTC cycles 114291895/114331344. */
static void test_receiver_retune_preserves_network_air(void)
{
    const uint64_t request_cycle = UINT64_C(114291895);
    const uint64_t release_cycle = UINT64_C(114331344);

    setenv("DSP54_RF_BTS_PHASE", "0", 1);
    /* Separate normal delivery, RACH-air cancellation and AGCH-air
     * cancellation at genuine network-configuration boundaries. */
    for (unsigned cancel_at = 0; cancel_at < 3u; ++cancel_at) {
        CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
        CobbaRfContractState before, after;
        GsmBtsRach emitted, rach;
        GsmBtsAgch queued, agch;
        CobbaRfOwner owner;

        cobba_rf_state_init(&g_test_rf_state);
        owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_install_bts_config(&owner, &cfg);
        p1_test_master_cycle(0u);
        cobba_rf_receiver_tune(&owner, 1u);
        p1_test_master_cycle(release_cycle);
        p1_test_rach_service();
        assert(cobba_rf_rach_p27_tx_at(&owner, captured_rom6_rach16,
                                      request_cycle, release_cycle,
                                      release_cycle) == 1);
        cobba_rf_rach_ledger(&owner, &emitted);
        assert(emitted.air_pending && !emitted.pending);
        assert(emitted.air_slot_end_qs == UINT64_C(9528237));
        assert(emitted.request_now_fn == 1904u && emitted.target_fn == 1904u &&
               emitted.air_fn == 1905u);

        /* The active burst is already on air; a downlink retune during its
         * guard must reset receiver acquisition without deleting that air. */
        p1_test_master_cycle((emitted.air_active_end_qs + 1u) * 12u);
        p1_test_rach_service();
        cobba_rf_contract_state(&owner, &before);
        cobba_rf_receiver_tune(&owner, 2u);
        cobba_rf_contract_state(&owner, &after);
        assert(after.master_cycle == before.master_cycle &&
               after.master_qs == before.master_qs);
        assert(g_test_rf_state.handset.synth_arfcn == 2u &&
               !g_test_rf_state.bts_locked &&
               !g_test_rf_state.radio.rx_assignment.valid);
        cobba_rf_rach_ledger(&owner, &rach);
        assert(rach.air_pending && rach.air_consumed == 0u &&
               rach.missed_lock_count == emitted.missed_lock_count);
        assert(rach.air_start_qs == emitted.air_start_qs &&
               rach.air_slot_end_qs == emitted.air_slot_end_qs);

        if (cancel_at == 1u) {
            cfg.bsic = 6u;
            cobba_rf_reconfigure_bts(&owner, &cfg);
            cobba_rf_rach_ledger(&owner, &rach);
            assert(!rach.air_pending && rach.config_invalidated_count == 1u);
        }
        p1_test_master_cycle((emitted.air_slot_end_qs - 1u) * 12u);
        p1_test_rach_service();
        cobba_rf_rach_ledger(&owner, &rach);
        assert(rach.air_consumed == 0u);
        p1_test_master_cycle(emitted.air_slot_end_qs * 12u);
        p1_test_rach_service();
        cobba_rf_rach_ledger(&owner, &rach);
        cobba_rf_agch_ledger(&owner, &queued);
        if (cancel_at == 1u) {
            assert(rach.air_consumed == 0u && rach.decoded == 0u &&
                   !queued.pending && !queued.air_pending);
            continue;
        }
        assert(!rach.air_pending && rach.air_consumed == 1u &&
               rach.decoded == 1u &&
               rach.decode_result == GSM_RACH_DECODE_OK &&
               rach.sync_errors == 0u && rach.bit_errors == 0u &&
               rach.decoded_ra == 0x16u && rach.decoded_bsic == 5u);
        assert(queued.pending && !queued.air_pending && queued.staged_valid);
        assert(rach.decoded_fn == 1905u && rach.request_now_fn == 1904u &&
               rach.target_fn == 1904u && rach.air_fn == 1905u &&
               queued.rach_fn == 1904u);

        /* A later receiver reset must not erase the network's queued IA or
         * its source-clock crossing history. No lock/assignment is forced. */
        cobba_rf_receiver_tune(&owner, 1u);
        cobba_rf_agch_ledger(&owner, &agch);
        assert(agch.pending && agch.staged_valid &&
               agch.seq == queued.seq && agch.source_seq == queued.source_seq &&
               agch.block_start_qs == queued.block_start_qs);
        assert(memcmp(agch.l2, queued.l2, sizeof agch.l2) == 0);
        p1_test_master_cycle(queued.block_start_qs * 12u);
        p1_test_rach_service();
        cobba_rf_agch_ledger(&owner, &agch);
        assert(!agch.pending && agch.air_pending && agch.emitted == 1u);
        cobba_rf_receiver_tune(&owner, 2u);
        cobba_rf_agch_ledger(&owner, &agch);
        assert(agch.air_pending && agch.staged_valid);
        cobba_rf_rach_ledger(&owner, &rach);
        assert(rach.air_consumed == 1u && rach.decoded == 1u);

        if (cancel_at == 0u) {
            GsmBtsRxAssignment assignment;
            p1_test_master_cycle(queued.block_slot_end_qs * 12u);
            p1_test_rach_service();
            cobba_rf_agch_ledger(&owner, &agch);
            assert(!agch.pending && !agch.air_pending &&
                   agch.delivered == 1u && agch.assignment_activated &&
                   !agch.assignment_rejected && !agch.staged_valid);
            assert(cobba_rf_bts_rx_assignment_state(&owner, &assignment) == 1);
            assert(assignment.transaction_seq == queued.seq &&
                   assignment.source_seq == queued.source_seq &&
                   assignment.config_epoch == queued.cfg_epoch &&
                   assignment.arfcn == cfg.agch_arfcn &&
                   assignment.tn == cfg.agch_tn);
            p1_test_rach_service();
            cobba_rf_agch_ledger(&owner, &agch);
            assert(agch.delivered == 1u);
        }
        cfg.bsic = 6u;
        cobba_rf_reconfigure_bts(&owner, &cfg);
        cobba_rf_agch_ledger(&owner, &agch);
        assert(!agch.pending && !agch.air_pending && !agch.staged_valid &&
               !agch.assignment_pending && agch.invalidated_count == 1u);
    }
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
}

/* The received frame must survive both a 16-bit frame rollover and a
 * delayed BTS service call. The IA reference itself is modulo 42432. */
static void test_p27_received_frame_reference(void)
{
    const uint32_t air_frames[] = { 1905u, 65536u };

    setenv("DSP54_RF_BTS_PHASE", "0", 1);
    for (unsigned i = 0; i < sizeof air_frames / sizeof air_frames[0]; ++i) {
        /* Keep the same captured P27 and transaction metadata while selecting
         * each observed protocol edge as its physical air origin. */
        for (unsigned edge = 0; edge < 2u; ++edge) {
            CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
            CobbaRfOwner owner;
            GsmBtsRach rach;
            GsmBtsAgch agch;
            uint64_t shift =
                (uint64_t)(air_frames[i] - 1905u) * 5000u * 12u;
            uint64_t request = UINT64_C(114291895) + shift;
            uint64_t release = UINT64_C(114331344) + shift;
            Dsp54RfProtocol protocol = edge == 0u
                ? DSP54_RF_PROTOCOL_ROM4 : DSP54_RF_PROTOCOL_ROM6;
            Dsp54RfTopology topology = edge == 0u
                ? DSP54_RF_TOPOLOGY_PLUSSA_CRFU : DSP54_RF_TOPOLOGY_HAGAR;
            Dsp54RfRachTxOrigin origin = dsp54_rf_rach_tx_origin(
                protocol, 1, topology, request, release);
            uint64_t air_start = origin.air_start_cycle;
            uint32_t expected_target_fn = air_frames[i] - 1u;
            uint32_t expected_air_fn = air_frames[i];
            uint32_t expected_op84_fn = edge == 0u
                ? expected_target_fn : expected_air_fn;

            assert(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
            assert(origin.report_edge == (edge == 0u
                ? DSP54_RF_RACH_REPORT_REQUEST_EDGE
                : DSP54_RF_RACH_REPORT_AIR_EDGE));

            cobba_rf_state_init(&g_test_rf_state);
            owner = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_install_bts_config(&owner, &cfg);
            p1_test_master_cycle(release);
            p1_test_rach_service();

            /* An air origin outside its immutable P21 request/release span
             * is rejected without creating a transaction or IA. */
            assert(cobba_rf_rach_p27_tx_at(&owner, captured_rom6_rach16,
                                          request, release,
                                          request - 1u) == 0);
            cobba_rf_rach_ledger(&owner, &rach);
            assert(rach.emitted == 0u && rach.request_count == 0u &&
                   !rach.air_pending);

            assert(cobba_rf_rach_p27_tx_at_with_report(
                       &owner, captured_rom6_rach16, request, release,
                       air_start,
                       origin.report_edge == DSP54_RF_RACH_REPORT_REQUEST_EDGE
                           ? request : air_start,
                       NULL) == 1);
            cobba_rf_rach_ledger(&owner, &rach);
            assert(rach.request_now_fn == air_frames[i] - 1u &&
                   rach.target_fn == air_frames[i] - 1u &&
                   rach.target_low16 == (uint16_t)(air_frames[i] - 1u) &&
                   rach.air_fn == expected_air_fn &&
                   rach.op84_fn == expected_op84_fn &&
                   rach.target_fn != rach.air_fn &&
                   rach.air_start_qs == air_start / 12u);
            /* Delay receive service past the air frame to exercise the
             * frozen receive identity and independent CCCH target. */
            p1_test_master_cycle((rach.air_slot_end_qs + 5000u) * 12u);
            p1_test_rach_service();
            cobba_rf_rach_ledger(&owner, &rach);
            cobba_rf_agch_ledger(&owner, &agch);
            assert(rach.air_consumed == 1u && rach.decoded == 1u &&
                   rach.decode_result == GSM_RACH_DECODE_OK &&
                   rach.sync_errors == 0u && rach.bit_errors == 0u);
            assert(rach.decoded_fn == expected_air_fn &&
                   rach.request_now_fn == air_frames[i] - 1u &&
                   rach.target_fn == air_frames[i] - 1u);
            assert(agch.pending && agch.rach_fn == expected_target_fn &&
                   agch.l2[7] == 0x16u);
            /* Reconstruct FN from transmitted T1'/T2/T3, not from the
             * encoder or a copied expected IA reference. */
            unsigned t1p = agch.l2[8] >> 3;
            unsigned t3 = ((agch.l2[8] & 7u) << 3) | (agch.l2[9] >> 5);
            unsigned t2 = agch.l2[9] & 31u;
            uint32_t reference_fn = 1326u * t1p +
                51u * ((t3 + 26u - t2) % 26u) + t3;
            assert(reference_fn == expected_air_fn % 42432u);
            if (i == 0u)
                assert(agch.l2[8] == 0x0Au && agch.l2[9] == 0x47u);
            uint32_t scheduled_block_fn;
            unsigned scheduled_block_index;
            uint64_t scheduled_block_start_qs;
            uint64_t service_qs = rach.air_slot_end_qs + 5000u;
            assert(gsm_agch_next_ccch_block(expected_target_fn,
                                             &scheduled_block_fn,
                                             &scheduled_block_index) ==
                   GSM_AGCH_OK);
            scheduled_block_start_qs =
                (uint64_t)scheduled_block_fn * 5000u;
            while (scheduled_block_start_qs <= service_qs) {
                uint32_t next_fn;
                assert(gsm_agch_next_ccch_block(scheduled_block_fn,
                                                 &next_fn,
                                                 &scheduled_block_index) ==
                       GSM_AGCH_OK);
                scheduled_block_fn = next_fn;
                scheduled_block_start_qs =
                    (uint64_t)scheduled_block_fn * 5000u;
            }
            assert(agch.block_fn == scheduled_block_fn);
        }
    }
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
}

#include "test_cobba_rach_clock_only.h"

int main(void)
{
    cobba_rf_state_init(&g_test_rf_state);
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    test_rach_clock_only();
    test_epoch_extension();
    test_p27_iq_timing_and_guard();
    puts("cobba_rach: P27 IQ parity/guard PASS");
    test_native_edge_schedule_and_decode();
    puts("cobba_rach: native edge/schedule/emission/decode PASS");
    test_unlocked_shifted_rach_tx();
    puts("cobba_rach: unlocked NSE-5 RACH TX PASS");
    test_single_bit_framing_6150();
    puts("cobba_rach: 6150 1-bit framing + 3210 2-bit framing PASS");
    test_nsb3_p27_capture_admit_and_rejects();
    puts("cobba_rach: 6190 NSB-3 capture admit + 7 rejects PASS");
    test_p1_sequence_survives_acquisition_reset();
    puts("cobba_rach: P1 RACH sequence survives acquisition reset PASS");
    test_p1_page_completion_survives_reset_and_cancellation();
    puts("cobba_rach: P1 PAGE completion survives reset and cancellation PASS");
    test_missed_crossing_tolerance();
    puts("cobba_rach: missed-crossing tolerance PASS");
    test_receiver_retune_preserves_network_air();
    puts("cobba_rach: RX retune preserves RACH air/AGCH; config cancels PASS");
    test_p27_received_frame_reference();
    puts("cobba_rach: IA references the physical receive frame PASS");
    return 0;
}
