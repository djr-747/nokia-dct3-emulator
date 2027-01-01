#include "test_cobba_tx_tchfill.h"

#include "gsm/l1/gsm_dl.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/clocks.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void configure_distinct_tch_identity(GsmBtsRxAssignment *assignment,
                                      CobbaRfTxReceiverState *receiver)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);

    assert(cobba_rf_bts_rx_assignment_state(&owner, assignment) == 1);
    /* A later assignment shares its BTS config epoch. Distinct identities
     * expose a source-lane generation copied into decoded BTS metadata. */
    assignment->generation = assignment->config_epoch + 17u;
    g_test_rf_state.bts.assignment_generation = assignment->generation;
    g_test_rf_state.radio.rx_assignment = *assignment;
    receiver->assignment_generation = assignment->generation;
}

void assert_tch_frame_echo_delivery(const GsmBtsTchFsUlFrame *frame,
                                     const GsmBtsRxAssignment *assignment,
                                     const uint8_t codec[GSM_TCH_FS_CODEC_BYTES])
{
    GsmBtsState bts = {0};
    CobbaRadio radio = {0};
    uint8_t returned[GSM_TCH_FS_CODEC_BYTES];
    uint32_t group;

    radio.rx_assignment = *assignment;
    assert(gsm_radio_tch_audio_bind(&bts, &radio));
    assert(gsm_radio_tch_audio_set(&bts, &radio, GSM_RADIO_TCH_AUDIO_ECHO, 1));
    assert(gsm_radio_tch_audio_echo_accept(&radio, frame, returned, &group));
    assert(!memcmp(returned, codec, sizeof returned));
}

static void test_tchfill_fr_playlist_cycles(void)
{
    static const char fixture[] = "build/tchfill_fr_test.fr";
    uint8_t frames[2][GSM_TCH_FS_CODEC_BYTES];
    int16_t silence_waves[4][336][2];
    FILE *f;

    memcpy(frames[0], gsm_tch_fs_silence_frame, sizeof frames[0]);
    memcpy(frames[1], gsm_tch_fs_silence_frame, sizeof frames[1]);
    frames[1][10] ^= 0x40u;
    frames[1][32] ^= 0x01u;
    f = fopen(fixture, "wb");
    assert(f != NULL);
    assert(fwrite(frames, sizeof frames, 1u, f) == 1u);
    assert(fclose(f) == 0);

    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tchfill_enable(&cobba_owner, 5u);
    memcpy(silence_waves, g_test_rf_state.radio.tchfill.wave,
           sizeof silence_waves);

    assert(setenv("TCHFILL_FR", fixture, 1) == 0);
    /* Earlier master-cycle calls already cached the unset default; reset
     * re-reads the staged fixture. */
    cobba_rf_tchfill_playlist_reset();
    /* Group 0 selects the silence frame: re-synthesis reports change but
     * the waves are bit-identical to the enable fixture. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner2, 0u) == 1);
    assert(memcmp(silence_waves, g_test_rf_state.radio.tchfill.wave,
                  sizeof silence_waves) == 0);
    /* Same group: no work. */
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner3, 1u) == 0);
    assert(memcmp(silence_waves, g_test_rf_state.radio.tchfill.wave,
                  sizeof silence_waves) == 0);
    /* Group 1 selects the altered frame: waves change. */
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner4, 4u) == 1);
    assert(memcmp(silence_waves, g_test_rf_state.radio.tchfill.wave,
                  sizeof silence_waves) != 0);
    /* Group 2 wraps back to silence as the current block, but its first
     * diagonal half still carries the altered predecessor from group 1. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner5, 8u) == 1);
    assert(memcmp(silence_waves, g_test_rf_state.radio.tchfill.wave,
                  sizeof silence_waves) != 0);
    /* SACCH group never re-synthesizes. */
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner6, 12u) == 0);
    /* The group crossing the SACCH hole is still one four-burst diagonal:
     * FN13..16 share group 3, while FN17 begins group 4. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner7, 13u) == 1);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner8, 16u) == 0);
    /* Cache cleared with no file while the filler is still on: back to a
     * silent no-op via the empty playlist, not the disabled gate. */
    assert(unsetenv("TCHFILL_FR") == 0);
    cobba_rf_tchfill_playlist_reset();
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner9, 20u) == 0);
    /* Disabled filler never re-synthesizes. */
    cobba_rf_tchfill_disable(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_advance(&cobba_owner10, 16u) == 0);
    assert(remove(fixture) == 0);
}

static void expected_tchfill_group(CobbaRadio *radio, CobbaHandset *handset,
                                   const uint8_t previous[GSM_TCH_FS_CODEC_BYTES],
                                   const uint8_t next[GSM_TCH_FS_CODEC_BYTES],
                                   unsigned tsc, unsigned legacy_window,
                                   int16_t out[4][336][2])
{
    uint8_t prev_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t next_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[GSM_TCH_FS_BURST_BITS];
    uint8_t bits[148];

    assert(gsm_tch_fs_encode(previous, prev_coded));
    assert(gsm_tch_fs_encode(next, next_coded));
    for (unsigned phase = 0; phase < 4u; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j)
            physical[j] = (uint8_t)(prev_coded[phase + 4u][j] |
                                    next_coded[phase][j]);
        gsm_normal_burst_steal(physical, tsc, 0u, 0u, bits);
        if (legacy_window)
            rf_gmsk_laurent_2sps(radio, handset, bits, out[phase]);
        else
            /* TN1 begins at air QS625, on the odd HAGAR lattice. */
            rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, 625u, out[phase]);
    }
}

static void test_tchfill_stateful_diagonal_interleave(unsigned legacy_window)
{
    uint8_t previous[GSM_TCH_FS_CODEC_BYTES];
    uint8_t next[GSM_TCH_FS_CODEC_BYTES];
    int16_t expected[4][336][2];
    uint8_t encoded[3][GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[2][COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    uint8_t decoded[GSM_TCH_FS_CODEC_BYTES];
    GsmTchFsDecodeStats stats;
    uint8_t third[GSM_TCH_FS_CODEC_BYTES];

    memcpy(previous, gsm_tch_fs_silence_frame, sizeof previous);
    memcpy(next, gsm_tch_fs_silence_frame, sizeof next);
    next[10] ^= 0x40u;
    next[31] ^= 0x01u;
    memcpy(third, gsm_tch_fs_silence_frame, sizeof third);
    third[2] ^= 0x22u;
    third[17] ^= 0x80u;
    assert(gsm_tch_fs_encode(previous, encoded[0]));
    assert(gsm_tch_fs_encode(next, encoded[1]));
    assert(gsm_tch_fs_encode(third, encoded[2]));
    for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j) {
            physical[0][phase][j] = (uint8_t)(encoded[0][phase + 4u][j] |
                                              encoded[1][phase][j]);
            physical[1][phase][j] = (uint8_t)(encoded[1][phase + 4u][j] |
                                              encoded[2][phase][j]);
        }
    }
    /* Two adjacent physical groups reconstruct the middle frame exactly. */
    {
        uint8_t diagonal[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
        memcpy(diagonal[0], physical[0][0], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[1], physical[0][1], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[2], physical[0][2], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[3], physical[0][3], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[4], physical[1][0], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[5], physical[1][1], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[6], physical[1][2], GSM_TCH_FS_BURST_BITS);
        memcpy(diagonal[7], physical[1][3], GSM_TCH_FS_BURST_BITS);
        assert(gsm_tch_fs_decode(diagonal, decoded, &stats) ==
               GSM_TCH_FS_DECODE_OK);
        assert(memcmp(decoded, next, sizeof decoded) == 0);
    }
    (void)configure_traffic_receiver();
    g_test_rf_state.radio.legacy_rf_rx_window = (uint8_t)legacy_window;
    cobba_rf_tchfill_disable(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_set_codec_frame(&cobba_owner, previous, 5u));
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_set_codec_frame(&cobba_owner2, next, 5u));
    expected_tchfill_group(&g_test_rf_state.radio, &g_test_rf_state.handset,
                           previous, next, 5u, legacy_window, expected);
    assert(memcmp(expected, g_test_rf_state.radio.tchfill.wave,
                  sizeof expected) == 0);

    /* A fresh explicit enable starts with canonical silence as predecessor,
     * never stale audio from the prior bearer. */
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tchfill_enable(&cobba_owner3, 5u);
    expected_tchfill_group(&g_test_rf_state.radio, &g_test_rf_state.handset,
                           gsm_tch_fs_silence_frame,
                           gsm_tch_fs_silence_frame, 5u, legacy_window, expected);
    assert(memcmp(expected, g_test_rf_state.radio.tchfill.wave,
                  sizeof expected) == 0);
}

static void test_csd_tchfill_facch_complement(void)
{
    (void)configure_traffic_receiver();
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    CobbaRadio *radio = owner.radio;
    GsmBtsTrafficAssignment *ledger = &owner.bts->traffic_assignment.pub;
    uint32_t generation = radio->rx_assignment.generation;
    ledger->history_valid = 1u;
    ledger->bound_assignment_generation = generation;
    ledger->l2[10] = 0x03u;

    uint8_t bits[GSM_TCH_F96_INFO_BITS] = {1u};
    assert(cobba_rf_tchfill_advance(&owner, 0u));
    assert(!cobba_rf_tch_f96_queue(radio, generation + 1u, bits));
    assert(cobba_rf_tch_f96_queue(radio, generation, bits));
    assert(!cobba_rf_tch_f96_queue(radio, generation, bits));
    assert(!cobba_rf_tchfill_advance(&owner, 1u));

    GsmBtsFacchDlState *facch = &owner.bts->facch_dl;
    facch->wave_valid = 1u;
    facch->pub.assignment_generation = generation;
    facch->pub.burst_fn[0] = 4u;
    facch->pub.tn = radio->rx_assignment.tn;
    memset(facch->pub.burst_bits[0], 1, sizeof facch->pub.burst_bits[0]);
    assert(cobba_rf_tchfill_advance(&owner, 4u));
    assert(!radio->tchfill.data_queued && facch->data_mix_mask == 1u);
    for (unsigned i = 0u; i < GSM_TCH_F96_BURST_BITS; ++i) {
        unsigned symbol = i < 57u ? 3u + i : 88u + i - 57u;
        uint8_t expected = i & 1u ? radio->tchfill.data_bits[0][i] : 1u;
        assert(facch->pub.burst_bits[0][symbol] == expected);
    }
}

static void test_csd_late_sample(uint32_t first, uint32_t next, uint32_t late,
                                 uint32_t again, uint32_t following)
{
    (void)configure_traffic_receiver();
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    CobbaRadio *radio = owner.radio;
    GsmBtsTrafficAssignment *ledger = &owner.bts->traffic_assignment.pub;
    uint32_t generation = radio->rx_assignment.generation;
    ledger->history_valid = 1u;
    ledger->bound_assignment_generation = generation;
    ledger->l2[10] = 0x03u;

    /* The receiver can revisit the end of the previous group after the
     * first read of the next one. Only the forward air clock consumes RLP. */
    uint8_t bits[GSM_TCH_F96_INFO_BITS] = {1u};
    assert(cobba_rf_tchfill_advance(&owner, first));
    assert(cobba_rf_tch_f96_queue(radio, generation, bits));
    assert(cobba_rf_tchfill_advance(&owner, next));
    bits[1] = 1u;
    assert(cobba_rf_tch_f96_queue(radio, generation, bits));
    CobbaRfTchFill before;
    memcpy(&before, &radio->tchfill, sizeof before);
    assert(!cobba_rf_tchfill_advance(&owner, late));
    assert(!cobba_rf_tchfill_advance(&owner, again));
    assert(!memcmp(&before, &radio->tchfill, sizeof before));
    assert(cobba_rf_tchfill_advance(&owner, following));
    assert(!radio->tchfill.data_queued);

    GsmTchF96Tx expected = before.data_tx;
    uint8_t bursts[4][GSM_TCH_F96_BURST_BITS];
    gsm_tch_f96_tx_air_group(&expected, 1u, bits, bursts);
    assert(!memcmp(bursts, radio->tchfill.data_bits, sizeof bursts));
}

static void record_tchfill_provider(void *opaque, const CobbaRfProducerDecision *event)
{
    *(unsigned *)opaque = event->provider;
}

static void test_registered_csd_tchfill_without_acquisition_lock(void)
{
    (void)configure_traffic_receiver();
    CobbaRfState *rf = &g_test_rf_state;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    GsmBtsTrafficAssignment *ledger = &rf->bts.traffic_assignment.pub;
    CobbaRfSampleObserverContext observer;
    unsigned provider = COBBA_RF_PRODUCER_UNKNOWN;
    int acquisition_lock = rf->bts_locked;
    uint64_t air_qs = 4u * GSM_QS_PER_FRAME + GSM_QS_PER_SLOT + 80u;

    ledger->history_valid = 1u;
    ledger->bound_assignment_generation = rf->radio.rx_assignment.generation;
    ledger->l2[10] = 0x03u;
    rf->bts.lu_accept.delivered = 1u;
    rf->bts.lu_accept.history_valid = 1u;
    rf->bts.lu_accept.seq = 1u;
    rf->bts.lu_accept.source_seq = 1u;
    rf->bts.lu_accept.cfg_epoch = rf->bts.epoch;
    rf->bts_locked = 0;
    rf->bts_emit_qs = air_qs - rf->bts_phase_qs;
    rf->bts.clock.qs = rf->bts_emit_qs;
    cobba_rf_set_rx_enabled(&owner, 1);
    cobba_rf_sample_observer_context_init(&observer, NULL, NULL);
    cobba_rf_sample_observer_set_producer(&observer, record_tchfill_provider,
                                          &provider);
    owner.producer_observer = &observer;
    cobba_rf_clock_block(&owner, rf->radio.rx_assignment.arfcn, 1u);
    assert(provider == COBBA_RF_PRODUCER_TCH_FILL && !rf->bts_locked);
    rf->bts_locked = acquisition_lock;
}

void run_cobba_tx_tchfill_tests(void)
{
    uint8_t saved_window = g_test_rf_state.radio.legacy_rf_rx_window;
    test_tchfill_fr_playlist_cycles();
    test_tchfill_stateful_diagonal_interleave(0u);
    test_tchfill_stateful_diagonal_interleave(1u);
    test_csd_tchfill_facch_complement();
    test_csd_late_sample(4918u, 4922u, 4921u, 4923u, 4927u);
    test_csd_late_sample(GSM_FN_MODULUS - 9u, GSM_FN_MODULUS - 5u,
                         GSM_FN_MODULUS - 6u, GSM_FN_MODULUS - 4u, 0u);
    test_csd_late_sample(GSM_FN_MODULUS - 5u, 0u, GSM_FN_MODULUS - 2u, 1u, 4u);
    test_registered_csd_tchfill_without_acquisition_lock();
    g_test_rf_state.radio.legacy_rf_rx_window = saved_window;
}
