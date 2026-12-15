#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "dsp/c54x/dsp54_rf_edge_contract.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "test_cobba_ua_capture_internal.h"

static void test_stale_assignment_idle_image_arms(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    uint32_t frame;
    uint64_t capture_qs;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    g_test_rf_state.handset.synth_arfcn = 1u;
    assert(g_test_rf_state.radio.rx_assignment.valid == 1u);
    assert(g_test_rf_state.radio.rx_assignment.locked == 1u);

    /* Idle TS0 image while the assignment stands: latch past the assigned
     * tn-1 slot end so the edge carries the current (idle) window instead
     * of the previous frame's assigned burst. Aligned to the live clock:
     * earlier tests leave phase advanced, so a hardcoded frame number can
     * land inside the assigned slot unfinished region. */
    frame = (uint32_t)((g_test_rf_state.bts.clock.qs +
                        (uint64_t)g_test_rf_state.bts_phase_qs) / 5000u) + 2u;
    capture_qs = (uint64_t)frame * 5000u + 3u * 625u + 32u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(capture_qs), NULL);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner5, 1u, legacy_capture_geometry);
    assert(g_test_rf_state.radio.capture_assigned_slot_carried == 0u);

    /* The unheard release: lock dies, reservation (valid) stands. */
    g_test_rf_state.radio.rx_assignment.locked = 0u;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner6) == 1);

    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner7);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner8);
}

typedef struct CaptureProducerObserverCheck {
    unsigned count;
    CobbaRfProducerDecision first;
} CaptureProducerObserverCheck;

static void capture_producer_observer_check(
    void *opaque, const CobbaRfProducerDecision *event)
{
    CaptureProducerObserverCheck *check = opaque;

    assert(check != NULL && event != NULL);
    if (check->count++ == 0u)
        check->first = *event;
}

/* The direct mode-2 discriminator is deliberately tested at the peripheral
 * seam: P03/mode admission is owned by the DSP bridge, while capture validity,
 * FIFO emptiness, producer generation, and the effective cursor advance are
 * COBBA state.  Exercise every assigned TN and reject an intervening producer
 * or readout before the marker can be consumed. */
static void test_capture_setup_discriminator(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    for (unsigned tn = 0; tn < 8u; ++tn) {
        uint32_t frame = 9200u + tn;
        uint64_t capture_qs;

        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bridge_reset(&cobba_owner);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_install_bts_config(&cobba_owner2, &cfg);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_align_sch(&cobba_owner3);
        install_direct_assignment_for_tn(tn);
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_arm_xcch(&cobba_owner4);
        capture_qs = (uint64_t)frame * 5000u +
                     (uint64_t)tn * 625u + 625u + 32u;
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(capture_qs), NULL);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner6, 1u, legacy_capture_geometry);

        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner7));
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_arm(&cobba_owner8) == 1);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_pending(&cobba_owner9));
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_fifo_flush_capture(&cobba_owner10);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner11, 32u) == 1);
        /* Activation leaves the marker live until the setup block has been
         * consumed; this is the exact P27 one-shot contract. */
        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_pending(&cobba_owner12));
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_discard(&cobba_owner13, 32u) == 1);
        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner14));
        for (unsigned i = 0; i < 608u; ++i) {
            uint64_t src_qs;
            uint32_t src_fn, src_pos, src_block;
            char src_burst, src_lane;
            uint64_t expected_qs = (uint64_t)frame * 5000u +
                                   (uint64_t)tn * 625u + 56u + i;
            uint32_t expected_fn = (uint32_t)(expected_qs / 5000u);
            uint32_t expected_pos = (uint32_t)(expected_qs % 5000u);

            CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_clock_block(&cobba_owner15, 1u, 1u);
            CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
            (void)cobba_rf_sample(&cobba_owner16, 1u);
            CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
            assert(cobba_rf_last_sample_source(&cobba_owner17, &src_qs, &src_fn, &src_pos,
                                               &src_burst, &src_lane,
                                               &src_block));
            assert(src_qs == expected_qs);
            assert(src_fn == expected_fn && src_pos == expected_pos);
            assert(src_burst == 'D');
        }
    }

    /* Intermediate producer edges do not invalidate the P04 ownership token;
     * the exact capture remains admissible at the later native P03 edge. */
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner18);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner19, &cfg);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner20);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner21);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner22, test_cycle_for_s(9300u * 5000u + 625u + 32u), NULL);
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner23, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner24, 1u, 32u);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner25) == 1);
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner26);

    /* A prior activation is a readout, not a fresh setup candidate. */
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner27);
    CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner28, &cfg);
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner29);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner30);
    CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner31, test_cycle_for_s(9301u * 5000u + 625u + 32u), NULL);
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner32, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner33));
    CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner34, 32u) == 1);
    CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner35) == 0);

    /* Explicit invalidation is the mode-change/reset/stream-fall contract. */
    CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner36);
    CobbaRfOwner cobba_owner37 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner37, &cfg);
    CobbaRfOwner cobba_owner38 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner38);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner39 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner39);
    CobbaRfOwner cobba_owner40 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner40, test_cycle_for_s(9302u * 5000u + 625u + 32u), NULL);
    CobbaRfOwner cobba_owner41 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner41, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner42 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner42));
    CobbaRfOwner cobba_owner43 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner43) == 1);
    CobbaRfOwner cobba_owner44 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_pending(&cobba_owner44));
    cobba_rf_latched_capture_setup_invalidate(&g_test_rf_state);
    CobbaRfOwner cobba_owner45 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner45));
    CobbaRfOwner cobba_owner46 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner46, 32u) == 1);
    CobbaRfOwner cobba_owner47 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner47, 32u) == 0);

    /* Once the receiver-owned assignment has been cleared, a new TS0 image
     * is an ordinary pre-registration capture even if DSP descriptor RAM
     * still carries the old assigned-channel value.  P03 may expose it, but
     * it must retain offset 32 rather than consume the assigned setup block. */
    CobbaRfOwner cobba_owner48 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner48);
    CobbaRfOwner cobba_owner49 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner49, &cfg);
    CobbaRfOwner cobba_owner50 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner50);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner51 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner51);
    CobbaRfOwner cobba_owner52 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner52);
    CobbaRfOwner cobba_owner53 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner53, test_cycle_for_s(9303u * 5000u + 625u + 32u), NULL);
    CobbaRfOwner cobba_owner54 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner54, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner55 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner55));
    CobbaRfOwner cobba_owner56 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner56) == 1);
    CobbaRfOwner cobba_owner57 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_pending(&cobba_owner57));
    CobbaRfOwner cobba_owner58 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner58);
    CobbaRfOwner cobba_owner59 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner59, 32u) == 1);
    CobbaRfOwner cobba_owner60 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner60, 32u) == 0);
    {
        uint64_t src_qs;
        uint32_t src_fn, src_pos, src_block;
        char src_burst, src_lane;

        CobbaRfOwner cobba_owner61 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner61, 1u, 1u);
        CobbaRfOwner cobba_owner62 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner62, 1u);
        CobbaRfOwner cobba_owner63 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner63, &src_qs, &src_fn, &src_pos,
                                           &src_burst, &src_lane,
                                           &src_block));
        /* At TS0 position 657 the normal burst has not completed yet, so
         * P04 correctly exposes the preceding frame's offset-32 word. */
        assert(src_fn == 9302u && src_pos == 24u);
    }
    CobbaRfOwner cobba_owner64 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner64);
}

/* Exercise an explicitly caller-supplied 64/8 capture geometry: 32 ordinary
 * lead scalars are the P27 offset and 32 are consumed as setup before the
 * ordinary TS0 decoder starts at the selected frame boundary. This covers
 * the real latch/FIFO/sample path and verifies transfer leaves the independent
 * BTS clock at the value established by master_cycle. */
static void test_explicit_ordinary_capture_geometry_starts_at_source_zero(void)
{
    static CobbaRfState without_observer;
    CobbaRfBtsConfig cfg = canonical_bts();
    const GsmRadioCaptureGeometry setup_geometry = { 64u, 8u, 0u };
    CobbaRfSampleObserverContext observer_context;
    CaptureProducerObserverCheck observer_check = { 0 };
    uint64_t frame_start_qs;
    uint64_t capture_qs;
    uint64_t bts_clock_qs;
    uint32_t source_fn = (uint32_t)(g_test_rf_state.bts.clock.qs / 5000u) + 4u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&cobba_owner);
    cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_bts_rx_assignment_clear(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_arm_xcch(&cobba_owner4);

    /* P04 occurs in the following frame while the selected normal burst is
     * already in progress, so the ordinary TS0 latch owns source_fn. */
    frame_start_qs = (uint64_t)source_fn * 5000u;
    capture_qs = (uint64_t)(source_fn + 1u) * 5000u + 625u + 32u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(capture_qs), NULL);
    bts_clock_qs = g_test_rf_state.bts.clock.qs;
    without_observer = g_test_rf_state;
    CobbaRfOwner plain_owner = cobba_rf_owner_from_state(&without_observer);
    assert(cobba_rf_latch_frame_capture(&plain_owner, 1u,
                                        setup_geometry) ==
           COBBA_RF_LATCH_PUBLISHED);
    cobba_rf_sample_observer_context_init(&observer_context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(
        &observer_context, capture_producer_observer_check, &observer_check);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latch_frame_capture_with_observer(
               &cobba_owner6, 1u, setup_geometry, &observer_context) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(observer_check.count > 0u);
    assert(observer_check.first.source_qs != 0u);
    assert(without_observer.radio.capture_count ==
           g_test_rf_state.radio.capture_count);
    assert(without_observer.radio.capture_epoch ==
           g_test_rf_state.radio.capture_epoch);
    assert(without_observer.radio.capture_first_air_qs ==
           g_test_rf_state.radio.capture_first_air_qs);
    assert(memcmp(without_observer.radio.capture,
                  g_test_rf_state.radio.capture,
                  sizeof without_observer.radio.capture) == 0);
    assert(memcmp(without_observer.radio.capture_src_qs,
                  g_test_rf_state.radio.capture_src_qs,
                  sizeof without_observer.radio.capture_src_qs) == 0);
    assert(memcmp(without_observer.radio.capture_src_fn,
                  g_test_rf_state.radio.capture_src_fn,
                  sizeof without_observer.radio.capture_src_fn) == 0);
    assert(memcmp(without_observer.radio.capture_src_pos,
                  g_test_rf_state.radio.capture_src_pos,
                  sizeof without_observer.radio.capture_src_pos) == 0);
    assert(g_test_rf_state.radio.capture_first_air_qs ==
           frame_start_qs - 64u);
    assert(!g_test_rf_state.radio.capture_assigned_slot_carried);
    assert(g_test_rf_state.bts.clock.qs == bts_clock_qs);

    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner7) == 1);
    CobbaRfOwner cobba_owner7a = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_pending(&cobba_owner7a));
    cobba_rf_fifo_flush_capture(&cobba_owner7a);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner8, 32u) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner9, 1u, 32u);
    for (unsigned i = 0u; i < 32u; ++i) {
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner10, 1u);
    }

    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner11, 1u, 1u);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner12, 1u);
    {
        uint64_t src_qs = 0u;
        uint32_t src_fn = 0u, src_pos = UINT32_MAX;
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);

        assert(cobba_rf_last_sample_source(&cobba_owner13, &src_qs, &src_fn,
                                           &src_pos, NULL, NULL, NULL));
        assert(src_qs == frame_start_qs);
        assert(src_fn == source_fn && src_pos == 0u);
    }
    assert(g_test_rf_state.bts.clock.qs == bts_clock_qs);
}

static void capture_assigned_ua_payload_words(
    unsigned ul_fn, unsigned tn, GsmRadioCaptureGeometry geometry,
    int16_t samples[608], uint64_t *capture_first_air_qs,
    uint64_t *slot_start_qs_out)
{
    /* Canonical fixture input: ARFCN 1 is -60 dBm with -40 dBm full scale;
     * the settled legacy post-acquisition path contributes 813 Q15. */
    const int32_t fixture_rx_gain_q15 = 813;
    /* The UA queue helper installs its own canonical config in fresh state. */
    GsmBtsUa ua;
    GsmUlBlock decoded;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];
    int16_t wave[336][2];
    uint64_t slot_start_qs;
    uint64_t capture_qs;
    uint64_t expected_first_air_qs;
    uint64_t bts_clock_qs;
    uint32_t frame;

    assert((tn == 1u || tn == 2u) && ul_fn >= 9000u);
    assert(samples && capture_first_air_qs && slot_start_qs_out);
    cobba_rf_state_init(&g_test_rf_state);
    queue_ua_at_tn(ul_fn, tn, &ua, &decoded, 0);
    assert(decoded.decode_result == GSM_UL_DECODE_OK);
    assert(decoded.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(g_test_rf_state.observer.fs_dbm == -40);
    assert(g_test_rf_state.observer.raw_amp == -1);
    assert(g_test_rf_state.observer.burst_amp == -1);
    assert(g_test_rf_state.radio.cell_arfcn[0] == ua.arfcn);
    assert(g_test_rf_state.radio.cell_dbm[0] == -60);
    assert(g_test_rf_state.radio.acquisition.agc_settled);
    assert(!g_test_rf_state.handset.rx_gain_valid);

    gsm_bcch_encode(ua.l2, coded);
    gsm_normal_burst(coded[0], ua.tsc, bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
        &g_test_rf_state.handset, bits, ua.block_start_qs, wave);

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_arm_xcch(&cobba_owner);
    /* Assigned P04 selection requires the handset's real tuned carrier. */
    g_test_rf_state.handset.synth_arfcn = ua.arfcn;
    frame = ua.block_fn;
    slot_start_qs = (uint64_t)frame * UINT64_C(5000) +
                    (uint64_t)tn * RF_SLOT_QS;
    *slot_start_qs_out = slot_start_qs;
    capture_qs = slot_start_qs + 625u + 32u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&cobba_owner2, test_cycle_for_s(capture_qs), NULL);
    bts_clock_qs = g_test_rf_state.bts.clock.qs;

    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latch_frame_capture(&cobba_owner3, ua.arfcn,
                                        geometry) ==
           COBBA_RF_LATCH_PUBLISHED);
    expected_first_air_qs = slot_start_qs - geometry.assigned_lead_qs;
    if (geometry.start_alignment_qs > 1u) {
        uint64_t rem = expected_first_air_qs % geometry.start_alignment_qs;
        if (rem)
            expected_first_air_qs += geometry.start_alignment_qs - rem;
    }
    if (g_test_rf_state.radio.capture_first_air_qs != expected_first_air_qs) {
        fprintf(stderr,
                "ALIGN_CAPTURE_MISMATCH tn=%u actual=%llu expected=%llu slot=%llu "
                "geometry=%u/%u/%u\n",
                tn,
                (unsigned long long)g_test_rf_state.radio.capture_first_air_qs,
                (unsigned long long)expected_first_air_qs,
                (unsigned long long)slot_start_qs,
                geometry.ordinary_lead_qs, geometry.assigned_lead_qs,
                geometry.start_alignment_qs);
    }
    assert(g_test_rf_state.radio.capture_first_air_qs ==
           expected_first_air_qs);
    *capture_first_air_qs = expected_first_air_qs;

    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    {
        int armed = cobba_rf_latched_capture_setup_arm(&cobba_owner4);
        if (!armed)
            fprintf(stderr, "ALIGN_SETUP_ARM ul_fn=%u tn=%u geometry=%u/%u/%u "
                    "reason=%s first_air=%llu slot=%llu\n", ul_fn, tn,
                    geometry.ordinary_lead_qs, geometry.assigned_lead_qs,
                    geometry.start_alignment_qs,
                    cobba_rf_latched_capture_setup_arm_reason(&cobba_owner4),
                    (unsigned long long)g_test_rf_state.radio.capture_first_air_qs,
                    (unsigned long long)slot_start_qs);
        assert(armed == 1);
    }
    cobba_rf_fifo_flush_capture(&cobba_owner4);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner5, 32u) == 1);

    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner6, 1u, 32u);
    for (unsigned i = 0u; i < 32u; ++i) {
        uint64_t src_qs = 0u;
        uint32_t src_fn = 0u, src_pos = UINT32_MAX;
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner7, 1u);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_last_sample_source(&cobba_owner8, &src_qs, &src_fn,
                                           &src_pos, NULL, NULL, NULL));
        assert(src_qs == expected_first_air_qs + 32u + i);
        assert(src_fn == src_qs / 5000u && src_pos == src_qs % 5000u);
    }

    for (unsigned i = 0u; i < 608u; ++i) {
        int16_t expected_sample = INT16_MIN;
        uint64_t src_qs = 0u;
        uint32_t src_fn = 0u, src_pos = UINT32_MAX;
        uint32_t src_block = 0u;
        char src_burst = 0, src_lane = 0;
        uint64_t expected_qs = expected_first_air_qs + 64u + i;
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner9, 1u, 1u);
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
        samples[i] = (int16_t)cobba_rf_sample(&cobba_owner10, 1u);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_last_sample_source(&cobba_owner11, &src_qs, &src_fn,
                                           &src_pos, &src_burst, &src_lane,
                                           &src_block));
        assert(src_qs == expected_qs);
        assert(src_fn == src_qs / 5000u && src_pos == src_qs % 5000u);
        assert(gsm_gmsk_serial_sample_at_qs(wave, 336u, slot_start_qs,
                                            expected_qs, &expected_sample) == 1);
        expected_sample = (int16_t)(((int32_t)expected_sample *
                                     fixture_rx_gain_q15) >> 15);
        if (samples[i] != expected_sample) {
            fprintf(stderr,
                    "ALIGN_SAMPLE_MISMATCH ul_fn=%u tn=%u i=%u actual=%d expected=%d "
                    "source_qs=%llu source=%c/%c geometry=%u/%u/%u\n",
                    ul_fn, tn, i, samples[i], expected_sample,
                    (unsigned long long)src_qs, src_burst, src_lane,
                    geometry.ordinary_lead_qs, geometry.assigned_lead_qs,
                    geometry.start_alignment_qs);
        }
        assert(samples[i] == expected_sample);
    }
    /* The 64-QS HAGAR window begins its consumer at the slot origin. The
     * shorter S-8 window consumes from the burst payload at slot+56 instead. */
    if (expected_first_air_qs + 64u == slot_start_qs) {
        assert(samples[0] == (int16_t)(((int32_t)wave[0][0] *
                                        fixture_rx_gain_q15) >> 15));
        assert(samples[1] == (int16_t)(((int32_t)wave[0][1] *
                                        fixture_rx_gain_q15) >> 15));
    }
    assert(g_test_rf_state.bts.clock.qs == bts_clock_qs);
}

static void test_aligned_assigned_capture_pair_phase(void)
{
    static const unsigned tns[] = { 1u, 2u };
    const GsmRadioCaptureGeometry aligned = { 64u, 64u, 2u };

    for (unsigned i = 0u; i < sizeof tns / sizeof tns[0]; ++i) {
        unsigned tn = tns[i];
        GsmRadioCaptureGeometry unaligned = {
            64u, (tn & 1u) ? 63u : 64u, 0u
        };
        int16_t aligned_words[608];
        int16_t reference_words[608];
        uint64_t aligned_first_air_qs = 0u;
        uint64_t reference_first_air_qs = 0u;
        uint64_t aligned_slot_start_qs = 0u;
        uint64_t reference_slot_start_qs = 0u;

        capture_assigned_ua_payload_words(9000u + 2u * i, tn, aligned,
                                          aligned_words,
                                          &aligned_first_air_qs,
                                          &aligned_slot_start_qs);
        capture_assigned_ua_payload_words(9051u + 2u * i, tn, unaligned,
                                          reference_words,
                                          &reference_first_air_qs,
                                          &reference_slot_start_qs);
        assert(aligned_slot_start_qs - aligned_first_air_qs ==
               reference_slot_start_qs - reference_first_air_qs);
        assert(memcmp(aligned_words, reference_words,
                      sizeof aligned_words) == 0);

        /* The new aligned windows equal explicit physical-origin references:
         * odd TN uses lead 63; even TN uses lead 64. */
        assert(aligned_first_air_qs == aligned_slot_start_qs -
               ((tn & 1u) ? 63u : 64u));
        assert((aligned_slot_start_qs & 1u) == (tn & 1u));
        assert(aligned_first_air_qs + 64u ==
               aligned_slot_start_qs + ((tn & 1u) ? 1u : 0u));
    }
}

static void test_plussa_s8_assigned_capture_origin(void)
{
    const GsmRadioCaptureGeometry geometry =
        dsp54_rf_p04_result_for_topology(
            DSP54_RF_PROTOCOL_ROM4, 0x0299u,
            DSP54_RF_TOPOLOGY_PLUSSA_CRFU).capture_geometry;
    int16_t samples[608];
    uint64_t first_air_qs = 0u;
    uint64_t slot_start_qs = 0u;

    capture_assigned_ua_payload_words(9110u, 1u, geometry, samples,
                                      &first_air_qs, &slot_start_qs);
    assert(first_air_qs == slot_start_qs - 8u);
    assert(g_test_rf_state.radio.capture_src_qs[0] == slot_start_qs - 8u);
    assert(g_test_rf_state.radio.capture_src_pos[0] ==
           (uint32_t)((slot_start_qs - 8u) % 5000u));
    /* TN1's S-8 origin is odd QS 617 within the frame, so its first source
     * scalar is Q. This pins both the historical origin and lane phase. */
    assert(g_test_rf_state.radio.capture_src_lane[0] == 'Q');
}

static void prepare_idle_capture_image(CobbaRfState *state, uint32_t frame)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    const GsmRadioCaptureGeometry geometry = { 8u, 8u, 0u };
    uint64_t capture_qs = (uint64_t)frame * 5000u + 625u + 32u;

    cobba_rf_state_init(state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(state);
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(state);
    cobba_rf_receiver_tune(&cobba_owner2, cfg.arfcn);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(state);
    cobba_rf_align_sch(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(state);
    cobba_rf_arm_xcch(&cobba_owner4);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(state);
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(capture_qs), NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(state);
    assert(cobba_rf_latch_frame_capture(&cobba_owner6, cfg.arfcn, geometry) ==
           COBBA_RF_LATCH_PUBLISHED);
}

static void test_capture_armed_identity_lifetime(void)
{
    static CobbaRfState reinitialized_owner;
    static CobbaRfState independent_owner;
    const uint32_t frame = 9400u;

    prepare_idle_capture_image(&reinitialized_owner, frame);
    CobbaRfOwner cobba_owner =
        cobba_rf_owner_from_state(&reinitialized_owner);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner) == 1);
    /* Cancel the consumed setup token so the next P04 publishes a fresh
     * capture epoch for the identical air image. */
    cobba_rf_latched_capture_setup_invalidate(&reinitialized_owner);
    CobbaRfOwner cobba_owner2 =
        cobba_rf_owner_from_state(&reinitialized_owner);
    assert(cobba_rf_latch_frame_capture(
               &cobba_owner2, 1u,
               (GsmRadioCaptureGeometry){ 8u, 8u, 0u }) ==
           COBBA_RF_LATCH_PUBLISHED);
    CobbaRfOwner cobba_owner3 =
        cobba_rf_owner_from_state(&reinitialized_owner);
    const char *duplicate_reason =
        cobba_rf_latched_capture_setup_arm_reason(&cobba_owner3);
    if (strcmp(duplicate_reason, "already-armed") != 0)
        fprintf(stderr, "capture duplicate reason=%s\n", duplicate_reason);
    assert(strcmp(duplicate_reason, "already-armed") == 0);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner3) == 0);

    /* A second owner may independently arm the same air identity. */
    prepare_idle_capture_image(&independent_owner, frame);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&independent_owner);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner4) == 1);

    /* Reinitializing the same owner address starts a fresh lifecycle. The
     * deterministic frame recreates the prior epoch and air coordinate. */
    prepare_idle_capture_image(&reinitialized_owner, frame);
    CobbaRfOwner cobba_owner5 =
        cobba_rf_owner_from_state(&reinitialized_owner);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner5) == 1);
}

/* A P04 edge replaces the finite front-end image.  The old marker must be
 * gone before the replacement is published, while the new image may be
 * armed immediately when the peripheral generation still matches.  This is
 * the state transition used by the DSP bridge's p03-high/mode-2 re-arm path;
 * the test deliberately stays at the public COBBA seam. */
static void test_capture_setup_p04_rearm(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfCaptureSetupState before, after;
    uint64_t first_qs;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    first_qs = 9400u * 5000u + 625u + 32u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(first_qs), NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner6, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner7) == 1);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner8, &before);
    assert(before.capture_epoch != 0u);
    assert(before.setup_pending == 1u);
    assert(before.capture_valid && !before.capture_active);

    /* The next P04 publish clears the old pending marker first, then gets a
     * distinct successful-capture epoch and can arm that new image. */
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner9, test_cycle_for_s(first_qs + 5000u), NULL);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner10, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner11, &after);
    assert(after.capture_epoch != before.capture_epoch);
    assert(after.setup_pending == 0u);
    assert(after.capture_valid && !after.capture_active);
    assert(after.capture_block_generation == after.fifo_block_generation);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner12) == 1);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner13, &after);
    assert(after.setup_pending == 1u);

    /* The native mode-2 setup clocks two producer generations before the
     * first p27 read.  That finite transfer is permitted after a clean arm;
     * an earlier producer (covered above) still prevents the arm itself. */
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner14);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner15, 32u) == 1);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner16, 1u, 32u);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner17, 1u, 32u);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner18, 32u) == 1);

    /* Reset/failed-P04 state cannot retain a pending marker or published
     * capture epoch into the next acquisition. */
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner19);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner20));
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner21, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner22, &after);
    assert(after.capture_epoch == 0u);
    assert(after.setup_pending == 0u);
    assert(!after.capture_valid);
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner23);
}

/* Latch dedupe + re-arm guard: a second P04 for the same air frame is a
 * no-op — strobing the same frame twice latches the same data — so epoch,
 * cursor, pending marker, token, drain, swap, and pipeline history are all
 * preserved exactly and no fresh publication occurs.  The next P03 must
 * still refuse it ("already-armed") instead of resetting the cursor and
 * re-serving an already-consumed burst; the in-flight readout continues
 * from the untouched image.  A fresh frame arms normally afterwards.  This
 * is the state transition behind the call-2 FACCH DL double burst-0
 * readout (608+608 identical pops); the test stays at the public COBBA
 * seam. */
static void test_capture_setup_duplicate_frame_rearm_refused(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfCaptureSetupState first, dup, next;
    uint16_t first_words[RF_CAPTURE_WORDS];
    uint32_t frame;
    uint64_t frame_qs;
    uint64_t first_air0;
    uint32_t first_epoch, cap_epoch, cap_index;
    uint32_t unarmed_epoch;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    /* Aligned to the live clock: earlier tests leave phase advanced, so a
     * hardcoded frame number would sit in the past and the air would never
     * advance to the intended fresh frame. */
    frame = (uint32_t)((g_test_rf_state.bts.clock.qs +
                        (uint64_t)g_test_rf_state.bts_phase_qs) / 5000u) + 2u;
    frame_qs = (uint64_t)frame * 5000u + 625u + 32u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(frame_qs), NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner6, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner7), "ok") == 0);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner8) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner9, &first);
    first_epoch = first.capture_epoch;
    assert(first_epoch != 0u);
    assert(first.setup_pending == 1u);
    memcpy(first_words, g_test_rf_state.radio.capture, sizeof first_words);
    first_air0 = g_test_rf_state.radio.capture_src_qs[0];

    /* Start the readout: the cursor advances into the first image. */
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner10);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner11, 32u) == 1);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner12, 1u, 32u);
    assert(g_test_rf_state.radio.capture_cursor == 64u);
    assert(g_test_rf_state.radio.capture_active == 1);

    /* Duplicate P04 for the SAME frame: no air advance.  The latch is a
     * no-op and preserves every capture-owned field exactly. */
    {
        CobbaRfCaptureImage swap_before =
            g_test_rf_state.handset.capture_swap;
        CobbaRfCaptureImage prev_before =
            g_test_rf_state.radio.capture_previous;
        CobbaRfCaptureBlockPhase phase_before =
            g_test_rf_state.radio.capture_block_phase;
        uint32_t epoch_before = g_test_rf_state.radio.capture_epoch;
        uint32_t epoch_counter_before =
            g_test_rf_state.radio.capture_epoch_counter;
        unsigned cursor_before = g_test_rf_state.radio.capture_cursor;
        unsigned count_before = g_test_rf_state.radio.capture_count;
        int valid_before = g_test_rf_state.radio.capture_valid;
        int active_before = g_test_rf_state.radio.capture_active;
        uint64_t air_before = g_test_rf_state.radio.capture_first_air_qs;
        int air_valid_before = g_test_rf_state.radio.capture_first_air_valid;
        int carried_before =
            g_test_rf_state.radio.capture_assigned_slot_carried;
        int pending_before = g_test_rf_state.radio.capture_setup_pending;
        uint32_t arm_gen_before =
            g_test_rf_state.radio.capture_setup_arm_generation;
        int token_before = g_test_rf_state.radio.capture_token_valid;
        uint32_t block_gen_before =
            g_test_rf_state.radio.capture_block_generation;
        int drain_before = g_test_rf_state.handset.capture_shifted_drain;
        int swapped_before = g_test_rf_state.radio.capture_pipeline_swapped;

        assert(epoch_before == first_epoch);
        assert(pending_before == 1);
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner13, 1u, legacy_capture_geometry);
        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_capture_setup_state(&cobba_owner14, &dup);
        assert(dup.capture_epoch == first_epoch);
        assert(dup.capture_cursor == cursor_before);
        assert(dup.capture_count == count_before);
        assert(!dup.capture_valid && dup.capture_active);
        assert(dup.setup_pending == 1u);
        assert(dup.token_valid == (unsigned)token_before);
        assert(g_test_rf_state.radio.capture_epoch == epoch_before);
        assert(g_test_rf_state.radio.capture_epoch_counter ==
               epoch_counter_before);
        assert(g_test_rf_state.radio.capture_cursor == cursor_before);
        assert(g_test_rf_state.radio.capture_count == count_before);
        assert(g_test_rf_state.radio.capture_valid == valid_before);
        assert(g_test_rf_state.radio.capture_active == active_before);
        assert(g_test_rf_state.radio.capture_first_air_qs == air_before);
        assert(g_test_rf_state.radio.capture_first_air_valid ==
               air_valid_before);
        assert(g_test_rf_state.radio.capture_assigned_slot_carried ==
               carried_before);
        assert(g_test_rf_state.radio.capture_setup_pending == pending_before);
        assert(g_test_rf_state.radio.capture_setup_arm_generation ==
               arm_gen_before);
        assert(g_test_rf_state.radio.capture_token_valid == token_before);
        assert(g_test_rf_state.radio.capture_block_generation ==
               block_gen_before);
        assert(g_test_rf_state.handset.capture_shifted_drain == drain_before);
        assert(g_test_rf_state.radio.capture_pipeline_swapped ==
               swapped_before);
        assert(memcmp(&g_test_rf_state.handset.capture_swap, &swap_before,
                      sizeof swap_before) == 0);
        assert(memcmp(&g_test_rf_state.radio.capture_previous, &prev_before,
                      sizeof prev_before) == 0);
        assert(memcmp(&g_test_rf_state.radio.capture_block_phase,
                      &phase_before, sizeof phase_before) == 0);
        assert(memcmp(g_test_rf_state.radio.capture, first_words,
                      sizeof first_words) == 0);
        assert(g_test_rf_state.radio.capture_src_qs[0] == first_air0);
    }

    /* The re-arm is refused: no pending marker, no cursor reset.  The latch
     * dedupe preserves the first arm's consumed token, so the guard's
     * first-failing condition is now token-invalid; the already-armed
     * backstop in cobba_capture.c stays for any path that republishes
     * identical air under a fresh epoch. */
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner15),
                  "token-invalid") == 0);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner16) == 0);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_setup_pending(&cobba_owner17));
    assert(g_test_rf_state.radio.capture_cursor == 64u);
    assert(g_test_rf_state.radio.capture_active == 1);
    assert(g_test_rf_state.radio.capture_epoch == first_epoch);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);

    /* The served words continue the in-flight readout (first epoch,
     * index 64), not a reset re-readout of the duplicate image. */
    for (unsigned i = 0; i < 32u; ++i)
        (void)cobba_rf_sample(&cobba_owner18, 1u);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner19, 1u, 1u);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner20, 1u);
    cap_epoch = 0u;
    cap_index = UINT32_MAX;
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_last_sample_capture_source(&cobba_owner21, &cap_epoch, &cap_index));
    assert(cap_epoch == first_epoch && cap_index == 64u);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);

    /* Hold-in-flight conformance: retire the in-flight readout so the
     * fresh frame publishes directly. */
    if (g_test_rf_state.radio.capture_active &&
        g_test_rf_state.radio.capture_cursor <
            g_test_rf_state.radio.capture_count)
        cobba_rf_clock_block(&cobba_owner22, 1u,
            g_test_rf_state.radio.capture_count -
                g_test_rf_state.radio.capture_cursor);

    /* A fresh frame arms normally after the refused duplicate. */
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner23, test_cycle_for_s(frame_qs + 5000u), NULL);
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner24, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner25, &next);
    assert(next.capture_epoch != dup.capture_epoch);
    assert(g_test_rf_state.radio.capture_src_qs[0] != first_air0);
    assert(g_test_rf_state.radio.capture_src_qs[0] == first_air0 + 5000u);
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner26), "ok") == 0);
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner27) == 1);
    CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner28, &next);
    assert(next.setup_pending == 1u);

    /* An image no transaction has claimed yet still re-publishes: same air,
     * fresh epoch and token, and the republished image arms normally. */
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner29, test_cycle_for_s(frame_qs + 2u * 5000u), NULL);
    CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner30, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner31, &next);
    unarmed_epoch = next.capture_epoch;
    assert(unarmed_epoch != 0u && unarmed_epoch != first_epoch);
    assert(next.setup_pending == 0u);
    assert(next.capture_valid && !next.capture_active);
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner32, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner33, &next);
    assert(next.capture_epoch != unarmed_epoch);
    assert(next.setup_pending == 0u);
    assert(next.capture_valid && !next.capture_active);
    assert(next.token_valid == 1u);
    assert(g_test_rf_state.radio.capture_src_qs[0] == first_air0 + 2u * 5000u);
    CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner34), "ok") == 0);
    CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner35) == 1);
    CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner36);
}

/* Latch at an exact air position: unlike test_cycle_for_s (fixed phase
 * assumption), this compensates the live handset phase so boundary tests
 * land exactly on the intended quarter-symbol. */
static void test_capture_early_p04_hold_inflight_serves_burst(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfCaptureSetupState st;
    uint16_t held_words[RF_CAPTURE_WORDS];
    uint32_t frame;
    uint64_t first_air, fresh_air;
    uint32_t first_epoch, fresh_epoch, stashed_epoch;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_traffic_assignment();
    g_test_rf_state.handset.synth_arfcn = 1u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    frame = (uint32_t)((g_test_rf_state.bts.clock.qs +
                        (uint64_t)g_test_rf_state.bts_phase_qs) / 5000u) + 2u;

    /* On-grid P04 just before the tn1 slot completes: carries frame F-1. */
    test_latch_at_air((uint64_t)frame * 5000u + 1249u);
    first_air = (uint64_t)(frame - 1u) * 5000u + 625u - 8u;
    assert(g_test_rf_state.radio.capture_src_qs[0] == first_air);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner5), "ok") == 0);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner6) == 1);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner7, &st);
    first_epoch = st.capture_epoch;
    assert(first_epoch != 0u);

    /* Live-faithful readout: activate at 32, discard the setup block (the
     * bridge's effective offset 64), then drain to 576/672: the live
     * pre-state a1 p0 c576/672. */
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner8);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner9, 32u) == 1);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner10, 32u) == 1);
    assert(g_test_rf_state.radio.capture_cursor == 64u);
    assert(g_test_rf_state.radio.capture_setup_pending == 0);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner11, 1u, 512u);
    assert(g_test_rf_state.radio.capture_cursor == 576u);
    assert(g_test_rf_state.radio.capture_active == 1);
    assert(g_test_rf_state.radio.capture_valid == 0);
    memcpy(held_words, g_test_rf_state.radio.capture, sizeof held_words);

    /* Early mid-frame P04: fresh window F while the F-1 drain is in flight.
     * HOLD: the current bank is untouched (no cursor reset) and the fresh
     * frame waits in the pending bank. */
    test_latch_at_air((uint64_t)frame * 5000u + 1822u);
    fresh_air = (uint64_t)frame * 5000u + 625u - 8u;
    assert(g_test_rf_state.radio.capture_cursor == 576u);
    assert(g_test_rf_state.radio.capture_active == 1);
    assert(g_test_rf_state.radio.capture_valid == 0);
    assert(g_test_rf_state.radio.capture_setup_pending == 0);
    assert(g_test_rf_state.radio.capture_epoch == first_epoch);
    assert(g_test_rf_state.radio.capture_src_qs[0] == first_air);
    assert(memcmp(g_test_rf_state.radio.capture, held_words,
                  sizeof held_words) == 0);
    assert(g_test_rf_state.handset.capture_shifted_drain == 0);
    assert(g_test_rf_state.radio.capture_previous.valid);
    assert(g_test_rf_state.radio.capture_previous.src_qs[0] == fresh_air);
    assert(g_test_rf_state.radio.capture_previous.count == RF_CAPTURE_WORDS);
    assert(g_test_rf_state.radio.capture_previous.cursor == 0u);
    assert(g_test_rf_state.radio.capture_previous.token_valid);
    stashed_epoch = g_test_rf_state.radio.capture_previous.epoch;
    assert(stashed_epoch != 0u && stashed_epoch != first_epoch);

    /* A P03 arm attempted mid-drain is refused and disturbs nothing: the
     * fresh frame cannot preempt the in-flight readout. (The in-flight
     * image's own token was consumed by its arm, so token-invalid names
     * the first failing guard, ahead of capture-active.) */
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner12),
                  "token-invalid") == 0);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner13) == 0);
    assert(g_test_rf_state.radio.capture_cursor == 576u);
    assert(g_test_rf_state.radio.capture_epoch == first_epoch);
    assert(g_test_rf_state.radio.capture_src_qs[0] == first_air);

    /* In-flight drain preserved to 672/672 from the current bank. */
    for (unsigned i = 0u; i < 96u; ++i) {
        uint64_t src_qs;
        uint32_t src_fn, src_pos, src_block;
        char src_burst, src_lane;

        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner14, 1u, 1u);
        CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner15, 1u);
        CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner16, &src_qs, &src_fn, &src_pos,
                                           &src_burst, &src_lane,
                                           &src_block));
        assert(src_fn == frame - 1u);
        assert(src_burst == 'D');
    }
    assert(g_test_rf_state.radio.capture_cursor == 672u);
    assert(g_test_rf_state.radio.capture_active == 0);
    assert(g_test_rf_state.radio.capture_epoch == first_epoch);

    /* Next on-grid P04 lands exactly on the slot-completion boundary: it
     * carries frame F (same window the early edge stashed) instead of
     * skipping to F+1. */
    test_latch_at_air((uint64_t)(frame + 1u) * 5000u + 1250u);
    assert(g_test_rf_state.radio.capture_src_qs[0] == fresh_air);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner17, &st);
    fresh_epoch = st.capture_epoch;
    assert(fresh_epoch != 0u && fresh_epoch != first_epoch);
    assert(fresh_epoch != stashed_epoch);

    /* Fresh frame still served: arms normally and drains fully. */
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner18), "ok") == 0);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner19) == 1);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner20);
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner21, 32u) == 1);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner22, 32u) == 1);
    for (unsigned i = 0u; i < 608u; ++i) {
        uint64_t src_qs;
        uint32_t src_fn, src_pos, src_block;
        char src_burst, src_lane;

        CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner23, 1u, 1u);
        CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner24, 1u);
        CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner25, &src_qs, &src_fn, &src_pos,
                                           &src_burst, &src_lane,
                                           &src_block));
        assert(src_fn == frame);
        assert(src_burst == 'D');
    }
    assert(g_test_rf_state.radio.capture_cursor == 672u);
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner26);
}

static uint32_t selected_capture_source_fn(void)
{
    uint64_t src_qs;
    uint32_t src_fn, src_pos, src_block;
    char src_burst, src_lane;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner) == 1);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner3, 32u) == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner4, 32u) == 1);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner5, 1u, 1u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner6, 1u);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_last_sample_source(&cobba_owner7, &src_qs, &src_fn, &src_pos,
                                       &src_burst, &src_lane,
                                       &src_block));
    assert(src_burst == 'D');
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    /* Hold-in-flight conformance: retire the readout so the next P04 in the
     * latch/consume cadence sees an idle bank and publishes directly. */
    if (g_test_rf_state.radio.capture_active &&
        g_test_rf_state.radio.capture_cursor <
            g_test_rf_state.radio.capture_count)
        cobba_rf_clock_block(&cobba_owner8, 1u,
            g_test_rf_state.radio.capture_count -
                g_test_rf_state.radio.capture_cursor);
    return src_fn;
}

static void latch_assigned_frame(uint32_t fn)
{
    uint64_t p04_qs = (uint64_t)fn * 5000u + 625u + 625u + 32u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, test_cycle_for_s(p04_qs), NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner2, 1u, legacy_capture_geometry);
}

/* P03 owns a complete four-burst SDCCH transaction, not a fixed generation
 * of the two-deep P04 history.  Pin both observed sides of the boundary:
 * registration begins with current phase 1 / previous phase 0 and must read
 * the previous banks, while call contention resolution begins with current
 * phase 0 / previous phase 50 and must read the current banks. */
static void test_capture_completed_frame_bank(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);
    latch_assigned_frame(9435u);
    for (uint32_t fn = 9436u; fn <= 9439u; ++fn) {
        latch_assigned_frame(fn);
        assert(selected_capture_source_fn() == fn - 1u);
    }

    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner5);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner6, &cfg);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner7);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner8);
    latch_assigned_frame(9485u);
    for (uint32_t fn = 9486u; fn <= 9489u; ++fn) {
        latch_assigned_frame(fn);
        assert(selected_capture_source_fn() == fn);
    }

    /* Neither bank begins the allocated block: the timer contract must fail
     * closed rather than selecting a convenient generation. */
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner10, &cfg);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner11);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner12);
    latch_assigned_frame(9502u);
    latch_assigned_frame(9503u);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner13) == 0);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner14);
}

/* TCH/F P03 consumes the current image published by the same frame's P04.
 * The reserved SACCH frame between FACCH burst 3 and burst 4 still publishes
 * an image, but has no P03 consumer; the next traffic P04 supersedes it. */
static void test_capture_traffic_uses_current_bank_across_gap(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_traffic_assignment();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    latch_assigned_frame(9526u);
    assert(selected_capture_source_fn() == 9526u);
    latch_assigned_frame(9527u);
    assert(selected_capture_source_fn() == 9527u);

    /* FN 9528 (mod 26 == 12) publishes without a P03 edge.  FN 9529 then
     * arrives before the consumer and owns the next P03 readout. */
    latch_assigned_frame(9528u);
    latch_assigned_frame(9529u);
    assert(selected_capture_source_fn() == 9529u);

    /* Ordinary one-publication/one-consumer cadence continues. */
    latch_assigned_frame(9530u);
    assert(selected_capture_source_fn() == 9530u);
    latch_assigned_frame(9531u);
    assert(selected_capture_source_fn() == 9531u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner5);
}

/* A dedicated handset may retune its downlink tap for neighbour measurements
 * without releasing the BTS-owned uplink receiver tuple.  Only the native
 * channel/release lifecycle may clear that assignment. */
static void test_assigned_sample_retune_preserves_receiver(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_traffic_assignment();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner5, 1u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner6, &assignment) == 1);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner7, 2u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner8, &assignment) == 1);
    assert(assignment.channel_type == 1u && assignment.tn == 1u);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner9);
}

/* An unassigned retune that lands back on the modeled cell re-arms the TS0
 * return (sync_pending + release_resync) so the fresh hunt can re-lock.  An
 * unassigned retune onto any other carrier (dead-air scan) and an assigned
 * retune (dedicated neighbour measurement) leave both flags clear. */
static void test_unassigned_retune_onto_cell_arms_ts0_return(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner4);
    cobba_rf_receiver_untune(&g_test_rf_state.handset);

    /* Dead-air scan: unassigned retune off the cell resets without arming. */
    g_test_rf_state.ctsi_sync_pending = 0;
    g_test_rf_state.ctsi_release_resync = 0;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner5, 60u);
    assert(g_test_rf_state.ctsi_sync_pending == 0);
    assert(g_test_rf_state.ctsi_release_resync == 0);

    /* Return dwell back onto the cell (arfcn 1): the same unassigned retune
     * path arms the TS0 return. */
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner6, 1u);
    assert(g_test_rf_state.ctsi_sync_pending == 1);
    assert(g_test_rf_state.ctsi_release_resync == 1);

    /* Assigned retune onto the cell: a dedicated neighbour measurement
     * retunes away and back without reset or arm. */
    install_direct_traffic_assignment();
    g_test_rf_state.ctsi_sync_pending = 0;
    g_test_rf_state.ctsi_release_resync = 0;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner7, 60u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner8, 1u);
    assert(g_test_rf_state.ctsi_sync_pending == 0);
    assert(g_test_rf_state.ctsi_release_resync == 0);

    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner10);
}

/* A same-cell departure and return with intact timing suspends instead of
 * resetting (measurement-excursion serving survival): the departure
 * snapshots validated on-cell timing into the anchor and retains lock +
 * map flag, and the return whose cell/epoch/phase still match confirms
 * them so idle captures resume. Drifted timing resets through the
 * fresh-hunt path and restores nothing; the hunt + SCH handoff still owns
 * the re-lock. */
static void test_same_cell_return_restores_lock_with_intact_timing(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner4);
    assert(g_test_rf_state.bts_locked == 1);
    /* Normalize onto the cell; a stale anchor from an earlier test can only
     * restore the same locked state asserted below. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner5, 1u);
    assert(g_test_rf_state.bts_locked == 1);

    /* Departure: unassigned retune off the cell suspends (lock and map flag
     * retained for the excursion). */
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner6, 60u);
    assert(g_test_rf_state.bts_locked == 1);
    assert(g_test_rf_state.radio.timing_map.valid == 1u);
    g_test_rf_state.handset.rx_enabled = 1;
    cobba_rf_clock_block(&cobba_owner6, 60u, 32u);
    assert(g_test_rf_state.lastch == 60u);

    /* Intact return: same cell/epoch/phase confirms the retained lock. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner7, 1u);
    cobba_rf_clock_block(&cobba_owner7, 1u, 32u);
    assert(g_test_rf_state.lastch == 1u);
    assert(g_test_rf_state.bts_locked == 1);
    assert(g_test_rf_state.radio.timing_map.valid == 1u);

    /* Drifted return: phase moved while away, so the return resets through
     * the fresh-hunt path and nothing is restored; the hunt still owns
     * the re-lock. */
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner8, 60u);
    assert(g_test_rf_state.bts_locked == 1);
    assert(g_test_rf_state.radio.timing_map.valid == 1u);
    g_test_rf_state.bts_phase_qs += 1u;
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner9, 1u);
    assert(g_test_rf_state.bts_locked == 0);
    assert(g_test_rf_state.radio.timing_map.valid == 0u);

    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner10);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner11);
}

/* A late unassigned on-cell return through the synth programming tap must
 * re-arm TS0 exactly like the direct receiver_tune path: the tap forwards
 * the live flags, so both sync_pending and release_resync are set.  A
 * by-value snapshot would discard the release_resync half of the arm.  An
 * off-cell scan through the same tap keeps both flags clear.  Words are the
 * live dual-modulus dividers with offset 0x13A6 (ARFCN 60 = 0x27A2,
 * ARFCN 1 = 0x2727). */
static void test_synth_tap_late_return_arms_ts0(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner4);
    cobba_rf_receiver_untune(&g_test_rf_state.handset);

    /* Dead-air scan via the tap: unassigned retune off the cell resets
     * without arming. */
    g_test_rf_state.ctsi_sync_pending = 0;
    g_test_rf_state.ctsi_release_resync = 0;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner5, 0x27A2u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_receiver_channel(&cobba_owner6) == 60u);
    assert(g_test_rf_state.ctsi_sync_pending == 0);
    assert(g_test_rf_state.ctsi_release_resync == 0);

    /* Late return dwell back onto the cell (arfcn 1): the same tap path
     * arms the full TS0 return. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner7, 0x2727u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_receiver_channel(&cobba_owner8) == 1u);
    assert(g_test_rf_state.ctsi_sync_pending == 1);
    assert(g_test_rf_state.ctsi_release_resync == 1);

    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner10);
}

/* A late unassigned on-cell return must NOT revive the TS0 lock the
 * off-channel reset cleared: only the SCH handoff re-establishes it.
 * Reviving it republished on the surviving (possibly stale) fn/read mapping
 * and drifted 5110/6110 standby.  The arm still sets both rephase flags
 * while the latch stays quiet until the handoff. */
static void test_late_return_keeps_lock_cleared_until_handoff(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfCaptureSetupState state;
    uint64_t first_qs;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_test_rf_state.bts_locked == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner4);
    cobba_rf_receiver_untune(&g_test_rf_state.handset);

    first_qs = 9400u * 5000u + 625u + 32u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(first_qs), NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner6, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner7, &state);
    assert(state.capture_epoch != 0u);

    /* Off-cell scan excursion: the reset clears the lock and the latch goes
     * quiet.  Clear the flags first to prove the off-cell path arms nothing. */
    g_test_rf_state.ctsi_sync_pending = 0;
    g_test_rf_state.ctsi_release_resync = 0;
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner8, 60u);
    assert(g_test_rf_state.bts_locked == 0);
    assert(g_test_rf_state.ctsi_sync_pending == 0);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner9, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner10, &state);
    assert(state.capture_epoch == 0u);

    /* Late return dwell back onto the cell: the arm sets both rephase flags
     * but the lock stays cleared and the latch stays quiet — only the SCH
     * handoff may re-establish the lock. */
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner11, 1u);
    assert(g_test_rf_state.bts_locked == 0);
    assert(g_test_rf_state.ctsi_sync_pending == 1);
    assert(g_test_rf_state.ctsi_release_resync == 1);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner12, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_capture_setup_state(&cobba_owner13, &state);
    assert(state.capture_epoch == 0u);

    /* A further off-cell scan keeps the cleared state (no revive). */
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_receiver_tune(&cobba_owner14, 60u);
    assert(g_test_rf_state.bts_locked == 0);

    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner15);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner16);
}

/* A snapshot taken after the first P03 edge must retain which P04 bank owns
 * the remaining three bursts.  Resetting process-local execution state before
 * load makes this fail if the v10 tail is omitted. */
static void test_capture_block_phase_snapshot(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    size_t snapshot_size;
    uint8_t *snapshot;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);
    latch_assigned_frame(9588u);
    latch_assigned_frame(9589u);
    assert(selected_capture_source_fn() == 9588u);

    snapshot_size = cobba_rf_snapshot_size();
    snapshot = (uint8_t *)malloc(snapshot_size);
    assert(snapshot != NULL);
    assert(cobba_rf_snapshot_save(&g_test_rf_state, snapshot, snapshot_size) ==
           (int)snapshot_size);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner5);
    assert(cobba_rf_snapshot_load(&g_test_rf_state, snapshot, snapshot_size, false) == 0);
    free(snapshot);

    for (uint32_t fn = 9590u; fn <= 9592u; ++fn) {
        latch_assigned_frame(fn);
        assert(selected_capture_source_fn() == fn - 1u);
    }
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner6);
}

/* Compare actual FIFO output with an independently encoded waveform without
 * assuming a calibrated receiver amplitude. Provenance fixes the scalar's
 * frame/position; substantial reference samples must retain their polarity. */
unsigned assert_response_sample(CobbaRfOwner *owner, uint16_t sample,
    uint32_t frame, uint8_t tn, const int16_t wave[336][2])
{
    uint64_t qs;
    uint32_t fn, pos, block;
    char burst, lane;
    int16_t expected;
    uint64_t burst_start_qs;

    assert(cobba_rf_last_sample_source(owner, &qs, &fn, &pos,
                                      &burst, &lane, &block));
    assert(fn == frame);
    if (pos < (uint32_t)tn * RF_SLOT_QS ||
        pos - (uint32_t)tn * RF_SLOT_QS >= RF_GMSK_WAVE_QS)
        return 0u;
    burst_start_qs = (uint64_t)frame * UINT64_C(5000) +
                     (uint64_t)tn * RF_SLOT_QS;
    assert(gsm_gmsk_serial_sample_at_qs(wave, 336u, burst_start_qs,
        qs, &expected) == 1);
    if (expected > -1024 && expected < 1024)
        return 0u;
    assert((int16_t)sample != 0);
    assert(((int16_t)sample < 0) == (expected < 0));
    return 1u;
}


void cobba_ua_capture_setup_tests(void)
{
    test_capture_setup_discriminator();
    test_capture_armed_identity_lifetime();
    test_explicit_ordinary_capture_geometry_starts_at_source_zero();
    test_aligned_assigned_capture_pair_phase();
    test_plussa_s8_assigned_capture_origin();
    test_capture_setup_p04_rearm();
}

void cobba_ua_capture_bank_tests(void)
{
    test_capture_completed_frame_bank();
    test_capture_traffic_uses_current_bank_across_gap();
}

void cobba_ua_capture_assigned_retune_test(void)
{
    test_assigned_sample_retune_preserves_receiver();
}

void cobba_ua_capture_return_tests(void)
{
    test_unassigned_retune_onto_cell_arms_ts0_return();
    test_same_cell_return_restores_lock_with_intact_timing();
    test_synth_tap_late_return_arms_ts0();
    test_late_return_keeps_lock_cleared_until_handoff();
}

void cobba_ua_capture_block_phase_test(void)
{
    test_capture_block_phase_snapshot();
}

void cobba_ua_capture_late_rearm_tests(void)
{
    test_capture_setup_duplicate_frame_rearm_refused();
    test_capture_early_p04_hold_inflight_serves_burst();
}

void cobba_ua_capture_idle_test(void)
{
    test_stale_assignment_idle_image_arms();
}
