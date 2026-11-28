#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

extern CobbaRfState g_test_rf_state;
CobbaRfTxReceiverState configure_traffic_receiver(void);
CobbaRfBtsConfig cobba_tx_test_bts(void);
CobbaRfTxTiming cobba_tx_test_timing_at(uint64_t now);
void cobba_tx_test_publish_facch_lane(uint16_t current[8], unsigned lane,
                                      uint16_t steal_mask);
static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

void test_cobba_tx_facch_schedule(void)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);

    /* TCH/F follows the live shared-clock UL block; SACCH/idle positions skip. */
    static const unsigned ul_lane_offset[8] =
        { 0u, 1u, 3u, 4u, 6u, 7u, 9u, 10u };
    static const uint8_t expected_l2[23] = {
        0x01, 0x3F, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    CobbaRfTxBridgeStats stats;
    GsmBtsFacchDl dl;
    GsmBtsFacchDl first_dl;
    CobbaRfFacchDlRequest request;
    CobbaRfFacchDlRequest staged_request;
    CobbaRfP1Event event;
    CobbaRfTxTiming timing;
    GsmUlBlock block;
    GsmUlFacchBlock facch_roundtrip;
    uint32_t stale_source_fn = 0u;
    uint32_t retained_source_fn = 0u;
    uint8_t coded[COBBA_RF_FACCH_DL_BURSTS][GSM_FACCH_BURST_BITS];
    uint8_t filler[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[COBBA_RF_FACCH_DL_BURSTS][GSM_FACCH_BURST_BITS];
    uint8_t expected_burst[148];
    uint16_t current[8] = {0};
    unsigned ul_base_fn;

    /* P04's assigned-TN path follows the physical receiver tuning, not the
     * retired native MDI channel identity. */
    g_test_rf_state.handset.synth_arfcn = receiver.arfcn;
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
    assert(event.channel_type == 1u && event.tn == 1u &&
           event.subslot == 0u && event.tsc == 5u && event.arfcn == 1u);
    ul_base_fn = (unsigned)(((g_test_rf_state.bts.clock.qs + g_test_rf_state.bts_phase_qs) / 5000u + 1u) % GSM_UA_FN_MODULUS);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 8u; ++lane) {
        uint64_t now = (uint64_t)(ul_base_fn + ul_lane_offset[lane]) *
                       5000u * 12u;
        uint16_t steal_mask = lane < 4u ? 0x0400u : 0x0200u;

        cobba_rf_master_cycle(&owner, now, NULL);
        cobba_tx_test_publish_facch_lane(current, lane, steal_mask);
        timing = cobba_tx_test_timing_at(now);
        cobba_rf_tx_service(&owner, &timing);
        receiver.master_cycle = now;
        cobba_rf_tx_bts_receive_service(&owner, &timing, &receiver);
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 8u && stats.schedule_rejected == 0u);

    timing = cobba_tx_test_timing_at(stats.last_deadline + 592u * 12u + 1u);
    cobba_rf_tx_service(&owner, &timing);
    receiver.master_cycle = timing.now_cycle;
    cobba_rf_tx_bts_receive_service(&owner, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 1);
    assert(block.decode_result == GSM_UL_DECODE_OK);
    assert(block.lane_mask == 0xFFu);
    assert(block.meta.block_fn == ul_base_fn);
    assert(block.meta.tn == 1u && block.meta.subslot == 0u &&
           block.meta.tsc == 5u && block.meta.arfcn == 1u);
    assert(block.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(memcmp(block.l2, expected_l2, sizeof expected_l2) == 0);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded);
    assert(event.channel_type == 1u && event.tn == 1u &&
           event.subslot == 0u && event.tsc == 5u && event.arfcn == 1u);
    assert(event.ul.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(memcmp(event.ul.l2, expected_l2, sizeof expected_l2) == 0);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.pending == 1u && dl.air_pending == 0u &&
           dl.source == COBBA_RF_FACCH_DL_SOURCE_UA);
    assert(dl.uplink_block_fn == block.meta.block_fn &&
           dl.block_fn == dl.burst_fn[0] &&
           dl.delivery_fn == dl.burst_fn[7]);
    assert(dl.channel_type == 1u && dl.tn == 1u && dl.subslot == 0u &&
           dl.tsc == 5u && dl.arfcn == 1u);
    assert(memcmp(dl.l2, (const uint8_t[]){
                      0x01, 0x73, 0x01,
                      0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
                      0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
                      0x2B, 0x2B, 0x2B, 0x2B,
                  }, 23u) == 0);
    first_dl = dl;
    memset(&staged_request, 0, sizeof staged_request);
    memcpy(staged_request.l2, (const uint8_t[]){
               0x03, 0x40, 0x09, 0x03, 0x0F,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B,
           }, sizeof staged_request.l2);
    staged_request.meta = block.meta;
    /* Queue before activation.  The transport canonicalizes this validated
     * content onto the physical diagonal: successor bursts 0..3 share the
     * predecessor's burst 4..7 positions with complementary stolen halves. */
    staged_request.meta.block_fn = dl.block_fn;
    staged_request.meta.source_seq++;
    staged_request.meta.cfg_epoch = dl.cfg_epoch;
    staged_request.assignment_generation = dl.assignment_generation;
    staged_request.native_config_epoch = dl.native_config_epoch;
    staged_request.block_fn = (dl.block_fn + 11u) % GSM_UA_FN_MODULUS;
    staged_request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    staged_request.provenance = 0x43u;
    staged_request.externally_validated = 1u;
    assert(cobba_rf_bts_queue_facch_dl_chained(&owner, &staged_request) == 1);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.seq == first_dl.seq && dl.pending == 1u &&
           dl.block_start_qs == first_dl.block_start_qs &&
           dl.capture_deadline_qs == first_dl.capture_deadline_qs);
    gsm_facch_encode(dl.l2, coded);
    assert(gsm_tch_fs_encode(gsm_tch_fs_silence_frame, filler));
    for (unsigned burst = 0; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        /* TS 45.003: even symbols are stolen in the first four bursts and
         * signalled by HU; odd symbols are stolen in the last four and
         * signalled by HL. */
        unsigned hl = burst >= 4u;
        unsigned hu = burst < 4u;
        unsigned filler_row = burst < 4u ? burst + 4u : burst - 4u;
        assert(dl.burst_fn[burst] % 26u != 12u &&
               dl.burst_fn[burst] % 26u != 25u);
        for (unsigned bit = 0u; bit < GSM_FACCH_BURST_BITS; ++bit)
            physical[burst][bit] = (uint8_t)(coded[burst][bit] |
                                             filler[filler_row][bit]);
        gsm_normal_burst_steal(physical[burst], dl.tsc, hl, hu,
                               expected_burst);
        assert(memcmp(dl.burst_bits[burst], expected_burst,
                      sizeof expected_burst) == 0);
    }
    /* The mixed physical rows still contain the exact FACCH diagonal after
     * the complementary speech half is overlaid.  This isolates any native
     * handset failure from the BTS encoder/interleaver itself. */
    assert(gsm_ul_decode_facch_bits(physical, &facch_roundtrip) ==
           GSM_UL_DECODE_OK);
    assert(!memcmp(facch_roundtrip.l2, dl.l2, sizeof dl.l2));

    /* A traffic-mode P04 latch must retain the assigned TN1 receive slot,
     * just as the live DSP consumes it through the finite mode-2 capture.
     * With the background RF amplitude forced to zero and the settled burst
     * gain kept nonzero in main(), a nonzero word here can only come from the
     * queued FACCH waveform. */
    cobba_rf_arm_xcch(&owner);
    cobba_rf_master_cycle(&owner, (dl.block_start_qs + 1u) * 12u, NULL);
    for (unsigned burst = 0; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)dl.burst_fn[burst] * 5000u +
                              (uint64_t)dl.tn * 625u + 625u + 32u;
        uint64_t source_qs = 0u;
        uint32_t source_fn = 0u, source_pos = 0u, source_block = 0u;
        char source_burst = 0, source_lane = 0;
        unsigned nonzero = 0u;

        /* P04 publishes the final image before this delayed P03 consumer.
         * The immutable transaction must survive that real pipeline edge. */
        if (burst + 1u == COBBA_RF_FACCH_DL_BURSTS) {
            uint64_t first_following_boundary =
                dl.capture_deadline_qs - 5000u;

            capture_qs = first_following_boundary + 251u;
            assert(capture_qs < dl.capture_deadline_qs);
        }

        cobba_rf_master_cycle(&owner, capture_qs * 12u, NULL);
        cobba_rf_latch_frame_capture(&owner, dl.arfcn, legacy_capture_geometry);
        assert(cobba_rf_capture_peek_fn(&owner, 64u) == dl.burst_fn[burst]);
        assert(cobba_rf_capture_peek_burst(&owner, 64u) == 'D');

        for (unsigned i = 64u; i < 64u + 608u; ++i)
            nonzero += (int16_t)cobba_rf_capture_peek_word(&owner, i) != 0;
        assert(nonzero != 0u);

        /* Receiver consumption is separate from BTS completion. Prove the
         * real capture -> FIFO -> sample path with diagnostics disabled and
         * retain the absolute source coordinate, including the delayed final
         * image, rather than crediting a same-FN retry. */
        cobba_rf_fifo_flush_capture(&owner);
        assert(cobba_rf_activate_latched_capture_offset(&owner, 64u) == 1);
        cobba_rf_clock_block(&owner, dl.arfcn, 1u);
        (void)cobba_rf_sample(&owner, dl.arfcn);
        assert(cobba_rf_last_sample_source(&owner,
                   &source_qs, &source_fn, &source_pos, &source_burst,
                   &source_lane, &source_block) == 1);
        assert(source_qs == dl.block_start_qs +
                            (uint64_t)((dl.burst_fn[burst] + GSM_UA_FN_MODULUS -
                                        dl.block_fn) % GSM_UA_FN_MODULUS) * 5000u + 56u);
        assert(source_fn == dl.burst_fn[burst]);
        assert(source_pos == (uint32_t)dl.tn * 625u + 56u);
        assert(source_burst == 'D' && source_block != 0u);

        /* Hold-in-flight conformance: retire the readout so the next burst
         * latches onto an idle bank and publishes directly. */
        if (g_test_rf_state.radio.capture_active &&
            g_test_rf_state.radio.capture_cursor <
                g_test_rf_state.radio.capture_count)
            cobba_rf_clock_block(&owner, dl.arfcn,
                g_test_rf_state.radio.capture_count -
                    g_test_rf_state.radio.capture_cursor);
    }
    /* The delayed final receiver read does not postpone the already-ended
     * network transmission or the promotion of its staged successor. */
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.seq == first_dl.seq + 1u && dl.pending == 0u &&
           dl.air_pending == 1u && dl.delivered == 1u &&
           dl.block_fn == first_dl.burst_fn[4] &&
           dl.block_start_qs == first_dl.block_start_qs +
               (uint64_t)((first_dl.burst_fn[4] + GSM_UA_FN_MODULUS -
                           first_dl.block_fn) % GSM_UA_FN_MODULUS) * 5000u &&
           dl.request_count == first_dl.request_count + 1u &&
           dl.missed_count == 0u && dl.rejected_count == 0u);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.channel_type == 1u && event.tn == 1u &&
           event.subslot == 0u && event.tsc == 5u && event.arfcn == 1u);
    assert(event.block_fn == first_dl.block_fn && event.delivery_fn == first_dl.delivery_fn);
    assert(event.ul.meta.block_fn == first_dl.uplink_block_fn &&
           event.ul.meta.source_seq == first_dl.source_seq &&
           event.ul.meta.cfg_epoch == first_dl.cfg_epoch);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);

    /* The staged successor was already promoted at the predecessor's first
     * burst.  Consume its own eight immutable images back-to-back and prove
     * the completion ring preserves the independent transaction identity. */
    for (unsigned burst = 4u; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)dl.burst_fn[burst] * 5000u +
                              (uint64_t)dl.tn * 625u + 625u + 32u;

        cobba_rf_master_cycle(&owner, capture_qs * 12u, NULL);
        cobba_rf_latch_frame_capture(&owner, dl.arfcn, legacy_capture_geometry);
        assert(cobba_rf_capture_peek_fn(&owner, 64u) == dl.burst_fn[burst]);
        assert(cobba_rf_capture_peek_burst(&owner, 64u) == 'D');
        cobba_rf_fifo_flush_capture(&owner);
        assert(cobba_rf_activate_latched_capture_offset(&owner, 64u) == 1);
        cobba_rf_clock_block(&owner, dl.arfcn, 1u);
        (void)cobba_rf_sample(&owner, dl.arfcn);

        /* Hold-in-flight conformance: retire the readout so the next burst
         * latches onto an idle bank and publishes directly. */
        if (g_test_rf_state.radio.capture_active &&
            g_test_rf_state.radio.capture_cursor <
                g_test_rf_state.radio.capture_count)
            cobba_rf_clock_block(&owner, dl.arfcn,
                g_test_rf_state.radio.capture_count -
                    g_test_rf_state.radio.capture_cursor);
    }
    cobba_rf_master_cycle(&owner, (dl.capture_deadline_qs + 1u) * 12u, NULL);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.pending == 0u && dl.air_pending == 0u &&
           dl.delivered == 2u &&
           dl.missed_count == 0u && dl.rejected_count == 0u);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_FACCH_DL && event.valid);
    assert(event.block_fn == dl.block_fn && event.delivery_fn == dl.delivery_fn);
    assert(event.ul.meta.block_fn == dl.uplink_block_fn &&
           event.ul.meta.source_seq == staged_request.meta.source_seq &&
           event.ul.meta.cfg_epoch == dl.cfg_epoch);
    assert(memcmp(event.ul.l2, staged_request.l2,
                  sizeof staged_request.l2) == 0);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);

    /* Network completion is independent of P27. Replacing all receive
     * images must not change the last consumed capture or complete the
     * network transaction before its immutable air interval has ended. */
    uint32_t consumed_epoch = g_test_rf_state.handset.last_sample_capture_epoch;
    uint32_t consumed_index = g_test_rf_state.handset.last_sample_capture_index;
    uint64_t consumed_qs = g_test_rf_state.handset.last_sample_src_qs;
    uint32_t native_generation = g_test_rf_state.radio.native_channel.generation;
    memset(&request, 0, sizeof request);
    memcpy(request.l2, dl.l2, sizeof request.l2);
    request.meta = block.meta;
    request.meta.block_fn = 50u;
    request.meta.source_seq = dl.source_seq + 1u;
    request.meta.cfg_epoch = dl.cfg_epoch;
    request.assignment_generation = dl.assignment_generation;
    request.native_config_epoch = dl.native_config_epoch;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);
    request.source = COBBA_RF_FACCH_DL_SOURCE_UA;
    request.provenance = 0x55u;
    request.externally_validated = 1u;
    assert(cobba_rf_bts_queue_facch_dl(&owner, &request) == 1);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    cobba_rf_master_cycle(&owner, (dl.block_start_qs + 1u) * 12u, NULL);
    for (unsigned burst = 0; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)dl.burst_fn[burst] * 5000u +
                              (uint64_t)dl.tn * 625u + 625u + 32u;

        cobba_rf_master_cycle(&owner, capture_qs * 12u, NULL);
        cobba_rf_latch_frame_capture(&owner, dl.arfcn, legacy_capture_geometry);
        assert(cobba_rf_capture_peek_fn(&owner, 64u) == dl.burst_fn[burst]);
        assert(cobba_rf_capture_peek_burst(&owner, 64u) == 'D');
        retained_source_fn = cobba_rf_capture_peek_fn(&owner, 64u);
    }
    assert(g_test_rf_state.handset.last_sample_capture_epoch == consumed_epoch);
    assert(g_test_rf_state.handset.last_sample_capture_index == consumed_index);
    assert(g_test_rf_state.handset.last_sample_src_qs == consumed_qs);
    cobba_rf_master_cycle(&owner, (dl.block_active_end_qs - 1u) * 12u, NULL);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.delivered == 2u && dl.air_pending == 1u);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);
    cobba_rf_master_cycle(&owner, dl.block_active_end_qs * 12u, NULL);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.delivered == 3u && dl.air_pending == 0u &&
           dl.missed_count == 0u && dl.rejected_count == 0u);
    assert(g_test_rf_state.radio.native_channel.generation == native_generation);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.ul.meta.source_seq == request.meta.source_seq);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);

    /* A retained capture from the previous transaction remains physically
     * readable, but its absolute source coordinate must not satisfy the next
     * FACCH even when it is popped after that later block has armed. */
    request.meta.block_fn = 70u;
    request.meta.source_seq++;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);
    assert(cobba_rf_bts_queue_facch_dl(&owner, &request) == 1);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    cobba_rf_master_cycle(&owner, (dl.block_start_qs + 1u) * 12u, NULL);
    cobba_rf_fifo_flush_capture(&owner);
    assert(cobba_rf_activate_latched_capture_offset(&owner, 64u) == 1);
    cobba_rf_clock_block(&owner, dl.arfcn, 1u);
    (void)cobba_rf_sample(&owner, dl.arfcn);
    assert(cobba_rf_last_sample_source(&owner,
               NULL, &stale_source_fn, NULL, NULL, NULL, NULL) == 1);
    assert(stale_source_fn == retained_source_fn);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.delivered == 3u && dl.air_pending == 1u);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);
    /* No fresh receiver image is required for network transmission, and
     * the stale receiver observation must not be relabelled by the clock. */
    cobba_rf_master_cycle(&owner, dl.block_active_end_qs * 12u, NULL);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.delivered == 4u && dl.air_pending == 0u &&
           dl.missed_count == 0u && dl.rejected_count == 0u);
    assert(cobba_rf_last_sample_source(&owner, NULL, &stale_source_fn,
                                      NULL, NULL, NULL, NULL) == 1);
    assert(stale_source_fn == retained_source_fn);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.ul.meta.source_seq == request.meta.source_seq);
    assert(cobba_rf_p1_stream_pop(&owner, &event) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.emitted == 8u && stats.air_received == 8u &&
           stats.bts_decoded == 1u && stats.bts_rejected == 0u);

    unsigned invalidated_before = dl.invalidated_count;

    /* Assignment/config epochs own an in-flight transaction.  A BTS
     * reconfiguration invalidates it instead of letting old capture
     * provenance leak across the new frozen configuration. */
    request.meta.block_fn = 89u;
    request.meta.source_seq++;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);
    assert(cobba_rf_bts_queue_facch_dl(&owner, &request) == 1);
    cobba_rf_facch_dl_ledger(&owner, &dl);
    staged_request = request;
    staged_request.meta.source_seq++;
    staged_request.block_fn =
        (uint32_t)(((dl.capture_deadline_qs -
                     (uint64_t)dl.tn * 625u) / 5000u) %
                   GSM_UA_FN_MODULUS);
    staged_request.meta.block_fn =
        (staged_request.block_fn + GSM_UA_FN_MODULUS - 11u) %
        GSM_UA_FN_MODULUS;
    assert(cobba_rf_bts_queue_facch_dl_chained(&owner, &staged_request) == 1);
    cobba_rf_master_cycle(&owner, (dl.block_start_qs + 1u) * 12u, NULL);
    {
        CobbaRfBtsConfig changed = cobba_tx_test_bts();
        changed.cid++;
        cobba_rf_reconfigure_bts(&owner, &changed);
    }
    cobba_rf_facch_dl_ledger(&owner, &dl);
    assert(dl.pending == 0u && dl.air_pending == 0u &&
           dl.delivered == 4u && dl.invalidated_count == invalidated_before + 2u);
}
