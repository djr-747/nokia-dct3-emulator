#define main cobba_ua_embedded_main
#include "test_cobba_ua.c"
#undef main

#include "gsm/l3/gsm_mo_call.h"
#include "hw/cobba/cobba.h"

#include <stdlib.h>

/* A completed MO Channel Release is the only call-owned RF evidence which
 * may open the following DISC window.  Keep this test at the BTS seam so a
 * model-only token, stale tuple, or missing Channel Release cannot silently
 * turn into a queued UA. */
static void test_mo_disc_admission_token(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsFacchDl observed;
    GsmBtsRxAssignment assignment;
    GsmUlBlock decoded;
    uint8_t channel_release[GSM_BTS_FACCH_DL_L2_BYTES];
    uint8_t disc[GSM_UL_L2_BYTES];

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner,
                                &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner2);
    install_direct_traffic_assignment();
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &assignment) == 1);
    g_test_rf_state.bts.clock.qs =
        (uint64_t)1016u * (uint64_t)(unsigned)g_test_rf_state.radio.acquisition.rpf +
        (uint64_t)g_test_rf_state.bts_phase_qs;

    memset(&observed, 0, sizeof observed);
    observed.delivered = 1u;
    observed.history_valid = 1u;
    observed.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    observed.provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE;
    observed.source_seq = 200u;
    observed.cfg_epoch = assignment.config_epoch;
    observed.assignment_generation = assignment.generation;
    observed.native_config_epoch = assignment.native_config_epoch;
    observed.block_fn = 1000u;
    observed.delivery_fn = 1007u;
    observed.arfcn = assignment.arfcn;
    observed.bsic = assignment.bsic;
    observed.channel_type = assignment.channel_type;
    observed.tn = assignment.tn;
    observed.subslot = assignment.subslot;
    observed.tsc = assignment.tsc;
    memset(channel_release, GSM_MO_CALL_FILL, sizeof channel_release);
    channel_release[0] = 0x03u;
    channel_release[1] = 0x02u;
    channel_release[2] = 0x0du;
    channel_release[3] = 0x06u;
    channel_release[4] = 0x0du;
    channel_release[5] = 0x00u;
    memcpy(observed.l2, channel_release, sizeof observed.l2);
    observed.provenance ^= 1u;
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 0);
    observed.provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE;
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 1);
    {
        GsmBtsRelease admitted = g_test_rf_state.bts.release;
        assert(rf_mo_channel_release_admit(&g_test_rf_state.bts,
                                           &observed) == 0);
        assert(g_test_rf_state.bts.release.await_disc == admitted.await_disc &&
               g_test_rf_state.bts.release.disc_ack_valid == admitted.disc_ack_valid &&
               g_test_rf_state.bts.release.disc_ack_source_seq == admitted.disc_ack_source_seq &&
               g_test_rf_state.bts.release.disc_ack_block_fn == admitted.disc_ack_block_fn &&
               g_test_rf_state.bts.release.cfg_epoch == admitted.cfg_epoch &&
               g_test_rf_state.bts.release.assignment_generation == admitted.assignment_generation &&
               g_test_rf_state.bts.release.native_config_epoch == admitted.native_config_epoch &&
               g_test_rf_state.bts.release.arfcn == admitted.arfcn &&
               g_test_rf_state.bts.release.bsic == admitted.bsic &&
               g_test_rf_state.bts.release.tn == admitted.tn &&
               g_test_rf_state.bts.release.subslot == admitted.subslot &&
               g_test_rf_state.bts.release.tsc == admitted.tsc);
    }

    memset(&decoded, 0, sizeof decoded);
    decoded.meta.block_fn = 1014u;
    decoded.meta.cfg_epoch = assignment.generation;
    decoded.meta.source_seq = 201u;
    decoded.meta.arfcn = assignment.arfcn;
    decoded.meta.bsic = assignment.bsic;
    decoded.meta.tn = assignment.tn;
    decoded.meta.subslot = assignment.subslot;
    decoded.meta.tsc = assignment.tsc;
    decoded.decode_result = GSM_UL_DECODE_OK;
    decoded.lapdm.kind = GSM_UL_LAPDM_DISC;
    decoded.lapdm.sapi = 0u;
    memset(disc, GSM_MO_CALL_FILL, sizeof disc);
    disc[0] = 0x01u; disc[1] = 0x53u; disc[2] = 0x01u;
    memcpy(decoded.l2, disc, sizeof decoded.l2);
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 1);
    assert(g_test_rf_state.bts.disc.pending == 1u &&
           g_test_rf_state.bts.disc.l2[0] == 0x01u &&
           g_test_rf_state.bts.disc.l2[1] == 0x73u &&
           g_test_rf_state.bts.disc.l2[2] == 0x01u);

    /* The admitted DISC is scheduled entirely from the current BTS
     * assignment. The native channel stays invalid and is not an input to
     * the RF lifecycle. */
    assert(g_test_rf_state.radio.disc_wave_valid == 1);
    assert(g_test_rf_state.radio.rx_assignment.valid == 1u);
    assert(g_test_rf_state.radio.rx_assignment.native_config_epoch == 0u);
    assert(g_test_rf_state.radio.native_channel.valid == 0);
    assert(g_test_rf_state.bts.release.disc_ack_valid == 1u);
    assert(g_test_rf_state.bts.release.await_disc == 0u);

    memset(&g_test_rf_state.bts.disc, 0,
           sizeof g_test_rf_state.bts.disc);
    memset(&g_test_rf_state.bts.release, 0,
           sizeof g_test_rf_state.bts.release);
    g_test_rf_state.radio.disc_wave_valid = 0;

    /* Reinstall a fresh BTS assignment and exercise a complete DISC air
     * transaction while retaining the assigned receiver state. */
    install_direct_traffic_assignment();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4,
               &assignment) == 1);
    g_test_rf_state.bts.clock.qs =
        (uint64_t)1015u * (uint64_t)(unsigned)g_test_rf_state.radio.acquisition.rpf +
        (uint64_t)g_test_rf_state.bts_phase_qs;
    observed.source_seq = 300u;
    observed.cfg_epoch = assignment.config_epoch;
    observed.assignment_generation = assignment.generation;
    observed.native_config_epoch = assignment.native_config_epoch;
    observed.arfcn = assignment.arfcn;
    observed.bsic = assignment.bsic;
    observed.tn = assignment.tn;
    observed.subslot = assignment.subslot;
    observed.tsc = assignment.tsc;
    observed.block_fn = 1000u;
    observed.delivery_fn = 1007u;
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 1);
    decoded.meta.block_fn = 1014u;
    decoded.meta.cfg_epoch = assignment.generation;
    decoded.meta.source_seq = 301u;
    decoded.meta.arfcn = assignment.arfcn;
    decoded.meta.bsic = assignment.bsic;
    decoded.meta.tn = assignment.tn;
    decoded.meta.subslot = assignment.subslot;
    decoded.meta.tsc = assignment.tsc;
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 1);
    assert(g_test_rf_state.bts.release.await_disc == 0u);
    {
        uint64_t start = g_test_rf_state.bts.disc.block_start_qs;
        uint64_t end = g_test_rf_state.bts.disc.block_slot_end_qs;
        unsigned delivered = g_test_rf_state.bts.disc.delivered;

        rf_disc_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked, start - 1u, start, 1);
        assert(!g_test_rf_state.bts.disc.pending &&
               g_test_rf_state.bts.disc.air_pending);
        rf_disc_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked, end - 1u, end, 1);
        assert(g_test_rf_state.bts.disc.delivered == delivered + 1u &&
               !g_test_rf_state.bts.disc.pending &&
               !g_test_rf_state.bts.disc.air_pending &&
               g_test_rf_state.bts.disc.history_valid == 1u &&
               g_test_rf_state.radio.disc_history_valid == 1);
        assert(g_test_rf_state.radio.rx_assignment.valid == 0u &&
               g_test_rf_state.radio.rx_assignment.native_config_epoch == 0u &&
               g_test_rf_state.radio.native_channel.valid == 0 &&
               g_test_rf_state.bts.release.await_disc == 0u &&
               g_test_rf_state.bts.release.disc_ack_valid == 1u);
        assert(g_test_rf_state.bts.disc.source_seq == 301u);
    }

    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 0);
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 0);

    memset(&g_test_rf_state.bts.disc, 0,
           sizeof g_test_rf_state.bts.disc);
    memset(&g_test_rf_state.bts.release, 0,
           sizeof g_test_rf_state.bts.release);
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 0);
    channel_release[4] = 0x2eu;
    memcpy(observed.l2, channel_release, sizeof observed.l2);
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 0);
    puts("cobba_ua: observed MO Channel Release gates DISC/UA and rejects stale/no-token PASS");
}

int main(void)
{
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);
    test_mo_disc_admission_token();
    return 0;
}
