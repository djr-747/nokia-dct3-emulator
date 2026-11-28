#define main cobba_ua_embedded_main
#include "test_cobba_ua.c"
#undef main

#include "gsm/l3/gsm_mo_call.h"
#include "hw/cobba/cobba.h"

#include <stdlib.h>

/* Crossed SDCCH/8 DISC opportunity (5110 p20 call-2 service loss).  The BTS
 * must answer every DISC with a UA (GSM 04.06 5.4.4 L2 liveness); when the
 * first SDCCH/8 downlink slot already crossed, the response advances to the
 * next usable slot instead of dropping.  Dropping leaves the BTS receiver
 * assignment valid forever, so P04 keeps latching dedicated captures into
 * idle and the handset declares loss of service (MMI 80->02, no re-camp).
 * Probe-grounded numbers: C1 UL 10076/+22 admitted; C2 UL 18917/+4 crossed
 * against an identical ~7.2fn service pipeline (now_s 94621217). */
static void setup_crossed_disc(unsigned long long now_s,
                               uint32_t chanrel_delivery_fn,
                               unsigned long long chanrel_source_seq,
                               GsmBtsRxAssignment *assignment,
                               GsmBtsFacchDl *observed)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    uint8_t channel_release[GSM_BTS_FACCH_DL_L2_BYTES];

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner,
                                &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner2);
    install_direct_traffic_assignment();
    assert(g_test_rf_state.radio.acquisition.rpf == 5000);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, assignment) == 1);
    g_test_rf_state.bts.clock.qs =
        now_s - (uint64_t)g_test_rf_state.bts_phase_qs;

    memset(observed, 0, sizeof *observed);
    observed->delivered = 1u;
    observed->history_valid = 1u;
    observed->source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    observed->provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE;
    observed->source_seq = chanrel_source_seq;
    observed->cfg_epoch = assignment->config_epoch;
    observed->assignment_generation = assignment->generation;
    observed->native_config_epoch = assignment->native_config_epoch;
    observed->delivery_fn = chanrel_delivery_fn;
    observed->arfcn = assignment->arfcn;
    observed->bsic = assignment->bsic;
    observed->channel_type = assignment->channel_type;
    observed->tn = assignment->tn;
    observed->subslot = assignment->subslot;
    observed->tsc = assignment->tsc;
    memset(channel_release, GSM_MO_CALL_FILL, sizeof channel_release);
    channel_release[0] = 0x03u;
    channel_release[1] = 0x02u;
    channel_release[2] = 0x0du;
    channel_release[3] = 0x06u;
    channel_release[4] = 0x0du;
    channel_release[5] = 0x00u;
    memcpy(observed->l2, channel_release, sizeof observed->l2);
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, observed) == 1);
}

static void craft_disc(GsmUlBlock *decoded,
                       const GsmBtsRxAssignment *assignment,
                       uint32_t block_fn, unsigned long long source_seq)
{
    uint8_t disc[GSM_UL_L2_BYTES];

    memset(decoded, 0, sizeof *decoded);
    decoded->meta.block_fn = block_fn;
    decoded->meta.cfg_epoch = assignment->generation;
    decoded->meta.source_seq = source_seq;
    decoded->meta.arfcn = assignment->arfcn;
    decoded->meta.bsic = assignment->bsic;
    decoded->meta.tn = assignment->tn;
    decoded->meta.subslot = assignment->subslot;
    decoded->meta.tsc = assignment->tsc;
    decoded->decode_result = GSM_UL_DECODE_OK;
    decoded->lapdm.kind = GSM_UL_LAPDM_DISC;
    decoded->lapdm.sapi = 0u;
    memset(disc, GSM_MO_CALL_FILL, sizeof disc);
    disc[0] = 0x01u; disc[1] = 0x53u; disc[2] = 0x01u;
    memcpy(decoded->l2, disc, sizeof decoded->l2);
}

static void assert_ua_l2(const uint8_t *l2)
{
    unsigned i;

    assert(l2[0] == 0x01u && l2[1] == 0x73u && l2[2] == 0x01u);
    for (i = 3u; i < GSM_UA_L2_BYTES; ++i)
        assert(l2[i] == GSM_MO_CALL_FILL);
}

static void complete_disc_air(void)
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
           g_test_rf_state.bts.disc.history_valid == 1u);
    /* The completed UA is the physical release boundary: the BTS receiver
     * assignment retires exactly here. */
    assert(g_test_rf_state.radio.rx_assignment.valid == 0u);
}

/* Control: usable first opportunity keeps its exact legacy mapping. */
static void test_mo_disc_usable_first_slot(void)
{
    GsmBtsRxAssignment assignment;
    GsmBtsFacchDl observed;
    GsmUlBlock decoded;

    setup_crossed_disc(50416217ull, 10069u, 9u, &assignment, &observed);
    craft_disc(&decoded, &assignment, 10076u, 127u);
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 1);
    assert(g_test_rf_state.bts.disc.pending == 1u);
    assert(g_test_rf_state.bts.disc.block_fn == 10098u);
    assert(g_test_rf_state.bts.disc.delivery_fn == 10101u);
    assert_ua_l2(g_test_rf_state.bts.disc.l2);
    complete_disc_air();
    puts("cobba_mo_disc_late: usable first SDCCH/8 slot keeps exact mapping PASS");
}

/* A crossed first opportunity advances one SDCCH/8 multiframe (+51fn)
 * instead of dropping the mandated UA. */
static void test_mo_disc_crossed_advances(void)
{
    GsmBtsRxAssignment assignment;
    GsmBtsFacchDl observed;
    GsmUlBlock decoded;

    setup_crossed_disc(94621217ull, 18909u, 19u, &assignment, &observed);
    craft_disc(&decoded, &assignment, 18917u, 242u);
    assert(rf_disc_enqueue(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.handset,
                           &g_test_rf_state.observer,
                           g_test_rf_state.bts_on,
                           g_test_rf_state.bts_phase_qs, &decoded) == 1);
    assert(g_test_rf_state.bts.disc.pending == 1u);
    /* First candidate 18921 already crossed at now_s; next usable slot. */
    assert(g_test_rf_state.bts.disc.block_fn == 18972u);
    assert(g_test_rf_state.bts.disc.delivery_fn == 18975u);
    assert_ua_l2(g_test_rf_state.bts.disc.l2);
    complete_disc_air();
    puts("cobba_mo_disc_late: crossed slot advances one multiframe PASS");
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
    test_mo_disc_usable_first_slot();
    test_mo_disc_crossed_advances();
    return 0;
}
