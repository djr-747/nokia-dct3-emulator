#define main cobba_ua_embedded_main
#include "test_cobba_ua.c"
#undef main

#include "gsm/l3/gsm_mo_call.h"
#include "hw/cobba/cobba.h"

#include <stdlib.h>

/* Dual-responder race (5110 call-2): one UL DISC arms BOTH the port-path
 * DISC (carrying UA bytes, shadowed on air) and a serving FACCH UA.  When
 * the port DISC's completion lands mid-UA-block, its teardown must defer
 * until OUR UA completes instead of zeroing the assignment under it.
 * Probe-grounded numbers: UL DISC 18903 -> port DISC blk 18921/end
 * 18924f + RF_SLOT_QS + RF_GMSK_WAVE_QS; FACCH UA blk 18919/delivery
 * 18926 (chained diagonal,
 * candidate(18903,1)); bursts 0-4 consumed (mask 0x1F) before the DISC
 * end.  Pre-fix this test FAILS at the deferred-assignment assert: the
 * teardown zeroes chtype mid-block, svc-inval retires the partial mask,
 * and the UA never delivers. */
#define RACE_UL_FN 18903u
#define RACE_DISC_BLOCK_FN 18921u
#define RACE_DISC_DELIVERY_FN 18924u
#define RACE_UA_BLOCK_FN 18919u
#define RACE_UA_DELIVERY_FN 18926u
#define RACE_RPF 5000u
#define RACE_DISC_END_QS \
    ((uint64_t)RACE_DISC_DELIVERY_FN * RACE_RPF + RF_SLOT_QS + \
     RF_GMSK_WAVE_QS)

static void setup_race(GsmBtsRxAssignment *assignment, uint64_t now_s,
                       uint32_t chanrel_delivery_fn,
                       unsigned long long chanrel_source_seq,
                       unsigned long long disc_source_seq,
                       uint32_t disc_ul_fn)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsFacchDl observed;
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
    assert(g_test_rf_state.radio.acquisition.rpf == (int)RACE_RPF);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, assignment) == 1);
    g_test_rf_state.bts.clock.qs =
        now_s - (uint64_t)g_test_rf_state.bts_phase_qs;

    memset(&observed, 0, sizeof observed);
    observed.delivered = 1u;
    observed.history_valid = 1u;
    observed.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    observed.provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE;
    observed.source_seq = chanrel_source_seq;
    observed.cfg_epoch = assignment->config_epoch;
    observed.assignment_generation = assignment->generation;
    observed.native_config_epoch = assignment->native_config_epoch;
    observed.delivery_fn = chanrel_delivery_fn;
    observed.arfcn = assignment->arfcn;
    observed.bsic = assignment->bsic;
    observed.channel_type = assignment->channel_type;
    observed.tn = assignment->tn;
    observed.subslot = assignment->subslot;
    observed.tsc = assignment->tsc;
    memset(channel_release, GSM_MO_CALL_FILL, sizeof channel_release);
    channel_release[0] = 0x03u;
    channel_release[1] = 0x02u;
    channel_release[2] = 0x0du;
    channel_release[3] = 0x06u;
    channel_release[4] = 0x0du;
    channel_release[5] = 0x00u;
    memcpy(observed.l2, channel_release, sizeof observed.l2);
    assert(rf_mo_channel_release_admit(&g_test_rf_state.bts, &observed) == 1);

    memset(&decoded, 0, sizeof decoded);
    decoded.meta.block_fn = disc_ul_fn;
    decoded.meta.cfg_epoch = assignment->generation;
    decoded.meta.source_seq = disc_source_seq;
    decoded.meta.arfcn = assignment->arfcn;
    decoded.meta.bsic = assignment->bsic;
    decoded.meta.tn = assignment->tn;
    decoded.meta.subslot = assignment->subslot;
    decoded.meta.tsc = assignment->tsc;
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
}

/* Queue the serving FACCH UA armed by the same UL DISC, on the chained
 * diagonal (ordinal 1: the predecessor Channel Release owns ordinal 0). */
static void queue_race_ua(const GsmBtsRxAssignment *assignment,
                          unsigned long long disc_source_seq)
{
    CobbaRfFacchDlRequest request;
    uint32_t ordinal0;
    uint32_t ordinal1;

    assert(cobba_rf_facch_dl_candidate(RACE_UL_FN, 0u, &ordinal0) == 1);
    assert(ordinal0 == 18915u);
    assert(cobba_rf_facch_dl_candidate(RACE_UL_FN, 1u, &ordinal1) == 1);
    assert(ordinal1 == RACE_UA_BLOCK_FN);
    memset(&request, 0, sizeof request);
    assert(gsm_ua_build_disc_ua(request.l2) == 1);
    request.meta.block_fn = RACE_UL_FN;
    request.meta.cfg_epoch = assignment->config_epoch;
    request.meta.source_seq = disc_source_seq;
    request.meta.arfcn = assignment->arfcn;
    request.meta.bsic = assignment->bsic;
    request.meta.tn = assignment->tn;
    request.meta.subslot = assignment->subslot;
    request.meta.tsc = assignment->tsc;
    request.assignment_generation = assignment->generation;
    request.block_fn = RACE_UA_BLOCK_FN;
    request.source = COBBA_RF_FACCH_DL_SOURCE_UA;
    request.provenance = 0x55u;
    request.externally_validated = 1u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner, &request) == 1);
    assert(g_test_rf_state.bts.facch_dl.valid == 1u);
    assert(g_test_rf_state.bts.facch_dl.pub.block_fn == RACE_UA_BLOCK_FN);
    assert(g_test_rf_state.bts.facch_dl.pub.delivery_fn ==
           RACE_UA_DELIVERY_FN);
}

/* Immutable capture instant of one UA diagonal burst. */
static uint64_t ua_burst_qs(unsigned burst)
{
    GsmBtsFacchDlState *s = &g_test_rf_state.bts.facch_dl;
    uint64_t rpf =
        (uint64_t)(unsigned)g_test_rf_state.radio.acquisition.rpf;
    uint32_t frame_delta =
        (s->pub.burst_fn[burst] + GSM_UA_FN_MODULUS - s->pub.block_fn) %
        GSM_UA_FN_MODULUS;

    return s->pub.block_start_qs + (uint64_t)frame_delta * rpf + 56u;
}

static void complete_port_disc(void)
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
           !g_test_rf_state.bts.disc.air_pending);
}

/* PRIMARY: the port-DISC teardown defers across an in-flight serving FACCH
 * UA and fires exactly once when OUR UA completes. */
static void test_deferred_invalidate_across_ua(void)
{
    GsmBtsRxAssignment assignment;
    uint64_t disc_end;
    uint64_t ua_deadline;
    uint64_t gen0;
    unsigned rejected0;
    unsigned facch_done0;

    setup_race(&assignment,
               (uint64_t)RACE_UL_FN * RACE_RPF + 625u + 1000u,
               18898u, 500u, 501u, RACE_UL_FN);
    assert(g_test_rf_state.bts.disc.block_fn == RACE_DISC_BLOCK_FN);
    assert(g_test_rf_state.bts.disc.delivery_fn == RACE_DISC_DELIVERY_FN);
    /* Race math: disc end = (ceil(UL+4)_51 + 3)f + 1353qs. */
    assert(g_test_rf_state.bts.disc.block_slot_end_qs == RACE_DISC_END_QS);
    queue_race_ua(&assignment, 501u);
    disc_end = g_test_rf_state.bts.disc.block_slot_end_qs;
    ua_deadline = g_test_rf_state.bts.facch_dl.pub.capture_deadline_qs;
    /* Race precondition: the DISC end lands strictly inside the UA block. */
    assert(disc_end < ua_deadline);
    assert(g_test_rf_state.bts.facch_dl.pub.block_start_qs < disc_end);
    gen0 = g_test_rf_state.bts.assignment_generation;
    facch_done0 = g_test_rf_state.bts.facch_done_count;

    /* Arm both responders on their immutable starts (UA first: 18919 < 18921). */
    rf_facch_dl_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked,
                        g_test_rf_state.bts.facch_dl.pub.block_start_qs);
    assert(!g_test_rf_state.bts.facch_dl.pub.pending &&
           g_test_rf_state.bts.facch_dl.pub.air_pending);
    rf_disc_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                    &g_test_rf_state.observer, g_test_rf_state.bts_on,
                    g_test_rf_state.bts_locked,
                    g_test_rf_state.bts.disc.block_start_qs - 1u,
                    g_test_rf_state.bts.disc.block_start_qs, 1);
    assert(!g_test_rf_state.bts.disc.pending &&
           g_test_rf_state.bts.disc.air_pending);

    /* The DISC completion falls inside the UA's immutable air interval.
     * No receiver samples are needed to establish that network-time race. */
    assert(ua_burst_qs(4u) < disc_end);
    assert(ua_burst_qs(5u) < disc_end);
    assert(ua_burst_qs(6u) > disc_end);

    /* The port DISC completes mid-UA-block: the assignment must SURVIVE
     * (deferred teardown), not zero chtype under the UA.  FAILS pre-fix. */
    complete_port_disc();
    assert(g_test_rf_state.radio.rx_assignment.valid == 1u);
    assert(g_test_rf_state.radio.rx_assignment.channel_type == 1u);
    assert(g_test_rf_state.bts.assignment_generation == gen0);

    /* Servicing the UA after the DISC end must not svc-invalidate it. */
    rejected0 = g_test_rf_state.bts.facch_dl.pub.rejected_count;
    rf_facch_dl_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked, disc_end + 10u);
    assert(g_test_rf_state.bts.facch_dl.valid == 1u);
    assert(g_test_rf_state.bts.facch_dl.pub.air_pending == 1u);
    assert(g_test_rf_state.bts.facch_dl.pub.rejected_count == rejected0);

    /* Transmission completes on the BTS clock even with no receiver reads;
     * the deferred teardown fires exactly once. */
    rf_facch_dl_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked, ua_deadline);
    assert(g_test_rf_state.bts.facch_dl.pub.delivered == 1u);
    assert(!g_test_rf_state.bts.facch_dl.pub.air_pending);
    assert(g_test_rf_state.bts.facch_done_count == facch_done0 + 1u);
    assert(g_test_rf_state.radio.rx_assignment.valid == 0u);
    assert(g_test_rf_state.bts.assignment_generation == gen0 + 1u);

    /* Single-flight: further service/invalidate must not re-fire teardown. */
    rf_facch_dl_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked, ua_deadline + RACE_RPF);
    rf_facch_dl_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.observer, 1u);
    assert(g_test_rf_state.bts.assignment_generation == gen0 + 1u);
    puts("cobba_mo_disc_deferred: teardown defers across UA, fires once PASS");
}

/* If the in-flight UA dies (op02/reset race) instead of completing, the
 * deferred teardown still fires on the inval path: no leaked assignment. */
static void test_deferred_consumed_by_inval(void)
{
    GsmBtsRxAssignment assignment;
    uint64_t gen0;

    setup_race(&assignment,
               (uint64_t)RACE_UL_FN * RACE_RPF + 625u + 1000u,
               18898u, 600u, 601u, RACE_UL_FN);
    queue_race_ua(&assignment, 601u);
    gen0 = g_test_rf_state.bts.assignment_generation;

    rf_facch_dl_service(&g_test_rf_state.bts, &g_test_rf_state.radio,
                        &g_test_rf_state.observer, g_test_rf_state.bts_on,
                        g_test_rf_state.bts_locked,
                        g_test_rf_state.bts.facch_dl.pub.block_start_qs);
    complete_port_disc();
    /* Deferred, not torn down.  FAILS pre-fix. */
    assert(g_test_rf_state.radio.rx_assignment.valid == 1u);

    /* The in-flight UA is invalidated before its end; retire its deferral. */
    rf_facch_dl_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                           &g_test_rf_state.observer, 1u);
    assert(g_test_rf_state.radio.rx_assignment.valid == 0u);
    assert(g_test_rf_state.bts.assignment_generation == gen0 + 1u);
    puts("cobba_mo_disc_deferred: inval path consumes deferral PASS");
}

/* Control: with no FACCH in flight the DISC teardown stays immediate
 * (legacy release boundary, unchanged by the deferral). */
static void test_immediate_without_facch(void)
{
    GsmBtsRxAssignment assignment;
    uint64_t gen0;

    setup_race(&assignment,
               (uint64_t)RACE_UL_FN * RACE_RPF + 625u + 1000u,
               18898u, 700u, 701u, RACE_UL_FN);
    assert(g_test_rf_state.bts.facch_dl.valid == 0u);
    gen0 = g_test_rf_state.bts.assignment_generation;
    complete_port_disc();
    assert(g_test_rf_state.radio.rx_assignment.valid == 0u);
    assert(g_test_rf_state.bts.assignment_generation == gen0 + 1u);
    puts("cobba_mo_disc_deferred: immediate teardown without FACCH PASS");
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
    test_deferred_invalidate_across_ua();
    test_deferred_consumed_by_inval();
    test_immediate_without_facch();
    return 0;
}
