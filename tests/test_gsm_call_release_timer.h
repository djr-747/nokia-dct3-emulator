#include "test_gsm_call_epoch.h"

static void mt_test_current_assignment(GsmCallP1Adapter *a)
{
    a->rf->bts.epoch = a->config_epoch;
    a->rf->bts.assignment_generation = a->assignment_generation;
    a->rf->radio.rx_assignment.valid = 1u;
    a->rf->radio.rx_assignment.generation = a->assignment_generation;
    a->rf->radio.rx_assignment.config_epoch = a->config_epoch;
}

static void mt_test_sdcch_delivery(const CobbaRfSdcchDlRequest *request)
{
    unsigned delivered = sdcch_ledger.delivered;
    memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
    sdcch_ledger.delivered = delivered + 1u;
    sdcch_ledger.source_seq = request->meta.source_seq;
    sdcch_ledger.block_fn = request->block_fn;
    sdcch_ledger.cfg_epoch = request->meta.cfg_epoch;
    sdcch_ledger.assignment_generation = request->assignment_generation;
    sdcch_ledger.arfcn = request->meta.arfcn;
    sdcch_ledger.bsic = request->meta.bsic;
    sdcch_ledger.tn = request->meta.tn;
    sdcch_ledger.subslot = request->meta.subslot;
    sdcch_ledger.tsc = request->meta.tsc;
    memcpy(sdcch_ledger.l2, request->l2, sizeof sdcch_ledger.l2);
}

/* Queue admission and an old counter are not physical completion. */
static void mt_test_require_sdcch_ua(GsmCallP1Adapter *a,
                                    const CobbaRfSdcchDlRequest *request)
{
    assert(a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           a->release_ua.pending);
    mt_test_sdcch_delivery(request);
    unsigned delivered = sdcch_ledger.delivered;
    sdcch_ledger.delivered = a->release_ua.delivered_floor;
    (void)gsm_call_p1_service_tick(a);
    assert(a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY);
    sdcch_ledger.delivered = delivered;
    uint64_t source = sdcch_ledger.source_seq;
    sdcch_ledger.source_seq ^= 1u;
    (void)gsm_call_p1_service_tick(a);
    assert(a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY);
    sdcch_ledger.source_seq = source;
    sdcch_ledger.l2[1] ^= 0x20u;
    (void)gsm_call_p1_service_tick(a);
    assert(a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY);
    sdcch_ledger.l2[1] ^= 0x20u;
    (void)gsm_call_p1_service_tick(a);
    assert(a->mt_call.state == GSM_MT_CALL_RELEASED && !a->release_ua.pending);
}

/* Continue a real MT adapter journey after its CHANNEL RELEASE aired. */
static void test_mt_release_silence_timer(const GsmCallP1Adapter *released)
{
    GsmCallP1Adapter a = *released;
    uint64_t cycle = a.rf->bts.clock.cycle;
    uint32_t epoch = a.rf->bts.epoch, generation = a.rf->bts.assignment_generation;
    GsmBtsRxAssignment assignment = a.rf->radio.rx_assignment;
    unsigned pops = fake_p1_pop_calls;
    a.release_guard_phase = 0u;
    a.rf->bts.clock.cycle = 1000u;
    a.rf->bts.epoch = a.config_epoch;
    a.rf->bts.assignment_generation = a.assignment_generation;
    a.rf->radio.rx_assignment.valid = 1u;
    a.rf->radio.rx_assignment.generation = a.assignment_generation;
    a.rf->radio.rx_assignment.config_epoch = a.config_epoch;
    a.cobba_generation_valid = 1u;
    a.cobba_generation_seen = fake_p1_generation;
    assert(a.call.stage == GSM_CALL_IDLE &&
           a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           !a.channel_release.pending && !a.sacch_stream_on);
    (void)gsm_call_p1_service_from_cobba(&a, 1u);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_call_p1_service_from_cobba(&a, 1u);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_from_cobba(&a, 1u);
    assert(a.mt_call.state == GSM_MT_CALL_RELEASED && !a.release_ua.pending);
    assert(fake_p1_pop_calls == pops && !a.rf->radio.rx_assignment.valid);
    a.rf->bts.clock.cycle = cycle;
    a.rf->bts.epoch = epoch;
    a.rf->bts.assignment_generation = generation;
    a.rf->radio.rx_assignment = assignment;
}

typedef struct MtReleaseTimerFixture {
    uint64_t cycle, fake_qs;
    int rpf;
    uint32_t epoch, generation;
    GsmBtsRxAssignment rx;
    GsmBtsFacchDl facch;
    GsmBtsSdcchDl sdcch;
    GsmBtsSacchDl sacch;
    CobbaRfFacchDlRequest facch_requests[8];
    CobbaRfSdcchDlRequest sdcch_requests[8];
    unsigned facch_count, sdcch_count;
    unsigned live_valid;
    uint32_t live_fn;
    int queue_allowed;
} MtReleaseTimerFixture;

static MtReleaseTimerFixture mt_timer_begin(GsmCallP1Adapter *a,
    const GsmCallP1Adapter *seed, EvidenceQueue *input)
{
    MtReleaseTimerFixture f;
    *a = *seed;
    f.fake_qs = fake_live_qs; f.rpf = a->rf->radio.acquisition.rpf;
    f.cycle = a->rf->bts.clock.cycle; f.epoch = a->rf->bts.epoch;
    f.generation = a->rf->bts.assignment_generation;
    f.rx = a->rf->radio.rx_assignment;
    f.facch = facch_ledger; f.sdcch = sdcch_ledger; f.sacch = sacch_ledger;
    memcpy(f.facch_requests, facch_queued, sizeof facch_queued);
    memcpy(f.sdcch_requests, queued, sizeof queued);
    f.facch_count = facch_queue_calls; f.sdcch_count = queue_calls;
    f.live_valid = facch_live_fn_valid; f.live_fn = facch_live_fn;
    f.queue_allowed = queue_enabled;
    queue_enabled = 1; facch_live_fn_valid = 0u;
    facch_ledger.pending = facch_ledger.air_pending = 0u;
    sdcch_ledger.pending = sdcch_ledger.air_pending = 0u;
    a->rf->bts.clock.cycle = 1000u;
    mt_test_current_assignment(a);
    a->release_guard_phase = a->cc_guard_phase = a->cc_release_retries = 0u;
    a->rf->radio.acquisition.rpf = 5000; fake_live_qs = UINT64_C(5000) * 9900u;
    memset(input, 0, sizeof *input);
    a->next = next; a->next_opaque = input;
    (void)gsm_call_p1_service_tick(a);
    return f;
}

static void mt_timer_restore(GsmCallP1Adapter *a, const MtReleaseTimerFixture *f)
{
    fake_live_qs = f->fake_qs; a->rf->radio.acquisition.rpf = f->rpf;
    a->rf->bts.clock.cycle = f->cycle; a->rf->bts.epoch = f->epoch;
    a->rf->bts.assignment_generation = f->generation;
    a->rf->radio.rx_assignment = f->rx;
    facch_ledger = f->facch; sdcch_ledger = f->sdcch; sacch_ledger = f->sacch;
    memcpy(facch_queued, f->facch_requests, sizeof facch_queued);
    memcpy(queued, f->sdcch_requests, sizeof queued);
    facch_queue_calls = f->facch_count; queue_calls = f->sdcch_count;
    facch_live_fn_valid = f->live_valid; facch_live_fn = f->live_fn;
    queue_enabled = f->queue_allowed;
}

static GsmCallP1Evidence mt_timer_disc(const GsmCallP1Adapter *a)
{
    GsmCallP1Evidence e;
    disc_frame(&e, a->last_sequence + 1u, 9230u);
    e.assignment_generation = a->assignment_generation;
    e.config_epoch = a->config_epoch;
    e.native_config_epoch = a->native_config_epoch;
    e.arfcn = a->arfcn; e.bsic = a->bsic;
    e.channel_type = a->channel_type; e.tn = a->tn;
    e.subslot = a->subslot; e.tsc = a->tsc;
    e.ul.meta.cfg_epoch = a->assignment_generation;
    e.ul.meta.arfcn = a->arfcn; e.ul.meta.bsic = a->bsic;
    e.ul.meta.tn = a->tn; e.ul.meta.subslot = a->subslot; e.ul.meta.tsc = a->tsc;
    return e;
}

static void mt_timer_released(const GsmCallP1Adapter *a)
{
    assert(a->mt_call.state == GSM_MT_CALL_RELEASED &&
           a->call.stage == GSM_CALL_IDLE && !a->release.pending &&
           !a->channel_release.pending && !a->release_ua.pending &&
           !a->connect_ack.pending && !a->sacch_stream_on &&
           !a->release_guard_phase);
}

static void test_mt_release_tail_variants(const GsmCallP1Adapter *released)
{
    GsmCallP1Adapter a;
    EvidenceQueue input;
    MtReleaseTimerFixture f = mt_timer_begin(&a, released, &input);
    assert(!a.channel_release.pending && a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    a.rf->bts.clock.cycle += 3u * 13000000u;
    input.e[input.n++] = mt_timer_disc(&a);
    assert(gsm_call_p1_service(&a, 1u) == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY && a.release_ua.pending);
    unsigned source = a.mt_call.source_sequence;
    uint64_t tx = a.next_tx_source_sequence;
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_tick(&a);
    mt_timer_released(&a);
    assert(!a.rf->radio.rx_assignment.valid && a.mt_call.source_sequence == source &&
           a.next_tx_source_sequence == tx);
    mt_timer_restore(&a, &f);

    for (unsigned bad = 0; bad < 2u; ++bad) {
        f = mt_timer_begin(&a, released, &input);
        a.rf->bts.clock.cycle += 4u * 13000000u;
        GsmCallP1Evidence e = mt_timer_disc(&a);
        if (bad) e.ul.l2[2] = 0x05u;
        else ++e.config_epoch;
        input.e[input.n++] = e;
        assert(!gsm_call_p1_service(&a, 1u));
        a.rf->bts.clock.cycle += 13000000u;
        (void)gsm_call_p1_service_tick(&a);
        mt_timer_released(&a);
        mt_timer_restore(&a, &f);
    }

    for (unsigned i = 0; i < sizeof call_epochs / sizeof call_epochs[0]; i++) {
        const struct CallEpochCase *test = &call_epochs[i];
        f = mt_timer_begin(&a, released, &input);
        vary_call_epoch(a.rf, test);
        GsmBtsRxAssignment newer = a.rf->radio.rx_assignment;
        uint64_t start = a.release_guard_since_cycle;
        a.rf->bts.clock.cycle += 13000000u;
        input.e[input.n++] = mt_timer_disc(&a);
        (void)gsm_call_p1_service(&a, 1u);
        assert(a.release_guard_since_cycle ==
               (test->may_restart ? a.rf->bts.clock.cycle : start));
        a.rf->bts.clock.cycle += 5u * 13000000u;
        (void)gsm_call_p1_service_tick(&a);
        mt_timer_released(&a);
        if (!test->may_restart) {
            assert(!memcmp(&newer, &a.rf->radio.rx_assignment, sizeof newer));
        }
        mt_timer_restore(&a, &f);
    }

    f = mt_timer_begin(&a, released, &input);
    a.rf->bts.clock.cycle = 5u;
    (void)gsm_call_p1_service_tick(&a);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_tick(&a);
    mt_timer_released(&a);
    mt_timer_restore(&a, &f);
    puts("call: MT quiet release, lost UA, malformed/stale input, RF fences and rollback PASS");
}

static void test_mt_release_pending_timer(const GsmCallP1Adapter *queued_release)
{
    GsmCallP1Adapter a;
    EvidenceQueue input;
    MtReleaseTimerFixture f = mt_timer_begin(&a, queued_release, &input);
    unsigned source = a.mt_call.source_sequence;
    uint64_t tx = a.next_tx_source_sequence;
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE && a.channel_release.pending);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.channel_release.pending && a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_tick(&a);
    mt_timer_released(&a);
    assert(!a.rf->radio.rx_assignment.valid && a.mt_call.source_sequence == source &&
           a.next_tx_source_sequence == tx);
    mt_timer_restore(&a, &f);
}

/* Private D2M observation may arrive late or be malformed. It cannot own
 * admission of the next network transaction after real release. */
static void test_mt_rearm_observation_invariance(const GsmCallP1Adapter *released)
{
    GsmCallP1Adapter baseline = *released;
    unsigned variant;
    baseline.native_ua_pending = 0u;
    assert(gsm_call_p1_rearm(&baseline) == 1);
    for (variant = 1u; variant <= 3u; ++variant) {
        GsmCallP1Adapter candidate = *released;
        candidate.native_ua_pending = 1u;
        candidate.native_ua_pending_sequence = variant;
        candidate.native_ua_pending_config_epoch ^= variant;
        memset(candidate.native_ua_pending_l2, (int)(variant * 73u),
               sizeof candidate.native_ua_pending_l2);
        assert(gsm_call_p1_rearm(&candidate) == 1);
        assert(!memcmp(&candidate, &baseline, sizeof baseline));
        assert(gsm_call_p1_provision(&candidate, "123456789") == 1);
    }
    puts("call: next admission independent of absent/delayed/malformed D2M observation PASS");
}
