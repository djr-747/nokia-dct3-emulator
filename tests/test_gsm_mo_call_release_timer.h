#include "test_gsm_call_epoch.h"

static unsigned bind_release_receiver(GsmMoCallP1Adapter *a)
{
    a->rf->radio.rx_assignment.valid = 1u;
    a->rf->radio.rx_assignment.generation = a->assignment_generation;
    a->rf->radio.rx_assignment.config_epoch = a->config_epoch;
    return rx_clear_calls;
}

/* A real CHREL has aired. The final DISC/UA exchange may never arrive.
 * The BTS must retire its old bearer without inventing a mobile reply. */
typedef struct MoReleaseTimerFixture {
    uint64_t cycle, qs;
    int rpf;
    uint32_t epoch, generation;
    GsmBtsRxAssignment assignment;
    CobbaRfFacchDlRequest request;
    GsmBtsFacchDl ledger;
    CobbaRfSdcchDlRequest sdcch_request;
    GsmBtsSdcchDl sdcch;
    GsmBtsSacchDl sacch;
    unsigned retired, queued, attempts, baselines;
    int queue_allowed;
} MoReleaseTimerFixture;

static MoReleaseTimerFixture mo_timer_begin(GsmMoCallP1Adapter *a,
                                            const GsmMoCallP1Adapter *released)
{
    MoReleaseTimerFixture f;
    *a = *released;
    f.cycle = a->rf->bts.clock.cycle;
    f.qs = a->rf->bts.clock.qs; f.rpf = a->rf->radio.acquisition.rpf;
    f.epoch = a->rf->bts.epoch;
    f.generation = a->rf->bts.assignment_generation;
    f.assignment = a->rf->radio.rx_assignment;
    f.request = last_facch; f.ledger = facch_ledger;
    f.sdcch_request = last_sdcch; f.sdcch = sdcch_ledger;
    f.sacch = sacch_ledger;
    f.retired = rx_clear_calls; f.queued = queue_count;
    f.attempts = facch_queue_attempts; f.baselines = baseline_count;
    f.queue_allowed = queue_ok;
    queue_ok = 1; memset(&facch_ledger, 0, sizeof facch_ledger);
    a->release_guard_phase = a->cc_guard_phase = a->cc_release_retries = 0u;
    a->rf->radio.acquisition.rpf = 5000;
    a->rf->bts.clock.qs = UINT64_C(5000) * 9900u;
    a->rf->bts.clock.cycle = 1000u;
    a->rf->bts.epoch = a->config_epoch;
    a->rf->bts.assignment_generation = a->assignment_generation;
    bind_release_receiver(a);
    GsmMoCallState state = a->call.state;
    assert(state == GSM_MO_CALL_WAIT_DISC || state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY ||
           state == GSM_MO_CALL_WAIT_CONNECT_ACK || state == GSM_MO_CALL_WAIT_NETWORK_RELEASE ||
           state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
    if (state == GSM_MO_CALL_WAIT_DISC) {
        assert(!a->sacch_stream_on);
        assert(!a->pending.pending && !a->ua_result_pending);
    } else if (state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY) {
        /* A still-pending SACCH cannot add a new transmission to this
         * isolated release-timer fixture. Restore the backend afterward. */
        sacch_ledger.pending = 1u;
    }
    (void)gsm_mo_call_p1_service_tick(a);
    assert(a->call.state == state);
    return f;
}

static void mo_timer_restore(GsmMoCallP1Adapter *a, const MoReleaseTimerFixture *f)
{
    a->rf->bts.clock.cycle = f->cycle;
    a->rf->bts.clock.qs = f->qs; a->rf->radio.acquisition.rpf = f->rpf;
    a->rf->bts.epoch = f->epoch;
    a->rf->bts.assignment_generation = f->generation;
    a->rf->radio.rx_assignment = f->assignment;
    last_facch = f->request; facch_ledger = f->ledger;
    last_sdcch = f->sdcch_request; sdcch_ledger = f->sdcch;
    sacch_ledger = f->sacch;
    rx_clear_calls = f->retired; queue_count = f->queued;
    facch_queue_attempts = f->attempts; baseline_count = f->baselines;
    queue_ok = f->queue_allowed;
}

static void mo_timer_released(const GsmMoCallP1Adapter *a)
{
    assert(a->call.state == GSM_MO_CALL_RELEASED && !a->active &&
           !a->pending.pending && !a->retry_valid && !a->traffic_assigned &&
           !a->ua_result_pending &&
           !a->tchfill_on && !a->sacch_stream_on &&
           !a->release_guard_phase);
}

static CobbaRfP1Event mo_timer_disc(const GsmMoCallP1Adapter *a)
{
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
    traffic_sabm_l2(l2); l2[1] = 0x53u;
    return ul_event(a->last_sequence + 1u, a->assignment_generation,
                    a->config_epoch, a->native_config_epoch, a->channel_type, 9230u,
                    GSM_UL_LAPDM_DISC, l2);
}

static void test_mo_release_silence_timer(const GsmMoCallP1Adapter *released)
{
    GsmMoCallP1Adapter a;
    MoReleaseTimerFixture f = mo_timer_begin(&a, released);
    uint64_t source = a.call.source_sequence, native = a.native_last_sequence;
    uint64_t next_tx = a.next_tx_source_sequence;
    /* Repeated owner polls and a stopped clock cannot consume the guard. */
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_DISC);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_DISC);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    mo_timer_released(&a);
    assert(rx_clear_calls == f.retired + 1u &&
           a.call.source_sequence == source && a.native_last_sequence == native &&
           a.next_tx_source_sequence == next_tx);
    /* The timer clears owned work; the ordinary rearm gate still applies. */
    assert(gsm_mo_call_p1_can_rearm(&a, 1));
    assert(gsm_mo_call_p1_rearm(&a, 1) && a.call.state == GSM_MO_CALL_READY &&
           !a.release_guard_phase);
    a.rf->bts.clock.cycle += 10u * 13000000u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_READY && rx_clear_calls == f.retired + 1u);
    mo_timer_restore(&a, &f);

    /* A new genuine DISC is answered normally and restarts the quiet guard.
     * Lose its UA completion; the timer does not call that UA delivered. */
    f = mo_timer_begin(&a, released);
    a.rf->bts.clock.cycle += 3u * 13000000u;
    CobbaRfP1Event e = mo_timer_disc(&a);
    assert(gsm_mo_call_p1_service_event(&a, &e) &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY && a.ua_result_pending);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    mo_timer_released(&a);
    assert(rx_clear_calls == f.retired + 1u);
    mo_timer_restore(&a, &f);

    /* Neither stale tuple evidence nor malformed bytes can keep it alive. */
    for (unsigned bad = 0; bad < 2u; ++bad) {
        f = mo_timer_begin(&a, released);
        a.rf->bts.clock.cycle += 4u * 13000000u;
        e = mo_timer_disc(&a);
        if (bad) e.ul.l2[2] = 0x05u;
        else ++e.config_epoch;
        assert(!gsm_mo_call_p1_service_event(&a, &e));
        a.rf->bts.clock.cycle += 13000000u;
        (void)gsm_mo_call_p1_service_tick(&a);
        mo_timer_released(&a);
        assert(rx_clear_calls == f.retired + 1u);
        mo_timer_restore(&a, &f);
    }

    for (unsigned i = 0; i < sizeof call_epochs / sizeof call_epochs[0]; i++) {
        const struct CallEpochCase *test = &call_epochs[i];
        f = mo_timer_begin(&a, released);
        vary_call_epoch(a.rf, test);
        GsmBtsRxAssignment newer = a.rf->radio.rx_assignment;
        uint64_t start = a.release_guard_since_cycle;
        a.rf->bts.clock.cycle += 13000000u;
        e = mo_timer_disc(&a);
        (void)gsm_mo_call_p1_service_event(&a, &e);
        assert(a.release_guard_since_cycle ==
               (test->may_restart ? a.rf->bts.clock.cycle : start));
        a.rf->bts.clock.cycle += 5u * 13000000u;
        (void)gsm_mo_call_p1_service_tick(&a);
        mo_timer_released(&a);
        if (!test->may_restart) {
            assert(rx_clear_calls == f.retired);
            assert(!memcmp(&newer, &a.rf->radio.rx_assignment, sizeof newer));
        }
        mo_timer_restore(&a, &f);
    }

    /* A rolled-back BTS clock establishes a fresh interval. */
    f = mo_timer_begin(&a, released);
    a.rf->bts.clock.cycle = 5u;
    (void)gsm_mo_call_p1_service_tick(&a);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_DISC);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    mo_timer_released(&a);
    mo_timer_restore(&a, &f);
    puts("mo-adapter: BTS quiet release, lost UA, stale input/ownership, rollback and rearm PASS");
}

/* The BTS can also lose the initial transmission-completion report. This
 * expires local release work; it must not fabricate that physical report. */
static void test_mo_release_pending_timer(const GsmMoCallP1Adapter *queued)
{
    GsmMoCallP1Adapter a;
    MoReleaseTimerFixture f = mo_timer_begin(&a, queued);
    unsigned source = a.call.source_sequence;
    uint64_t tx = a.next_tx_source_sequence;
    assert(a.pending.pending && a.channel_release_result_pending &&
           a.call.pending_delivery == GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE);
    a.rf->bts.clock.cycle += 5u * 13000000u - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_RELEASED);
    mo_timer_released(&a);
    assert(a.call.source_sequence == source && a.next_tx_source_sequence == tx &&
           a.call.pending_delivery == GSM_MO_CALL_DELIVERY_NONE &&
           rx_clear_calls == f.retired + 1u);
    mo_timer_restore(&a, &f);
}
