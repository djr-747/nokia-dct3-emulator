#include "harness/scenarios/gsm_call_lifecycle.h"

#include <string.h>

/* Existing transport/observer ports, also used by normal rearm. */
extern void cobba_rf_facch_dl_ledger(CobbaRfOwner *, GsmBtsFacchDl *) __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *, GsmBtsSdcchDl *) __attribute__((weak));
extern void cobba_rf_page_ledger(CobbaRfOwner *, GsmBtsPage *) __attribute__((weak));
extern const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *, GsmBtsSacchDl *) __attribute__((weak));
extern void dct3_mt_timeline_note(const char *, const char *) __attribute__((weak));

#define RELEASE_GUARD_CYCLES (UINT64_C(5) * 13000000u)

static int owns_epoch(const GsmCallP1Adapter *a)
{
    const GsmBtsRxAssignment *rx = &a->rf->radio.rx_assignment;
    return a->rf->bts.epoch == a->config_epoch &&
           a->rf->bts.assignment_generation == a->assignment_generation &&
           (!rx->valid || (rx->generation == a->assignment_generation &&
                          rx->config_epoch == a->config_epoch));
}

static unsigned release_phase(const GsmCallP1Adapter *a)
{
    if (a->call.stage != GSM_CALL_IDLE) return GSM_MT_RELEASE_GUARD_NONE;
    switch (a->mt_call.state) {
    case GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
        return GSM_MT_RELEASE_GUARD_ADMISSION;
    case GSM_MT_CALL_WAIT_CHANNEL_RELEASE:
        return a->channel_release.pending ? GSM_MT_RELEASE_GUARD_TRANSMIT
                                         : GSM_MT_RELEASE_GUARD_QUIET;
    case GSM_MT_CALL_WAIT_UA_DELIVERY:
        return GSM_MT_RELEASE_GUARD_QUIET;
    default:
        return GSM_MT_RELEASE_GUARD_NONE;
    }
}

void gsm_call_lifecycle_uplink(GsmCallP1Adapter *a)
{
    if (a && a->rf && a->release_guard_phase == GSM_MT_RELEASE_GUARD_QUIET &&
        release_phase(a) == GSM_MT_RELEASE_GUARD_QUIET && owns_epoch(a))
        a->release_guard_since_cycle = a->rf->bts.clock.cycle;
}

void gsm_call_lifecycle_sdcch_floor(GsmCallP1Adapter *a, GsmCallPendingFacch *p)
{
    GsmBtsSdcchDl l;
    if (!a || !a->rf || !p || a->channel_type == 1u ||
        !cobba_rf_sdcch_dl_ledger) return;
    memset(&l, 0, sizeof l);
    CobbaRfOwner owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&owner, &l);
    p->delivered_floor = l.delivered;
}

static int sdcch_complete(const GsmCallP1Adapter *a,
                          const GsmCallPendingFacch *p, const GsmBtsSdcchDl *l)
{
    return p->pending && l->delivered > p->delivered_floor &&
        l->source_seq == p->source_sequence && l->block_fn == p->block_fn &&
        l->assignment_generation == a->assignment_generation &&
        l->cfg_epoch == a->config_epoch && l->arfcn == a->arfcn &&
        l->bsic == a->bsic && l->tn == a->tn && l->subslot == a->subslot &&
        l->tsc == a->tsc && !memcmp(l->l2, p->l2, sizeof p->l2);
}

static int sdcch_delivery(GsmCallP1Adapter *a)
{
    GsmBtsSdcchDl l;
    if (a->channel_type == 1u || !cobba_rf_sdcch_dl_ledger || !owns_epoch(a) ||
        (!a->channel_release.pending && !a->release_ua.pending &&
         !a->release.pending)) return 0;
    memset(&l, 0, sizeof l);
    CobbaRfOwner owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&owner, &l);
    if (a->mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        sdcch_complete(a, &a->release, &l)) {
        a->release.pending = 0u;
        return 1;
    }
    if (a->mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
        sdcch_complete(a, &a->channel_release, &l)) {
        a->channel_release.pending = 0u;
        a->sacch_stream_on = 0u;
        return 1;
    }
    if (a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
        sdcch_complete(a, &a->release_ua, &l) &&
        gsm_mt_call_admit_ua_delivery(&a->mt_call)) {
        a->release_ua.pending = 0u;
        a->channel_release.pending = 0u;
        a->sacch_stream_on = 0u;
        if (dct3_mt_timeline_note) dct3_mt_timeline_note("mt-call", "released");
        gsm_call_p1_assignment_retire(a);
        return 1;
    }
    return 0;
}

static void retire_release(GsmCallP1Adapter *a, unsigned phase)
{
    a->connect_ack.pending = a->release.pending = 0u;
    a->channel_release.pending = a->release_ua.pending = 0u;
    a->sacch_stream_on = a->codec_voice_armed = a->native_ua_pending = 0u;
    a->t301_deadline_cycle = a->repage_deadline_cycle = 0u;
    if (owns_epoch(a)) gsm_call_p1_assignment_retire(a);
    if (phase && dct3_mt_timeline_note)
        dct3_mt_timeline_note("mt-call", phase == GSM_MT_RELEASE_GUARD_QUIET
            ? "release-quiet-timeout" : phase == GSM_MT_RELEASE_GUARD_ADMISSION
            ? "release-admission-timeout" : "release-transmit-timeout");
}

/* Network policy: T305 is 30 s; T308/T313 are network-selected
 * at 30 s too. Reposted RR/I frames do not restart these CC timers.
 * A failed timeout queue gets five further BTS seconds before local
 * radio deactivation, without inventing a peer reply or air completion. */
static unsigned cc_phase(const GsmCallP1Adapter *a)
{
    switch (a->mt_call.state) {
    case GSM_MT_CALL_WAIT_NETWORK_RELEASE: return 2u;
    case GSM_MT_CALL_WAIT_RELEASE_COMPLETE: return 3u;
    default: return 0u;
    }
}

static int cc_tick(GsmCallP1Adapter *a)
{
    const uint64_t interval = UINT64_C(30) * 13000000u;
    const uint64_t grace = UINT64_C(5) * 13000000u;
    uint64_t now;
    unsigned phase = cc_phase(a);
    GsmCallTimeout action;
    if (!phase) {
        if (a->cc_guard_phase) a->cc_guard_phase = a->cc_release_retries = 0u;
        return 0;
    }
    now = a->rf->bts.clock.cycle;
    if (a->cc_guard_phase != phase || now < a->cc_guard_since_cycle) {
        if (phase != 3u) a->cc_release_retries = 0u;
        a->cc_guard_phase = (uint8_t)phase;
        a->cc_guard_since_cycle = now;
        return 0;
    }
    if (now - a->cc_guard_since_cycle < interval) return 0;
    action = phase == 1u ? GSM_CALL_TIMEOUT_CONNECT
        : phase == 2u ? GSM_CALL_TIMEOUT_DISCONNECT
        : phase == 3u && !a->cc_release_retries ? GSM_CALL_TIMEOUT_RELEASE_RETRY
        : GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED;
    if (owns_epoch(a) && gsm_call_p1_queue_timeout(a, action)) {
        if (action == GSM_CALL_TIMEOUT_RELEASE_RETRY) ++a->cc_release_retries;
        a->cc_guard_since_cycle = now;
        if (dct3_mt_timeline_note)
            dct3_mt_timeline_note("mt-call", phase == 1u
                ? "t313" : phase == 2u ? "t305" : "t308");
        return 1;
    }
    if (owns_epoch(a) && now - a->cc_guard_since_cycle < interval + grace) return 0;
    if (!gsm_mt_call_admit_cc_radio_timeout(&a->mt_call)) return 0;
    GsmCallEvent e = { .type = GSM_CALL_EV_NETWORK_TIMEOUT };
    GsmCallOutput out;
    if (gsm_call_step(&a->call, &e, &out) != GSM_CALL_OK) return 0;
    a->cc_guard_phase = a->cc_release_retries = 0u;
    retire_release(a, 0u);
    if (dct3_mt_timeline_note)
        dct3_mt_timeline_note("mt-call", "cc-radio-timeout");
    return 1;
}

int gsm_call_lifecycle_tick(GsmCallP1Adapter *a)
{
    uint64_t now;
    unsigned phase;
    int work;
    if (!a || !a->rf || !a->provisioned) return 0;
    work = sdcch_delivery(a);
    work += cc_tick(a);
    phase = release_phase(a);
    if (!phase) {
        if (a->release_guard_phase) a->release_guard_phase = GSM_MT_RELEASE_GUARD_NONE;
        return work;
    }
    now = a->rf->bts.clock.cycle;
    if (a->release_guard_phase != phase || now < a->release_guard_since_cycle) {
        a->release_guard_phase = (uint8_t)phase;
        a->release_guard_since_cycle = now;
        return work;
    }
    if (now - a->release_guard_since_cycle < RELEASE_GUARD_CYCLES ||
        !gsm_mt_call_admit_release_timeout(&a->mt_call)) return work;
    a->release_guard_phase = GSM_MT_RELEASE_GUARD_NONE;
    retire_release(a, phase);
    return work + 1;
}

int gsm_call_p1_rearm_ledgers_clear(const GsmCallP1Adapter *a)
{
    GsmBtsFacchDl facch;
    GsmBtsSdcchDl sdcch;
    GsmBtsPage page;
    GsmBtsSacchDl sacch;

    /* A missing ledger seam is not evidence that the transport is clear. */
    if (!cobba_rf_facch_dl_ledger || !cobba_rf_sdcch_dl_ledger ||
        !cobba_rf_page_ledger || !cobba_rf_sacch_dl_ledger)
        return 0;
    memset(&facch, 0, sizeof facch);
    memset(&sdcch, 0, sizeof sdcch);
    memset(&page, 0, sizeof page);
    memset(&sacch, 0, sizeof sacch);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_facch_dl_ledger(&cobba_owner, &facch);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner2, &sdcch);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(a->rf);
    cobba_rf_page_ledger(&cobba_owner3, &page);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(a->rf);
    if (a->rf) cobba_rf_sacch_dl_ledger(&cobba_owner4, &sacch);
    return !facch.pending && !facch.air_pending && !sdcch.pending &&
           !sdcch.air_pending && !page.pending && !page.air_pending &&
           !sacch.pending && !sacch.air_pending;
}

int gsm_call_p1_rearm(GsmCallP1Adapter *a)
{
    GsmCallP1NextEvidence next;
    void *opaque;
    uint64_t last_sequence;
    uint64_t native_last_sequence;
    uint64_t next_tx_source_sequence;

    if (!a || !a->provisioned || a->call.stage != GSM_CALL_IDLE ||
        a->mt_call.state != GSM_MT_CALL_RELEASED || a->release.pending ||
        a->channel_release.pending || a->release_ua.pending ||
        a->connect_ack.pending || a->sacch_stream_on ||
        !gsm_call_p1_rearm_ledgers_clear(a))
        return 0;

    /* Reinitialize only protocol/link state.  Observer cursors and callback
     * identity remain monotonic across the new physical transaction. */
    next = a->next;
    opaque = a->next_opaque;
    last_sequence = a->last_sequence;
    native_last_sequence = a->native_last_sequence;
    next_tx_source_sequence = a->next_tx_source_sequence;
    { CobbaRfState *keep_rf = a->rf; memset(a, 0, sizeof *a); a->rf = keep_rf; }
    gsm_call_init(&a->call);
    gsm_mt_call_init(&a->mt_call);
    a->next = next;
    a->next_opaque = opaque;
    a->last_sequence = last_sequence;
    a->native_last_sequence = native_last_sequence;
    a->next_tx_source_sequence = next_tx_source_sequence;
    return 1;
}
