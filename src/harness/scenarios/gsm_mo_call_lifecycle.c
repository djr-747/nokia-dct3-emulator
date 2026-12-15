#include "harness/scenarios/gsm_mo_call_lifecycle.h"

#include <string.h>

/* Existing adapter ports, shared with normal physical completion/rearm. */
extern void cobba_rf_tchfill_disable(CobbaRadio *) __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *) __attribute__((weak));
extern void cobba_rf_facch_dl_ledger(CobbaRfOwner *, GsmBtsFacchDl *) __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *, GsmBtsSdcchDl *) __attribute__((weak));
extern const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *, GsmBtsSacchDl *) __attribute__((weak));
extern int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *, GsmBtsRxAssignment *) __attribute__((weak));
extern void dct3_mt_timeline_note(const char *, const char *) __attribute__((weak));

/* Same five-second network policy as the SMS release adapters. This clock
 * keeps advancing if the handset stops transmitting; no host/MMI clock. */
#define RELEASE_QUIET_CYCLES (UINT64_C(5) * 13000000u)
#define CC_GUARD_CYCLES (UINT64_C(30) * 13000000u)

static unsigned release_phase(const GsmMoCallP1Adapter *a)
{
    switch (a->call.state) {
    case GSM_MO_CALL_WAIT_DISC:
    case GSM_MO_CALL_WAIT_UA_DELIVERY:
        return GSM_MO_RELEASE_GUARD_QUIET;
    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
        return GSM_MO_RELEASE_GUARD_ADMISSION;
    case GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY:
    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY:
        return GSM_MO_RELEASE_GUARD_TRANSMIT;
    default:
        return GSM_MO_RELEASE_GUARD_NONE;
    }
}

static int owns_epoch(const GsmMoCallP1Adapter *a)
{
    const GsmBtsRxAssignment *rx = &a->rf->radio.rx_assignment;
    return a->rf->bts.epoch == a->config_epoch &&
           a->rf->bts.assignment_generation == a->assignment_generation &&
           (!rx->valid || (rx->generation == a->assignment_generation &&
                          rx->config_epoch == a->config_epoch));
}

void gsm_mo_call_lifecycle_uplink(GsmMoCallP1Adapter *a)
{
    if (a && a->rf && a->release_guard_phase == GSM_MO_RELEASE_GUARD_QUIET &&
        release_phase(a) == GSM_MO_RELEASE_GUARD_QUIET && owns_epoch(a))
        a->release_guard_since_cycle = a->rf->bts.clock.cycle;
}

static void retire_release(GsmMoCallP1Adapter *a, unsigned phase)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(a->rf);
    memset(&a->pending, 0, sizeof a->pending);
    a->retry_valid = a->retry_kind = a->retry_provenance = 0u;
    a->retry_uplink_fn = 0u;
    a->sabm_result_pending = a->cipher_result_pending = 0u;
    a->rr_result_pending = a->traffic_sabm_result_pending = 0u;
    a->assignment_result_pending = a->connect_ack_result_pending = 0u;
    a->connect_rr_result_pending = a->release_result_pending = 0u;
    a->ua_result_pending = a->channel_release_result_pending = 0u;
    a->network_disconnect_result_pending = 0u;
    a->network_release_complete_result_pending = 0u;
    a->network_channel_release_result_pending = 0u;
    a->active = a->traffic_assigned = a->codec_valid = 0u;
    a->sacch_stream_on = 0u;
    /* This logical leg may already have lost RF ownership to another
     * generation. End its local transaction, preserving the new radio. */
    if (owns_epoch(a)) {
        if (a->tchfill_on && cobba_rf_tchfill_disable)
            cobba_rf_tchfill_disable(&a->rf->radio);
        gsm_call_p1_receiver_retire(&owner, a->assignment_generation, a->config_epoch);
    }
    a->tchfill_on = 0u;
    if (phase && dct3_mt_timeline_note)
        dct3_mt_timeline_note("mo-call", phase == GSM_MO_RELEASE_GUARD_QUIET
            ? "release-quiet-timeout" : phase == GSM_MO_RELEASE_GUARD_ADMISSION
            ? "release-admission-timeout" : "release-transmit-timeout");
}

/* Network policy: T305 is 30 s; T308/T313 are network-selected
 * at 30 s too. Reposted RR/I frames do not restart these CC timers.
 * A failed timeout queue gets five further BTS seconds before local
 * radio deactivation, without inventing a peer reply or air completion. */
static unsigned cc_phase(const GsmMoCallP1Adapter *a)
{
    switch (a->call.state) {
    case GSM_MO_CALL_WAIT_CONNECT_ACK: return 1u;
    case GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY:
    case GSM_MO_CALL_WAIT_NETWORK_RELEASE: return 2u;
    case GSM_MO_CALL_WAIT_RELEASE_DELIVERY:
    case GSM_MO_CALL_WAIT_RELEASE_COMPLETE: return 3u;
    case GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY: return 4u;
    default: return 0u;
    }
}

bool gsm_mo_call_lifecycle_quiet_through(const GsmMoCallP1Adapter *a,
                                         uint64_t through)
{
    uint64_t now = a->rf->bts.clock.cycle;
    unsigned cc = cc_phase(a);
    unsigned release = release_phase(a);
    return through >= now && cc == a->cc_guard_phase &&
           release == a->release_guard_phase &&
           (!cc || (now >= a->cc_guard_since_cycle &&
                    through - a->cc_guard_since_cycle < CC_GUARD_CYCLES)) &&
           (!release || (now >= a->release_guard_since_cycle &&
                         through - a->release_guard_since_cycle < RELEASE_QUIET_CYCLES));
}

static int cc_tick(GsmMoCallP1Adapter *a)
{
    const uint64_t interval = CC_GUARD_CYCLES;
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
    if (owns_epoch(a) && gsm_mo_call_p1_queue_timeout(a, action)) {
        if (action == GSM_CALL_TIMEOUT_RELEASE_RETRY) ++a->cc_release_retries;
        a->cc_guard_since_cycle = now;
        if (dct3_mt_timeline_note)
            dct3_mt_timeline_note("mo-call", phase == 1u
                ? "t313" : phase == 2u ? "t305" : "t308");
        return 1;
    }
    if (owns_epoch(a) && now - a->cc_guard_since_cycle < interval + grace) return 0;
    if (!gsm_mo_call_admit_cc_radio_timeout(&a->call)) return 0;
    a->cc_guard_phase = a->cc_release_retries = 0u;
    retire_release(a, 0u);
    if (dct3_mt_timeline_note)
        dct3_mt_timeline_note("mo-call", "cc-radio-timeout");
    return 1;
}

int gsm_mo_call_lifecycle_tick(GsmMoCallP1Adapter *a)
{
    uint64_t now;
    unsigned phase;
    if (!a || !a->rf || !a->armed) return 0;
    int cc_work = cc_tick(a);
    phase = release_phase(a);
    if (!phase) {
        if (a->release_guard_phase) a->release_guard_phase = GSM_MO_RELEASE_GUARD_NONE;
        return cc_work;
    }
    now = a->rf->bts.clock.cycle;
    if (a->release_guard_phase != phase || now < a->release_guard_since_cycle) {
        a->release_guard_phase = (uint8_t)phase;
        a->release_guard_since_cycle = now;
        return cc_work;
    }
    if (now - a->release_guard_since_cycle < RELEASE_QUIET_CYCLES ||
        !gsm_mo_call_admit_release_timeout(&a->call)) return cc_work;
    a->release_guard_phase = GSM_MO_RELEASE_GUARD_NONE;
    retire_release(a, phase);
    return cc_work + 1;
}

static int rearm_ledgers_clear(const GsmMoCallP1Adapter *a)
{
    GsmBtsFacchDl facch;
    GsmBtsSdcchDl sdcch;
    GsmBtsSacchDl sacch;
    if (!cobba_rf_facch_dl_ledger || !cobba_rf_sdcch_dl_ledger ||
        !cobba_rf_sacch_dl_ledger)
        return 0;
    memset(&facch, 0, sizeof facch);
    memset(&sdcch, 0, sizeof sdcch);
    memset(&sacch, 0, sizeof sacch);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_facch_dl_ledger(&cobba_owner, &facch);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner2, &sdcch);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(a->rf);
    if (a->rf) cobba_rf_sacch_dl_ledger(&cobba_owner3, &sacch);
    return !facch.pending && !facch.air_pending &&
           !sdcch.pending && !sdcch.air_pending &&
           !sacch.pending && !sacch.air_pending;
}

/* Keep the complete re-arm admission gate in one place.  The observer calls
 * below only copy externally-owned ledger state into the supplied locals;
 * this helper never changes the adapter itself. */
static int rearm_gate(const GsmMoCallP1Adapter *a, int bts_registered,
                      GsmBtsRxAssignment *assignment)
{
    if (!a || !assignment || !a->armed || !bts_registered ||
        a->call.state != GSM_MO_CALL_RELEASED || a->pending.pending ||
        a->retry_valid || a->sabm_result_pending || a->cipher_result_pending ||
        a->rr_result_pending || a->traffic_sabm_result_pending ||
        a->assignment_result_pending || a->connect_ack_result_pending ||
        a->connect_rr_result_pending || a->release_result_pending ||
        a->channel_release_result_pending || a->ua_result_pending ||
        a->network_disconnect_result_pending ||
        a->network_release_complete_result_pending ||
        a->network_channel_release_result_pending ||
        a->tchfill_on ||
        a->sacch_stream_on || !rearm_ledgers_clear(a) ||
        !cobba_rf_bts_rx_assignment_state)
        return 0;

    memset(assignment, 0, sizeof *assignment);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner, assignment);
    if (assignment->valid)
        return 0;
    return 1;
}

int gsm_mo_call_p1_can_rearm(const GsmMoCallP1Adapter *a,
                             int bts_registered)
{
    GsmBtsRxAssignment assignment;
    return rearm_gate(a, bts_registered, &assignment);
}

int gsm_mo_call_p1_rearm(GsmMoCallP1Adapter *a, int bts_registered)
{
    GsmBtsRxAssignment assignment;
    uint64_t last_sequence, native_last_sequence, next_tx_source_sequence;
    uint64_t last_tx_source_sequence;
    uint8_t last_tx_provenance, armed;
    uint16_t dwell;
    uint32_t retired_assignment, retired_native;
    char expected_called[21];

    if (!rearm_gate(a, bts_registered, &assignment))
        return 0;

    last_sequence = a->last_sequence;
    native_last_sequence = a->native_last_sequence;
    next_tx_source_sequence = a->next_tx_source_sequence;
    last_tx_source_sequence = a->last_tx_source_sequence;
    last_tx_provenance = a->last_tx_provenance;
    armed = a->armed;
    dwell = a->alert_dwell_frames;
    memcpy(expected_called, a->expected_called_number,
           sizeof expected_called);
    retired_assignment = a->retired_assignment_generation;
    if (a->assignment_generation > retired_assignment)
        retired_assignment = a->assignment_generation;
    retired_native = a->retired_native_config_epoch;
    if (a->native_config_epoch > retired_native)
        retired_native = a->native_config_epoch;

    { CobbaRfState *keep_rf = a->rf; memset(a, 0, sizeof *a); a->rf = keep_rf; }
    gsm_mo_call_init(&a->call);
    a->armed = armed;
    a->alert_dwell_frames = dwell;
    memcpy(a->expected_called_number, expected_called,
           sizeof a->expected_called_number);
    /* The L3 default is 12345; re-apply a configured number to the fresh
     * call.  The stored value was validated at configure time. */
    if (a->expected_called_number[0] &&
        !gsm_mo_call_configure_called_number(&a->call,
                                             a->expected_called_number))
        return 0;
    a->last_sequence = last_sequence;
    a->native_last_sequence = native_last_sequence;
    a->next_tx_source_sequence = next_tx_source_sequence;
    a->last_tx_source_sequence = last_tx_source_sequence;
    a->last_tx_provenance = last_tx_provenance;
    a->retired_assignment_generation = retired_assignment;
    a->retired_native_config_epoch = retired_native;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (cobba_rf_p1_stream_baseline)
        cobba_rf_p1_stream_baseline(&cobba_owner);
    return 1;
}
