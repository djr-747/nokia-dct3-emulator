#include "harness/scenarios/gsm_live_peer_internal.h"
#include "harness/scenarios/gsm_live_peer_link.h"
#include "harness/scenarios/gsm_call_lifecycle.h"
#include "harness/scenarios/gsm_live_peer_sms_wait.h"

#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/l3/gsm_mo_call.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "harness/p1_stream.h"
#include "harness/scenarios/gsm_live_peer_prelude.h"
#include "harness/scenarios/gsm_live_peer_retry.h"
#include "hw/cobba/cobba.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Small live-peer unit closures do not link every retry owner.  Native builds
 * provide these seams; a weak absence keeps those closures focused while the
 * production source list resolves the strong retry implementations. */
extern int gsm_mo_call_p1_service_tick(GsmMoCallP1Adapter *)
    __attribute__((weak));
extern bool gsm_mo_call_p1_poll_quiet(const GsmMoCallP1Adapter *, uint64_t)
    __attribute__((weak));
extern int gsm_live_peer_retry_mt_sms_page_if_available(GsmLivePeer *)
    __attribute__((weak));
extern void gsm_live_peer_prepare_mt_sms_request(GsmLivePeer *, int)
    __attribute__((weak));

int gsm_live_peer_i_copy_number(char *dst, size_t cap, const char *src)
{
    size_t n, digits;

    if (!dst || !cap || !src)
        return 0;
    n = strlen(src);
    if (!n)
        return 0;
    digits = src[0] == '+' ? n - 1u : n;
    if (!digits || digits > GSM_LIVE_PEER_NUMBER_MAX)
        return 0;
    for (size_t i = src[0] == '+' ? 1u : 0u; i < n; ++i) {
        if (src[i] < '0' || src[i] > '9')
            return 0;
    }
    if (n + 1u > cap)
        return 0;
    memcpy(dst, src, n + 1u);
    return 1;
}

static int copy_imsi(char *dst, size_t cap, const char *src)
{
    size_t n;

    if (!dst || !cap || !src)
        return 0;
    n = strlen(src);
    if (n < 3u || n > GSM_LIVE_PEER_IMSI_MAX || n + 1u > cap)
        return 0;
    for (size_t i = 0; i < n; ++i) {
        if (src[i] < '0' || src[i] > '9')
            return 0;
    }
    memcpy(dst, src, n + 1u);
    return 1;
}

void gsm_live_peer_i_sync_source_floor(GsmLivePeer *peer)
{
    uint64_t floor;

    if (!peer)
        return;
    floor = peer->source_floor;
    if (peer->mt_call.next_tx_source_sequence < floor)
        peer->mt_call.next_tx_source_sequence = floor;
    if (peer->mt_sms.next_tx_source_sequence < floor)
        peer->mt_sms.next_tx_source_sequence = floor;
    if (peer->mo_call.next_tx_source_sequence < floor)
        peer->mo_call.next_tx_source_sequence = floor;
    if (peer->mo_sms.next_tx_source_sequence < floor)
        peer->mo_sms.next_tx_source_sequence = floor;
}

const char *gsm_live_peer_state_name(GsmLivePeerState state)
{
    static const char *const names[] = {
        "ready", "mt-call", "mt-sms", "mo-call", "mo-sms",
        "mo-sms-loopback", "ss", "failed"
    };
    return (unsigned)state < sizeof names / sizeof names[0]
               ? names[state] : "invalid";
}

const char *gsm_live_peer_reason_name(GsmLivePeerReason reason)
{
    static const char *const names[] = {
        "none", "bad-argument", "no-rf", "busy", "not-armed",
        "stale-p1", "stale-native", "stale-source", "assignment-floor",
        "config-epoch", "native-epoch", "unsupported-payload",
        "adapter-rejected", "protocol-failed", "physical-incomplete",
        "clear-await-handset-disconnect", "service-rejected"
    };
    return (unsigned)reason < sizeof names / sizeof names[0]
               ? names[reason] : "invalid";
}

const char *gsm_live_peer_audio_mode_name(GsmLivePeerAudioMode mode)
{
    switch (mode) {
    case GSM_LIVE_PEER_AUDIO_FISH: return "fish";
    case GSM_LIVE_PEER_AUDIO_ECHO: return "echo";
    case GSM_LIVE_PEER_AUDIO_NET: return "net";
    default: return "invalid";
    }
}

GsmLivePeerState gsm_live_peer_state(const GsmLivePeer *peer)
{
    return peer ? peer->state : GSM_LIVE_PEER_FAILED;
}

void gsm_live_peer_i_peer_reason(GsmLivePeer *peer, GsmLivePeerReason reason)
{
    if (peer)
        peer->reason = reason;
}

static int call_audio_connected(const GsmLivePeer *peer)
{
    if (!peer)
        return 0;
    if (peer->state == GSM_LIVE_PEER_MT_CALL) {
        const GsmCallP1Adapter *call = &peer->mt_call;
        /* CONNECT ACK delivery owns admission. Codec/private observations
         * measure the handset; they must not hold the network speech source. */
        return call->assigned && call->channel_type == 1u &&
               call->mt_call.state == GSM_MT_CALL_COMPLETE &&
               !call->connect_ack.pending && call->sacch_stream_on &&
               (call->call.stage == GSM_CALL_CONNECT ||
                call->call.stage == GSM_CALL_TCH ||
                call->call.stage == GSM_CALL_AUDIO_LOOP);
    }
    return peer->state == GSM_LIVE_PEER_MO_CALL &&
           peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER &&
           !peer->mo_call.call.csd_bearer[0] &&
           peer->mo_call.call.state == GSM_MO_CALL_ACTIVE &&
           peer->mo_call.active && peer->mo_call.assigned &&
           peer->mo_call.traffic_assigned && peer->mo_call.sacch_stream_on;
}

/* The live peer enables the physical speech source on connect and disables
 * it on release. Legacy radio runs can still auto-arm their bearer. */
static int sync_audio(GsmLivePeer *peer)
{
    GsmLivePeerRadioPort *ports;
    int connected;
    GsmLivePeerAudioMode mode;

    if (!peer || !peer->ports.radio || !peer->ports.bts)
        return 0;
    ports = &peer->ports;
    if (!peer->audio_bound) {
        if (!gsm_radio_tch_audio_bind(ports->bts, ports->radio) ||
            !gsm_radio_tch_audio_set_fish_source(ports->radio,
                                                 peer->fish_frames,
                                                 peer->fish_frame_count))
            return 0;
        peer->audio_bound = 1u;
        peer->audio_connected = 0u;
        peer->audio_bound_mode = peer->audio_mode;
        cobba_rf_tchfill_disable(ports->radio);
    }
    connected = call_audio_connected(peer);
    /* An internet-owned leg plays the queued network downlink, never
     * local fill or echo: the relay is its only speech source.  Radio
     * legs keep the configured mode. */
    mode = gsm_live_peer_effective_audio_mode(peer);
    if (peer->audio_connected == (uint8_t)connected &&
        peer->audio_bound_mode == (uint8_t)mode)
        return 1;
    if (connected) {
        if (!gsm_radio_tch_audio_set(ports->bts, ports->radio,
                                     (unsigned)mode, 1))
            return 0;
        CobbaRfOwner cobba_owner = { 0 };
        cobba_owner.bts = ports->bts;
        cobba_owner.radio = ports->radio;
        cobba_owner.handset = ports->handset;
        cobba_owner.observer = ports->observer;
        cobba_owner.bts_on = ports->bts_on;
        cobba_owner.bts_phase_qs = ports->bts_phase_qs;
        cobba_owner.ctsi_oracle = ports->ctsi_oracle;
        cobba_owner.ctsi_bcch_sch = ports->ctsi_bcch_sch;
        cobba_owner.log_on = ports->log_on;
        cobba_owner.lcg = ports->lcg;
        unsigned tsc = peer->state == GSM_LIVE_PEER_MT_CALL ? peer->mt_call.tsc : peer->mo_call.tsc;
        cobba_rf_tchfill_enable(&cobba_owner, tsc);
    } else {
        cobba_rf_tchfill_disable(ports->radio);
        if (!gsm_radio_tch_audio_set(ports->bts, ports->radio,
                                     (unsigned)mode, 0))
            return 0;
    }
    peer->audio_connected = (uint8_t)connected;
    peer->audio_bound_mode = (uint8_t)mode;
    return 1;
}

static int call_next_evidence(void *opaque, GsmCallP1Evidence *out)
{
    GsmLivePeer *peer = (GsmLivePeer *)opaque;

    if (!peer || !out || !peer->call_evidence_pending)
        return 0;
    *out = peer->call_evidence;
    peer->call_evidence_pending = 0u;
    return 1;
}

static int tuple_event(const CobbaRfP1Event *event)
{
    return event && event->valid && event->assignment_valid && event->config_valid &&
           event->assignment_generation && event->config_epoch &&
           event->arfcn_valid && event->bsic_valid &&
           event->channel_type_valid && event->tn_valid &&
           event->subslot_valid && event->tsc_valid &&
           event->arfcn != 0u && event->arfcn <= 1023u &&
           event->bsic < 64u && event->channel_type < 16u &&
           event->tn < 8u && event->subslot < 8u && event->tsc < 8u;
}

static int tuple_report(const NativeD2mReport *report)
{
    /* W1: no native_config_epoch term. The receiver epoch must
     * not gate normal acceptance; staleness is enforced by BTS-side floors
     * (assignment_generation/config_epoch), the report-sequence check above,
     * and the exact FN + L2 match in the adapters. */
    return report && report->assignment_valid && report->config_valid &&
           report->assignment_generation &&
           report->config_epoch &&
           report->arfcn_valid && report->bsic_valid &&
           report->channel_type_valid && report->tn_valid &&
           report->subslot_valid && report->tsc_valid;
}

static int accept_p1_cursor(GsmLivePeer *peer, const CobbaRfP1Event *event)
{
    int target_cookie;

    if (!peer || !event || !event->sequence)
        return 0;
    if (event->sequence <= peer->p1_sequence) {
        CobbaRfOwner cobba_owner = { 0 };
        cobba_owner.observer = peer->ports.observer;
        cobba_owner.bts = peer->ports.bts;
        cobba_owner.radio = peer->ports.radio;
        cobba_owner.handset = peer->ports.handset;
        cobba_rf_p1_stream_trace_stale(
            &cobba_owner, event, peer->p1_sequence);
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_STALE_P1);
        return 0;
    }
    /* The stream has been physically consumed once the coordinator sees it.
     * Advance this cursor even when later semantic checks reject the item. */
    peer->p1_sequence = event->sequence;
    /* Target FACCH repeats its assignment cookie; P1 and the MO adapter guard it. */
    target_cookie = event->type == COBBA_RF_P1_UL_BLOCK && event->valid &&
        event->decoded && event->target_generation &&
        event->channel_type_valid && event->channel_type == 1u && event->source_seq &&
        event->transaction_seq && event->ul.meta.source_seq == event->source_seq;
    if (tuple_event(event)) {
        if (event->assignment_generation <= peer->assignment_floor) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR);
            return 0;
        }
        const GsmBtsState *bts = peer->ports.bts;
        if (event->type == COBBA_RF_P1_ASSIGNMENT &&
            peer->state == GSM_LIVE_PEER_READY &&
            peer->mo_owner == GSM_LIVE_PEER_MO_NONE &&
            bts && bts->frozen && event->config_epoch == bts->epoch &&
            event->assignment_generation == bts->assignment_generation &&
            (peer->config_epoch_floor || peer->active_config_epoch) &&
            event->config_epoch > peer->config_epoch_floor &&
            event->config_epoch > peer->active_config_epoch) {
            /* A live assignment from the reconfigured BTS can replace an
             * idle peer's cell tuple. Delayed events cannot move it back. */
            peer->config_epoch_floor = event->config_epoch;
            gsm_live_peer_i_clear_active_tuple(peer);
        }
        if (peer->config_epoch_floor &&
            event->config_epoch != peer->config_epoch_floor) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_CONFIG_EPOCH);
            return 0;
        }
        if (peer->active_assignment_generation &&
            event->assignment_generation < peer->active_assignment_generation) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR);
            return 0;
        }
        if (peer->active_config_epoch &&
            event->config_epoch != peer->active_config_epoch) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_CONFIG_EPOCH);
            return 0;
        }
        if (event->type == COBBA_RF_P1_ASSIGNMENT) {
            peer->active_assignment_generation = event->assignment_generation;
            peer->active_config_epoch = event->config_epoch;
            peer->active_native_config_epoch = 0u;
            /* SDCCH and traffic can publish different source ranges. Advance
             * the uplink watermark's scope only on a fresh assignment. */
            if (event->assignment_generation > peer->uplink_assignment_generation) {
                peer->uplink_assignment_generation = event->assignment_generation;
                memset(peer->uplink_source_floor, 0, sizeof peer->uplink_source_floor);
            }
        }
    }
    if (event->type == COBBA_RF_P1_UL_BLOCK && event->ul.meta.source_seq && !target_cookie) {
        uint64_t source = event->ul.meta.source_seq;
        unsigned producer = event->ul.meta.source;
        if (producer >= GSM_UL_SOURCE_COUNT ||
            source <= peer->uplink_source_floor[producer]) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_STALE_SOURCE);
            return 0;
        }
        peer->uplink_source_floor[producer] = source;
        /* Keep network request IDs ahead of observed uplink IDs for the
         * adapter ledgers. Network allocation can advance independently. */
        if (source > peer->source_floor) {
            peer->source_floor = source;
            gsm_live_peer_i_sync_source_floor(peer);
        }
    }
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
    return 1;
}

static int accept_native_cursor(GsmLivePeer *peer,
                                const NativeD2mReport *report)
{
    if (!peer || !report || !report->sequence)
        return 0;
    if (report->sequence <= peer->native_sequence) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_STALE_NATIVE);
        return 0;
    }
    peer->native_sequence = report->sequence;
    if (tuple_report(report)) {
        if (report->assignment_generation <= peer->assignment_floor) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR);
            return 0;
        }
        if (peer->config_epoch_floor &&
            report->config_epoch != peer->config_epoch_floor) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_CONFIG_EPOCH);
            return 0;
        }
        if (peer->active_assignment_generation &&
            report->assignment_generation < peer->active_assignment_generation) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR);
            return 0;
        }
        if (peer->active_config_epoch &&
            report->config_epoch != peer->active_config_epoch) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_CONFIG_EPOCH);
            return 0;
        }
        /* W1: the native-epoch floor no longer rejects reports. The floor
         * value is still maintained (commit_tuple) and published in status
         * as diagnostic provenance, but normal acceptance uses only
         * BTS-side floors, the report sequence, and adapter exact-match. */
    }
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
    return 1;
}

void gsm_live_peer_i_clear_active_tuple(GsmLivePeer *peer)
{
    if (!peer)
        return;
    peer->active_assignment_generation = 0u;
    peer->active_config_epoch = 0u;
    peer->active_native_config_epoch = 0u;
}

static int commit_tuple(GsmLivePeer *peer, uint32_t assignment,
                        uint32_t config, uint32_t native, uint64_t source)
{
    if (!peer || !assignment || !config || !source ||
        assignment <= peer->assignment_floor ||
        (peer->config_epoch_floor && config != peer->config_epoch_floor)) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_PHYSICAL_INCOMPLETE);
        return 0;
    }
    peer->assignment_floor = assignment;
    if (!peer->config_epoch_floor)
        peer->config_epoch_floor = config;
    if (native > peer->native_config_epoch_floor)
        peer->native_config_epoch_floor = native;
    if (source > peer->source_floor)
        peer->source_floor = source;
    return 1;
}

int gsm_live_peer_i_reset_mo_detectors(GsmLivePeer *peer)
{
    /* Terminal attribution survives this rearm: the coordinator's notify
     * runs after the finish path, so the init below would otherwise wipe
     * the handset-driven marker before it is read.  The next MO start
     * clears both markers per transaction. */
    uint8_t link_clear_local = 0u, link_clear_remote = 0u;
    if (!peer || !peer->ports.opaque_owner)
        return 0;
    link_clear_local = peer->mo_call.link_clear_local;
    link_clear_remote = peer->mo_call.link_clear_remote;
    peer->mo_owner = GSM_LIVE_PEER_MO_NONE;
    gsm_live_peer_clear_mo_prelude(peer);
    peer->mo_call.rf = peer->ports.opaque_owner;
    gsm_mo_call_p1_init(&peer->mo_call, peer->mo_call_alert_dwell_frames);
    peer->mo_call.link_clear_local = link_clear_local;
    peer->mo_call.link_clear_remote = link_clear_remote;
    peer->mo_call.rf = peer->ports.opaque_owner;
    gsm_live_peer_i_sync_source_floor(peer);
    if (!gsm_mo_call_p1_arm(&peer->mo_call))
        return 0;
    peer->mo_sms.rf = peer->ports.opaque_owner;
    if (!gsm_mo_sms_adapter_init(&peer->mo_sms))
        return 0;
    peer->mo_sms.rf = peer->ports.opaque_owner;
    return 1;
}

static void init_mt_call_adapter(GsmLivePeer *peer)
{
    peer->mt_call.rf = peer->ports.opaque_owner;
    gsm_call_p1_init(&peer->mt_call, call_next_evidence, peer);
    peer->mt_call.rf = peer->ports.opaque_owner;
    gsm_live_peer_i_sync_source_floor(peer);
    peer->call_evidence_pending = 0u;
}

static int start_mt_call(GsmLivePeer *peer,
                         const GsmLivePeerMtCallRequest *request)
{
    if (!peer || !request ||
        peer->state != GSM_LIVE_PEER_READY || peer->mo_owner != GSM_LIVE_PEER_MO_NONE) {
        gsm_live_peer_i_peer_reason(peer, peer && peer->state != GSM_LIVE_PEER_READY
                             ? GSM_LIVE_PEER_REASON_BUSY
                             : GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    /* Backpressure admission: no free terminal slot means the service
     * has not drained the control queue for two ended calls.  Defer the
     * new transaction rather than overwrite an undelivered terminal;
     * the network re-pages. */
    if (peer->link_terminal_count >= GSM_LIVE_PEER_TERMINAL_QUEUE) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
        return 0;
    }
    if (!request->caller_number) {
        /* Unknown CLI: the internet page carries none.  The service
         * consult for this offer already ran at the intake boundary,
         * so it is not repeated; the adapter runs cli-less. */
        peer->caller_number[0] = 0;
    } else {
        if (!gsm_live_peer_i_copy_number(peer->caller_number, sizeof peer->caller_number,
                         request->caller_number)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
            return 0;
        }
        /* Production service consult at this control boundary (never
         * per-tick).  Adapters still own all GSM state below; a
         * reject/defer only stops the local transaction before it is
         * provisioned. */
        {
            GsmLinkDecision decision = gsm_live_peer_service_decide_mt_call(
                peer, peer->caller_number);
            if (decision == GSM_LINK_DECISION_REJECT) {
                gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_SERVICE_REJECTED);
                return 0;
            }
            if (decision == GSM_LINK_DECISION_DEFER) {
                gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
                return 0;
            }
        }
    }
    /* Fresh service attribution for this transaction.  The mask restarts
     * per call so a retained terminal wait (drained first by the poll
     * path) never suppresses the new call's edges; the pending terminal
     * record itself is untouched and keeps its place in line. */
    peer->link_notify_mask = 0u;
    peer->mt_call.link_clear_local = 0u;
    peer->mt_call.link_clear_remote = 0u;
    peer->mt_call.link_alerting_observed = 0u;
    /* Retry only when this request began on a real BTS assignment which
     * subsequently retires; the native MDI mirror is not RF identity. */
    peer->mt_call_retry_armed =
        peer->ports.radio->rx_assignment.valid &&
        peer->ports.radio->rx_assignment.generation != 0u;
    peer->mt_call_page_retry_count = 0u;
    peer->mt_call_assignment_generation_floor =
        peer->ports.bts->assignment_generation;
    peer->mt_call_native_generation_floor = 0u;
    init_mt_call_adapter(peer);
    /* Unknown CLI runs cli-less: the SETUP carries no calling-party
     * BCD (withheld), so the number install is skipped. */
    if (peer->caller_number[0] &&
        !gsm_call_p1_set_caller_number(&peer->mt_call,
                                       peer->caller_number)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ADAPTER_REJECTED);
        return 0;
    }
    if (!gsm_call_p1_provision(&peer->mt_call, peer->imsi)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ADAPTER_REJECTED);
        return 0;
    }
    gsm_live_peer_i_clear_active_tuple(peer);
    peer->state = GSM_LIVE_PEER_MT_CALL;
    peer->progress = GSM_LIVE_PEER_PROGRESS_QUEUED;
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
    return 1;
}

static int start_mo_owner(GsmLivePeer *peer, GsmLivePeerMoOwner owner,
                          const uint8_t *sabm)
{
    if (!peer || owner == GSM_LIVE_PEER_MO_NONE ||
        peer->mo_owner != GSM_LIVE_PEER_MO_NONE || !peer->mo_prelude_count)
        return 0;
    /* Backpressure admission: no free terminal slot means the service
     * has not drained the control queue for two ended calls.  Defer the
     * new transaction rather than overwrite an undelivered terminal;
     * the handset reposts SABM and the prelude is retained. */
    if (peer->link_terminal_count >= GSM_LIVE_PEER_TERMINAL_QUEUE) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
        return 0;
    }
    if (owner == GSM_LIVE_PEER_MO_CALL_OWNER) {
        if (!peer->mo_call.armed && !gsm_mo_call_p1_arm(&peer->mo_call))
            return 0;
        int ss = sabm[5] == GSM_MO_SERVICE_SS;
        if (ss && !gsm_live_peer_i_ss_begin(peer, sabm))
            return 0;
        peer->mo_call.call.ss_enabled = ss;
        peer->mo_call.call.emergency = sabm[5] == GSM_MO_SERVICE_EMERGENCY;
        /* Fresh service attribution for this transaction (mask restarts
         * per call; a retained terminal wait keeps its place in line).
         * Under a MANUAL backend policy the network CONNECT waits for
         * the service's remote answer instead of firing on assignment
         * complete. */
        peer->link_notify_mask = 0u;
        peer->mo_call.link_clear_local = 0u;
        peer->mo_call.link_clear_remote = 0u;
        /* Remote progress is per-transaction: a CONNECTED echo from the
         * previous call must never release this call's answer hold. */
        peer->link_mo_echo_bits = 0u;
        peer->link_mo_link_owned = 0u;
        /* The hold is per-transaction policy, never sticky: a MANUAL call
         * holds the automatic CONNECT for the remote answer, anything
         * else starts unheld so CONNECT fires on assignment complete. */
        gsm_mo_call_p1_set_answer_hold(
            &peer->mo_call,
            peer->service_ops.answer_policy == GSM_LINK_ANSWER_MANUAL);
        peer->mo_owner = owner;
        peer->state = ss ? GSM_LIVE_PEER_SS : GSM_LIVE_PEER_MO_CALL;
        for (unsigned i = 0; i < peer->mo_prelude_count; ++i) {
            if (!gsm_mo_call_p1_service_event(&peer->mo_call,
                                               &peer->mo_prelude[i])) {
                peer->mo_owner = GSM_LIVE_PEER_MO_NONE;
                peer->state = GSM_LIVE_PEER_READY;
                return 0;
            }
        }
        peer->progress = GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
        return 1;
    }
    peer->mo_sms.rf = peer->ports.opaque_owner;
    if (!gsm_mo_sms_adapter_init(&peer->mo_sms) ||
        !gsm_live_peer_i_sms_mo_begin(peer) ||
        !gsm_mo_sms_adapter_arm(&peer->mo_sms))
        return 0;
    gsm_live_peer_i_sync_source_floor(peer);
    peer->mo_owner = owner;
    peer->state = GSM_LIVE_PEER_MO_SMS;
    for (unsigned i = 0; i < peer->mo_prelude_count; ++i) {
        if (!gsm_mo_sms_adapter_service_event(&peer->mo_sms,
                                              &peer->mo_prelude[i])) {
            peer->mo_owner = GSM_LIVE_PEER_MO_NONE;
            peer->state = GSM_LIVE_PEER_READY;
            return 0;
        }
    }
    peer->progress = GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
    return 1;
}

static int is_sabm(const CobbaRfP1Event *event)
{
    return event && event->type == COBBA_RF_P1_UL_BLOCK &&
           event->ul.decode_result == GSM_UL_DECODE_OK &&
           event->ul.lapdm.kind == GSM_UL_LAPDM_SABM &&
           event->ul.lapdm.sapi == 0u;
}

static GsmLivePeerMoOwner classify_mo_sabm(const GsmLivePeer *peer,
                                          const CobbaRfP1Event *event)
{
    if (!is_sabm(event))
        return GSM_LIVE_PEER_MO_NONE;
    const GsmMoService service = gsm_mo_call_service_request(event->ul.l2);
    if (service == GSM_MO_SERVICE_ORDINARY || service == GSM_MO_SERVICE_SS)
        return GSM_LIVE_PEER_MO_CALL_OWNER;
    if (service == GSM_MO_SERVICE_EMERGENCY &&
        peer->service_ops.answer_policy == GSM_LINK_ANSWER_AUTO_KEEP &&
        !gsm_link_endpoint_enabled(&peer->link_endpoint) &&
        (!peer->ports.bts || !peer->ports.bts->link_port ||
         !gsm_link_endpoint_enabled(peer->ports.bts->link_port)))
        return GSM_LIVE_PEER_MO_CALL_OWNER;
    if (gsm_mo_sms_adapter_service_sabm_valid(event->ul.l2))
        return GSM_LIVE_PEER_MO_SMS_OWNER;
    return GSM_LIVE_PEER_MO_NONE;
}

static int service_mo_p1(GsmLivePeer *peer, const CobbaRfP1Event *event)
{
    if (peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER)
        return gsm_mo_call_p1_service_event(&peer->mo_call, event);
    if (peer->mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER)
        return gsm_mo_sms_adapter_service_event(&peer->mo_sms, event);
    return 0;
}

static int service_mo_native(GsmLivePeer *peer,
                             const NativeD2mReport *report)
{
    /* Pure observation: the native callback records diagnostic evidence
     * in the adapter and never queues air frames or changes call
     * state.  Pending network ringing/answer/clear applies on the
     * peer's execution owner (progress, below). */
    if (peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER)
        return gsm_mo_call_p1_service_native(&peer->mo_call, report);
    if (peer->mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER)
        return gsm_mo_sms_adapter_service_native(&peer->mo_sms, report);
    return 0;
}

/* Live BTS air-clock frame number from the execution owner's own typed
 * ports (same domain as the adapters' live_air_fn: scheduled
 * quarter-symbols over the radio's frames-per-fn rate, modulo the FN
 * wheel).  Fail-closed without RF state: no anchor, no originated
 * frame.  Never reaches through the opaque owner: the port comment
 * reserves that for legacy adapter callbacks. */
int gsm_live_peer_i_live_air_fn(GsmLivePeer *peer, uint32_t *fn)
{
    uint64_t now_s, rpf;

    if (!peer || !fn || !peer->ports.bts || !peer->ports.radio ||
        !peer->ports.bts_phase_qs)
        return 0;
    if (peer->ports.radio->acquisition.rpf <= 0)
        return 0;
    rpf = (uint64_t)(unsigned)peer->ports.radio->acquisition.rpf;
    now_s = peer->ports.bts->clock.qs +
            (uint64_t)*peer->ports.bts_phase_qs;
    *fn = (uint32_t)((now_s / rpf) % GSM_UA_FN_MODULUS);
    return 1;
}

/* Pending internet-leg MO actions at the owning control boundary: remote
 * ringing/answer release the MANUAL holds, remote hangup starts the
 * network clear — all anchored on the live BTS clock, which the adapter
 * maps into the next scheduled bearer opportunity (a refused anchor
 * preserves the hold/clear for the next poll).  Observation callbacks
 * never reach this: they only record.  CLEAR has priority:
 * a remotely-hung-up leg never rings or answers first. */
static void service_mo_link_actions(GsmLivePeer *peer)
{
    uint32_t anchor;
    int clear_pending;

    if (!peer || peer->mo_owner != GSM_LIVE_PEER_MO_CALL_OWNER ||
        peer->state != GSM_LIVE_PEER_MO_CALL)
        return;
    clear_pending = peer->mo_call.link_clear_remote &&
                    !peer->mo_call.link_clear_local;
    if (!(peer->link_mo_echo_bits &
          (GSM_LINK_NOTIFY_CONNECTED | GSM_LINK_NOTIFY_ALERTING)) &&
        !clear_pending)
        return;
    if (!gsm_live_peer_i_live_air_fn(peer, &anchor))
        return;
    if (clear_pending) {
        (void)gsm_mo_call_p1_start_network_clear(&peer->mo_call,
                                                 anchor);
        return;
    }
    /* Consume what the adapter accepts: a delivered action must not
     * linger into the next call (or pin the poll awake forever).  A
     * refused hold retries next poll. */
    if ((peer->link_mo_echo_bits & GSM_LINK_NOTIFY_CONNECTED) &&
        gsm_live_peer_service_remote_answer(peer, anchor))
        peer->link_mo_echo_bits &= (uint8_t)
            ~(GSM_LINK_NOTIFY_CONNECTED | GSM_LINK_NOTIFY_ALERTING);
    else if ((peer->link_mo_echo_bits & GSM_LINK_NOTIFY_ALERTING) &&
             gsm_live_peer_service_remote_ringing(peer, anchor))
        peer->link_mo_echo_bits &= (uint8_t)~GSM_LINK_NOTIFY_ALERTING;
}

int gsm_live_peer_i_commit_adapter_tuple(GsmLivePeer *peer, uint32_t assignment,
                                uint32_t config, uint32_t native,
                                uint64_t source)
{
    if (!commit_tuple(peer, assignment, config, native, source))
        return 0;
    gsm_live_peer_i_clear_active_tuple(peer);
    return 1;
}

static int finish_mo_call(GsmLivePeer *peer)
{
    if (!peer || peer->mo_call.call.state != GSM_MO_CALL_RELEASED ||
        peer->mo_call.pending.pending || peer->mo_call.retry_valid ||
        peer->mo_call.sacch_stream_on)
        return 0;
    /* RELEASED follows the adapter's exact FACCH completion or link release
     * boundary. A second DISC-ledger join would exclude calls whose handset
     * has already dropped the link, and would gate service on DSP epochs. */
    if (!gsm_live_peer_i_commit_adapter_tuple(peer, peer->mo_call.assignment_generation,
                              peer->mo_call.config_epoch,
                              peer->mo_call.native_config_epoch,
                              peer->mo_call.last_tx_source_sequence))
        return 0;
    if (peer->state == GSM_LIVE_PEER_SS)
        gsm_live_peer_i_ss_finish(peer);
    peer->progress = GSM_LIVE_PEER_PROGRESS_COMPLETE;
    peer->state = GSM_LIVE_PEER_READY;
    /* Transaction state dies with the leg: no echo may survive into
     * the next call (or pin the quiet poll awake).  The retained
     * terminal path in link_notify_progress is the single source of
     * the to_net CLEAR for this leg: it carries the observed handset
     * origin and CC cause, and a second immediate CLEAR here would
     * race it with a synthetic NETWORK/cause-0. */
    peer->link_mo_echo_bits = 0u;
    peer->link_mo_link_owned = 0u;
    return gsm_live_peer_i_reset_mo_detectors(peer);
}

static int finish_mt_call(GsmLivePeer *peer)
{
    if (!peer || peer->mt_call.call.stage != GSM_CALL_IDLE ||
        peer->mt_call.mt_call.state != GSM_MT_CALL_RELEASED ||
        peer->mt_call.release.pending || peer->mt_call.channel_release.pending ||
        peer->mt_call.release_ua.pending || peer->mt_call.connect_ack.pending ||
        peer->mt_call.sacch_stream_on)
        return 0;
    if (!gsm_live_peer_i_commit_adapter_tuple(peer, peer->mt_call.assignment_generation,
                              peer->mt_call.config_epoch,
                              peer->mt_call.native_config_epoch,
                              peer->mt_call.last_tx_source_sequence))
        return 0;
    peer->progress = GSM_LIVE_PEER_PROGRESS_COMPLETE;
    peer->state = GSM_LIVE_PEER_READY;
    peer->link_mt_link_owned = 0u;
    peer->link_mt_echo_bits = 0u;
    return gsm_live_peer_i_reset_mo_detectors(peer);
}

/* DSP54_PEER_CENSUS counts polls and P1 events that report work. Include
 * busy speech polls so the diagnostic retains its reference tick counts. */
static int peer_census_on = -1;
static unsigned long long peer_census_poll, peer_census_poll_work;
static unsigned long long peer_census_event, peer_census_event_work;

static int peer_census_enabled(void)
{
    if (peer_census_on < 0) {
        const char *e = getenv("DSP54_PEER_CENSUS");
        peer_census_on = (e && *e && *e != '0') ? 1 : 0;
    }
    return peer_census_on;
}

static void peer_census_note(int from_poll, int work)
{
    unsigned long long total;
    if (!peer_census_enabled())
        return;
    if (from_poll) {
        ++peer_census_poll;
        peer_census_poll_work += work > 0;
    } else {
        ++peer_census_event;
        peer_census_event_work += work > 0;
    }
    total = peer_census_poll + peer_census_event;
    if (total % 1000000u == 0)
        fprintf(stderr,
                "[peer-census] calls=%llu poll=%llu (work %llu) event=%llu (work %llu)\n",
                total, peer_census_poll, peer_census_poll_work,
                peer_census_event, peer_census_event_work);
}

static void link_notify_progress(GsmLivePeer *peer);

static void link_record_clear(GsmLinkCtrlRecord *record, int origin,
                              int gsm_cause);
static int link_notify_record_send(GsmLivePeer *peer,
                                   const GsmLinkCtrlRecord *record);

static int progress(GsmLivePeer *peer, unsigned budget, int from_poll)
{
    int work = 0;

    if (!peer)
        return -1;
    if (!budget)
        budget = 1u;
    /* Internet-leg adapter handoffs from the intake: the intake only
     * records (see link_mt_adapter_wanted / link_mt_release_wanted);
     * this boundary runs the full adapter machinery.  The release is
     * preserved until the adapter accepts it or the leg is already
     * terminal: a mid-assignment or paging leg is not yet clearable,
     * and losing the request would leave the radio leg up with the
     * relay gone. */
    if (peer->link_mt_release_wanted) {
        if (peer->link_mt_link_owned &&
            peer->state == GSM_LIVE_PEER_MT_CALL) {
            if (!peer->mt_call.assigned) {
                /* Nothing on air past the broadcast page: abort the
                 * transaction outright instead of paging a forgotten
                 * call forever.  A late handset RACH finds no pending
                 * page and dies in the prelude. */
                peer->link_mt_release_wanted = 0u;
                peer->link_mt_link_owned = 0u;
                init_mt_call_adapter(peer);
                peer->progress = GSM_LIVE_PEER_PROGRESS_COMPLETE;
                peer->state = GSM_LIVE_PEER_READY;
                (void)gsm_live_peer_i_reset_mo_detectors(peer);
                (void)gsm_live_peer_request_mt_call_clear(peer);
            } else if (gsm_call_p1_start_network_clear(&peer->mt_call)) {
                /* Genuine radio release first: originate network
                 * DISCONNECT over the air interface (the handset
                 * answers with RELEASE and the existing tail closes
                 * the leg to IDLE/RELEASED).  The to_net CLEAR still
                 * goes out so the relay forgets the call; the agent
                 * drops it for the forgotten call. */
                peer->link_mt_release_wanted = 0u;
                (void)gsm_live_peer_request_mt_call_clear(peer);
            }
        } else {
            peer->link_mt_release_wanted = 0u;
        }
    }
    if (peer->link_mt_adapter_wanted) {
        GsmLivePeerMtCallRequest req = { 0 };
        peer->link_mt_adapter_wanted = 0u;
        if (peer->state == GSM_LIVE_PEER_READY &&
            gsm_live_peer_request_mt_call(peer, &req)) {
            peer->link_mt_link_owned = 1u;
        } else {
            /* The single call slot went to a radio leg between the
             * intake and this boundary: retain the busy-out below
             * rather than double-answering. */
            peer->link_mt_busy_out_wanted = 1u;
            peer->link_mt_busy_cause = 17u;
        }
        work++;
    }
#ifndef __EMSCRIPTEN__
    if (peer->link_mt_busy_out_wanted) {
        /* Same-poll makeup through the shared drain flush (direct
         * endpoint transport, never the milestone notify path). */
        if (gsm_live_peer_link_flush_busy_out(peer))
            work++;
    }
#endif
    /* Internet-leg MO actions live here — on the execution owner, never
     * in an observation callback. */
    service_mo_link_actions(peer);
    gsm_live_peer_i_sms_poll(peer);
    switch (peer->state) {
    case GSM_LIVE_PEER_MT_CALL:
        work = peer->call_evidence_pending
            ? gsm_call_p1_service(&peer->mt_call, budget)
            : gsm_call_p1_service_tick(&peer->mt_call);
        /* No re-paging while cancellation is pending: the leg is going
         * down, not up. */
        if (!peer->link_mt_release_wanted &&
            gsm_live_peer_retry_mt_call_page(peer))
            work++;
        if (peer->mt_call.call.stage == GSM_CALL_IDLE &&
            peer->mt_call.mt_call.state == GSM_MT_CALL_RELEASED &&
            finish_mt_call(peer))
            work++;
        break;
    case GSM_LIVE_PEER_MT_SMS:
        work = gsm_mt_sms_adapter_poll(&peer->mt_sms);
        if (!peer->sms_link.mt.active && gsm_live_peer_retry_mt_sms_page_if_available)
            work += gsm_live_peer_retry_mt_sms_page_if_available(peer);
        if (peer->sms_link.mt.active ? gsm_live_peer_i_sms_mt_finish(peer) :
            gsm_live_peer_i_finish_mt_sms(peer))
            work++;
        break;
    case GSM_LIVE_PEER_SS:
    case GSM_LIVE_PEER_MO_CALL:
        if (gsm_mo_call_p1_service_tick)
            work = gsm_mo_call_p1_service_tick(&peer->mo_call);
        if (peer->mo_call.call.state == GSM_MO_CALL_RELEASED &&
            finish_mo_call(peer))
            work++;
        break;
    case GSM_LIVE_PEER_MO_SMS:
        work = gsm_live_peer_i_sms_mo_service(peer);
        break;
    case GSM_LIVE_PEER_MO_SMS_LOOPBACK:
        work = gsm_mt_sms_adapter_poll(&peer->mt_sms);
        if (gsm_live_peer_retry_mt_sms_page_if_available)
            work += gsm_live_peer_retry_mt_sms_page_if_available(peer);
        if (gsm_live_peer_i_finish_mt_sms(peer))
            work++;
        break;
    default:
        break;
    }
    link_notify_progress(peer);
    (void)sync_audio(peer);
    peer_census_note(from_poll, work);
    return work;
}

/* Durable milestone publish: enqueue the record on the bound production
 * endpoint before marking the edge delivered.  With no bound endpoint
 * (legacy local mode) there is nothing to preserve and the edge passes
 * straight through.  On a full queue the edge stays unmarked so the next
 * poll retries it: no event is lost and none is duplicated. */
static int link_notify_record_send(GsmLivePeer *peer,
                                   const GsmLinkCtrlRecord *record)
{
    if (!peer || !record)
        return 0;
    if (!peer->ports.bts || !peer->ports.bts->link_port ||
        !gsm_link_endpoint_enabled(peer->ports.bts->link_port))
        return 1;
    return gsm_link_ctrl_send(peer->ports.bts->link_port, record);
}

static void link_record_originate(GsmLinkCtrlRecord *record,
                                 const char *digits)
{
    size_t n = 0u;

    memset(record, 0, sizeof *record);
    record->kind = GSM_LINK_CTRL_CALL_ORIGINATE;
    if (digits) {
        while (digits[n] && n + 1u < sizeof record->payload) {
            record->payload[n] = (uint8_t)digits[n];
            ++n;
        }
    }
    record->payload[n] = 0u;
    record->payload_len = (uint8_t)(n + 1u);
}

static void link_record_status(GsmLinkCtrlRecord *record,
                              unsigned milestone_bit)
{
    memset(record, 0, sizeof *record);
    record->kind = GSM_LINK_CTRL_CALL_STATUS;
    record->payload[0] = (uint8_t)milestone_bit;
    record->payload_len = 1u;
}

static void link_record_clear(GsmLinkCtrlRecord *record, int origin,
                             int gsm_cause)
{
    memset(record, 0, sizeof *record);
    record->kind = GSM_LINK_CTRL_CALL_CLEAR;
    record->payload[0] = (uint8_t)origin;
    record->payload[1] = (uint8_t)gsm_cause;
    record->payload_len = 2u;
}

/* Edge-triggered service notifies for the voice-call milestones.  Runs at
 * the poll control boundary (never per-tick); every emit below is an
 * observation of already-admitted adapter state, never an injection. */
static void link_notify_progress(GsmLivePeer *peer)
{
    int in_call;
    int is_mo;

    if (!peer)
        return;
    is_mo = peer->state == GSM_LIVE_PEER_MO_CALL;
    /* Emergency calls terminate at the local peer. The radio still goes
     * through the ordinary call and media state machines. */
    in_call = peer->state == GSM_LIVE_PEER_MT_CALL ||
              (is_mo && !peer->mo_call.call.emergency);
    if (in_call) {
        peer->link_was_in_call = 1u;
        peer->link_was_mo = is_mo ? 1u : 0u;
    }
    if (!in_call && peer->link_was_in_call &&
        (peer->link_notify_mask ||
         (peer->link_was_mo ?
              (peer->mo_call.link_clear_local ||
               peer->mo_call.link_clear_remote) :
              (peer->mt_call.link_clear_local ||
               peer->mt_call.link_clear_remote))) &&
        peer->link_terminal_count < GSM_LIVE_PEER_TERMINAL_QUEUE) {
        /* The terminal notify fires when the leg carried observable
         * progress (mask) or a recorded clearing direction.  The second
         * disjunct covers failures that never raised a milestone, such as
         * a pre-alerting MT reject.  Snapshot the record immutably: a
         * full queue leaves the whole edge for the next poll, and later
         * calls cannot overwrite it. */
        unsigned slot = (unsigned)(peer->link_terminal_head +
                                   peer->link_terminal_count) %
                        GSM_LIVE_PEER_TERMINAL_QUEUE;
        int leg_is_mo = 0, origin = 0, gsm_cause = 0;
        gsm_live_peer_link_disconnect_parts(peer, &leg_is_mo, &origin,
                                           &gsm_cause);
        link_record_clear(&peer->link_terminal_record[slot], origin,
                          gsm_cause);
        peer->link_terminal_leg_is_mo[slot] = (uint8_t)(leg_is_mo ? 1 : 0);
        peer->link_terminal_origin[slot] = (uint8_t)origin;
        peer->link_terminal_cause[slot] = (uint8_t)gsm_cause;
        peer->link_terminal_count++;
    }
    while (peer->link_terminal_count) {
        /* Drain FIFO before any live-call edge: terminals queued behind
         * a full control queue keep their places, and live edges wait
         * behind them so record order is preserved. */
        unsigned slot = peer->link_terminal_head;
        if (!link_notify_record_send(peer, &peer->link_terminal_record[slot]))
            return;
        gsm_live_peer_notify_disconnected(peer,
                                          peer->link_terminal_leg_is_mo[slot],
                                          peer->link_terminal_origin[slot],
                                          peer->link_terminal_cause[slot]);
        /* No voice reset here: the agent's END_ACK echo drives the
         * consumer-side reset once DL production has quiesced. */
        peer->link_terminal_head =
            (uint8_t)((peer->link_terminal_head + 1u) %
                      GSM_LIVE_PEER_TERMINAL_QUEUE);
        peer->link_terminal_count--;
    }
    if (!in_call) {
        peer->link_was_in_call = 0u;
        peer->link_was_mo = 0u;
        peer->link_notify_mask = 0u;
        return;
    }
    if (!is_mo) {
        if (!(peer->link_notify_mask & GSM_LINK_NOTIFY_ALERTING) &&
            gsm_live_peer_mt_alerting_observed(peer)) {
            GsmLinkCtrlRecord rec;
            link_record_status(&rec, GSM_LINK_NOTIFY_ALERTING);
            if (!link_notify_record_send(peer, &rec))
                return;
            peer->link_notify_mask |= GSM_LINK_NOTIFY_ALERTING;
            gsm_live_peer_notify_mt_alerting(peer);
        }
    } else {
        const char *digits = NULL;
        if (!(peer->link_notify_mask & GSM_LINK_NOTIFY_ORIGINATE) &&
            gsm_live_peer_mo_originated(peer, &digits)) {
            GsmLinkCtrlRecord rec;
            link_record_originate(&rec, digits);
            if (!link_notify_record_send(peer, &rec))
                return;
            peer->link_notify_mask |= GSM_LINK_NOTIFY_ORIGINATE;
            gsm_live_peer_notify_mo_originate(peer, digits);
        }
    }
    if (!(peer->link_notify_mask & GSM_LINK_NOTIFY_CONNECTED) &&
        call_audio_connected(peer)) {
        GsmLinkCtrlRecord rec;
        link_record_status(&rec, GSM_LINK_NOTIFY_CONNECTED);
        if (!link_notify_record_send(peer, &rec))
            return;
        peer->link_notify_mask |= GSM_LINK_NOTIFY_CONNECTED;
        gsm_live_peer_notify_connected(peer);
    }
}

int gsm_live_peer_init(GsmLivePeer *peer, const GsmLivePeerConfig *config)
{
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1u] = {0};
    char smsc[GSM_LIVE_PEER_NUMBER_MAX + 2u] = {0};

    if (!peer)
        return 0;
    memset(peer, 0, sizeof *peer);
    if (!config || !config->ports || !config->ports->opaque_owner ||
        !config->ports->bts || !config->ports->radio ||
        !config->ports->handset || !config->ports->observer ||
        !config->ports->bts_on || !config->ports->bts_phase_qs ||
        !config->ports->ctsi_oracle || !config->ports->ctsi_bcch_sch ||
        !config->ports->log_on || !config->ports->lcg ||
        !config->imsi || !config->smsc || !config->fish_frames ||
        !config->fish_frame_count) {
        peer->state = GSM_LIVE_PEER_FAILED;
        peer->reason = config && (!config->ports ||
                                  !config->ports->opaque_owner)
            ? GSM_LIVE_PEER_REASON_NO_RF : GSM_LIVE_PEER_REASON_BAD_ARGUMENT;
        return 0;
    }
    if (!copy_imsi(imsi, sizeof imsi, config->imsi) ||
        !gsm_live_peer_i_copy_number(smsc, sizeof smsc, config->smsc)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        peer->reason = GSM_LIVE_PEER_REASON_BAD_ARGUMENT;
        return 0;
    }
    peer->ports = *config->ports;
    peer->fish_frames = config->fish_frames;
    peer->fish_frame_count = config->fish_frame_count;
    memcpy(peer->imsi, imsi, sizeof peer->imsi);
    memcpy(peer->smsc, smsc, sizeof peer->smsc);
    peer->mo_call_alert_dwell_frames =
        config->mo_call_alert_dwell_frames
            ? config->mo_call_alert_dwell_frames : 650u;
    peer->audio_mode = GSM_LIVE_PEER_AUDIO_FISH;
    peer->state = GSM_LIVE_PEER_READY;
    peer->reason = GSM_LIVE_PEER_REASON_NONE;
    init_mt_call_adapter(peer);
    if (!gsm_live_peer_i_reset_mo_detectors(peer)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NOT_ARMED);
        return 0;
    }
    if (!sync_audio(peer)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_PHYSICAL_INCOMPLETE);
        return 0;
    }
    peer->initialized = 1u;
    return 1;
}

int gsm_live_peer_rebind_audio(GsmLivePeer *peer)
{
    /* A warm boot rebuilds COBBA in place. The radio address survives
     * while the source, codec state and frame count are cleared. */
    if (!peer || !peer->initialized)
        return 0;
    peer->audio_bound = 0;
    return sync_audio(peer);
}

int gsm_live_peer_set_audio_mode(GsmLivePeer *peer,
                                 GsmLivePeerAudioMode mode)
{
    if (!peer || !peer->initialized ||
        (mode != GSM_LIVE_PEER_AUDIO_FISH &&
         mode != GSM_LIVE_PEER_AUDIO_ECHO &&
         mode != GSM_LIVE_PEER_AUDIO_NET)) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    if (peer->state != GSM_LIVE_PEER_READY &&
        peer->state != GSM_LIVE_PEER_MO_CALL &&
        peer->state != GSM_LIVE_PEER_MT_CALL) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
        return 0;
    }
    peer->audio_mode = mode;
    if (!sync_audio(peer)) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_PHYSICAL_INCOMPLETE);
        return 0;
    }
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
    return 1;
}

int gsm_live_peer_request_mt_call_clear(GsmLivePeer *peer)
{
    if (!peer || !peer->initialized) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    /* Service-routed disconnect: with a service interface and a bound
     * production endpoint, enqueue a CALL_CLEAR for the agent and report
     * acceptance for routing.  The local call is unchanged until the
     * handset or the service completes release; the op_id is zero for the
     * agent to mint on transmission.  Without a service the host Clear
     * click still has no decoded handset DISCONNECT behind it, so the
     * request stays out of the protocol queues. */
    if (gsm_live_peer_service_present(peer) && peer->ports.bts &&
        peer->ports.bts->link_port) {
        GsmLinkCtrlRecord rec;

        memset(&rec, 0, sizeof rec);
        rec.kind = GSM_LINK_CTRL_CALL_CLEAR;
        /* Origin and GSM cause travel separately: the host click is the
         * local side initiating clearing, with no CC cause behind it. */
        rec.payload[0] = (uint8_t)GSM_LINK_CLEAR_ORIGIN_NETWORK;
        rec.payload[1] = 0u;
        rec.payload_len = 2u;
        if (gsm_link_ctrl_send(peer->ports.bts->link_port, &rec)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
            /* No voice reset here: the agent's END_ACK echo drives
             * the consumer-side reset once DL production quiesces. */
            return 1;
        }
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
        return 0;
    }
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_MT_CLEAR_UNAVAILABLE);
    return 0;
}

/* Admit remote ringing for a MANUAL-policy MO call: releases the withheld
 * network ALERTING with the remote endpoint's real progress.  The hold
 * stays set (it still guards CONNECT), so a failed queue is simply
 * retried.  Returns nonzero when the ALERTING is released or already on
 * the air; the service, not the host, decides when the remote rings. */
int gsm_live_peer_service_remote_ringing(GsmLivePeer *peer, uint32_t uplink_fn)
{
    if (!peer || !peer->initialized ||
        peer->state != GSM_LIVE_PEER_MO_CALL ||
        peer->service_ops.answer_policy != GSM_LINK_ANSWER_MANUAL)
        return 0;
    /* Already ringing or beyond: the admission stands, no second ALERTING
     * may air. */
    if (gsm_mo_call_p1_alerting_release_in_flight(&peer->mo_call))
        return 1;
    if (gsm_mo_call_p1_emit_held_alerting(&peer->mo_call, uplink_fn))
        return 1;
    return gsm_mo_call_p1_alerting_release_in_flight(&peer->mo_call) ?
        1 : 0;
}

/* Release the MANUAL answer hold with the remote endpoint's real answer.
 * The uplink_fn anchors the FACCH opportunity like the other
 * network-originated frames.  Returns nonzero when the CONNECT is
 * released or already on the air; the service, not the host, decides
 * when the remote answered.  A failed release preserves the hold (so a
 * later attempt can proceed) unless the attempt armed the transport
 * retry, which the repeat call observes as in flight.  Refused unless
 * the peer runs a MANUAL policy: under AUTO_KEEP the CONNECT already
 * fired on assignment complete, so there is nothing to release and no
 * second CONNECT may air. */
int gsm_live_peer_service_remote_answer(GsmLivePeer *peer, uint32_t uplink_fn)
{
    if (!peer || !peer->initialized ||
        peer->state != GSM_LIVE_PEER_MO_CALL ||
        peer->service_ops.answer_policy != GSM_LINK_ANSWER_MANUAL)
        return 0;
    /* An answer already on the air need not air again: a repeat is the
     * release, not a second CONNECT. */
    if (gsm_mo_call_p1_connect_release_in_flight(&peer->mo_call))
        return 1;
    if (!peer->mo_call.call.answer_hold)
        return 0;
    if (!gsm_mo_call_p1_set_answer_hold(&peer->mo_call, 0))
        return 0;
    if (gsm_mo_call_p1_emit_held_connect(&peer->mo_call, uplink_fn))
        return 1;
    /* No CONNECT left the adapter (bad anchor, failed validation, or a
     * commit that never ran): restore the hold unless the attempt armed
     * the transport retry, which the repeat call observes as in flight. */
    if (!gsm_mo_call_p1_connect_release_in_flight(&peer->mo_call))
        gsm_mo_call_p1_set_answer_hold(&peer->mo_call, 1);
    return 0;
}

int gsm_live_peer_request_mt_call(GsmLivePeer *peer,
                                  const GsmLivePeerMtCallRequest *request)
{
    if (!peer || !peer->initialized) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    return start_mt_call(peer, request);
}

/* A page does not establish who requested the eventual dedicated channel.
 * Retain BTS access evidence until SAPI0 proves PAGING RESPONSE or MO service. */
static void probe_mt_sms_access(GsmLivePeer *peer, const CobbaRfP1Event *e)
{
    if (peer->state!=GSM_LIVE_PEER_MT_SMS || !peer->sms_link.mt.active ||
        peer->mt_sms.paging_response_seen || peer->mt_sms.payload_started ||
        peer->mt_sms.state>GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE) return;
    if (e->type==COBBA_RF_P1_RACH) {
        gsm_live_peer_clear_mo_prelude(peer);
        if (e->valid && e->decoded) {
            peer->mo_prelude[0]=*e; peer->mo_prelude_count=1u;
        }
    } else if (e->type==COBBA_RF_P1_AGCH) {
        if (e->valid && gsm_live_peer_mo_prelude_has_type(peer,COBBA_RF_P1_RACH) &&
            !gsm_live_peer_mo_prelude_has_type(peer,COBBA_RF_P1_AGCH) &&
            peer->mo_prelude_count<GSM_LIVE_PEER_MO_PRELUDE_MAX)
            peer->mo_prelude[peer->mo_prelude_count++]=*e;
    } else if (e->type==COBBA_RF_P1_ASSIGNMENT) {
        if (tuple_event(e) && gsm_live_peer_mo_prelude_has_type(peer,COBBA_RF_P1_RACH) &&
            gsm_live_peer_mo_prelude_has_type(peer,COBBA_RF_P1_AGCH))
            (void)gsm_live_peer_mo_prelude_store_assignment(peer,e);
    } else if (e->valid && e->decoded &&
        classify_mo_sabm(peer,e)==GSM_LIVE_PEER_MO_SMS_OWNER &&
        gsm_live_peer_mo_prelude_tuple_match(peer,e)) {
        (void)gsm_live_peer_i_sms_mt_yield_access(peer);
    }
}

int gsm_live_peer_service_p1(GsmLivePeer *peer,
                             const CobbaRfP1Event *event)
{
    int accepted = 0;
    GsmLivePeerMoOwner owner;

    if (!peer || !peer->initialized || !event)
        return -1;
    if (!accept_p1_cursor(peer, event))
        return 0;
    probe_mt_sms_access(peer,event);
    if (peer->state == GSM_LIVE_PEER_MT_CALL) {
        if (!gsm_call_p1_from_event(event, &peer->call_evidence)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD);
            return 0;
        }
        peer->call_evidence_pending = 1u;
        accepted = gsm_call_p1_service(&peer->mt_call, 1u) > 0;
        peer->call_evidence_pending = 0u;
    } else if (peer->state == GSM_LIVE_PEER_MT_SMS ||
               peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK) {
        accepted = gsm_mt_sms_adapter_service_event(&peer->mt_sms, event);
    } else if (peer->mo_owner != GSM_LIVE_PEER_MO_NONE) {
        accepted = service_mo_p1(peer, event);
    } else if (event->type == COBBA_RF_P1_RACH) {
        /* A RACH is the physical boundary for a new contention attempt.  Do
         * not let an older assignment or its malformed marker claim the
         * following SABM.  Cursor/floor state remains monotonic in the caller. */
        gsm_live_peer_clear_mo_prelude(peer);
        if (event->valid && event->decoded) {
            peer->mo_prelude[0] = *event;
            peer->mo_prelude_count = 1u;
        }
        accepted = 1;
    } else if (event->type == COBBA_RF_P1_AGCH) {
        if (event->valid &&
            gsm_live_peer_mo_prelude_has_type(peer, COBBA_RF_P1_RACH) &&
            !gsm_live_peer_mo_prelude_has_type(peer, COBBA_RF_P1_AGCH) &&
            peer->mo_prelude_count < GSM_LIVE_PEER_MO_PRELUDE_MAX)
            peer->mo_prelude[peer->mo_prelude_count++] = *event;
        accepted = 1;
    } else if (event->type == COBBA_RF_P1_ASSIGNMENT) {
        /* The BTS publishes an IA tuple only after staged assignment
         * activation. Invalid markers remain consumed, never replayed. */
        if (tuple_event(event) &&
            gsm_live_peer_mo_prelude_has_type(peer, COBBA_RF_P1_RACH) &&
            gsm_live_peer_mo_prelude_has_type(peer, COBBA_RF_P1_AGCH)) {
            accepted = gsm_live_peer_mo_prelude_store_assignment(peer, event);
            if (!accepted)
                gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD);
        } else {
            accepted = 1;
        }
    } else if ((owner = classify_mo_sabm(peer, event)) != GSM_LIVE_PEER_MO_NONE) {
        if (!gsm_live_peer_mo_prelude_tuple_match(peer, event)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NOT_ARMED);
            return 0;
        }
        if (!start_mo_owner(peer, owner, event->ul.l2)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NOT_ARMED);
            return 0;
        }
        gsm_live_peer_clear_mo_prelude(peer);
        accepted = service_mo_p1(peer, event);
    }
    (void)progress(peer, 1u, 0);
    /* A newer physical record can be valid yet irrelevant to the current
     * owner (or arrive while the coordinator is READY).  Keep that ordinary
     * idle observation quiet; cursor/tuple admission above already records
     * stale or malformed provenance failures. */
    return accepted;
}

int gsm_live_peer_service_native(GsmLivePeer *peer,
                                 const NativeD2mReport *report)
{
    int accepted;

    if (!peer || !peer->initialized || !report)
        return -1;
    if (!accept_native_cursor(peer, report))
        return 0;
    if (peer->state == GSM_LIVE_PEER_MT_CALL)
        accepted = gsm_call_p1_service_native(&peer->mt_call, report);
    else if (peer->state == GSM_LIVE_PEER_MT_SMS ||
             peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK)
        accepted = gsm_mt_sms_adapter_service_native(&peer->mt_sms, report);
    else
        accepted = service_mo_native(peer, report);
    /* Normal service cadence belongs to gsm_live_peer_poll (driven by the
     * functional scheduler every post-tick). Consuming a shared observer
     * report must not pump an extra progress unit: diagnostics subscribe
     * without changing normal protocol timing. */
    return accepted;
}

/* Only skip the empty clock poll. Incoming P1 events always take the event
 * path, including a handset DISCONNECT during a pending SACCH block.
 * Pending internet-leg work always bypasses the shortcut: a quiet audio
 * path must never starve adapter handoffs, releases, retained responses,
 * or remote progress/clear. */
static int speech_poll_quiet(const GsmLivePeer *peer)
{
    if (peer->link_mt_adapter_wanted || peer->link_mt_release_wanted ||
        peer->link_mt_busy_out_wanted || peer->link_mo_echo_bits ||
        (peer->mo_call.link_clear_remote &&
         !peer->mo_call.link_clear_local))
        return 0;
    if (!peer->audio_connected || !peer->audio_bound ||
        peer->audio_bound_mode != gsm_live_peer_effective_audio_mode(peer) || !peer->ports.bts)
        return 0;
    const GsmBtsSacchDl *sacch = &peer->ports.bts->sacch_dl.pub;
    if (!sacch->pending && !sacch->air_pending)
        return 0;

    if (peer->state == GSM_LIVE_PEER_MT_CALL) {
        if (peer->mt_call.call.stage != GSM_CALL_AUDIO_LOOP ||
            peer->call_evidence_pending || peer->mt_call.t301_deadline_cycle ||
            peer->mt_call.repage_deadline_cycle)
            return 0;
    } else if (peer->state == GSM_LIVE_PEER_MO_CALL) {
        const GsmMoCallP1Adapter *mo = &peer->mo_call;
        if (mo->pending.pending || mo->retry_valid ||
            (!mo->codec_valid && peer->ports.bts->codec_frame.seq > mo->codec_frame_floor))
            return 0;
    } else {
        return 0;
    }
    return call_audio_connected(peer) && !peer_census_enabled();
}

bool gsm_live_peer_voice_poll_stable(const GsmLivePeer *peer, bool link_polled)
{
    return peer && peer->initialized && peer->ports.bts &&
           (link_polled || (!peer->ports.bts->link_port &&
                            !peer->mt_sms.read_monotonic && !peer->sms_link.read_monotonic)) &&
           /* A first codec frame can advance an MO adapter without a P1 event. */
           (peer->state != GSM_LIVE_PEER_MO_CALL || peer->mo_call.codec_valid) &&
           speech_poll_quiet(peer);
}

static bool local_control_quiet(const GsmLivePeer *peer)
{
    return peer->ports.bts && !peer->ports.bts->link_port &&
           !peer->mt_sms.read_monotonic && !peer->sms_link.read_monotonic &&
           !peer->sms_link.mo.routed && !peer->sms_link.mt.active &&
           !peer->sms_link.terminal_count && !gsm_link_sms_port_enabled(&peer->link_endpoint.sms) &&
           !peer->link_mt_adapter_wanted && !peer->link_mt_release_wanted &&
           !peer->link_mt_busy_out_wanted && !peer->link_mo_echo_bits &&
           !peer->link_terminal_count &&
           peer->audio_bound && !peer->audio_connected &&
           peer->audio_bound_mode == gsm_live_peer_effective_audio_mode(peer) &&
           !peer_census_enabled();
}

bool gsm_live_peer_ready_poll_quiet(const GsmLivePeer *peer)
{
    return peer && peer->initialized && peer->state == GSM_LIVE_PEER_READY &&
           !peer->link_was_in_call && !peer->link_was_mo && !peer->link_notify_mask &&
           !peer->link_mt_link_owned && local_control_quiet(peer);
}

static bool local_setup_quiet(const GsmLivePeer *peer)
{
    return peer->link_was_in_call && local_control_quiet(peer);
}

bool gsm_live_peer_sms_poll_quiet(const GsmLivePeer *peer, uint64_t through)
{
    if (!peer || !peer->initialized || !peer->ports.bts ||
        through < peer->ports.bts->clock.cycle || peer->link_was_in_call ||
        peer->link_notify_mask || peer->link_was_mo || peer->link_mt_link_owned ||
        peer->call_evidence_pending ||
        !local_control_quiet(peer))
        return false;
    if (peer->state == GSM_LIVE_PEER_MO_SMS)
        return mo_sms_wait(&peer->mo_sms, peer->ports.bts, through);
    return (peer->state == GSM_LIVE_PEER_MT_SMS || peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK) &&
           mt_sms_wait(&peer->mt_sms, peer->ports.bts, through);
}

/* After the ordinary poll, setup waits only on P1 evidence or a repeat
 * page. Keep retries for a retiring assignment, queue admission, and
 * the first poll with both halves of a new LAPDm link on their own grant. */
static uint64_t mt_setup_wait_until(const GsmLivePeer *peer)
{
    const GsmCallP1Adapter *a = &peer->mt_call;
    const GsmMtCallState state = a->mt_call.state;
    if (a->t301_deadline_cycle || a->cc_guard_phase || a->release_guard_phase ||
        a->link_clear_local || a->link_clear_remote || a->release.pending ||
        a->channel_release.pending || a->release_ua.pending || a->connect_ack.pending ||
        (gsm_live_peer_mt_alerting_observed(peer) &&
         !(peer->link_notify_mask & GSM_LINK_NOTIFY_ALERTING)))
        return 0;

    if (!a->assigned) {
        if (state != GSM_MT_CALL_READY || a->setup_queue_attempted || a->setup_queued ||
            a->sabm_seen || a->bts_ua_seen || a->sacch_stream_on)
            return 0;
        if (a->call.stage == GSM_CALL_RACH_IA && !a->got_agch && !peer->mt_call_retry_armed)
            return a->repage_deadline_cycle;
        if (!a->repage_deadline_cycle && (a->call.stage == GSM_CALL_ARM_PAGE ||
                                         a->call.stage == GSM_CALL_PAGING_RESPONSE))
            return UINT64_MAX;
        return 0;
    }
    if (a->repage_deadline_cycle || !a->got_agch)
        return 0;
    if (a->channel_type == 8u && !a->sacch_stream_on) {
        if (a->call.stage == GSM_CALL_SETUP && !a->setup_queued && !a->setup_queue_attempted &&
            ((state == GSM_MT_CALL_READY && (!a->sabm_seen || !a->bts_ua_seen)) ||
             state == GSM_MT_CALL_WAIT_INITIAL_CIPHER))
            return UINT64_MAX;
        if (a->call.stage == GSM_CALL_ALERTING && a->setup_queued &&
            (state == GSM_MT_CALL_WAIT_CONFIRMED || state == GSM_MT_CALL_WAIT_ALERTING ||
             state == GSM_MT_CALL_WAIT_ASSIGNMENT))
            return UINT64_MAX;
    }
    if (a->channel_type == 1u && !a->subslot && a->sacch_stream_on && a->setup_queued &&
        a->call.stage == GSM_CALL_ALERTING && state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
        (!a->sabm_seen || !a->bts_ua_seen))
        return UINT64_MAX;
    return 0;
}

/* The caller rechecks P1 input and SACCH refill before every group. An
 * exclusive deadline always leaves the timer edge to the ordinary poll. */
uint64_t gsm_live_peer_mt_wait_until(const GsmLivePeer *peer, uint64_t through)
{
    if (!peer || !peer->initialized || peer->state != GSM_LIVE_PEER_MT_CALL ||
        peer->call_evidence_pending || peer->link_mt_link_owned || peer->link_was_mo ||
        !local_setup_quiet(peer))
        return 0;
    const GsmCallP1Adapter *a = &peer->mt_call;
    if (!a->rf || peer->ports.bts != &a->rf->bts || !a->provisioned)
        return 0;
    const GsmBtsSacchDl *sacch = &a->rf->bts.sacch_dl.pub;
    if (a->sacch_stream_on && (a->sacch_owner.state != a->rf ||
        !a->sacch_anchor_source_seq || a->sacch_anchor_block_fn >= GSM_UA_FN_MODULUS ||
        (!sacch->pending && !sacch->air_pending)))
        return 0;
    uint64_t now = a->rf->bts.clock.cycle;
    if (through < now)
        return 0;
    uint64_t deadline = mt_setup_wait_until(peer);
    if (deadline)
        return through < deadline ? deadline : 0;
    if (!(peer->link_notify_mask & GSM_LINK_NOTIFY_ALERTING) ||
        !a->assigned || !a->setup_queued || a->channel_type != 1u || a->subslot ||
        a->repage_deadline_cycle || (!a->sacch_stream_on && a->call.stage != GSM_CALL_IDLE))
        return 0;
    if (a->call.stage == GSM_CALL_ALERTING && a->mt_call.state == GSM_MT_CALL_WAIT_CONNECT) {
        if (a->sacch_stream_on && !a->cc_guard_phase && !a->release_guard_phase)
            deadline = a->t301_deadline_cycle;
    } else if (!a->t301_deadline_cycle) {
        deadline = gsm_call_facch_wait_until(a, now);
    }
    return through < deadline ? deadline : 0;
}

static bool local_ring_poll_quiet(const GsmLivePeer *peer)
{
    return peer->mt_call.call.stage == GSM_CALL_ALERTING && peer->ports.bts &&
           peer->mt_call.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
           gsm_live_peer_mt_wait_until(peer, peer->ports.bts->clock.cycle);
}

bool gsm_live_peer_mo_poll_quiet(const GsmLivePeer *peer, uint64_t through)
{
    if (!peer || peer->state != GSM_LIVE_PEER_MO_CALL ||
        peer->mo_owner != GSM_LIVE_PEER_MO_CALL_OWNER || peer->mo_call.call.emergency ||
        !local_setup_quiet(peer) ||
        (peer->mo_call.link_clear_remote && !peer->mo_call.link_clear_local &&
         (peer->mo_call.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT ||
          peer->mo_call.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK) &&
         !peer->mo_call.pending.pending && !peer->mo_call.retry_valid) ||
        !peer->link_was_mo || !(peer->link_notify_mask & GSM_LINK_NOTIFY_ORIGINATE) ||
        !gsm_mo_call_p1_poll_quiet)
        return false;
    return gsm_mo_call_p1_poll_quiet(&peer->mo_call, through);
}

int gsm_live_peer_poll(GsmLivePeer *peer, unsigned budget)
{
    if (!peer || !peer->initialized)
        return -1;
    if (speech_poll_quiet(peer) || local_ring_poll_quiet(peer))
        return 0;
    return progress(peer, budget, 1);
}
