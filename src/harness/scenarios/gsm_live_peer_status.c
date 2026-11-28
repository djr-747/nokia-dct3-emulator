#include "harness/scenarios/gsm_live_peer.h"

#include <string.h>

static int unpack_number(char *dst, size_t cap, const uint8_t *raw,
                         size_t raw_len)
{
    size_t at = 0u;
    int international;

    if (!dst || cap < 2u || !raw || raw_len < 2u ||
        raw_len > 1u + GSM_SMS_MAX_ADDRESS_BYTES)
        return 0;
    international = (raw[0] & 0x70u) == 0x10u;
    if (international) {
        if (at + 1u >= cap)
            return 0;
        dst[at++] = '+';
    }
    for (size_t i = 1u; i < raw_len; ++i) {
        uint8_t low = raw[i] & 0x0Fu;
        uint8_t high = raw[i] >> 4;

        if (low > 9u || at + 1u >= cap)
            return 0;
        dst[at++] = (char)('0' + low);
        if (high == 0x0Fu)
            break;
        if (high > 9u || at + 1u >= cap)
            return 0;
        dst[at++] = (char)('0' + high);
    }
    if (!at || (international && at == 1u))
        return 0;
    dst[at] = '\0';
    return 1;
}

const char *gsm_live_peer_progress_name(GsmLivePeerProgress progress)
{
    static const char *const names[] = {
        "idle", "queued", "on-air", "handset-response", "complete",
        "failed", "waiting", "active"
    };
    return (unsigned)progress < sizeof names / sizeof names[0]
               ? names[progress] : "waiting";
}

static GsmLivePeerProgress live_peer_progress(const GsmLivePeer *peer)
{
    if (!peer)
        return GSM_LIVE_PEER_PROGRESS_FAILED;
    if (peer->state == GSM_LIVE_PEER_FAILED)
        return GSM_LIVE_PEER_PROGRESS_FAILED;
    if (peer->state == GSM_LIVE_PEER_READY)
        return peer->progress;

    switch (peer->state) {
    case GSM_LIVE_PEER_MT_CALL:
        if (peer->mt_call.call.stage == GSM_CALL_FAILED ||
            peer->mt_call.mt_call.state == GSM_MT_CALL_FAILED)
            return GSM_LIVE_PEER_PROGRESS_FAILED;
        if (peer->mt_call.call.stage == GSM_CALL_IDLE &&
            peer->mt_call.mt_call.state == GSM_MT_CALL_RELEASED &&
            !peer->mt_call.release.pending &&
            !peer->mt_call.channel_release.pending &&
            !peer->mt_call.release_ua.pending &&
            !peer->mt_call.connect_ack.pending &&
            !peer->mt_call.sacch_stream_on)
            return GSM_LIVE_PEER_PROGRESS_COMPLETE;
        if (peer->mt_call.call.stage == GSM_CALL_TCH &&
            peer->mt_call.mt_call.state == GSM_MT_CALL_COMPLETE &&
            !peer->mt_call.connect_ack.pending)
            return GSM_LIVE_PEER_PROGRESS_ACTIVE;
        if (peer->mt_call.call.stage == GSM_CALL_PAGE_AIR)
            return GSM_LIVE_PEER_PROGRESS_ON_AIR;
        if (peer->mt_call.call.stage >= GSM_CALL_PAGING_RESPONSE ||
            peer->mt_call.sabm_seen || peer->mt_call.bts_ua_seen)
            return GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
        if (peer->mt_call.provisioned)
            return GSM_LIVE_PEER_PROGRESS_QUEUED;
        return GSM_LIVE_PEER_PROGRESS_WAITING;

    case GSM_LIVE_PEER_MT_SMS:
    case GSM_LIVE_PEER_MO_SMS_LOOPBACK:
        if (peer->mt_sms.state == GSM_MT_SMS_ADAPTER_FAILED)
            return GSM_LIVE_PEER_PROGRESS_FAILED;
        if (peer->mt_sms.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE)
            return GSM_LIVE_PEER_PROGRESS_COMPLETE;
        if (peer->mt_sms.rach_seen || peer->mt_sms.paging_response_seen ||
            peer->mt_sms.contention_ua_delivered ||
            peer->mt_sms.cipher_complete_seen ||
            peer->mt_sms.rr_delivered || peer->mt_sms.sapi3_sabm_delivered ||
            peer->mt_sms.link_established || peer->mt_sms.transaction_complete)
            return GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
        if (peer->mt_sms.page_seen)
            return GSM_LIVE_PEER_PROGRESS_ON_AIR;
        if (peer->mt_sms.started)
            return GSM_LIVE_PEER_PROGRESS_QUEUED;
        return GSM_LIVE_PEER_PROGRESS_WAITING;

    case GSM_LIVE_PEER_MO_CALL:
        if (peer->mo_call.call.state == GSM_MO_CALL_FAILED)
            return GSM_LIVE_PEER_PROGRESS_FAILED;
        if (peer->mo_call.call.state == GSM_MO_CALL_RELEASED &&
            !peer->mo_call.pending.pending && !peer->mo_call.retry_valid &&
            !peer->mo_call.sacch_stream_on)
            return GSM_LIVE_PEER_PROGRESS_COMPLETE;
        if (peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER &&
            peer->mo_call.call.state == GSM_MO_CALL_ACTIVE)
            return GSM_LIVE_PEER_PROGRESS_ACTIVE;
        if (peer->mo_call.rach_seen || peer->mo_call.agch_seen ||
            peer->mo_call.assigned || peer->mo_call.sabm_seen ||
            peer->mo_call.traffic_sabm_seen)
            return GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
        return GSM_LIVE_PEER_PROGRESS_WAITING;

    case GSM_LIVE_PEER_MO_SMS:
        if (peer->mo_sms.state == GSM_MO_SMS_ADAPTER_FAILED)
            return GSM_LIVE_PEER_PROGRESS_FAILED;
        if (peer->mo_sms.state == GSM_MO_SMS_ADAPTER_COMPLETE)
            return GSM_LIVE_PEER_PROGRESS_COMPLETE;
        if (peer->mo_sms.rach_seen || peer->mo_sms.agch_seen ||
            peer->mo_sms.assigned || peer->mo_sms.sapi0_sabm_seen ||
            peer->mo_sms.sapi3_sabm_seen || peer->mo_sms.link_established)
            return GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE;
        return GSM_LIVE_PEER_PROGRESS_WAITING;

    default:
        return GSM_LIVE_PEER_PROGRESS_WAITING;
    }
}

void gsm_live_peer_status(const GsmLivePeer *peer, GsmLivePeerStatus *status)
{
    if (!status)
        return;
    memset(status, 0, sizeof *status);
    if (!peer)
        return;
    status->state = peer->state;
    status->reason = peer->reason;
    status->progress = live_peer_progress(peer);
    status->audio_mode = peer->audio_mode;
    status->initialized = peer->initialized;
    status->mo_call_armed = peer->mo_call.armed;
    status->mo_call_active = peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER &&
                             peer->mo_call.call.state == GSM_MO_CALL_ACTIVE;
    status->mo_sms_active = peer->mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER;
    status->loopback_pending = peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK;
    status->p1_sequence = peer->p1_sequence;
    status->native_sequence = peer->native_sequence;
    status->source_floor = peer->source_floor;
    status->assignment_floor = peer->assignment_floor;
    status->config_epoch_floor = peer->config_epoch_floor;
    status->native_config_epoch_floor = peer->native_config_epoch_floor;
    status->active_assignment_generation = peer->active_assignment_generation;
    status->active_config_epoch = peer->active_config_epoch;
    status->active_native_config_epoch = peer->active_native_config_epoch;
    status->state_name = gsm_live_peer_state_name(peer->state);
    status->reason_name = gsm_live_peer_reason_name(peer->reason);
    status->progress_name = gsm_live_peer_progress_name(status->progress);
    status->mt_call_clear_available = 0u;
    status->mt_call_clear_name = peer->state == GSM_LIVE_PEER_MT_CALL
        ? "await-handset-disconnect" : "unavailable";
    status->audio_mode_name = gsm_live_peer_audio_mode_name(peer->audio_mode);
    status->request_pending = peer->state != GSM_LIVE_PEER_READY &&
                              peer->state != GSM_LIVE_PEER_FAILED;
    status->protocol_complete = 0u;
    status->physical_complete = 0u;
    if (peer->state == GSM_LIVE_PEER_MT_CALL) {
        status->payload_valid = peer->mt_call.provisioned;
        status->protocol_complete = peer->mt_call.mt_call.state == GSM_MT_CALL_RELEASED;
        status->physical_complete = status->protocol_complete &&
                                     !peer->mt_call.release_ua.pending;
    } else if (peer->state == GSM_LIVE_PEER_MT_SMS ||
               peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK) {
        status->payload_valid = 1u;
        status->protocol_complete = gsm_mt_sms_adapter_complete(&peer->mt_sms);
        status->physical_complete = status->protocol_complete &&
                                     peer->mt_sms.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE;
    } else if (peer->state == GSM_LIVE_PEER_MO_CALL) {
        status->payload_valid = peer->mo_call.assigned;
        status->protocol_complete = peer->mo_call.call.state == GSM_MO_CALL_RELEASED;
        status->physical_complete = status->protocol_complete &&
                                     !peer->mo_call.pending.pending;
    } else if (peer->state == GSM_LIVE_PEER_MO_SMS) {
        uint8_t raw[1u + GSM_SMS_MAX_ADDRESS_BYTES];

        status->protocol_complete = gsm_mo_sms_adapter_protocol_complete(&peer->mo_sms);
        status->physical_complete = gsm_mo_sms_adapter_physical_complete(&peer->mo_sms);
        status->payload_valid = peer->mo_sms.sms.payload_valid;
        status->mo_sms_text_len = peer->mo_sms.sms.submit.ud_len;
        if (peer->mo_sms.sms.submit.da_len <= GSM_SMS_MAX_ADDRESS_BYTES) {
            raw[0] = peer->mo_sms.sms.submit.da_toa;
            memcpy(raw + 1u, peer->mo_sms.sms.submit.da,
                   peer->mo_sms.sms.submit.da_len);
            (void)unpack_number(status->mo_sms_recipient,
                                sizeof status->mo_sms_recipient, raw,
                                peer->mo_sms.sms.submit.da_len + 1u);
        }
    }
    memcpy(status->caller_number, peer->caller_number,
           sizeof status->caller_number);
    memcpy(status->sms_sender, peer->mt_sms_sender,
           sizeof status->sms_sender);
}
