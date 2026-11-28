/* SMS construction, local loopback and physical completion. */
#include "harness/scenarios/gsm_live_peer_internal.h"
#include "harness/scenarios/gsm_live_peer_retry.h"
#include "harness/diagnostics/contract.h"
#include "hw/cobba/cobba.h"
#include <string.h>
extern void gsm_live_peer_prepare_mt_sms_request(GsmLivePeer *, int)
    __attribute__((weak));

static int copy_text(uint8_t *dst, size_t cap, const uint8_t *src,
                     size_t count)
{
    if (!dst || (count && !src) || count > cap)
        return 0;
    if (count)
        memcpy(dst, src, count);
    return 1;
}

static int copy_scts(uint8_t dst[7], const uint8_t src[7])
{
    if (!dst || !src)
        return 0;
    memcpy(dst, src, 7u);
    return 1;
}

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

int gsm_live_peer_i_arm_mt_sms(GsmLivePeer *peer, int loopback)
{
    peer->mt_sms.rf = peer->ports.opaque_owner;
    gsm_live_peer_i_sync_source_floor(peer);
    if (!gsm_mt_sms_adapter_arm(&peer->mt_sms, peer->imsi)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_ADAPTER_REJECTED);
        return 0;
    }
    if (gsm_live_peer_prepare_mt_sms_request)
        gsm_live_peer_prepare_mt_sms_request(peer, loopback);
    gsm_live_peer_i_clear_active_tuple(peer);
    peer->state = loopback ? GSM_LIVE_PEER_MO_SMS_LOOPBACK
                           : GSM_LIVE_PEER_MT_SMS;
    peer->progress = GSM_LIVE_PEER_PROGRESS_QUEUED;
    gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_NONE);
    return 1;
}

int gsm_live_peer_i_start_mt_sms(GsmLivePeer *peer, int loopback)
{
    GsmMtSmsConfig cfg;

    if (!peer)
        return 0;
    memset(&cfg, 0, sizeof cfg);
    if (peer->mt_sms_use_raw_originator) {
        cfg.originator.raw = peer->mt_sms_originator_raw;
        cfg.originator.raw_len = peer->mt_sms_originator_raw_len;
    } else {
        cfg.originator.digits = peer->mt_sms_sender;
    }
    cfg.smsc.digits = peer->mt_sms_smsc;
    cfg.cp_ti = peer->mt_sms_cp_ti;
    cfg.cp_data_normative_iei = peer->mt_sms_cp_data_normative_iei;
    cfg.rp_mr = peer->mt_sms_rp_mr;
    memcpy(cfg.scts, peer->mt_sms_scts, sizeof cfg.scts);
    cfg.septets = peer->mt_sms_text;
    cfg.septet_count = peer->mt_sms_text_len;
    peer->mt_sms.rf = peer->ports.opaque_owner;
    if (!gsm_mt_sms_adapter_init(&peer->mt_sms, &cfg)) {
        peer->state = GSM_LIVE_PEER_FAILED;
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD);
        return 0;
    }
    return gsm_live_peer_i_arm_mt_sms(peer, loopback);
}

int gsm_live_peer_i_snapshot_mo_sms_loopback(GsmLivePeer *peer)
{
    const GsmSmsSubmit *submit;

    if (!peer || !gsm_mo_sms_adapter_protocol_complete(&peer->mo_sms) ||
        !gsm_mo_sms_adapter_physical_complete(&peer->mo_sms) ||
        !gsm_mo_sms_success(&peer->mo_sms.sms))
        return 0;
    submit = &peer->mo_sms.sms.submit;
    if (!submit->da_len || submit->da_len > GSM_SMS_MAX_ADDRESS_BYTES ||
        submit->ud_len > GSM_SMS_MAX_SEPTETS)
        return 0;
    peer->loopback_originator_raw[0] = submit->da_toa;
    memcpy(peer->loopback_originator_raw + 1u, submit->da, submit->da_len);
    peer->loopback_originator_raw_len = (uint8_t)(submit->da_len + 1u);
    memcpy(peer->loopback_text, submit->ud, submit->ud_len);
    peer->loopback_text_len = submit->ud_len;
    memcpy(peer->loopback_smsc, peer->smsc, sizeof peer->loopback_smsc);
    memcpy(peer->mt_sms_originator_raw, peer->loopback_originator_raw,
           peer->loopback_originator_raw_len);
    peer->mt_sms_originator_raw_len = peer->loopback_originator_raw_len;
    peer->mt_sms_use_raw_originator = 1u;
    if (!unpack_number(peer->mt_sms_sender, sizeof peer->mt_sms_sender,
                       peer->loopback_originator_raw,
                       peer->loopback_originator_raw_len))
        peer->mt_sms_sender[0] = '\0';
    memcpy(peer->mt_sms_text, peer->loopback_text, peer->loopback_text_len);
    peer->mt_sms_text_len = peer->loopback_text_len;
    memcpy(peer->mt_sms_smsc, peer->loopback_smsc,
           sizeof peer->mt_sms_smsc);
    memset(peer->mt_sms_scts, 0, sizeof peer->mt_sms_scts);
    peer->mt_sms_cp_ti = 0u;
    peer->mt_sms_cp_data_normative_iei = 0u;
    peer->mt_sms_rp_mr = submit->message_ref;
    return 1;
}

int gsm_live_peer_i_finish_mt_sms(GsmLivePeer *peer)
{
    if (!peer || !gsm_mt_sms_adapter_complete(&peer->mt_sms) ||
        peer->mt_sms.state != GSM_MT_SMS_ADAPTER_SMS_COMPLETE)
        return 0;
    if (!gsm_live_peer_i_commit_adapter_tuple(peer, peer->mt_sms.assignment_generation,
                              peer->mt_sms.config_epoch,
                              peer->mt_sms.native_config_epoch,
                              peer->mt_sms.last_tx_source_sequence))
        return 0;
    if (peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK) {
        peer->progress = GSM_LIVE_PEER_PROGRESS_COMPLETE;
        peer->state = GSM_LIVE_PEER_READY;
        return gsm_live_peer_i_reset_mo_detectors(peer);
    }
    peer->progress = GSM_LIVE_PEER_PROGRESS_COMPLETE;
    peer->state = GSM_LIVE_PEER_READY;
    return gsm_live_peer_i_reset_mo_detectors(peer);
}

int gsm_live_peer_i_loopback_safe_idle(const GsmLivePeer *peer)
{
    CobbaRfContractState contract;
    const GsmBtsRxAssignment *assignment;
    const GsmBtsSdcchDl *ledger;
    const GsmBtsLuAccept *lu_accept;

    if (!peer || !peer->ports.opaque_owner || !peer->ports.radio ||
        !peer->ports.bts)
        return 0;
    memset(&contract, 0, sizeof contract);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(peer->ports.opaque_owner);
    cobba_rf_contract_peek_state(&cobba_owner, &contract);
    assignment = &peer->ports.radio->rx_assignment;
    ledger = &peer->ports.bts->sdcch_dl.pub;
    lu_accept = &peer->ports.bts->lu_accept;
    return contract.serving_bsic_valid &&
           peer->ports.bts->assignment_generation >
               peer->mo_sms.assignment_generation &&
           !assignment->valid &&
           !ledger->pending &&
           !ledger->air_pending &&
           !lu_accept->pending &&
           !lu_accept->air_pending;
}

int gsm_live_peer_request_mt_sms(GsmLivePeer *peer,
                                 const GsmLivePeerMtSmsRequest *request)
{
    if (!peer || !peer->initialized || !request ||
        peer->state != GSM_LIVE_PEER_READY ||
        peer->mo_owner != GSM_LIVE_PEER_MO_NONE || !request->sender ||
        (request->septet_count && !request->septets) ||
        request->septet_count > GSM_SMS_MAX_SEPTETS ||
        request->cp_ti > 7u || request->cp_data_normative_iei > 1u ||
        !gsm_live_peer_i_copy_number(peer->mt_sms_sender, sizeof peer->mt_sms_sender,
                     request->sender)) {
        gsm_live_peer_i_peer_reason(peer, peer && peer->state != GSM_LIVE_PEER_READY
                             ? GSM_LIVE_PEER_REASON_BUSY
                             : GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    if (request->smsc) {
        if (!gsm_live_peer_i_copy_number(peer->mt_sms_smsc, sizeof peer->mt_sms_smsc,
                         request->smsc)) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
            return 0;
        }
    } else {
        memcpy(peer->mt_sms_smsc, peer->smsc, sizeof peer->mt_sms_smsc);
    }
    if (!copy_text(peer->mt_sms_text, sizeof peer->mt_sms_text,
                   request->septets, request->septet_count) ||
        !copy_scts(peer->mt_sms_scts, request->scts)) {
        gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    peer->mt_sms_text_len = request->septet_count;
    peer->mt_sms_use_raw_originator = 0u;
    peer->mt_sms_cp_ti = request->cp_ti;
    peer->mt_sms_cp_data_normative_iei = request->cp_data_normative_iei;
    peer->mt_sms_rp_mr = request->rp_mr;
    /* Production service consult at this control boundary (never per-tick).
     * The adapter flow below still owns the GSM transaction. */
    {
        GsmLinkDecision decision = gsm_live_peer_service_decide_mt_sms(
            peer, peer->mt_sms_sender,
            (unsigned)peer->mt_sms_text_len);
        if (decision == GSM_LINK_DECISION_REJECT) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_SERVICE_REJECTED);
            return 0;
        }
        if (decision == GSM_LINK_DECISION_DEFER) {
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_BUSY);
            return 0;
        }
    }
    return gsm_live_peer_i_start_mt_sms(peer, 0);
}
