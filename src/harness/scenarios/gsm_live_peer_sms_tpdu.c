/* Raw SMSC delivery uses the same physical lifecycle as local requests. */
#include "harness/scenarios/gsm_live_peer_internal.h"
#include "harness/scenarios/gsm_live_peer_sms.h"

/* The durable controller already admitted this raw TPDU. Construction must
 * succeed before replacing any live adapter; no text re-encoding occurs. */
int gsm_live_peer_request_mt_sms_tpdu(GsmLivePeer *peer,
    const GsmMtSmsConfig *cfg, const uint8_t *tpdu, size_t length)
{
    GsmMtSmsAdapter next={0};
    if (!peer || !peer->initialized || !cfg || !tpdu || !length ||
        peer->state!=GSM_LIVE_PEER_READY || peer->mo_owner!=GSM_LIVE_PEER_MO_NONE) {
        gsm_live_peer_i_peer_reason(peer,peer && peer->state!=GSM_LIVE_PEER_READY ?
            GSM_LIVE_PEER_REASON_BUSY : GSM_LIVE_PEER_REASON_BAD_ARGUMENT);
        return 0;
    }
    next.rf=peer->ports.opaque_owner;
    if (!gsm_mt_sms_adapter_init_tpdu(&next,cfg,tpdu,length)) {
        gsm_live_peer_i_peer_reason(peer,GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD);
        return 0;
    }
    if (peer->sms_link.mt.active && !gsm_mt_sms_adapter_set_deadline(&next,
        peer->sms_link.mt.request.deadline_mono_ms, peer->sms_link.read_monotonic,
        peer->sms_link.clock_ctx)) return 0;
    peer->mt_sms=next;
    /* Diagnostics must not retain a previous text request's sender/content.
     * The phone receives the original sender, DCS and UDH from its raw TPDU. */
    peer->mt_sms_sender[0]=0;
    peer->mt_sms_text_len=0u;
    peer->mt_sms_use_raw_originator=0u;
    return gsm_live_peer_i_arm_mt_sms(peer,0);
}
