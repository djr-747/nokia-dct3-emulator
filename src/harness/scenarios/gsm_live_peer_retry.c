#include "harness/scenarios/gsm_live_peer_retry.h"

#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_live_peer.h"

/* Focused coordinator closures do not link the full SMS adapter. */
extern int gsm_mt_sms_adapter_retry_page(GsmMtSmsAdapter *, const char *)
    __attribute__((weak));

void gsm_live_peer_prepare_mt_sms_retry(GsmLivePeer *peer)
{
    if (!peer || !peer->ports.bts || !peer->ports.radio)
        return;
    peer->mt_sms.page_retry_armed =
        peer->ports.radio->rx_assignment.valid &&
        peer->ports.radio->rx_assignment.generation != 0u;
    peer->mt_sms.page_retry_count = 0u;
    peer->mt_sms.page_retry_assignment_generation_floor =
        peer->ports.bts->assignment_generation;
    peer->mt_sms.page_retry_native_generation_floor = 0u;
}

void gsm_live_peer_prepare_mt_sms_loopback_retry(GsmLivePeer *peer)
{
    uint32_t assignment_floor;

    if (!peer || !peer->ports.bts || !peer->ports.radio)
        return;
    assignment_floor = peer->mo_sms.assignment_generation;
    peer->mt_sms.page_retry_assignment_generation_floor = assignment_floor;
    peer->mt_sms.page_retry_native_generation_floor = 0u;
    /* loopback_safe_idle() established that the old BTS assignment retired;
     * retain that generation edge rather than arming a retry for a fresh
     * unassigned request. */
    peer->mt_sms.page_retry_armed =
        assignment_floor != 0u &&
        peer->ports.bts->assignment_generation > assignment_floor &&
        !peer->ports.radio->rx_assignment.valid;
    peer->mt_sms.page_retry_count = 0u;
}

void gsm_live_peer_prepare_mt_sms_request(GsmLivePeer *peer, int loopback)
{
    if (loopback)
        gsm_live_peer_prepare_mt_sms_loopback_retry(peer);
    else
        gsm_live_peer_prepare_mt_sms_retry(peer);
}

static int retry_bts_idle(const GsmLivePeer *peer, uint8_t armed,
                         uint8_t retry_count, uint32_t assignment_floor)
{
    const GsmBtsState *bts;
    const CobbaRadio *radio;

    if (!peer || !armed || retry_count != 0u ||
        !peer->ports.opaque_owner ||
        !peer->ports.bts || !peer->ports.radio)
        return 0;
    bts = peer->ports.bts;
    radio = peer->ports.radio;
    /* The network may repeat a page even while the handset is not listening.
     * Queue admission owns the BTS air-lock check; this policy only fences
     * the retired assignment and its outstanding network transactions. */
    if (!peer->ports.bts_on || !*peer->ports.bts_on ||
        !bts->frozen || bts->cfg.bsic > 0x3fu ||
        radio->rx_assignment.valid ||
        bts->assignment_generation == assignment_floor)
        return 0;
    /* No retained downlink may cross the old assignment boundary. */
    return !bts->page.pending && !bts->page.air_pending &&
           !bts->lu_accept.pending && !bts->lu_accept.air_pending &&
           !bts->release.pending && !bts->release.air_pending &&
           !bts->disc.pending && !bts->disc.air_pending &&
           !bts->facch_dl.pub.pending && !bts->facch_dl.pub.air_pending &&
           !bts->sdcch_dl.pub.pending && !bts->sdcch_dl.pub.air_pending &&
           !bts->sacch_dl.pub.pending && !bts->sacch_dl.pub.air_pending;
}

static int mt_call_retry_idle(const GsmLivePeer *peer)
{
    if (!peer || peer->mt_call.call.stage != GSM_CALL_RACH_IA ||
        peer->mt_call.mt_call.state != GSM_MT_CALL_READY ||
        !peer->mt_call.provisioned)
        return 0;
    return retry_bts_idle(peer, peer->mt_call_retry_armed,
                         peer->mt_call_page_retry_count,
                         peer->mt_call_assignment_generation_floor);
}

static int mt_sms_retry_idle(const GsmLivePeer *peer)
{
    if (!peer || !peer->mt_sms.started || !peer->mt_sms.page_seen ||
        peer->mt_sms.state != GSM_MT_SMS_ADAPTER_WAIT_RACH ||
        peer->mt_sms.pending.pending)
        return 0;
    return retry_bts_idle(peer, peer->mt_sms.page_retry_armed,
                         peer->mt_sms.page_retry_count,
                         peer->mt_sms.page_retry_assignment_generation_floor);
}

int gsm_live_peer_retry_mt_call_page(GsmLivePeer *peer)
{
    if (!mt_call_retry_idle(peer) || !gsm_call_p1_retry_page(&peer->mt_call))
        return 0;
    peer->mt_call_page_retry_count = 1u;
    peer->progress = GSM_LIVE_PEER_PROGRESS_QUEUED;
    return 1;
}

int gsm_live_peer_retry_mt_sms_page(GsmLivePeer *peer)
{
    if (!mt_sms_retry_idle(peer) ||
        !gsm_mt_sms_adapter_retry_page ||
        !gsm_mt_sms_adapter_retry_page(&peer->mt_sms, peer->imsi))
        return 0;
    peer->progress = GSM_LIVE_PEER_PROGRESS_QUEUED;
    return 1;
}

int gsm_live_peer_retry_mt_sms_page_if_available(GsmLivePeer *peer)
{
    return gsm_live_peer_retry_mt_sms_page(peer);
}
