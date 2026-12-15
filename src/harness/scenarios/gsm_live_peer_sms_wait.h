#ifndef DCT3_GSM_LIVE_PEER_SMS_WAIT_H
#define DCT3_GSM_LIVE_PEER_SMS_WAIT_H

#include "harness/scenarios/gsm_live_peer.h"
#include "gsm/bts/gsm_bts_clock.h"
#include "hw/cobba/cobba.h"

#include <string.h>

/* A queued downlink can wait for RF service only while it is still our
 * undelivered block. Invalidation, replacement and failed queue admission
 * all need the ordinary adapter poll, even without new P1 input. */
static bool sms_dl_wait(const GsmBtsState *bts, unsigned floor, uint64_t seq,
                        uint32_t fn, const uint8_t *l2, uint8_t provenance)
{
    const GsmBtsSdcchDl *l = &bts->sdcch_dl.pub;
    return bts->sdcch_dl.valid && l->pending && l->delivered == floor &&
           l->source_seq == seq && l->block_fn == fn && l->provenance == provenance &&
           l->cfg_epoch == bts->epoch && l->assignment_generation == bts->assignment_generation &&
           !memcmp(l->l2, l2, sizeof l->l2);
}

static bool mt_sms_wait(const GsmMtSmsAdapter *a, const GsmBtsState *bts, uint64_t through)
{
    if (!a->started || !a->rf || bts != &a->rf->bts || a->transaction_complete ||
        a->read_monotonic || a->aborting || a->cancel_kind ||
        a->page_epoch != bts->epoch || a->cipher_complete_pending ||
        (a->transaction_deadline_cycle && through >= a->transaction_deadline_cycle) ||
        (a->release_deadline_cycle && through >= a->release_deadline_cycle))
        return false;
    if (!a->assigned) {
        if (a->pending.pending)
            return false;
        if (a->state == GSM_MT_SMS_ADAPTER_WAIT_PAGE ||
            a->state == GSM_MT_SMS_ADAPTER_WAIT_RACH) {
            /* Both repeat paging and a retry after a retired assignment
             * wait until the previous page leaves the air ledger. */
            const GsmBtsPage *p = &bts->page;
            return (p->pending || p->air_pending) && p->seq == a->page_sequence &&
                   p->cfg_epoch == a->page_epoch;
        }
        return a->state == GSM_MT_SMS_ADAPTER_WAIT_AGCH ||
               a->state == GSM_MT_SMS_ADAPTER_WAIT_ASSIGNMENT;
    }
    if (a->config_epoch != bts->epoch || a->assignment_generation != bts->assignment_generation)
        return false;
    const GsmMtSmsAdapterPending *p = &a->pending;
    if (p->pending)
        return sms_dl_wait(bts, p->delivered_floor, p->source_seq, p->block_fn,
                           p->l2, p->provenance);
    if (a->sms.state == GSM_MT_SMS_SEND_I || a->sms.state == GSM_MT_SMS_SEND_RR ||
        a->sms.state == GSM_MT_SMS_SEND_CP_ACK)
        return false;
    switch (a->state) {
    case GSM_MT_SMS_ADAPTER_WAIT_UA:
        return !a->contention_ua_delivered || !a->paging_response_seen;
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK:
        return a->sms_i_retry_qs && gsm_bts_clock_qs_for_cycle(through) < a->sms_i_retry_qs;
    case GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE:
    case GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE:
    case GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA:
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK:
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK:
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR:
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK:
    case GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC:
        return true;
    default:
        return false;
    }
}

static bool mo_sms_wait(const GsmMoSmsAdapter *a, const GsmBtsState *bts, uint64_t through)
{
    if (!a->armed || !a->rf || bts != &a->rf->bts || !a->assigned ||
        a->config_epoch != bts->epoch || a->assignment_generation != bts->assignment_generation ||
        a->physical_complete || a->cancelled || a->cancel_kind || a->tx_ready || a->cipher_rr_ready ||
        (a->transaction_deadline_cycle && through >= a->transaction_deadline_cycle) ||
        (a->rp_deadline_cycle && through >= a->rp_deadline_cycle) ||
        (a->release_deadline_cycle && through >= a->release_deadline_cycle))
        return false;
    const GsmMoSmsAdapterPending *p = &a->pending;
    if (p->pending)
        return bts->sdcch_dl.pub.missed == p->missed_floor &&
               bts->sdcch_dl.pub.invalidated == p->invalidated_floor &&
               sms_dl_wait(bts, p->delivered_floor, p->source_seq, p->block_fn,
                           p->l2, p->provenance);
    switch (a->state) {
    case GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA:
        return !a->contention_ua_seen;
    case GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE:
    case GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM:
    case GSM_MO_SMS_ADAPTER_WAIT_UL:
    case GSM_MO_SMS_ADAPTER_WAIT_RELEASE_ACK:
    case GSM_MO_SMS_ADAPTER_WAIT_DISC:
        return true;
    default:
        return false;
    }
}
#endif
