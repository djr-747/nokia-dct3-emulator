/* Internet MT budgets and network-side teardown. Ordinary local adapters
 * have no clock binding and retain their existing scheduling/protocol path. */
#include "harness/scenarios/gsm_mt_sms_internal.h"
#include "harness/scenarios/gsm_mt_sms_link.h"
#include "gsm/radio/clocks.h"
#include <string.h>

extern void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *) __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *, GsmBtsSdcchDl *) __attribute__((weak));
extern int cobba_rf_p1_has_work(const GsmBtsState *, const CobbaRadio *) __attribute__((weak));

static uint64_t after(const GsmMtSmsAdapter *a, uint64_t cycles)
{
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    uint64_t now=owner.bts->clock.cycle;
    return now>UINT64_MAX-cycles ? UINT64_MAX : now+cycles;
}

int gsm_mt_sms_adapter_yield_unanswered(GsmMtSmsAdapter *a)
{
    if (!a || !a->rf || !a->started || a->aborting || a->transaction_complete ||
        a->state>GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE || a->paging_response_seen ||
        a->pending.pending || a->payload_started || a->link_established ||
        a->contention_ua_delivered || a->last_tx_source_sequence) return 0;
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    GsmBtsState *b=owner.bts;
    if (!b || !owner.bts_on || !*owner.bts_on ||
        (a->page_epoch && b->epoch!=a->page_epoch) ||
        (a->assigned && (b->epoch!=a->config_epoch ||
                         b->assignment_generation!=a->assignment_generation))) return 0;
    if (b->page.seq==a->page_sequence && b->page.cfg_epoch==a->page_epoch &&
        (b->page.pending || b->page.air_pending) &&
        !cobba_rf_bts_withdraw_page(&owner,a->page_sequence,a->page_epoch)) return 0;
    /* No MT lower-link exchange ever began. The decoded MO request owns
     * this assignment, so retire the page without physical_complete(),
     * which would deconfigure that same bearer. Pure RP state is untouched. */
    a->aborting=1u; a->abort_reason=GSM_MT_SMS_ABORT_MO_ACCESS;
    a->assigned=0u; a->transaction_complete=1u;
    a->state=GSM_MT_SMS_ADAPTER_SMS_COMPLETE;
    return 1;
}

uint32_t gsm_mt_sms_i_live_anchor(const GsmMtSmsAdapter *a)
{
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    if (owner.bts && owner.radio && owner.bts_phase_qs && owner.radio->acquisition.rpf>0 &&
        owner.bts->clock.qs<=UINT64_MAX-*owner.bts_phase_qs) {
        uint64_t qs=owner.bts->clock.qs+*owner.bts_phase_qs;
        return (uint32_t)((qs/(unsigned)owner.radio->acquisition.rpf)%GSM_UA_FN_MODULUS);
    }
    return a->sms_anchor_fn;
}

void gsm_mt_sms_i_physical_complete(GsmMtSmsAdapter *a)
{
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    if (a->assigned && owner.bts &&
        owner.bts->assignment_generation==a->assignment_generation &&
        owner.bts->epoch==a->config_epoch && cobba_rf_bts_rx_assignment_clear)
        cobba_rf_bts_rx_assignment_clear(&owner);
    memset(&a->pending,0,sizeof a->pending);
    a->sms_tx_pending=a->sapi3_tx_pending=0u;
    a->link_established=a->sms_expected_ul_valid=0u;
    a->transaction_complete=1u;
    a->state=GSM_MT_SMS_ADAPTER_SMS_COMPLETE;
}

static void abort_begin(GsmMtSmsAdapter *a, uint8_t reason)
{
    if (a->aborting || a->transaction_complete) return;
    a->aborting=1u; a->abort_reason=reason;
    a->abort_deadline_cycle=after(a,5u*GSM_MCU_HZ);
    a->sms_expected_ul_valid=0u;
}

void gsm_mt_sms_i_expiry_check(GsmMtSmsAdapter *a)
{
    uint64_t now;
    if (!a || !a->rf || !a->read_monotonic || a->transaction_complete || a->aborting) return;
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    if (!a->payload_started && (!a->read_monotonic(a->clock_ctx,&now) ||
        now>=a->deadline_mono_ms)) abort_begin(a,GSM_MT_SMS_ABORT_EXPIRED);
    /* Overall signalling policy: bounded even after payload admission. A
     * timeout releases CM/RR; it is never a positive or negative RP result. */
    else if (a->started && a->transaction_deadline_cycle &&
        owner.bts->clock.cycle>=a->transaction_deadline_cycle)
        abort_begin(a,GSM_MT_SMS_ABORT_TIMEOUT);
}

int gsm_mt_sms_i_payload_permitted(GsmMtSmsAdapter *a)
{
    gsm_mt_sms_i_expiry_check(a);
    return a && !a->aborting;
}

void gsm_mt_sms_i_page_admitted(GsmMtSmsAdapter *a)
{
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    const GsmBtsPage *p=&owner.bts->page;
    a->page_sequence=p->seq; a->page_epoch=p->cfg_epoch;
    if (!a->started) {
        a->page_emitted_floor=p->emitted-(p->air_pending && p->emitted ? 1u : 0u);
        a->transaction_deadline_cycle=after(a,60u*GSM_MCU_HZ);
    }
}

static void pending_retire(GsmMtSmsAdapter *a, int delivered)
{
    uint8_t kind=a->pending.kind;
    if (delivered && kind==GSM_MT_SMS_ADAPTER_PENDING_CIPHER) a->sapi0_tx_ns=1u;
    memset(&a->pending,0,sizeof a->pending);
    a->sms_tx_pending=a->sapi3_tx_pending=0u;
    a->sms_expected_ul_valid=0u;
    if (a->cancel_kind && a->cancel_generation!=a->cancel_acked_generation)
        a->state=GSM_MT_SMS_ADAPTER_ABORT_ACK_TX_READY;
    else if (kind==GSM_MT_SMS_ADAPTER_PENDING_DISC_UA)
        a->state=GSM_MT_SMS_ADAPTER_SMS_DISC_UA_TX_READY;
    else if (a->contention_ua_delivered)
        a->state=GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY;
}

int gsm_mt_sms_i_abort_delivered(GsmMtSmsAdapter *a)
{
    if (!a->aborting) return 0;
    if (a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK) {
        int current=a->pending.cancel_generation==a->cancel_generation;
        pending_retire(a,1);
        if (current) {
            a->cancel_acked_generation=a->cancel_generation;
            if (a->cancel_kind==GSM_MT_SMS_CANCEL_SAPI0_DISC)
                gsm_mt_sms_i_physical_complete(a);
            else a->state=GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY;
        }
        return 1;
    }
    if ((a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE ||
         a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_DISC_UA) &&
        a->pending.cancel_generation==a->cancel_generation) return 0;
    /* Called only after the exact immutable delivery match. The frame may
     * have gone out, but cancelled protocol state must not resume. */
    pending_retire(a,1);
    return 1;
}

static void retire_or_withdraw_pending(GsmMtSmsAdapter *a)
{
    GsmBtsSdcchDl expected={0}, live={0};
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    if (!a->pending.pending || !cobba_rf_sdcch_dl_ledger) return;
    cobba_rf_sdcch_dl_ledger(&owner,&live);
    if (!live.pending && !live.air_pending &&
        (live.invalidated>a->pending.invalidated_floor || live.missed>a->pending.missed_floor)) {
        pending_retire(a,0); return;
    }
    if ((a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE ||
         a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_DISC_UA ||
         a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK) &&
        a->pending.cancel_generation==a->cancel_generation) return;
    expected.source_seq=a->pending.source_seq; expected.block_fn=a->pending.block_fn;
    expected.cfg_epoch=a->config_epoch; expected.assignment_generation=a->assignment_generation;
    expected.native_config_epoch=a->native_config_epoch;
    expected.source=0x53u; expected.provenance=a->pending.provenance;
    expected.arfcn=a->arfcn; expected.bsic=a->bsic; expected.tn=a->tn;
    expected.subslot=a->subslot; expected.tsc=a->tsc;
    memcpy(expected.l2,a->pending.l2,sizeof expected.l2);
    if (cobba_rf_bts_withdraw_sdcch_dl(&owner,&expected)) pending_retire(a,0);
}

static int queue_cancel_ack(GsmMtSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];
    memset(l2,0x2B,sizeof l2);
    l2[0]=a->cancel_kind==GSM_MT_SMS_CANCEL_SAPI0_DISC ? 1u : 0x0Du;
    l2[1]=0x73u; l2[2]=1u;
    if (a->cancel_kind==GSM_MT_SMS_CANCEL_CP_ERROR) {
        l2[0]=0x0Fu; l2[1]=a->cancel_rr_control;
    }
    a->state=GSM_MT_SMS_ADAPTER_ABORT_ACK_TX_READY;
    if (!gsm_mt_sms_i_queue_l2(a,l2,gsm_mt_sms_i_live_anchor(a),1,
        GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK,0x61u)) return 0;
    a->state=GSM_MT_SMS_ADAPTER_WAIT_ABORT_ACK_DELIVERY;
    return 1;
}

int gsm_mt_sms_i_cancel_ul(GsmMtSmsAdapter *a, const CobbaRfP1Event *e)
{
    uint8_t kind=0u;
    const uint8_t *l2=e->ul.l2;
    if (!a->paging_response_seen || a->transaction_complete) return 0;
    /* The already acknowledged ordinary CHANNEL RELEASE tail keeps its
     * existing DISC/UA path. This seam handles unsolicited early clearing. */
    if (e->ul.lapdm.kind==GSM_UL_LAPDM_DISC && l2[1]==0x53u && l2[2]==1u &&
        gsm_mt_sms_link_fill_tail(l2,3u)) {
        if (e->ul.lapdm.sapi==0u && l2[0]==1u) {
            if (a->state==GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC && a->release_ack_seen) return 0;
            kind=GSM_MT_SMS_CANCEL_SAPI0_DISC;
        } else if (e->ul.lapdm.sapi==3u && l2[0]==0x0Du &&
            (a->link_established || a->sapi3_sabm_delivered)) kind=GSM_MT_SMS_CANCEL_SAPI3_DISC;
    }
    if (a->payload_started && e->ul.lapdm.kind==GSM_UL_LAPDM_I &&
        e->ul.lapdm.sapi==3u && l2[0]==0x0Du && !(l2[1]&1u) &&
        ((l2[1]>>1)&7u)==a->sms.rx_next && (l2[1]>>5)==a->sms.tx_ns &&
        l2[2]==0x0Du && l2[3]==(uint8_t)(((a->sms.cp_ti^8u)<<4)|9u) &&
        l2[4]==0x10u && l2[5]<128u && gsm_mt_sms_link_fill_tail(l2,6u)) {
        kind=GSM_MT_SMS_CANCEL_CP_ERROR;
    }
    if (!kind || (a->cancel_kind && kind>a->cancel_kind)) return 0;
    if (kind!=a->cancel_kind || a->cancel_acked_generation==a->cancel_generation) {
        a->cancel_kind=kind; ++a->cancel_generation;
        a->cancel_rr_control=(uint8_t)(1u|(((a->sms.rx_next+1u)&7u)<<5)|(l2[1]&0x10u));
        abort_begin(a,GSM_MT_SMS_ABORT_HANDSET);
        a->abort_reason=GSM_MT_SMS_ABORT_HANDSET;
    }
    (void)gsm_mt_sms_i_abort_poll(a);
    return 1;
}

int gsm_mt_sms_i_abort_poll(GsmMtSmsAdapter *a)
{
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    GsmBtsState *bts=owner.bts;
    CobbaRadio *radio=owner.radio;
    gsm_mt_sms_i_expiry_check(a);
    if ((!a->read_monotonic && !a->aborting) || !a->started || a->transaction_complete) return 0;
    /* These are current BTS resource generations, not handset receipt facts.
     * Ending a retired route never clears a newer cell/assignment. */
    if ((a->page_epoch && bts->epoch!=a->page_epoch) ||
        (a->assigned && bts->assignment_generation!=a->assignment_generation) ||
        !owner.bts_on || !*owner.bts_on) {
        abort_begin(a,GSM_MT_SMS_ABORT_RETIRED);
        gsm_mt_sms_i_physical_complete(a); return 1;
    }
    if (!a->aborting) return 0;
    (void)cobba_rf_bts_withdraw_page(&owner,a->page_sequence,a->page_epoch);
    retire_or_withdraw_pending(a);
    if (a->pending.pending) return 0;
    if (a->assigned) {
        uint64_t deadline=a->abort_deadline_cycle;
        /* A late access attempt still gets its already-admitted lower-link
         * guard. Once RELEASE airs, its first T3109 deadline owns teardown. */
        if (a->access_deadline_cycle>deadline) deadline=a->access_deadline_cycle;
        if (a->release_deadline_cycle) deadline=a->release_deadline_cycle;
        if ((a->cancel_kind || a->contention_ua_delivered) && bts->clock.cycle>=deadline) {
            /* Bound network expiry as well as handset clears when release
             * admission fails. Retain every issued token until its real
             * delivery, withdrawal or invalidation above; preserve RP facts. */
            gsm_mt_sms_i_physical_complete(a); return 1;
        }
        if (a->contention_ua_delivered) {
            if (a->cancel_kind && a->cancel_generation!=a->cancel_acked_generation)
                return queue_cancel_ack(a);
            if (a->state<GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY ||
                a->state==GSM_MT_SMS_ADAPTER_FAILED) {
                a->sms_anchor_fn=gsm_mt_sms_i_live_anchor(a); a->sms_anchor_after=1u;
                a->state=GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY;
            }
        } else if (a->access_deadline_cycle && bts->clock.cycle>=a->access_deadline_cycle) {
            /* Network access/lower-link failure policy, before a usable
             * SAPI0 link exists. No CHANNEL RELEASE or RP result is invented. */
            gsm_mt_sms_i_physical_complete(a); return 1;
        }
        return 0;
    }
    int own_page_busy=bts->page.seq==a->page_sequence &&
        bts->page.cfg_epoch==a->page_epoch && (bts->page.pending || bts->page.air_pending);
    int page_was_air=a->page_seen || bts->page.emitted!=a->page_emitted_floor;
    /* Drain already-issued access evidence before deciding there is no
     * bearer. A page already aired retains a five-second network grace for
     * a late RACH/assignment; an exactly withdrawn unsent page needs none. */
    if (own_page_busy || bts->agch.pending || bts->agch.air_pending ||
        bts->agch.assignment_pending || bts->agch.staged_valid ||
        radio->rx_assignment.valid || !cobba_rf_p1_has_work ||
        cobba_rf_p1_has_work(bts,radio) ||
        ((page_was_air || a->rach_seen) && bts->clock.cycle<a->abort_deadline_cycle)) return 0;
    gsm_mt_sms_i_physical_complete(a);
    return 1;
}
