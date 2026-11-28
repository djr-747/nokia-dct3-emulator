#include "harness/scenarios/gsm_mt_sms_internal.h"

#include <ctype.h>
#include <stddef.h>
#include <string.h>

/* Keep the page retry closure independently testable without linking the
 * complete COBBA implementation. */
extern int cobba_rf_bts_queue_page(GsmBtsState *, CobbaRadio *, CobbaHandset *,
                                   int, int, uint32_t, const char *)
    __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) __attribute__((weak));
extern void cobba_rf_page_ledger(CobbaRfOwner *, GsmBtsPage *) __attribute__((weak));

static int imsi_valid(const char *imsi)
{
    size_t n;
    if (!imsi) return 0;
    n = strlen(imsi);
    if (n < 3u || n > 15u) return 0;
    for (size_t i = 0; i < n; ++i)
        if (!isdigit((unsigned char)imsi[i])) return 0;
    return 1;
}

int gsm_mt_sms_adapter_retry_page(GsmMtSmsAdapter *a, const char *imsi)
{
    if (!a || !a->rf || a->aborting || !a->page_retry_armed || a->page_retry_count ||
        !a->started || a->state != GSM_MT_SMS_ADAPTER_WAIT_RACH ||
        !imsi_valid(imsi) || !cobba_rf_bts_queue_page ||
        !cobba_rf_p1_stream_baseline)
        return 0;
    /* Baseline fences observation only; payload and event/native cursors stay
     * intact while one later idle PCH page is admitted. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_p1_stream_baseline(&cobba_owner);
    if (!cobba_rf_bts_queue_page(
            &a->rf->bts, &a->rf->radio, &a->rf->handset, a->rf->bts_on,
            a->rf->bts_locked, a->rf->bts_phase_qs, imsi))
        return 0;
    gsm_mt_sms_i_page_admitted(a);
    a->page_seen = 0u;
    a->state = GSM_MT_SMS_ADAPTER_WAIT_PAGE;
    a->page_retry_count = 1u;
    return 1;
}

int gsm_mt_sms_i_rearm_page(GsmMtSmsAdapter *a)
{
    GsmBtsPage ledger;

    if (!a || !a->rf || !a->started || a->aborting || !a->page_seen || a->rach_seen ||
        a->state != GSM_MT_SMS_ADAPTER_WAIT_RACH ||
        !imsi_valid(a->page_imsi) ||
        !cobba_rf_page_ledger || !cobba_rf_bts_queue_page)
        return 0;
    memset(&ledger, 0, sizeof ledger);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_page_ledger(&cobba_owner, &ledger);
    if (ledger.pending || ledger.air_pending)
        return 0;
    if (!cobba_rf_bts_queue_page(&a->rf->bts, &a->rf->radio, &a->rf->handset,
            a->rf->bts_on, a->rf->bts_locked, a->rf->bts_phase_qs, a->page_imsi)) return 0;
    gsm_mt_sms_i_page_admitted(a);
    return 1;
}

int gsm_mt_sms_adapter_arm(GsmMtSmsAdapter *a, const char *imsi)
{
    if (!a || !a->rf || !imsi_valid(imsi) || a->started ||
        !gsm_mt_sms_i_payload_permitted(a) ||
        !cobba_rf_bts_queue_page || !cobba_rf_p1_stream_baseline)
        return 0;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (cobba_rf_p1_stream_baseline)
        cobba_rf_p1_stream_baseline(&cobba_owner);
    if (!cobba_rf_bts_queue_page(&a->rf->bts, &a->rf->radio, &a->rf->handset, a->rf->bts_on, a->rf->bts_locked, a->rf->bts_phase_qs, imsi))
        return 0;
    memset(a->page_imsi, 0, sizeof a->page_imsi);
    memcpy(a->page_imsi, imsi, strlen(imsi) + 1u);
    gsm_mt_sms_i_page_admitted(a);
    a->started = 1u;
    return 1;
}
