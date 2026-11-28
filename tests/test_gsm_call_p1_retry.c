#include "harness/scenarios/gsm_call_adapter.h"
#include "mad2/cobba.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static CobbaRfState test_rf;
static unsigned baseline_calls;
static int queue_page_accept = 1;

void cobba_rf_bts_rx_assignment_install(CobbaRfOwner *o,
    const GsmBtsRxAssignment *assignment)
{
    (void)o; (void)assignment;
}

void cobba_rf_facch_dl_ledger(CobbaRfOwner *o,
                              GsmBtsFacchDl *out)
{
    (void)o;
    memset(out, 0, sizeof *out);
}

void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o,
                              GsmBtsSdcchDl *out)
{
    (void)o;
    memset(out, 0, sizeof *out);
}

void cobba_rf_page_ledger(CobbaRfOwner *o,
                              GsmBtsPage *out)
{
    (void)o;
    memset(out, 0, sizeof *out);
}

const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o,
                              GsmBtsSacchDl *out)
{
    static const GsmBtsSacchDl empty;
    (void)o;
    if (out) *out = empty;
    return &empty;
}

void cobba_rf_p1_stream_baseline(CobbaRfOwner *o)
{
    (void)o;
    ++baseline_calls;
}

int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio,
                            CobbaHandset *handset, int bts_on, int locked,
                            uint32_t phase, const char *imsi)
{
    (void)bts; (void)radio; (void)handset; (void)bts_on; (void)locked;
    (void)phase;
    return queue_page_accept && imsi && strcmp(imsi, "123456789") == 0;
}

/* Chained-FACCH doubles: seam absent in this fixture (drop behavior). */
int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o,
                                        const CobbaRfFacchDlRequest *request)
{
    (void)o; (void)request;
    return 0;
}

int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn)
{
    (void)o; (void)block_fn;
    return 0;
}

/* Explicit absent-RF doubles for the consolidated seams (RACH
 * ledger/schedule, P1 stream/generation). This retry fixture never
 * reaches them;
 * each reports the old missing-seam outcome loudly instead of failing
 * silent. */
void cobba_rf_rach_ledger(CobbaRfOwner *o, GsmBtsRach *out)
{
    (void)o;
    fprintf(stderr, "[test-double] cobba_rf_rach_ledger: absent-RF stub\n");
    if (out)
        memset(out, 0, sizeof *out);
}

uint64_t cobba_rf_rach_scheduled_qs(GsmBtsState *bts, uint32_t bts_phase_qs)
{
    (void)bts; (void)bts_phase_qs;
    fprintf(stderr, "[test-double] cobba_rf_rach_scheduled_qs: absent-RF stub\n");
    return 0u;
}

uint64_t cobba_rf_p1_generation(CobbaRadio *radio)
{
    (void)radio;
    fprintf(stderr, "[test-double] cobba_rf_p1_generation: absent-RF stub\n");
    return 0u;
}

int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *out)
{
    (void)o; (void)out;
    fprintf(stderr, "[test-double] cobba_rf_p1_stream_pop: absent-RF stub\n");
    return 0;
}

int main(void)
{
    GsmCallP1Adapter retry;
    uint8_t caller_info[GSM_MT_CALL_SETUP_INFO_MAX];
    uint8_t caller_len;
    unsigned baseline_before;

    memset(&retry, 0, sizeof retry);
    retry.rf = &test_rf;
    gsm_call_p1_init(&retry, NULL, NULL);
    assert(gsm_call_p1_set_caller_number(&retry, "+61412345678"));
    caller_len = retry.setup_info_len;
    memcpy(caller_info, retry.setup_info, sizeof caller_info);
    assert(gsm_call_p1_provision(&retry, "123456789") == 1);
    baseline_before = baseline_calls;
    retry.call.stage = GSM_CALL_RACH_IA;
    retry.last_sequence = 42u;
    retry.native_last_sequence = 17u;
    /* Native D2M is observer telemetry; without physical P1 evidence it must
     * not block retrying an otherwise untouched call attempt. */
    retry.native_ua_seen = 1u;
    retry.native_ua_pending = 1u;
    retry.native_ua_pending_sequence = 99u;
    assert(gsm_call_p1_retry_page(&retry) == 1);
    assert(retry.provisioned && retry.call.stage == GSM_CALL_ARM_PAGE &&
           retry.mt_call.state == GSM_MT_CALL_READY &&
           retry.last_sequence == 42u && retry.native_last_sequence == 17u &&
           !retry.native_ua_seen && !retry.native_ua_pending &&
           retry.setup_info_len == caller_len &&
           !memcmp(retry.setup_info, caller_info, sizeof caller_info) &&
           baseline_calls == baseline_before + 1u);
    assert(gsm_call_p1_retry_page(&retry) == 0);

    {
        GsmCallP1Adapter failed;
        GsmCallP1Adapter before;

        memset(&failed, 0, sizeof failed);
        failed.rf = &test_rf;
        gsm_call_p1_init(&failed, NULL, NULL);
        assert(gsm_call_p1_provision(&failed, "123456789") == 1);
        failed.call.stage = GSM_CALL_RACH_IA;
        before = failed;
        queue_page_accept = 0;
        assert(gsm_call_p1_retry_page(&failed) == 0);
        assert(!memcmp(&failed, &before, sizeof failed));
        queue_page_accept = 1;
    }
    puts("gsm_call_p1_retry: physical pre-RACH retry PASS");
    return 0;
}
