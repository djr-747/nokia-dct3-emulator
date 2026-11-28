/* MT SMS construction is separate from the physical exchange/retry path. */
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/l2/gsm_ua.h"

static int init_endpoint(GsmMtSmsAdapter *a, const GsmMtSms *sms)
{
    GsmMtSmsAdapter next = {0};
    next.rf = a->rf;
    next.sms = *sms;
    next.no_cipher = 1u;
    /* The native 5110 SAPI-0 link enters at N(S)=1, N(R)=1. Accepted
     * SAPI-0 air observations may update these before the release seam. */
    next.sapi0_tx_ns = 1u;
    next.sapi0_rx_nr = 1u;
    /* No handset uplink has established a grid phase yet. */
    next.sms_last_ul_fn = GSM_UA_FN_MODULUS;
    next.state = GSM_MT_SMS_ADAPTER_WAIT_PAGE;
    *a = next;
    return 1;
}

int gsm_mt_sms_adapter_init(GsmMtSmsAdapter *a, const GsmMtSmsConfig *cfg)
{
    GsmMtSms sms;
    if (!a || gsm_mt_sms_init(&sms, cfg) != GSM_SMS_OK)
        return 0;
    return init_endpoint(a, &sms);
}

int gsm_mt_sms_adapter_init_tpdu(GsmMtSmsAdapter *a,
    const GsmMtSmsConfig *cfg, const uint8_t *tpdu, size_t tpdu_len)
{
    GsmMtSms sms;
    if (!a || gsm_mt_sms_init_tpdu(&sms, cfg, tpdu, tpdu_len) != GSM_SMS_OK)
        return 0;
    return init_endpoint(a, &sms);
}

int gsm_mt_sms_adapter_set_deadline(GsmMtSmsAdapter *a, uint64_t deadline,
    GsmMtSmsReadMonotonic read_clock, void *ctx)
{
    uint64_t now;
    if (!a || !a->rf || a->started || !deadline || !read_clock ||
        !read_clock(ctx,&now) || now>=deadline) return 0;
    a->deadline_mono_ms=deadline; a->read_monotonic=read_clock; a->clock_ctx=ctx;
    return 1;
}
