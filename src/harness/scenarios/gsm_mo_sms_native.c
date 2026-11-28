/* Optional native receipt telemetry. P1 alone drives protocol/RF progress. */
#include "harness/scenarios/gsm_mo_sms_native.h"
#include <string.h>

static int fill_tail(const uint8_t *p, unsigned at)
{
    if (!p || at > GSM_UA_L2_BYTES) return 0;
    for (unsigned i=at; i<GSM_UA_L2_BYTES; ++i)
        if (p[i]!=0x2Bu) return 0;
    return 1;
}

static int native_tuple_match(const GsmMoSmsAdapter *a,
                              const NativeD2mReport *r)
{
    /* W1: no native_config_epoch term (see mt_sms twin). Staleness stays
     * enforced by BTS-side floors, report-sequence monotonicity, and the
     * exact FN + L2 UA match. */
    return a && r && r->assignment_valid && r->config_valid &&
           r->arfcn_valid && r->bsic_valid &&
           r->channel_type_valid && r->tn_valid && r->subslot_valid &&
           r->tsc_valid && r->assignment_generation == a->assignment_generation &&
           r->config_epoch == a->config_epoch &&
           r->arfcn == a->arfcn && r->bsic == a->bsic &&
           r->channel_type == a->channel_type && r->tn == a->tn &&
           r->subslot == a->subslot && r->tsc == a->tsc;
}

static int native_shape(const NativeD2mReport *r)
{
    uint32_t fn, arfcn;
    const uint8_t *ua = r ? r->body + 10u : NULL;
    return r && r->head_advanced && r->head_before != r->head_after &&
           r->op == 0x80u && r->len == 33u && r->fn_valid &&
           r->fn < GSM_UA_FN_MODULUS && r->assignment_valid &&
           r->config_valid && r->assignment_generation &&
           r->config_epoch && r->arfcn_valid &&
           r->bsic_valid && r->channel_type_valid && r->tn_valid &&
           r->subslot_valid && r->tsc_valid && r->body[0] == 0x80u &&
           r->body[1] == r->bsic &&
           (fn = ((uint32_t)r->body[3] << 16) | ((uint32_t)r->body[4] << 8) |
                 r->body[5]) == r->fn &&
           (arfcn = ((uint32_t)r->body[6] << 8) | r->body[7]) == r->arfcn &&
           ua[0] == 0x01u && ua[1] == 0x73u && ua[2] == 0x41u &&
           fill_tail(ua, 19u);
}

int gsm_mo_sms_native_ua_join(GsmMoSmsAdapter *a)
{
    if (!a || !a->native_pending || !a->sapi0_sabm_seen ||
        !a->contention_ua_seen || !native_tuple_match(a, &a->native_pending_report) ||
        a->native_pending_report.fn != a->contention_ua_delivery_fn ||
        memcmp(a->native_pending_report.body + 10u, a->contention_ua_l2,
               GSM_UA_L2_BYTES) != 0)
        return 0;
    a->native_ua_seen = 1u;
    a->cipher_token = 1u;
    return 1;
}

int gsm_mo_sms_adapter_service_native(GsmMoSmsAdapter *a,
                                      const NativeD2mReport *r)
{
    if (!a || !r || !a->armed || !r->sequence ||
        r->sequence <= a->native_last_sequence) return 0;
    /* Native D2M is also a monotonic observer stream.  Advance its cursor
     * before validating shape/tuple so rejected reports cannot be replayed. */
    a->native_last_sequence = r->sequence;
    if (a->native_ua_seen ||
        a->state > GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA)
        return 0;
    if (gsm_mo_sms_native_ua_join(a)) return 1;
    if (!native_shape(r)) return 0;
    if (a->assigned && !native_tuple_match(a,r)) return 0;
    if (a->native_pending && a->sapi0_sabm_seen && a->contention_ua_seen) {
        const int retained_exact =
            native_tuple_match(a, &a->native_pending_report) &&
            a->native_pending_report.fn == a->contention_ua_delivery_fn &&
            memcmp(a->native_pending_report.body + 10u, a->contention_ua_l2,
                   GSM_UA_L2_BYTES) == 0;
        const int incoming_exact = native_tuple_match(a, r) &&
            r->fn == a->contention_ua_delivery_fn &&
            memcmp(r->body + 10u, a->contention_ua_l2,
                   GSM_UA_L2_BYTES) == 0;
        if (retained_exact && !incoming_exact) return 0;
    }
    a->native_pending=1u;
    a->native_pending_sequence=r->sequence; a->native_pending_report=*r;
    (void)gsm_mo_sms_native_ua_join(a);
    return 1;
}

int gsm_mo_sms_adapter_service_from_native(GsmMoSmsAdapter *a,
                                           const NativeD2mReport *r)
{ return gsm_mo_sms_adapter_service_native(a,r); }
