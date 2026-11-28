/* Native D2M telemetry only: no RF queue or protocol-state transition. */
#include "harness/scenarios/gsm_mt_sms_native.h"
#include "harness/scenarios/gsm_mt_sms_link.h"
#include <string.h>

static int native_tuple_match(const GsmMtSmsAdapter *a,
                              const NativeD2mReport *r)
{
    /* NOTE (W1): no native_config_epoch term. The handset-private op02 epoch
     * must not gate normal matching; staleness is enforced by BTS-side floors
     * (assignment_generation/config_epoch), report-sequence monotonicity, and
     * the exact FN + L2 UA body match below. */
    return a && r && r->assignment_generation == a->assignment_generation &&
           r->config_epoch == a->config_epoch &&
           r->arfcn == a->arfcn && r->bsic == a->bsic &&
           r->channel_type == a->channel_type && r->tn == a->tn &&
           r->subslot == a->subslot && r->tsc == a->tsc &&
           r->assignment_valid && r->config_valid &&
           r->arfcn_valid && r->bsic_valid && r->channel_type_valid &&
           r->tn_valid && r->subslot_valid && r->tsc_valid;
}

static int native_report_same_tuple(const NativeD2mReport *a,
                                    const NativeD2mReport *b)
{
    return a && b && a->assignment_generation == b->assignment_generation &&
           a->config_epoch == b->config_epoch &&
           a->arfcn == b->arfcn && a->bsic == b->bsic &&
           a->channel_type == b->channel_type && a->tn == b->tn &&
           a->subslot == b->subslot && a->tsc == b->tsc;
}

static int native_ua_shape(const NativeD2mReport *r)
{
    const uint8_t *ua;
    if (!r || !r->head_advanced || r->head_before == r->head_after ||
        r->op != 0x80u || r->len != 33u || !r->fn_valid ||
        r->fn >= GSM_UA_FN_MODULUS || r->body[0] != 0x80u)
        return 0;
    if (r->body[1] != r->bsic ||
        (((uint32_t)r->body[3] << 16) | ((uint32_t)r->body[4] << 8) |
         r->body[5]) != r->fn ||
        (((uint16_t)r->body[6] << 8) | r->body[7]) != r->arfcn)
        return 0;
    ua = r->body + 10u;
    return ua[0] == 0x01u && ua[1] == 0x73u && ua[2] == 0x41u &&
           gsm_mt_sms_link_fill_tail(ua, 19u);
}

int gsm_mt_sms_native_join_ready(const GsmMtSmsAdapter *a)
{
    return a && a->native_pending && a->paging_response_seen &&
           native_tuple_match(a, &a->native_pending_report) &&
           a->native_pending_report.fn == a->contention_ua_delivery_fn &&
           memcmp(a->native_pending_report.body + 10u, a->contention_ua_l2,
                  GSM_UA_L2_BYTES) == 0;
}

static int native_expected_candidate(const GsmMtSmsAdapter *a,
                                     const NativeD2mReport *r)
{
    return a && r && a->paging_response_seen && a->contention_ua_delivered &&
           native_tuple_match(a, r) &&
           r->fn == a->contention_ua_delivery_fn &&
           memcmp(r->body + 10u, a->contention_ua_l2,
                  GSM_UA_L2_BYTES) == 0;
}

int gsm_mt_sms_adapter_service_native(GsmMtSmsAdapter *a,
                                      const NativeD2mReport *r)
{
    if (!a || !r || !a->started || !r->sequence ||
        r->sequence <= a->native_last_sequence)
        return 0;
    a->native_last_sequence = r->sequence;
    if (!native_ua_shape(r) || !r->assignment_valid || !r->config_valid ||
        !r->arfcn_valid || !r->bsic_valid ||
        !r->channel_type_valid || !r->tn_valid || !r->subslot_valid ||
        !r->tsc_valid)
        return 0;
    if (a->assigned && !native_tuple_match(a, r))
        return 0;
    if (a->native_pending) {
        /* A report can precede the IA/assignment.  Once assigned, only a
         * structurally matching newer report may replace a stale/wrong-FN
         * candidate; before assignment compare the report's own frozen
         * tuple fields. */
        if (a->assigned && !native_tuple_match(a, r))
            return 0;
        if (!a->assigned &&
            !native_report_same_tuple(&a->native_pending_report, r))
            return 0;
        if (r->sequence <= a->native_pending_sequence)
            return 0;
        /* Once the P1 UA marker exposes the expected delivery FN/echo, a
         * correct retained candidate is authoritative; a later wrong-FN
         * report must not displace it.  Before that point, latest same-tuple
         * evidence remains the only available ordering signal. */
        if (native_expected_candidate(a, &a->native_pending_report) &&
            !native_expected_candidate(a, r))
            return 0;
    }
    a->native_pending = 1u;
    a->native_pending_sequence = r->sequence;
    a->native_pending_report = *r;
    if (a->paging_response_seen && a->contention_ua_delivered) {
        if (!gsm_mt_sms_native_join_ready(a)) {
            a->native_pending = 0u;
            return 0;
        }
    }
    return 1;
}

int gsm_mt_sms_adapter_service_from_native(GsmMtSmsAdapter *a,
                                           const NativeD2mReport *r)
{ return gsm_mt_sms_adapter_service_native(a, r); }
