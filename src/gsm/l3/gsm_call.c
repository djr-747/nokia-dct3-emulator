#include "gsm/l3/gsm_call.h"

#include <string.h>

static void record(GsmCall *c, GsmCallStage before, GsmCallEventType ev,
                   GsmCallStage after, GsmCallIntent intent, GsmCallReason why)
{
    GsmCallTrace *t;
    c->sequence++;
    if (c->trace_count < GSM_CALL_TRACE_MAX) {
        t = &c->trace[c->trace_count++];
    } else {
        memmove(c->trace, c->trace + 1,
                (GSM_CALL_TRACE_MAX - 1u) * sizeof c->trace[0]);
        t = &c->trace[GSM_CALL_TRACE_MAX - 1u];
    }
    t->sequence = c->sequence;
    t->before = before;
    t->after = after;
    t->event = ev;
    t->intent = intent;
    t->reason = why;
    c->stage = after;
    c->reason = why;
}

void gsm_call_init(GsmCall *call)
{
    if (!call) return;
    memset(call, 0, sizeof *call);
    call->stage = GSM_CALL_IDLE;
}

static int needs_payload(GsmCallEventType type)
{
    return type == GSM_CALL_EV_RACH_RECEIVED ||
           type == GSM_CALL_EV_PAGING_RESPONSE || type == GSM_CALL_EV_SETUP ||
           type == GSM_CALL_EV_ALERTING || type == GSM_CALL_EV_CONNECT_ACK;
}

GsmCallResult gsm_call_step(GsmCall *call, const GsmCallEvent *event,
                            GsmCallOutput *output)
{
    GsmCallStage before;
    GsmCallStage after;
    GsmCallIntent intent = GSM_CALL_INTENT_NONE;
    GsmCallReason why = GSM_CALL_REASON_NONE;
    int valid = 1;

    if (!call || !event || !output) return GSM_CALL_BAD_ARGUMENT;
    before = call->stage;
    after = before;
    if (event->type > GSM_CALL_EV_NETWORK_TIMEOUT) valid = 0;
    if (valid && event->type == GSM_CALL_EV_ARM && !event->payload_valid)
        why = GSM_CALL_REASON_UNVALIDATED_PAYLOAD, valid = 0;
    if (valid && needs_payload(event->type) && !event->payload_valid)
        why = GSM_CALL_REASON_UNVALIDATED_PAYLOAD, valid = 0;
    if (valid && event->type == GSM_CALL_EV_TCH_READY && !event->tch_ready)
        why = GSM_CALL_REASON_OUT_OF_ORDER, valid = 0;
    if (valid && event->type == GSM_CALL_EV_VOICE_READY &&
        (!event->native_voice_ready || !event->tch_ready))
        why = GSM_CALL_REASON_MISSING_NATIVE_VOICE, valid = 0;

    if (valid && !(event->type == GSM_CALL_EV_FAIL && before != GSM_CALL_IDLE)) {
        switch (before) {
        case GSM_CALL_IDLE:
            if (event->type == GSM_CALL_EV_ARM) {
                after = GSM_CALL_ARM_PAGE; intent = GSM_CALL_INTENT_ARM_PAGE;
            } else valid = 0;
            break;
        case GSM_CALL_ARM_PAGE:
            if (event->type == GSM_CALL_EV_PAGE_SENT) {
                after = GSM_CALL_PAGE_AIR; intent = GSM_CALL_INTENT_PAGE_AIR;
            } else valid = 0;
            break;
        case GSM_CALL_PAGE_AIR:
            if (event->type == GSM_CALL_EV_PAGE_AIR) {
                after = GSM_CALL_RACH_IA; intent = GSM_CALL_INTENT_ENABLE_RACH;
            } else if (event->type == GSM_CALL_EV_RACH_RECEIVED) {
                /* Permit adapters that report the air page and RACH in one
                 * clock step, while preserving the explicit RACH stage. */
                after = GSM_CALL_PAGING_RESPONSE;
                intent = GSM_CALL_INTENT_SEND_PAGING_RESPONSE;
            } else valid = 0;
            break;
        case GSM_CALL_RACH_IA:
            if (event->type == GSM_CALL_EV_RACH_RECEIVED) {
                after = GSM_CALL_PAGING_RESPONSE;
                intent = GSM_CALL_INTENT_SEND_PAGING_RESPONSE;
            } else valid = 0;
            break;
        case GSM_CALL_PAGING_RESPONSE:
            if (event->type == GSM_CALL_EV_PAGING_RESPONSE) {
                after = GSM_CALL_SETUP; intent = GSM_CALL_INTENT_SEND_SETUP;
            } else valid = 0;
            break;
        case GSM_CALL_SETUP:
            if (event->type == GSM_CALL_EV_SETUP) {
                after = GSM_CALL_ALERTING; intent = GSM_CALL_INTENT_ALERT;
            } else valid = 0;
            break;
        case GSM_CALL_ALERTING:
            if (event->type == GSM_CALL_EV_MENU_PRESS) {
                after = GSM_CALL_ACCEPT_WAIT; intent = GSM_CALL_INTENT_SEND_CONNECT;
            } else valid = 0;
            break;
        case GSM_CALL_ACCEPT_WAIT:
            if (event->type == GSM_CALL_EV_CONNECT_ACK) {
                after = GSM_CALL_CONNECT; intent = GSM_CALL_INTENT_ENABLE_TCH;
            } else valid = 0;
            break;
        case GSM_CALL_CONNECT:
            if (event->type == GSM_CALL_EV_TCH_READY) {
                after = GSM_CALL_TCH; intent = GSM_CALL_INTENT_NONE;
            } else valid = 0;
            break;
        case GSM_CALL_TCH:
            if (event->type == GSM_CALL_EV_VOICE_READY) {
                after = GSM_CALL_AUDIO_LOOP; intent = GSM_CALL_INTENT_AUDIO_TONE;
            } else if (event->type == GSM_CALL_EV_RELEASE) {
                after = GSM_CALL_RELEASE; intent = GSM_CALL_INTENT_RELEASE;
            } else valid = 0;
            break;
        case GSM_CALL_AUDIO_LOOP:
            if (event->type == GSM_CALL_EV_RELEASE) {
                after = GSM_CALL_RELEASE; intent = GSM_CALL_INTENT_RELEASE;
            } else valid = 0;
            break;
        case GSM_CALL_RELEASE:
            if (event->type == GSM_CALL_EV_RELEASE_COMPLETE ||
                event->type == GSM_CALL_EV_NETWORK_TIMEOUT) {
                after = GSM_CALL_IDLE; intent = GSM_CALL_INTENT_NONE;
            } else valid = 0;
            break;
        case GSM_CALL_FAILED:
            if (event->type == GSM_CALL_EV_RELEASE_COMPLETE ||
                event->type == GSM_CALL_EV_NETWORK_TIMEOUT) {
                after = GSM_CALL_IDLE; intent = GSM_CALL_INTENT_NONE;
            } else valid = 0;
            break;
        default: valid = 0; break;
        }
    }
    if (event->type == GSM_CALL_EV_FAIL && before != GSM_CALL_IDLE && valid) {
        after = GSM_CALL_FAILED; intent = GSM_CALL_INTENT_FAILED;
        why = GSM_CALL_REASON_REMOTE_FAILURE;
    } else if (!valid) {
        if (why == GSM_CALL_REASON_NONE) why = GSM_CALL_REASON_OUT_OF_ORDER;
        output->before = before; output->after = before;
        output->intent = GSM_CALL_INTENT_NONE; output->reason = why;
        record(call, before, event->type, before, GSM_CALL_INTENT_NONE, why);
        return GSM_CALL_REJECTED;
    }
    output->before = before; output->after = after;
    output->intent = intent; output->reason = why;
    record(call, before, event->type, after, intent, why);
    return GSM_CALL_OK;
}

const char *gsm_call_stage_name(GsmCallStage s)
{
    static const char *n[] = {"IDLE","ARM_PAGE","PAGE_AIR","RACH_IA",
        "PAGING_RESPONSE","SETUP","ALERTING","ACCEPT_WAIT","CONNECT",
        "TCH","AUDIO_LOOP","RELEASE","FAILED"};
    return (s >= GSM_CALL_IDLE && s <= GSM_CALL_FAILED) ? n[s] : "UNKNOWN";
}

const char *gsm_call_reason_name(GsmCallReason r)
{
    static const char *n[] = {"none","out-of-order","unvalidated-payload",
        "missing-native-voice","remote-failure"};
    return (r >= GSM_CALL_REASON_NONE && r <= GSM_CALL_REASON_REMOTE_FAILURE)
               ? n[r]
               : "unknown";
}
