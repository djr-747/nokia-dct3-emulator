#include "gsm/l3/gsm_call.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static GsmCallEvent ev(GsmCallEventType type)
{
    GsmCallEvent e = { type, (const uint8_t *)"validated", 9, 1, 0, 0 };
    return e;
}

static void step(GsmCall *c, GsmCallEventType type, GsmCallIntent intent)
{
    GsmCallOutput out;
    GsmCallEvent e = ev(type);
    assert(gsm_call_step(c, &e, &out) == GSM_CALL_OK);
    assert(out.intent == intent);
}

static void test_incoming_call_requires_menu_and_voice_evidence(void)
{
    GsmCall c;
    GsmCallOutput out;
    GsmCallEvent e;
    gsm_call_init(&c);
    step(&c, GSM_CALL_EV_ARM, GSM_CALL_INTENT_ARM_PAGE);
    step(&c, GSM_CALL_EV_PAGE_SENT, GSM_CALL_INTENT_PAGE_AIR);
    step(&c, GSM_CALL_EV_PAGE_AIR, GSM_CALL_INTENT_ENABLE_RACH);
    step(&c, GSM_CALL_EV_RACH_RECEIVED, GSM_CALL_INTENT_SEND_PAGING_RESPONSE);
    step(&c, GSM_CALL_EV_PAGING_RESPONSE, GSM_CALL_INTENT_SEND_SETUP);
    step(&c, GSM_CALL_EV_SETUP, GSM_CALL_INTENT_ALERT);
    /* Alerting alone never answers; only the physical MENU event does. */
    e = ev(GSM_CALL_EV_CONNECT_ACK);
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_REJECTED);
    assert(c.stage == GSM_CALL_ALERTING);
    step(&c, GSM_CALL_EV_MENU_PRESS, GSM_CALL_INTENT_SEND_CONNECT);
    step(&c, GSM_CALL_EV_CONNECT_ACK, GSM_CALL_INTENT_ENABLE_TCH);
    e = ev(GSM_CALL_EV_TCH_READY); e.tch_ready = 1;
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_OK);
    assert(c.stage == GSM_CALL_TCH);
    e = ev(GSM_CALL_EV_VOICE_READY); e.native_voice_ready = 0; e.tch_ready = 1;
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_REJECTED);
    assert(c.stage == GSM_CALL_TCH);
    GsmCall silent = c;
    step(&silent, GSM_CALL_EV_RELEASE, GSM_CALL_INTENT_RELEASE);
    step(&silent, GSM_CALL_EV_RELEASE_COMPLETE, GSM_CALL_INTENT_NONE);
    assert(silent.stage == GSM_CALL_IDLE);
    e.native_voice_ready = 1;
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_OK);
    assert(c.stage == GSM_CALL_AUDIO_LOOP && out.intent == GSM_CALL_INTENT_AUDIO_TONE);
}

static void test_bad_payload_and_release_trace(void)
{
    GsmCall c; GsmCallOutput out; GsmCallEvent e;
    gsm_call_init(&c);
    e = ev(GSM_CALL_EV_ARM); e.payload_valid = 0;
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_REJECTED);
    assert(out.reason == GSM_CALL_REASON_UNVALIDATED_PAYLOAD && c.sequence == 1);
    step(&c, GSM_CALL_EV_ARM, GSM_CALL_INTENT_ARM_PAGE);
    e = ev(GSM_CALL_EV_FAIL);
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_OK);
    assert(c.stage == GSM_CALL_FAILED && out.intent == GSM_CALL_INTENT_FAILED);
    e = ev(GSM_CALL_EV_RELEASE_COMPLETE);
    assert(gsm_call_step(&c, &e, &out) == GSM_CALL_OK && c.stage == GSM_CALL_IDLE);
}

static void test_enum_name_boundaries(void)
{
    assert(strcmp(gsm_call_stage_name((GsmCallStage)-1), "UNKNOWN") == 0);
    assert(strcmp(gsm_call_stage_name((GsmCallStage)(GSM_CALL_FAILED + 1)),
                  "UNKNOWN") == 0);
    assert(strcmp(gsm_call_reason_name((GsmCallReason)-1), "unknown") == 0);
    assert(strcmp(gsm_call_reason_name(
                     (GsmCallReason)(GSM_CALL_REASON_REMOTE_FAILURE + 1)),
                  "unknown") == 0);
}

int main(void)
{
    test_incoming_call_requires_menu_and_voice_evidence();
    test_bad_payload_and_release_trace();
    test_enum_name_boundaries();
    puts("gsm_call: incoming-call FSM PASS");
    return 0;
}
