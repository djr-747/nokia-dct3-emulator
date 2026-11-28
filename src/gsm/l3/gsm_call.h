#ifndef MAD2_GSM_CALL_H
#define MAD2_GSM_CALL_H

#include <stddef.h>
#include <stdint.h>

/* Pure call-control model.  Radio timing, message encoding and firmware/UI
 * effects are supplied by the adapter; this module only consumes evidence. */
typedef enum {
    GSM_CALL_IDLE = 0,
    GSM_CALL_ARM_PAGE,
    GSM_CALL_PAGE_AIR,
    GSM_CALL_RACH_IA,
    GSM_CALL_PAGING_RESPONSE,
    GSM_CALL_SETUP,
    GSM_CALL_ALERTING,
    GSM_CALL_ACCEPT_WAIT,
    GSM_CALL_CONNECT,
    GSM_CALL_TCH,
    GSM_CALL_AUDIO_LOOP,
    GSM_CALL_RELEASE,
    GSM_CALL_FAILED
} GsmCallStage;

typedef enum {
    GSM_CALL_EV_ARM = 0,       /* validated externally-provisioned call data */
    GSM_CALL_EV_PAGE_SENT,
    GSM_CALL_EV_PAGE_AIR,
    GSM_CALL_EV_RACH_RECEIVED,
    GSM_CALL_EV_PAGING_RESPONSE,
    GSM_CALL_EV_SETUP,
    GSM_CALL_EV_ALERTING,
    GSM_CALL_EV_MENU_PRESS,    /* physical acceptance; never implicit */
    GSM_CALL_EV_CONNECT_ACK,
    GSM_CALL_EV_TCH_READY,
    GSM_CALL_EV_VOICE_READY,
    GSM_CALL_EV_RELEASE,
    GSM_CALL_EV_RELEASE_COMPLETE,
    GSM_CALL_EV_FAIL,
    GSM_CALL_EV_NETWORK_TIMEOUT /* local network release, no mobile ACK */
} GsmCallEventType;

typedef enum {
    GSM_CALL_INTENT_NONE = 0,
    GSM_CALL_INTENT_ARM_PAGE,
    GSM_CALL_INTENT_PAGE_AIR,
    GSM_CALL_INTENT_ENABLE_RACH,
    GSM_CALL_INTENT_SEND_PAGING_RESPONSE,
    GSM_CALL_INTENT_SEND_SETUP,
    GSM_CALL_INTENT_ALERT,
    GSM_CALL_INTENT_SEND_CONNECT,
    GSM_CALL_INTENT_ENABLE_TCH,
    GSM_CALL_INTENT_AUDIO_TONE,
    GSM_CALL_INTENT_RELEASE,
    GSM_CALL_INTENT_FAILED
} GsmCallIntent;

typedef enum {
    GSM_CALL_OK = 0,
    GSM_CALL_REJECTED = -1,
    GSM_CALL_BAD_ARGUMENT = -2
} GsmCallResult;

typedef enum {
    GSM_CALL_REASON_NONE = 0,
    GSM_CALL_REASON_OUT_OF_ORDER,
    GSM_CALL_REASON_UNVALIDATED_PAYLOAD,
    GSM_CALL_REASON_MISSING_NATIVE_VOICE,
    GSM_CALL_REASON_REMOTE_FAILURE
} GsmCallReason;

typedef struct {
    GsmCallEventType type;
    const uint8_t *payload; /* opaque: adapter owns and validates protocol bytes */
    size_t payload_len;
    uint8_t payload_valid;
    uint8_t native_voice_ready;
    uint8_t tch_ready;
} GsmCallEvent;

typedef struct {
    uint32_t sequence;
    GsmCallStage before;
    GsmCallStage after;
    GsmCallEventType event;
    GsmCallIntent intent;
    GsmCallReason reason;
} GsmCallTrace;

#define GSM_CALL_TRACE_MAX 32u
typedef struct {
    GsmCallStage stage;
    GsmCallReason reason;
    uint32_t sequence;
    GsmCallTrace trace[GSM_CALL_TRACE_MAX];
    size_t trace_count;
} GsmCall;

typedef struct {
    GsmCallStage before;
    GsmCallStage after;
    GsmCallIntent intent;
    GsmCallReason reason;
} GsmCallOutput;

void gsm_call_init(GsmCall *call);
GsmCallResult gsm_call_step(GsmCall *call, const GsmCallEvent *event,
                            GsmCallOutput *output);
const char *gsm_call_stage_name(GsmCallStage stage);
const char *gsm_call_reason_name(GsmCallReason reason);

#endif
