#ifndef GSM_CALL_TIMEOUT_H
#define GSM_CALL_TIMEOUT_H

/* Network-owned CC timer events (GSM 04.08 5.2.1.6, 5.4 and 11.3).
 * The adapter owns elapsed BTS time; pure protocol owns bytes and counters. */
typedef enum {
    GSM_CALL_TIMEOUT_CONNECT = 1,
    GSM_CALL_TIMEOUT_DISCONNECT,
    GSM_CALL_TIMEOUT_RELEASE_RETRY,
    GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED
} GsmCallTimeout;

#endif
