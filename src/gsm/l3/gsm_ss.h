#ifndef GSM_SS_H
#define GSM_SS_H

#include <stdint.h>

/* GSM 04.80/82/83. The local switch provisions the basic services it
 * can terminate. A zero-initialized subscriber has every option off. */
enum {
    GSM_SS_SPEECH,
    GSM_SS_FAX,
    GSM_SS_ASYNC,
    GSM_SS_GROUPS
};
enum {
    GSM_SS_ALWAYS,
    GSM_SS_BUSY,
    GSM_SS_NO_REPLY,
    GSM_SS_UNREACHABLE,
    GSM_SS_CONDITIONS
};

typedef struct {
    uint8_t active;
    uint8_t seconds;
    uint8_t length;
    uint8_t number[9]; /* ISDN address, including type and numbering plan */
} GsmSsForward;

typedef struct {
    GsmSsForward forward[GSM_SS_CONDITIONS][GSM_SS_GROUPS];
    uint8_t waiting; /* one bit per basic service group */
} GsmSsSubscriber;

typedef struct {
    GsmSsSubscriber subscriber;
    uint8_t operation;
    uint8_t service;
    uint8_t error;
    uint8_t length;
    uint8_t l3[128];
} GsmSsResult;

/* Parse one mobile-originated REGISTER. Success produces a RELEASE
 * COMPLETE (possibly Return Error or Reject), never mutates current.
 * A malformed envelope has no trustworthy transaction and returns 0. */
int gsm_ss_register(const GsmSsSubscriber *current, const uint8_t *l3,
                    unsigned length, GsmSsResult *result);

/* Resolve a mobile-terminated call. Unconditional forwarding takes
 * precedence. Pass GSM_SS_ALWAYS for the initial pre-paging decision.
 * The returned address is a dial string, or empty when not diverted. */
int gsm_ss_destination(const GsmSsSubscriber *subscriber, unsigned group,
                       unsigned condition, char number[18]);

#endif
