/* Process-local BTS SMS routes; excluded from machine snapshots. */
#ifndef GSM_LIVE_PEER_SMS_STATE_H
#define GSM_LIVE_PEER_SMS_STATE_H
#include "gsm/bts/gsm_link_sms_port.h"
#include "harness/scenarios/gsm_live_peer_sms.h"
typedef struct GsmLivePeerSmsMo {
    uint8_t routed, submitted, replied, decision, cause, have_ticket;
    uint8_t ticket[16];
    uint64_t epoch;
} GsmLivePeerSmsMo;
typedef struct GsmLivePeerSmsMt {
    GsmLinkSmsRecord request;
    uint8_t active, outcome_recorded, air_done_recorded;
    uint8_t outcome, cause;
} GsmLivePeerSmsMt;
typedef struct GsmLivePeerSmsState {
    GsmLivePeerSmsMo mo;
    GsmLivePeerSmsMt mt, last_mt;
    GsmLivePeerSmsReadMonotonic read_monotonic;
    void *clock_ctx;
    uint64_t clock_epoch;
    uint8_t mt_reference;
    /* Immutable terminal facts survive adapter rearm and voice calls while
     * the network owner is backpressured. Admission bounds this FIFO. */
    GsmLinkSmsRecord terminal[2];
    unsigned terminal_head, terminal_count;
    /* An MT record is retained until its owning procedure admits/defers it. */
    GsmLinkSmsRecord incoming;
    unsigned have_incoming;
    uint64_t stale, invalid;
} GsmLivePeerSmsState;
#endif
