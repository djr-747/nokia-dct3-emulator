/* SMS-only typed SPSC channels. Control/media cannot queue behind SMS I/O.
 * This live port stays outside snapshots. Binding/reset requires quiescence;
 * its nonce/epoch are host composition inputs, never handset observations. */
#ifndef GSM_LINK_SMS_PORT_H
#define GSM_LINK_SMS_PORT_H
#include <stdint.h>
#define GSM_LINK_SMS_QUEUE 8u
#define GSM_LINK_SMS_TPDU_MAX 320u

typedef enum GsmLinkSmsKind {
    GSM_LINK_SMS_MO_SUBMIT=1,
    GSM_LINK_SMS_MO_ACCEPTED,
    GSM_LINK_SMS_MO_REJECTED,
    GSM_LINK_SMS_MO_UNCERTAIN,
    GSM_LINK_SMS_MO_AIR_DONE,
    GSM_LINK_SMS_MO_CANCELLED,
    GSM_LINK_SMS_MT_DELIVER,
    GSM_LINK_SMS_MT_HANDSET_ACKED,
    GSM_LINK_SMS_MT_FAILED,
    GSM_LINK_SMS_MT_DEFERRED,
    GSM_LINK_SMS_MT_UNCERTAIN,
    GSM_LINK_SMS_MT_AIR_DONE,
    GSM_LINK_SMS_MO_MEMORY_AVAILABLE
} GsmLinkSmsKind;

typedef struct GsmLinkSmsRecord {
    uint8_t kind, rp_cause;
    uint8_t id[16]; /* MO local ticket or MT server message identity. */
    /* MT delivery attempt, echoed by every BTS outcome. The same message ID
     * can have later attempts; an old radio result cannot complete a new one.
     * MO records leave this zero. Zero itself is a valid MT opaque ID. */
    uint8_t attempt[16];
    uint64_t machine_epoch;
    /* Native host-monotonic expiry, checked on the BTS execution owner before
     * starting the adapter and before its first payload TX. The worker derives
     * a conservative deadline from the server-relative remaining budget. */
    uint64_t deadline_mono_ms;
    uint16_t tpdu_len;
    /* SUBMIT/DELIVER TPDU, or exactly the decoded two-byte RP-SMMA for
     * MO_MEMORY_AVAILABLE. This operation never invents an SMS payload. */
    uint8_t tpdu[GSM_LINK_SMS_TPDU_MAX];
} GsmLinkSmsRecord;

typedef struct GsmLinkSmsQueue {
    uint64_t write, read;
    GsmLinkSmsRecord records[GSM_LINK_SMS_QUEUE];
} GsmLinkSmsQueue;

typedef struct GsmLinkSmsPort {
    uint8_t enabled;
    uint8_t mt_ready; /* BTS-owned procedure admission, not private handset state. */
    uint8_t binding_nonce[16];
    uint64_t machine_epoch;
    /* Ticket sequence is owned only by the BTS producer. */
    uint64_t ticket_sequence;
    GsmLinkSmsQueue to_net, from_net;
} GsmLinkSmsPort;

void gsm_link_sms_port_bind(GsmLinkSmsPort *, uint64_t epoch, const uint8_t nonce[16]);
int gsm_link_sms_port_enabled(const GsmLinkSmsPort *);
/* BTS producer publishes protocol-owned eligibility at control boundaries.
 * The network owner does not fetch large payloads while this is false. */
void gsm_link_sms_set_mt_ready(GsmLinkSmsPort *, int ready);
int gsm_link_sms_mt_ready(const GsmLinkSmsPort *);
/* BTS producer: mint once per genuine MO transaction; reuse on reposts. */
int gsm_link_sms_ticket(GsmLinkSmsPort *, uint8_t out[16]);
int gsm_link_sms_send(GsmLinkSmsPort *, const GsmLinkSmsRecord *);
int gsm_link_sms_recv(GsmLinkSmsPort *, GsmLinkSmsRecord *);
/* Network consumer may peek and release only after semantic admission. */
int gsm_link_sms_take(GsmLinkSmsPort *, GsmLinkSmsRecord *);
int gsm_link_sms_peek(const GsmLinkSmsPort *, GsmLinkSmsRecord *);
int gsm_link_sms_consume(GsmLinkSmsPort *);
int gsm_link_sms_deliver(GsmLinkSmsPort *, const GsmLinkSmsRecord *);
unsigned gsm_link_sms_to_net_depth(const GsmLinkSmsPort *);
unsigned gsm_link_sms_from_net_depth(const GsmLinkSmsPort *);
#endif
