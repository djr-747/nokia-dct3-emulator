/* Pure stream-4 admission. The attached network owner journals semantic work;
 * callbacks neither hold machine pointers nor run on emulator/DSP threads. */
#ifndef GSM_LINK_AGENT_SMS_H
#define GSM_LINK_AGENT_SMS_H
#include "net/gsm_link_wire.h"
struct GsmLinkAgent;
typedef struct GsmLinkAgentSmsSink {
    void *ctx;
    int (*ready)(void *);
    /* 1 = retained by owner, 0 = backpressure, -1 = invalid/unsupported.
     * Returning 0 must have no externally visible side effects. */
    int (*receive)(void *,const GsmLinkWireMsg *);
} GsmLinkAgentSmsSink;

typedef struct GsmLinkAgentSmsStream {
    uint8_t in[GSM_LINK_WIRE_MAX_RECORD+4u],out[GSM_LINK_WIRE_MAX_RECORD+4u];
    unsigned in_len,out_len;
} GsmLinkAgentSmsStream;

unsigned gsm_link_agent_sms_capacity(const struct GsmLinkAgent *);
int gsm_link_agent_sms_inject(struct GsmLinkAgent *,const uint8_t *,unsigned);
int gsm_link_agent_sms_send(struct GsmLinkAgent *,const GsmLinkWireMsg *);
/* Network-owner pump only: control/media have independent admission. */
void gsm_link_agent_sms_dispatch(struct GsmLinkAgent *);
void gsm_link_agent_sms_flush(struct GsmLinkAgent *);
unsigned gsm_link_agent_offered_capabilities(const struct GsmLinkAgent *);
#endif
