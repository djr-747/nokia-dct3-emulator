/* Typed BTS SMS service boundary. Called only on the peer execution owner. */
#ifndef GSM_LIVE_PEER_SMS_H
#define GSM_LIVE_PEER_SMS_H
#include <stddef.h>
#include <stdint.h>
struct GsmLivePeer;
struct GsmMtSmsConfig;
typedef int (*GsmLivePeerSmsReadMonotonic)(void *, uint64_t *);
/* Bind on the execution owner after endpoint/SMS-port binding, before the
 * network worker starts. The clock and routes are never serialized. */
int gsm_live_peer_sms_attach(struct GsmLivePeer *, GsmLivePeerSmsReadMonotonic,
    void *clock_ctx);
/* Preserve a validated SMSC TPDU (PID/DCS/SCTS/UDH), with no text conversion.
 * cfg supplies the local SMSC address and CP/RP identifiers. */
int gsm_live_peer_request_mt_sms_tpdu(struct GsmLivePeer *,
    const struct GsmMtSmsConfig *, const uint8_t *, size_t);
#endif
