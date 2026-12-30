#ifndef DCT3_GSM_LIVE_PEER_WAIT_H
#define DCT3_GSM_LIVE_PEER_WAIT_H

#include <stdbool.h>
#include <stdint.h>

struct GsmLivePeer;

/* The execution owner checks these after a normal poll. The caller must
 * still fence P1, RF edges, queued input and any external link activity. */
bool gsm_live_peer_ready_poll_quiet(const struct GsmLivePeer *peer);
bool gsm_live_peer_voice_poll_stable(const struct GsmLivePeer *peer, bool link_polled);
/* Exclusive local MT deadline, or zero if service is due by through. */
uint64_t gsm_live_peer_mt_wait_until(const struct GsmLivePeer *peer, uint64_t through);
bool gsm_live_peer_mo_poll_quiet(const struct GsmLivePeer *peer, uint64_t through);
bool gsm_live_peer_sms_poll_quiet(const struct GsmLivePeer *peer, uint64_t through);
bool gsm_live_peer_waiting_for_sabm(const struct GsmLivePeer *peer);

#endif
