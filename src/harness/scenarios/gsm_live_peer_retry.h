#ifndef MAD2_GSM_LIVE_PEER_RETRY_H
#define MAD2_GSM_LIVE_PEER_RETRY_H

struct GsmLivePeer;

/* Admit one fresh MT page only after the current assignment/native channel
 * has observed a real teardown and the serving contract is quiescent. */
int gsm_live_peer_retry_mt_call_page(struct GsmLivePeer *peer);
int gsm_live_peer_retry_mt_sms_page(struct GsmLivePeer *peer);
int gsm_live_peer_retry_mt_sms_page_if_available(struct GsmLivePeer *peer);
void gsm_live_peer_prepare_mt_sms_retry(struct GsmLivePeer *peer);
/* The MO transaction has already observed its dedicated teardown before the
 * loopback MT adapter is created; retain that handoff as the retry floor. */
void gsm_live_peer_prepare_mt_sms_loopback_retry(struct GsmLivePeer *peer);
void gsm_live_peer_prepare_mt_sms_request(struct GsmLivePeer *peer,
                                          int loopback);

#endif
