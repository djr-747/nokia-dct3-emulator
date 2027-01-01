/* Coordinator-private seams shared with SMS request/lifecycle handling. */
#ifndef GSM_LIVE_PEER_INTERNAL_H
#define GSM_LIVE_PEER_INTERNAL_H
#include "harness/scenarios/gsm_live_peer.h"
int gsm_live_peer_i_copy_number(char *, size_t, const char *);
void gsm_live_peer_i_sync_source_floor(GsmLivePeer *);
void gsm_live_peer_i_clear_active_tuple(GsmLivePeer *);
int gsm_live_peer_i_commit_adapter_tuple(GsmLivePeer *, uint32_t, uint32_t, uint32_t, uint64_t);
int gsm_live_peer_i_reset_mo_detectors(GsmLivePeer *);
int gsm_live_peer_i_ss_begin(GsmLivePeer *, const uint8_t *);
void gsm_live_peer_i_ss_finish(GsmLivePeer *);
void gsm_live_peer_i_peer_reason(GsmLivePeer *, GsmLivePeerReason);
int gsm_live_peer_i_arm_mt_sms(GsmLivePeer *, int);
int gsm_live_peer_i_start_mt_sms(GsmLivePeer *, int);
int gsm_live_peer_i_snapshot_mo_sms_loopback(GsmLivePeer *);
int gsm_live_peer_i_finish_mt_sms(GsmLivePeer *);
int gsm_live_peer_i_loopback_safe_idle(const GsmLivePeer *);
int gsm_live_peer_i_live_air_fn(GsmLivePeer *, uint32_t *);
int gsm_live_peer_i_sms_mo_begin(GsmLivePeer *);
void gsm_live_peer_i_sms_poll(GsmLivePeer *);
int gsm_live_peer_i_sms_mo_service(GsmLivePeer *);
void gsm_live_peer_i_sms_flush(GsmLivePeer *);
int gsm_live_peer_i_sms_terminal(GsmLivePeer *, const GsmLinkSmsRecord *);
int gsm_live_peer_i_sms_mt_incoming(GsmLivePeer *, const GsmLinkSmsRecord *);
void gsm_live_peer_i_sms_mt_poll(GsmLivePeer *);
void gsm_live_peer_i_sms_mt_ready(GsmLivePeer *);
int gsm_live_peer_i_sms_mt_finish(GsmLivePeer *);
int gsm_live_peer_i_sms_mt_yield_access(GsmLivePeer *);
#endif
