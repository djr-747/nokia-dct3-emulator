/* Native composition only: config/credentials, clock and pre-worker SMS bind. */
#ifndef DCT3_GSM_LINK_BOOTSTRAP_H
#define DCT3_GSM_LINK_BOOTSTRAP_H
#include "boot_trace_config.h"
#include "net/gsm_link_owner.h"
struct GsmLivePeer;
/* 1 enabled, 0 disabled, -1 malformed; error text never includes secrets. */
int boot_link_configure(const BootTraceConfig *, GsmLinkOwnerConfig *, const char **error);
/* Endpoint must already be bound, with no worker/producer running. */
int boot_link_bind_sms(struct GsmLivePeer *, const GsmLinkOwnerConfig *, const char **error);
/* Opt-in BTS protocol census only; caller must have joined the DSP owner. */
void boot_link_sms_report(const struct GsmLivePeer *);
#endif
