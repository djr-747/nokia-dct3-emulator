#ifndef GSM_LIVE_PEER_PCM_H
#define GSM_LIVE_PEER_PCM_H

#include <stdint.h>

#include "hw/mad2/mad2.h"

typedef int (*GsmLivePeerPcmInitFn)(void);
typedef int (*GsmLivePeerPcmSourceFn)(Mad2 *, int, int16_t *);

int gsm_live_peer_pcm_bts_tch_ready(Mad2 *machine);
void gsm_live_peer_pcm_sync_named_at(Mad2 *machine, int enabled, int *bound,
                                     GsmLivePeerPcmInitFn init,
                                     GsmLivePeerPcmSourceFn source,
                                     const char *label, uint64_t rtc_mono);
void gsm_live_peer_pcm_sync_named(Mad2 *machine, int enabled, int *bound,
                                  GsmLivePeerPcmInitFn init,
                                  GsmLivePeerPcmSourceFn source,
                                  const char *label);
void gsm_live_peer_pcm_sync(Mad2 *machine, int enabled, int *bound,
                            GsmLivePeerPcmInitFn init,
                            GsmLivePeerPcmSourceFn source);

#endif
