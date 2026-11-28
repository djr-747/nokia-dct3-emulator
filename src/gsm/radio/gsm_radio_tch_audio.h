#ifndef GSM_RADIO_TCH_AUDIO_H
#define GSM_RADIO_TCH_AUDIO_H

/* Host/co-sim TCH audio policy.  The BTS owns the decoded uplink queue; this
 * small edge keeps the live-peer policy in each radio's transient state.
 * Echo reads a queued GSM-FR frame without consuming it, leaving the ordinary
 * observer drain as the sole queue owner. */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

enum {
    GSM_RADIO_TCH_AUDIO_FISH = 0,
    GSM_RADIO_TCH_AUDIO_ECHO = 1,
    /* Explicit network source mode: the queued network frame wins;
     * underrun, erasure, and no-data render the reviewed silence frame.
     * Fish/echo generation never runs in this mode, so packet loss can
     * neither replay fixture audio nor local echo. */
    GSM_RADIO_TCH_AUDIO_NET = 2
};

/* Bind one live peer to a radio instance.  The binding is transient and is
 * reset on each bind, so a warm reboot cannot retain an old audio mode or
 * decoded-frame sequence floor. */
int gsm_radio_tch_audio_bind(GsmBtsState *bts, CobbaRadio *radio);
int gsm_radio_tch_audio_set(GsmBtsState *bts, CobbaRadio *radio,
                            unsigned mode, int connected);
int gsm_radio_tch_audio_set_fish_source(CobbaRadio *radio,
                                        const uint8_t *frames,
                                        unsigned frame_count);
/* Legacy playlist reset hook.  Per-radio state is reset by bind/rebind. */
void gsm_radio_tch_audio_reset(void);
int gsm_radio_tch_audio_bound(const CobbaRadio *radio);
int gsm_radio_tch_audio_active(const CobbaRadio *radio);
unsigned gsm_radio_tch_audio_mode(const CobbaRadio *radio);

/* Source selection for one newly admitted four-traffic-burst group. */
int gsm_radio_tch_audio_fish_frame(const CobbaRadio *radio, uint32_t group,
                                   uint8_t codec[GSM_TCH_FS_CODEC_BYTES]);
int gsm_radio_tch_audio_echo_frame(GsmBtsState *bts, CobbaRadio *radio,
                                   uint8_t codec[GSM_TCH_FS_CODEC_BYTES]);
/* Accept a frame that the sole observer drain has already dequeued.  This is
 * the fallback path when TCH synthesis ran before that drain; it never pops
 * or mutates the BTS queue. The returned group is the next complete DL
 * group after the final UL burst, never the elapsed source group. */
int gsm_radio_tch_audio_echo_accept(CobbaRadio *radio,
                                    const GsmBtsTchFsUlFrame *frame,
                                    uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
                                    uint32_t *group);

/* The sampler must only emit the wave group selected by the current source.
 * This prevents an echo frame from being repeated when no new decoded
 * uplink frame was admitted for the next traffic group. */
void gsm_radio_tch_audio_mark_group(CobbaRadio *radio, uint32_t group);
int gsm_radio_tch_audio_group_ready(const CobbaRadio *radio, uint32_t group);

#endif /* GSM_RADIO_TCH_AUDIO_H */
