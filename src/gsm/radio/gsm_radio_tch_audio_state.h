#ifndef GSM_RADIO_TCH_AUDIO_STATE_H
#define GSM_RADIO_TCH_AUDIO_STATE_H

#include <stdint.h>

/* These aggregate forward declarations belong beside the per-radio state so
 * consumers can embed it without reopening the aggregate definition. */
typedef struct CobbaRadio CobbaRadio;
typedef struct CobbaObserverState CobbaObserverState;

/* Per-radio live-peer TCH policy.  These fields are transient host state and
 * are omitted from the explicit RF snapshot field list. */
typedef struct GsmRadioTchAudioState {
    uint64_t echo_seq;
    const uint8_t *fish_frames;
    uint32_t fish_frame_count;
    uint32_t ready_group;
    uint8_t bound;
    uint8_t mode;
    uint8_t connected;
    uint8_t ready;
} GsmRadioTchAudioState;

#endif /* GSM_RADIO_TCH_AUDIO_STATE_H */
