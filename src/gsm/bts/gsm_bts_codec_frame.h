#ifndef GSM_BTS_CODEC_FRAME_H
#define GSM_BTS_CODEC_FRAME_H

#include <stdint.h>

/* Network-side codec-frame observer (refactor Phase 9.4n). Pure protocol
 * data: stdint-only, no hardware, DSP, environment, host-I/O, or global
 * dependencies. Relocated verbatim from the handset RF state so adapters
 * and tests speak the BTS-owned type; layout is field-identical.
 *
 * The DSP bridge reports each real vec20 frame-clock seam; the note is
 * recorded only while a current frozen BTS TCH/F assignment is active. Its
 * generation/configuration/native era and channel tuple bind the
 * observation. It carries no call state and is intentionally transient
 * across process/snapshot boundaries. */

typedef struct GsmBtsCodecFrame {
    uint64_t seq;
    uint64_t deadline;
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint16_t serial_rx_enabled;
} GsmBtsCodecFrame;

#endif /* GSM_BTS_CODEC_FRAME_H */
