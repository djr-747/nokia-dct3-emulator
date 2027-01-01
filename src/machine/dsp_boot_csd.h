#ifndef DCT3_DSP_BOOT_CSD_H
#define DCT3_DSP_BOOT_CSD_H

#include "host/rlp.h"
#include "gsm/l1/gsm_ul.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { DSP_BOOT_CSD_RECORD_BYTES = 2u + RLP_AIR_FRAME_BYTES };

typedef struct DspBootCsdRx {
    GsmTchF96Rx diagonal;
    uint64_t air_frame;
    uint64_t first_ordinal;
    uint64_t captured_rtc;
    uint8_t channel;
    uint8_t record[DSP_BOOT_CSD_RECORD_BYTES];
} DspBootCsdRx;

typedef struct DspBootCsdTx {
    GsmTchF96Tx diagonal;
    uint64_t group;
    uint64_t stage;
    uint64_t wave;
    uint8_t edge;
    uint8_t group_valid;
    uint8_t queued;
    uint8_t next[GSM_TCH_F96_INFO_BITS];
    uint8_t bursts[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS];
} DspBootCsdTx;

bool dsp_boot_csd_queue_uplink(DspBootCsdTx *tx, uint8_t channel, bool transparent,
                               const uint8_t *record, size_t length);
bool dsp_boot_csd_uplink_burst(DspBootCsdTx *tx, uint64_t air_frame,
                              uint8_t bits[GSM_TCH_F96_BURST_BITS]);

static inline bool dsp_boot_csd_channel(uint8_t logical)
{
    return (logical & 0xf8u) == 0xd8u;
}

bool dsp_boot_csd_receive(DspBootCsdRx *rx, uint8_t channel, bool transparent, uint32_t frame,
                          const int8_t *samples, uint8_t steal_mask, uint64_t rtc);
bool dsp_boot_csd_encode_uplink(uint8_t channel, bool transparent, const uint8_t *record,
                               size_t length, uint8_t bits[RLP_AIR_FRAME_BITS]);
void dsp_boot_csd_decode_downlink(uint8_t channel, bool transparent,
                                  const uint8_t bits[RLP_AIR_FRAME_BITS],
                                  uint8_t record[DSP_BOOT_CSD_RECORD_BYTES]);

#endif
