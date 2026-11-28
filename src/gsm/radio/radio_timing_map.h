#ifndef GSM_RADIO_TIMING_MAP_H
#define GSM_RADIO_TIMING_MAP_H

#include <stdint.h>

/* GSM radio timeline geometry shared by RF providers and the timing map. */
#define RF_SLOT_QS 625u
#define RF_GMSK_WAVE_QS 672u
#define RF_NORMAL_BURST_END_QS (56u + RF_GMSK_WAVE_QS)
#define RF_NORMAL_BURST_QS 592u

struct GsmBtsState;
struct CobbaRadio;
struct CobbaHandset;

typedef struct CobbaRfTimingMap {
    uint32_t bts_epoch, phase_qs, rpf;
    uint8_t bts_source, valid;
} CobbaRfTimingMap;

int cobba_rf_timing_map_current(const struct GsmBtsState *bts,
                                const struct CobbaRadio *radio, int bts_on,
                                uint32_t bts_phase_qs);
int cobba_rf_serving_timing_map_current(
    const struct GsmBtsState *bts, const struct CobbaRadio *radio,
    const struct CobbaHandset *handset, int bts_on, uint32_t bts_phase_qs,
    uint16_t sample_arfcn);

#endif
