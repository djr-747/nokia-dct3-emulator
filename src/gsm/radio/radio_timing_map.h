#ifndef GSM_RADIO_TIMING_MAP_H
#define GSM_RADIO_TIMING_MAP_H

#include <stdbool.h>
#include <stdint.h>

/* GSM radio timeline geometry shared by RF providers and the timing map. */
#define RF_SLOT_QS 625u
#define RF_GMSK_WAVE_QS 672u
#define RF_NORMAL_BURST_END_QS (56u + RF_GMSK_WAVE_QS)
#define RF_NORMAL_BURST_QS 592u

struct GsmBtsState;
struct CobbaRadio;
struct CobbaHandset;
struct CobbaObserverState;

typedef struct CobbaRfTimingMap {
    uint32_t bts_epoch, phase_qs, rpf;
    uint8_t bts_source, valid;
} CobbaRfTimingMap;

void cobba_rf_retune_begin(struct CobbaRadio *radio, uint16_t arfcn, bool measuring);
bool cobba_rf_retune_matches(const struct GsmBtsState *bts, const struct CobbaRadio *radio,
                             int bts_on, uint32_t phase_qs, uint16_t arfcn);

int cobba_rf_timing_map_current(const struct GsmBtsState *bts,
                                const struct CobbaRadio *radio, int bts_on,
                                uint32_t bts_phase_qs);
int cobba_rf_serving_timing_map_current(
    const struct GsmBtsState *bts, const struct CobbaRadio *radio,
    const struct CobbaHandset *handset, int bts_on, uint32_t bts_phase_qs,
    uint16_t sample_arfcn);

/* The caller owns a clean, initialized BTS clock and quiet TX/RX transport. */
bool rf_can_advance_quiet_frame(const struct GsmBtsState *bts, const struct CobbaRadio *radio,
                                int bts_locked, uint32_t phase_qs, uint64_t rtc);
void rf_advance_quiet_frame(struct GsmBtsState *bts, struct CobbaRadio *radio,
                            struct CobbaObserverState *obs, uint32_t phase_qs,
                            uint64_t *master_qs, uint64_t rtc);

#endif
