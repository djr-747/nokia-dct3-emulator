#ifndef COBBA_CAPTURE_INTERNAL_H
#define COBBA_CAPTURE_INTERNAL_H

#include "mad2/cobba.h"

/* Carrier amplitude before gain and receiver noise at the ADC. */
uint16_t rf_amp_for_dbm(const CobbaObserverState *obs, int dbm);
int16_t rf_noise_adc_sample(const CobbaHandset *handset, const CobbaObserverState *obs,
                            int16_t word);

/* Convert a selected burst word without advancing the receiver. */
int16_t rf_burst_adc_sample(const CobbaRadio *radio, const CobbaHandset *handset,
                            const CobbaObserverState *obs, int16_t word, uint16_t amplitude);

void rf_capture_block_transaction_reset(CobbaRadio *radio);
void rf_capture_pipeline_swap_previous(CobbaRadio *radio,
                                       CobbaHandset *handset);
uint64_t rf_capture_common_frame_advance(const CobbaRfState *rf,
                                         uint64_t air_now, unsigned words);
uint16_t rf_capture_render_word(CobbaRfOwner *owner, uint64_t source_qs,
                                uint16_t channel, char *lane);

#endif
