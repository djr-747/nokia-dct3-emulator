#ifndef DCT3_DSP_BOOT_RADIO_HW_H
#define DCT3_DSP_BOOT_RADIO_HW_H

#include "machine/dsp_boot_radio.h"
#include "dsp/host/dsp_services.h"
#include "models/dsp54_model_contract.h"

void dsp_boot_radio_hw_synth(CobbaRfOwner *owner, Dsp54Rom6RxEffect effect);
void dsp_boot_radio_hw_xcch_tx(CobbaRfOwner *owner, const DspBootRadioAction *action,
                               const DspRfObservers *observers, unsigned version);
bool dsp_boot_radio_hw_read(CobbaRfOwner *owner, const DspBootRadioAction *action, bool verify,
                           uint16_t samples[DSP_BOOT_RX_WORDS], bool *first_is_q,
                           uint64_t *first_live_qs);
void dsp_boot_radio_hw_traffic_arm(CobbaRfOwner *owner);
bool dsp_boot_radio_hw_traffic_read(CobbaRfOwner *owner, const DspBootRadioAction *action,
                                   Dsp54RfTopology topology, uint16_t samples[DSP_BOOT_RX_WORDS]);

#endif
