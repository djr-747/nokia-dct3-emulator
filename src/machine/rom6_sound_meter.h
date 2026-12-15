#ifndef DCT3_ROM6_SOUND_METER_H
#define DCT3_ROM6_SOUND_METER_H

#include <stdint.h>

typedef struct {
    int32_t feedback;
    int32_t dc;
    int16_t previous_sample;
    int16_t previous_adc;
} DspRom6SoundMeterFilter;

typedef struct {
    uint64_t sum_squares;
    uint32_t samples;
} DspRom6SoundMeterPower;

int16_t dsp_rom6_sound_meter_remove_dc(DspRom6SoundMeterFilter *filter, int16_t adc);
int16_t dsp_rom6_sound_meter_filter(DspRom6SoundMeterFilter *filter, int16_t sample);
void dsp_rom6_sound_meter_add(DspRom6SoundMeterPower *window, int16_t filtered);
uint8_t dsp_rom6_sound_meter_finish(DspRom6SoundMeterPower *window);

#endif
