#ifndef DCT3_ROM6_SOUND_METER_SESSION_H
#define DCT3_ROM6_SOUND_METER_SESSION_H

#include <stdbool.h>
#include <stdint.h>

#include "rom6_sound_meter.h"
#include "rom6_sound_meter_clock.h"

typedef struct {
    DspRom6SoundMeterPower block;
    DspRom6SoundMeterPower window;
    DspRom6SoundMeterFilter filter;
    uint64_t sample;
    uint64_t block_due;
    uint32_t block_power;
    uint32_t slot_phase;
    uint8_t pending_level;
} DspRom6SoundMeterSession;

enum {
    DSP_ROM6_SOUND_METER_BLOCK_SAMPLES = 160,
    DSP_ROM6_SOUND_METER_REPORT_BLOCKS = 20,
};

static inline uint64_t dsp_rom6_sound_meter_next_block(const DspRom6SoundMeterSession *session)
{
    if (session->pending_level &&
        session->window.samples == DSP_ROM6_SOUND_METER_REPORT_BLOCKS - 1u)
        return 0;
    return session->block_due;
}

bool dsp_rom6_sound_meter_begin(DspRom6SoundMeterSession *session,
                              uint64_t first_sample, uint64_t ack, uint64_t next_frame);
void dsp_rom6_sound_meter_stop(DspRom6SoundMeterSession *session);
bool dsp_rom6_sound_meter_sample(DspRom6SoundMeterSession *session,
                                  uint64_t rtc, bool present, uint16_t adc);
uint8_t dsp_rom6_sound_meter_consume_block(DspRom6SoundMeterSession *session);

#endif
