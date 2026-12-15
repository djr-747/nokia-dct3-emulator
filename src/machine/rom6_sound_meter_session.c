#include "rom6_sound_meter_session.h"

#include "hw/cobba/cobba_audio.h"

enum { SAMPLE_PERIOD_RTC = GSM_MCU_HZ / 8000 };

bool dsp_rom6_sound_meter_begin(DspRom6SoundMeterSession *session,
                              uint64_t first_sample, uint64_t ack, uint64_t next_frame)
{
    const uint32_t frame = DSP_ROM6_SOUND_METER_FRAME_RTC;
    if (session->sample || !first_sample || first_sample < ack ||
        first_sample - ack > SAMPLE_PERIOD_RTC ||
        next_frame <= ack || next_frame - ack > frame)
        return false;
    *session = (DspRom6SoundMeterSession){
        .sample = first_sample,
        .slot_phase = (next_frame % frame + DSP_ROM6_SOUND_METER_SLOT_RTC) % frame,
    };
    return true;
}

void dsp_rom6_sound_meter_stop(DspRom6SoundMeterSession *session)
{
    *session = (DspRom6SoundMeterSession){0};
}

bool dsp_rom6_sound_meter_sample(DspRom6SoundMeterSession *session,
                                 uint64_t rtc, bool present, uint16_t adc)
{
    if (!session->sample || rtc != session->sample)
        return false;

    /* The physical receiver delivers a zero code when the PCM source is absent. */
    const int16_t pcm = present ? cobba_audio_dac_sample(adc) : 0;
    const int16_t centered = dsp_rom6_sound_meter_remove_dc(&session->filter, pcm);
    const int16_t filtered = dsp_rom6_sound_meter_filter(&session->filter, centered);
    dsp_rom6_sound_meter_add(&session->block, filtered);

    if (session->block.samples == DSP_ROM6_SOUND_METER_BLOCK_SAMPLES) {
        session->block_power = (uint32_t)(session->block.sum_squares /
                                        DSP_ROM6_SOUND_METER_BLOCK_SAMPLES);
        session->block_due = dsp_rom6_sound_meter_slot(rtc, session->slot_phase);
        session->block = (DspRom6SoundMeterPower){0};
    }
    session->sample += SAMPLE_PERIOD_RTC;
    return true;
}

uint8_t dsp_rom6_sound_meter_consume_block(DspRom6SoundMeterSession *session)
{
    session->window.sum_squares += session->block_power;
    session->block_due = 0;
    session->block_power = 0;
    ++session->window.samples;
    if (session->window.samples == DSP_ROM6_SOUND_METER_REPORT_BLOCKS)
        return dsp_rom6_sound_meter_finish(&session->window);
    return 0;
}
