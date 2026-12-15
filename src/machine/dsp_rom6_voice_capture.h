#ifndef DCT3_DSP_ROM6_VOICE_CAPTURE_H
#define DCT3_DSP_ROM6_VOICE_CAPTURE_H

#include <stdbool.h>

#include "machine/dsp_rom6_voice_features.h"

enum {
    DSP_ROM6_VOICE_PCM_RING = 320,
    DSP_ROM6_VOICE_WINDOW_STEP = 80,
    DSP_ROM6_VOICE_FEATURE_RING = 256,
    DSP_ROM6_VOICE_TRAINING_PARAMETERS = 7,
    DSP_ROM6_VOICE_RECORDING_LIMIT = 400
};

/* Codec and analysis run on separate deadlines. The ADC queue keeps the
 * oldest unread sample available even when analysis straddles two frames.
 * Kept by value so a joined DSP snapshot can preserve an in-flight window. */
typedef struct DspRom6VoiceCapture {
    int16_t pcm[DSP_ROM6_VOICE_PCM_RING];
    int16_t window[DSP_ROM6_VOICE_WINDOW];
    int16_t previous_sample;
    uint16_t pcm_head, pcm_count;
    uint16_t feature_head, feature_count;
    uint8_t features[DSP_ROM6_VOICE_FEATURE_RING][DSP_ROM6_VOICE_FEATURES];
} DspRom6VoiceCapture;

typedef enum DspRom6VoicePhase {
    DSP_ROM6_VOICE_IDLE,
    DSP_ROM6_VOICE_ACK_PENDING,
    DSP_ROM6_VOICE_RECORDING,
    DSP_ROM6_VOICE_STOP_PENDING,
    DSP_ROM6_VOICE_CAPTURED,
    DSP_ROM6_VOICE_TEMPLATE_PENDING,
    DSP_ROM6_VOICE_TEMPLATE_READY,
    DSP_ROM6_VOICE_TRAINING_DONE,
    DSP_ROM6_VOICE_PLAYBACK,
    DSP_ROM6_VOICE_PLAYBACK_DONE,
    DSP_ROM6_VOICE_RECOGNITION_SETUP_PENDING,
    DSP_ROM6_VOICE_RECOGNITION_CONFIGURED,
    DSP_ROM6_VOICE_RECOGNITION_START_PENDING,
    DSP_ROM6_VOICE_RECOGNIZING,
    DSP_ROM6_VOICE_RECOGNITION_CAPTURED,
    DSP_ROM6_VOICE_RECOGNITION_RESULT,
    DSP_ROM6_VOICE_CANCELED
} DspRom6VoicePhase;

typedef struct DspRom6VoiceRecording {
    DspRom6VoiceCapture capture;
    uint64_t next_sample, completion_due;
    int32_t energy;
    int16_t energy_delay[2], previous_energy_sample;
    int16_t floor, peak, energy_history[4];
    uint16_t energy_word[DSP_ROM6_VOICE_FEATURE_RING];
    uint16_t parameters[DSP_ROM6_VOICE_TRAINING_PARAMETERS];
    uint16_t frames, quiet_frames;
    uint8_t crossings;
    DspRom6VoicePhase phase;
} DspRom6VoiceRecording;

bool dsp_rom6_voice_push(DspRom6VoiceCapture *capture, uint16_t adc_word);
/* Analyze the next 80 queued ADC words. Returns false if a frame is incomplete. */
bool dsp_rom6_voice_analyze(DspRom6VoiceCapture *capture);
bool dsp_rom6_voice_capture_valid(const DspRom6VoiceCapture *capture);
bool dsp_rom6_voice_setup(DspRom6VoiceRecording *recording, uint16_t *shared);
bool dsp_rom6_voice_recognition_start(DspRom6VoiceRecording *recording, uint16_t *shared);
bool dsp_rom6_voice_control(DspRom6VoiceRecording *recording, uint16_t *shared);
void dsp_rom6_voice_route(DspRom6VoiceRecording *recording, bool microphone, uint64_t now);
void dsp_rom6_voice_input(DspRom6VoiceRecording *recording, uint16_t adc_word);
bool dsp_rom6_voice_recording_valid(const DspRom6VoiceRecording *recording);

#endif
