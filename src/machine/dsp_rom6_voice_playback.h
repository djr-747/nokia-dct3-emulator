#ifndef DCT3_DSP_ROM6_VOICE_PLAYBACK_H
#define DCT3_DSP_ROM6_VOICE_PLAYBACK_H

#include "machine/dsp_rom6_voice_capture.h"
#include "../../third_party/gsm610/dct3_gsm_fr.h"

enum {
    DSP_ROM6_VOICE_MAX_SAMPLES = DSP_ROM6_VOICE_RECORDING_LIMIT * DSP_ROM6_VOICE_WINDOW_STEP,
    DSP_ROM6_VOICE_CODEC_PERIOD = 1625,
    DSP_ROM6_VOICE_SPEECH_WORDS = 17,
    DSP_ROM6_VOICE_CODEC_GAIN = 0x5c,
    DSP_ROM6_VOICE_HOST_FORMAT = 0x60,
    DSP_ROM6_VOICE_HOST_STATUS = 0x61,
    DSP_ROM6_VOICE_HOST_EVENT = 0x6f,
    DSP_ROM6_VOICE_HOST_FRAME = 0x126,
    DSP_ROM6_VOICE_BUFFER_FRAMES = 3,
};

typedef struct DspRom6VoicePlayback {
    uint64_t next_sample;
    uint16_t recorded_origin, recorded, start, length, cursor;
    int32_t filter_delay[4][2];
    GsmFrEncoder encoder;
    GsmFrDecoder decoder;
    int16_t frame[GSM_FR_PCM_SAMPLES];
    int16_t recording[DSP_ROM6_VOICE_MAX_SAMPLES];
} DspRom6VoicePlayback;

typedef struct DspRom6VoiceReplay {
    uint64_t request_due;
    uint32_t written;
    uint16_t frames[DSP_ROM6_VOICE_BUFFER_FRAMES][DSP_ROM6_VOICE_SPEECH_WORDS];
    uint8_t head, count, cadence;
    bool ended, from_recording;
} DspRom6VoiceReplay;

typedef struct DspRom6VoiceTransport {
    GsmFrEncoder encoder;
    uint64_t record_due;
    uint16_t exported;
    DspRom6VoiceReplay replay;
} DspRom6VoiceTransport;

void dsp_rom6_voice_pack_frame(const uint8_t frame[GSM_FR_FRAME_BYTES],
                               uint16_t words[DSP_ROM6_VOICE_SPEECH_WORDS]);
void dsp_rom6_voice_unpack_frame(const uint16_t words[DSP_ROM6_VOICE_SPEECH_WORDS],
                                 uint8_t frame[GSM_FR_FRAME_BYTES]);
void dsp_rom6_voice_record_edge(DspRom6VoiceTransport *transport,
                                const DspRom6VoicePlayback *playback, uint64_t rtc);
bool dsp_rom6_voice_export(DspRom6VoiceTransport *transport,
                           const DspRom6VoicePlayback *playback, uint16_t *shared, uint64_t rtc);
void dsp_rom6_voice_replay_open(DspRom6VoiceReplay *replay,
                                DspRom6VoicePlayback *playback, uint16_t *shared);
void dsp_rom6_voice_replay_write(DspRom6VoiceReplay *replay, unsigned index);
bool dsp_rom6_voice_replay_ready(const DspRom6VoiceReplay *replay, const uint16_t *shared);
bool dsp_rom6_voice_replay_service(DspRom6VoiceReplay *replay, uint16_t *shared,
                                   bool routed, uint64_t rtc);
void dsp_rom6_voice_playback_window(DspRom6VoicePlayback *playback, const uint8_t *reply);
void dsp_rom6_voice_playback_route(DspRom6VoicePlayback *playback,
                                   const DspRom6VoiceReplay *replay, bool enabled, uint64_t now);
uint16_t dsp_rom6_voice_playback_sample(DspRom6VoicePlayback *playback,
                                        DspRom6VoiceReplay *replay, int16_t gain);
bool dsp_rom6_voice_playback_valid(const DspRom6VoicePlayback *playback, const DspRom6VoiceReplay *replay);

#endif
