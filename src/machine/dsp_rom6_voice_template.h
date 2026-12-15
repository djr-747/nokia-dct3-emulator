#ifndef DCT3_DSP_ROM6_VOICE_TEMPLATE_H
#define DCT3_DSP_ROM6_VOICE_TEMPLATE_H

#include "machine/dsp_rom6_voice_capture.h"

enum {
    DSP_ROM6_VOICE_TEMPLATE_HPI = 0x1f0,
    DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS = 13,
    DSP_ROM6_VOICE_TEMPLATE_GROUPS = 25,
    DSP_ROM6_VOICE_TEMPLATE_REPLY = 14,
    DSP_ROM6_VOICE_RECOGNITION_SLOTS = 10,
    DSP_ROM6_VOICE_RECOGNITION_PATH = 176,
    DSP_ROM6_VOICE_RECOGNITION_REPLY = 22,
    DSP_ROM6_VOICE_RECOGNITION_WORDS = DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS * DSP_ROM6_VOICE_TEMPLATE_GROUPS + 1
};

typedef struct DspRom6VoiceTemplate {
    uint16_t words[DSP_ROM6_VOICE_TEMPLATE_GROUPS * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS];
    uint16_t header, checksum;
    uint8_t groups, published;
} DspRom6VoiceTemplate;

typedef struct DspRom6VoiceRecognition {
    uint16_t primary_count, secondary_count, transfer_count;
    uint16_t parameters[2];
    uint16_t descriptors[DSP_ROM6_VOICE_RECOGNITION_SLOTS];
} DspRom6VoiceRecognition;

typedef struct DspRom6VoiceBanks {
    uint64_t next_import;
    uint16_t checksum_ok;
    uint8_t imported;
    uint16_t words[DSP_ROM6_VOICE_RECOGNITION_SLOTS][DSP_ROM6_VOICE_RECOGNITION_WORDS];
} DspRom6VoiceBanks;

typedef struct DspRom6VoiceScoring {
    int16_t paths[DSP_ROM6_VOICE_RECOGNITION_SLOTS][DSP_ROM6_VOICE_RECOGNITION_PATH];
    int16_t background, minimum;
    uint16_t frames;
} DspRom6VoiceScoring;

bool dsp_rom6_voice_recognition_setup(DspRom6VoiceRecognition *recognition,
                                      DspRom6VoiceRecording *recording, uint16_t *shared);
bool dsp_rom6_voice_recognition_valid(const DspRom6VoiceRecognition *recognition);
void dsp_rom6_voice_banks_open(DspRom6VoiceBanks *banks, uint16_t *shared);
bool dsp_rom6_voice_bank_ready(const DspRom6VoiceBanks *banks, const uint16_t *shared);
void dsp_rom6_voice_banks_service(DspRom6VoiceBanks *banks, const DspRom6VoiceRecognition *setup,
                                  uint16_t *shared, bool microphone, uint64_t rtc);
void dsp_rom6_voice_score(DspRom6VoiceScoring *scoring, const DspRom6VoiceRecognition *setup,
                         const DspRom6VoiceBanks *banks, const DspRom6VoiceRecording *recording);
bool dsp_rom6_voice_recognition_reply(const DspRom6VoiceScoring *scoring,
                                     const DspRom6VoiceRecognition *setup,
                                     const DspRom6VoiceRecording *recording,
                                     uint8_t reply[DSP_ROM6_VOICE_RECOGNITION_REPLY]);
bool dsp_rom6_voice_prepare_template(const DspRom6VoiceRecording *recording,
    DspRom6VoiceTemplate *result, uint8_t reply[DSP_ROM6_VOICE_TEMPLATE_REPLY]);
bool dsp_rom6_voice_begin_template(DspRom6VoiceRecording *recording,
    DspRom6VoiceTemplate *result, uint16_t *shared, uint8_t reply[DSP_ROM6_VOICE_TEMPLATE_REPLY]);
bool dsp_rom6_voice_publish_group(DspRom6VoiceTemplate *result, uint16_t *shared);

#endif
