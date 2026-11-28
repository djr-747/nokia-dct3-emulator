/* Host acoustic rendering of the separate ringer transducer, at 48 kHz.
 * The firmware's enable/divider remain the sole note/timing inputs. This
 * approximation is not a replacement for the PUP register device model. */
#ifndef DCT3_HOST_BUZZER_H
#define DCT3_HOST_BUZZER_H

#include <stdint.h>

enum { BUZZER_OUTPUT_HZ = 48000 };

typedef struct BuzzerVoice {
    uint32_t phase;
    uint32_t increment;
    uint16_t divider;
    uint16_t envelope;
    uint32_t tail;
    int32_t history[3][4];
} BuzzerVoice;

typedef struct BuzzerControl {
    uint64_t cycle;
    uint16_t divider;
    uint8_t enabled;
} BuzzerControl;

void buzzer_voice_reset(BuzzerVoice *voice);
int16_t buzzer_voice_sample(BuzzerVoice *voice, uint16_t divider, int enabled);

#endif
