#ifndef DCT3_GSM_FR_H
#define DCT3_GSM_FR_H

#include <stdbool.h>
#include <stdint.h>

enum { GSM_FR_PCM_SAMPLES = 160, GSM_FR_FRAME_BYTES = 33 };

/* Only the persistent fields of the fixed-point 06.10 decoder. A
 * zero-initialized instance starts a new stream. */
typedef struct GsmFrDecoder {
    int16_t residual[120];
    int16_t reflection[2][8];
    int16_t synthesis[9];
    int16_t deemphasis;
    uint16_t pitch;
    uint8_t reflection_bank;
} GsmFrDecoder;

typedef struct GsmFrEncoder {
    int16_t residual[120];
    int16_t analysis[8];
    int16_t reflection[2][8];
    int32_t dc_offset;
    int16_t last_input;
    int16_t preemphasis;
    uint8_t reflection_bank;
} GsmFrEncoder;

bool gsm_fr_decoder_valid(const GsmFrDecoder *decoder);
bool gsm_fr_decode(GsmFrDecoder *decoder,
                   const uint8_t frame[GSM_FR_FRAME_BYTES],
                   int16_t pcm[GSM_FR_PCM_SAMPLES]);
bool gsm_fr_encode(GsmFrEncoder *encoder,
                   const int16_t pcm[GSM_FR_PCM_SAMPLES],
                   uint8_t frame[GSM_FR_FRAME_BYTES]);

#endif
