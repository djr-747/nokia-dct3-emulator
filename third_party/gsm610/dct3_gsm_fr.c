#include "dct3_gsm_fr.h"

#include "gsm.h"
#include "private.h"
#include <string.h>

bool gsm_fr_decoder_valid(const GsmFrDecoder *decoder)
{
    return decoder->reflection_bank < 2 &&
           (!decoder->pitch || (decoder->pitch >= 40 && decoder->pitch <= 120));
}

bool gsm_fr_decode(GsmFrDecoder *decoder,
                   const uint8_t frame[GSM_FR_FRAME_BYTES],
                   int16_t pcm[GSM_FR_PCM_SAMPLES])
{
    struct gsm_state state = {0};
    uint8_t input[GSM_FR_FRAME_BYTES];
    if (!gsm_fr_decoder_valid(decoder))
        return false;
    state.nrp = decoder->pitch ? decoder->pitch : 40;
    state.j = decoder->reflection_bank;
    state.msr = decoder->deemphasis;
    memcpy(state.dp0, decoder->residual, sizeof decoder->residual);
    memcpy(state.LARpp, decoder->reflection, sizeof decoder->reflection);
    memcpy(state.v, decoder->synthesis, sizeof decoder->synthesis);
    memcpy(input, frame, sizeof input);
    if (gsm_decode(&state, input, pcm) != 0)
        return false;

    decoder->pitch = (uint16_t)state.nrp;
    decoder->reflection_bank = (uint8_t)state.j;
    decoder->deemphasis = state.msr;
    memcpy(decoder->residual, state.dp0, sizeof decoder->residual);
    memcpy(decoder->reflection, state.LARpp, sizeof decoder->reflection);
    memcpy(decoder->synthesis, state.v, sizeof decoder->synthesis);
    return true;
}

bool gsm_fr_encode(GsmFrEncoder *encoder,
                   const int16_t pcm[GSM_FR_PCM_SAMPLES],
                   uint8_t frame[GSM_FR_FRAME_BYTES])
{
    struct gsm_state state = {0};
    int16_t input[GSM_FR_PCM_SAMPLES];
    if (encoder->reflection_bank >= 2)
        return false;
    state.j = encoder->reflection_bank;
    state.L_z2 = encoder->dc_offset;
    state.z1 = encoder->last_input;
    state.mp = encoder->preemphasis;
    memcpy(state.dp0, encoder->residual, sizeof encoder->residual);
    memcpy(state.u, encoder->analysis, sizeof encoder->analysis);
    memcpy(state.LARpp, encoder->reflection, sizeof encoder->reflection);
    memcpy(input, pcm, sizeof input);
    gsm_encode(&state, input, frame);

    encoder->reflection_bank = (uint8_t)state.j;
    encoder->dc_offset = (int32_t)state.L_z2;
    encoder->last_input = state.z1;
    encoder->preemphasis = (int16_t)state.mp;
    memcpy(encoder->residual, state.dp0, sizeof encoder->residual);
    memcpy(encoder->analysis, state.u, sizeof encoder->analysis);
    memcpy(encoder->reflection, state.LARpp, sizeof encoder->reflection);
    return true;
}
