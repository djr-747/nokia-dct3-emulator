// GSM regular RACH bit codec (TS 05.02/05.03) — pure functions.

#include "gsm/l1/gsm_rach.h"

#include <limits.h>
#include <string.h>

const uint8_t gsm_rach_sync_sequence[GSM_RACH_SYNC_BITS] = {
    0,1,0,0,1,0,1,1,0,1,1,1,1,1,1,1,1,0,0,1,1,0,
    0,1,1,0,1,0,1,0,1,0,0,0,1,1,1,1,0,0,0,
};

/* The regular access burst starts with the eight-bit extended tail
 * 00111010.  These are physical burst bits, not reserved zero padding. */
static const uint8_t gsm_rach_extended_tail[GSM_RACH_EXT_TAIL_BITS] = {
    0,0,1,1,1,0,1,0,
};

/* G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4.  The four zero input
 * bits after the 14 information/parity bits are the K-1 flush bits which
 * expand 14 input bits to the 36-bit regular-RACH codeword. */
static void rach_conv_encode(const uint8_t input[GSM_RACH_CODE_INPUT_BITS],
                             uint8_t coded[GSM_RACH_CODE_BITS])
{
    unsigned state = 0;

    for (unsigned k = 0; k < GSM_RACH_CODE_INPUT_BITS; k++) {
        unsigned reg = ((state << 1) | (input[k] & 1u)) & 0x1Fu;
        coded[2u * k] = (uint8_t)(((reg >> 4) ^ (reg >> 3) ^ reg) & 1u);
        coded[2u * k + 1u] =
            (uint8_t)(((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u);
        state = reg & 0x0Fu;
    }
}

/* CRC-6: g(x) = x^6 + x^5 + x^3 + x^2 + x + 1,
 * polynomial 0x2f, initial 0, final XOR 0x3f.  The returned value is
 * serialized MSB-first, as required for the six parity bits. */
static uint8_t rach_crc6(uint8_t ra)
{
    unsigned crc = 0;

    for (unsigned i = 0; i < GSM_RACH_DATA_BITS; i++) {
        crc ^= ((unsigned)(ra >> i) & 1u) << 5;
        if (crc & 0x20u)
            crc = ((crc << 1) ^ 0x2Fu) & 0x3Fu;
        else
            crc = (crc << 1) & 0x3Fu;
    }

    return (uint8_t)(crc ^ 0x3Fu);
}

static void rach_data_bits(uint8_t ra, uint8_t bsic,
                           uint8_t input[GSM_RACH_CODE_INPUT_BITS])
{
    uint8_t crc = rach_crc6(ra);

    /* RACH RA octets are unpacked LSB-first.  CRC/parity is transmitted
     * MSB-first and is then XORed with BSIC MSB-first. */
    for (unsigned i = 0; i < GSM_RACH_DATA_BITS; i++)
        input[i] = (uint8_t)((ra >> i) & 1u);
    for (unsigned i = 0; i < GSM_RACH_CRC_BITS; i++) {
        unsigned bit = 5u - i;
        input[GSM_RACH_DATA_BITS + i] =
            (uint8_t)(((crc >> bit) ^ (bsic >> bit)) & 1u);
    }
    memset(input + GSM_RACH_DATA_BITS + GSM_RACH_CRC_BITS, 0,
           GSM_RACH_CODE_INPUT_BITS - GSM_RACH_DATA_BITS - GSM_RACH_CRC_BITS);
}

void gsm_rach_encode(uint8_t ra, uint8_t bsic,
                     uint8_t out_bits[GSM_RACH_BURST_BITS])
{
    uint8_t input[GSM_RACH_CODE_INPUT_BITS];

    if (!out_bits)
        return;

    memset(out_bits, 0, GSM_RACH_BURST_BITS);
    memcpy(out_bits, gsm_rach_extended_tail, GSM_RACH_EXT_TAIL_BITS);
    memcpy(out_bits + GSM_RACH_SYNC_OFFSET, gsm_rach_sync_sequence,
           GSM_RACH_SYNC_BITS);
    rach_data_bits(ra, (uint8_t)(bsic & 0x3Fu), input);
    rach_conv_encode(input, out_bits + GSM_RACH_CODE_OFFSET);
}

static unsigned abs_s8(int8_t value)
{
    int v = value;
    return (unsigned)(v < 0 ? -v : v);
}

/* Return zero when the TS0 correlator's one-third confidence threshold passes. */
static int rach_sync_check(const int8_t burst[GSM_RACH_BURST_BITS],
                           unsigned *sync_errors)
{
    int score = 0;
    unsigned energy = 0;
    unsigned errors = 0;

    for (unsigned i = 0; i < GSM_RACH_SYNC_BITS; i++) {
        int sample = burst[GSM_RACH_SYNC_OFFSET + i];
        unsigned expected = gsm_rach_sync_sequence[i];

        energy += abs_s8((int8_t)sample);
        score += expected ? -sample : sample;
        if ((sample < 0) != (int)expected)
            errors++;
    }

    if (sync_errors)
        *sync_errors = errors;
    if (energy == 0u || score * 3 < (int)energy)
        return GSM_RACH_DECODE_BAD_SYNC;
    return GSM_RACH_DECODE_OK;
}

/* Signed branch cost under the sbit convention: positive favours zero,
 * negative favours one.  A hard mismatch costs 127 when fed ±127. */
static unsigned rach_branch_cost(int8_t sample, unsigned expected)
{
    int value = sample;

    if (expected == 0u)
        return value < 0 ? (unsigned)-value : 0u;
    return value > 0 ? (unsigned)value : 0u;
}

/* Truncated K=5 Viterbi with known zero start and four zero flush inputs.
 * The code has only 18 trellis steps and 16 states, so a small stack-local
 * implementation is clearer and less error-prone than a generic dependency. */
static void rach_viterbi(const int8_t coded[GSM_RACH_CODE_BITS],
                         uint8_t decoded[GSM_RACH_CODE_INPUT_BITS],
                         unsigned *bit_errors)
{
    enum { STATES = 16, STEPS = GSM_RACH_CODE_INPUT_BITS };
    const unsigned inf = UINT_MAX / 4u;
    unsigned metric[STATES], next[STATES];
    uint8_t previous_state[STEPS][STATES];
    uint8_t previous_bit[STEPS][STATES];

    for (unsigned state = 0; state < STATES; state++)
        metric[state] = inf;
    metric[0] = 0;

    for (unsigned step = 0; step < STEPS; step++) {
        for (unsigned state = 0; state < STATES; state++)
            next[state] = inf;

        for (unsigned state = 0; state < STATES; state++) {
            if (metric[state] == inf)
                continue;
            for (unsigned input = 0; input < 2; input++) {
                unsigned reg = (state << 1) | input;
                unsigned next_state = reg & 0x0Fu;
                unsigned out0 = ((reg >> 4) ^ (reg >> 3) ^ reg) & 1u;
                unsigned out1 =
                    ((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u;
                unsigned branch =
                    rach_branch_cost(coded[2u * step], out0) +
                    rach_branch_cost(coded[2u * step + 1u], out1);
                unsigned candidate = metric[state] + branch;

                if (candidate < next[next_state]) {
                    next[next_state] = candidate;
                    previous_state[step][next_state] = (uint8_t)state;
                    previous_bit[step][next_state] = (uint8_t)input;
                }
            }
        }

        for (unsigned state = 0; state < STATES; state++)
            metric[state] = next[state];
    }

    /* The flush bits force the final encoder state to zero. */
    unsigned state = 0;
    if (metric[state] == inf) {
        memset(decoded, 0, GSM_RACH_CODE_INPUT_BITS);
        if (bit_errors)
            *bit_errors = UINT_MAX;
        return;
    }

    for (unsigned step = STEPS; step-- > 0;) {
        decoded[step] = previous_bit[step][state];
        state = previous_state[step][state];
    }

    if (bit_errors) {
        unsigned errors = 0;
        for (unsigned step = 0; step < STEPS; step++) {
            unsigned reg = 0;
            /* Recreate the selected path's output for a hard error count. */
            for (unsigned k = 0; k <= step; k++)
                reg = ((reg << 1) | decoded[k]) & 0x1Fu;
            unsigned out0 = ((reg >> 4) ^ (reg >> 3) ^ reg) & 1u;
            unsigned out1 =
                ((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u;
            if ((coded[2u * step] < 0) != (int)out0)
                errors++;
            if ((coded[2u * step + 1u] < 0) != (int)out1)
                errors++;
        }
        *bit_errors = errors;
    }
}

static int rach_crc_check(uint8_t decoded[GSM_RACH_CODE_INPUT_BITS],
                          uint8_t bsic, uint8_t *ra)
{
    uint8_t data = 0;
    uint8_t crc = 0;

    for (unsigned i = 0; i < GSM_RACH_DATA_BITS; i++)
        data |= (uint8_t)((decoded[i] & 1u) << i);

    /* Undo the BSIC whitening before checking the generated parity. */
    for (unsigned i = 0; i < GSM_RACH_CRC_BITS; i++) {
        unsigned bit = 5u - i;
        decoded[GSM_RACH_DATA_BITS + i] ^= (uint8_t)((bsic >> bit) & 1u);
        crc |= (uint8_t)((decoded[GSM_RACH_DATA_BITS + i] & 1u) << bit);
    }

    if (crc != rach_crc6(data))
        return GSM_RACH_DECODE_BAD_CRC;
    if (ra)
        *ra = data;
    return GSM_RACH_DECODE_OK;
}

int gsm_rach_decode_soft(const int8_t burst[GSM_RACH_BURST_BITS], uint8_t bsic,
                         uint8_t *ra, unsigned *sync_errors,
                         unsigned *bit_errors)
{
    uint8_t decoded[GSM_RACH_CODE_INPUT_BITS];
    int result;

    if (!burst || !ra)
        return GSM_RACH_DECODE_BAD_ARGUMENT;
    if (sync_errors)
        *sync_errors = 0;
    if (bit_errors)
        *bit_errors = 0;

    result = rach_sync_check(burst, sync_errors);
    if (result != GSM_RACH_DECODE_OK)
        return result;

    rach_viterbi(burst + GSM_RACH_CODE_OFFSET, decoded, bit_errors);
    return rach_crc_check(decoded, (uint8_t)(bsic & 0x3Fu), ra);
}

int gsm_rach_decode(const uint8_t burst[GSM_RACH_BURST_BITS], uint8_t bsic,
                    uint8_t *ra, unsigned *sync_errors, unsigned *bit_errors)
{
    int8_t soft[GSM_RACH_BURST_BITS];

    if (!burst || !ra)
        return GSM_RACH_DECODE_BAD_ARGUMENT;
    for (unsigned i = 0; i < GSM_RACH_BURST_BITS; i++)
        soft[i] = (burst[i] & 1u) ? -127 : 127;
    return gsm_rach_decode_soft(soft, bsic, ra, sync_errors, bit_errors);
}
