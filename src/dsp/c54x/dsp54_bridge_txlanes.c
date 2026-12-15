/* dsp54_bridge_txlanes: P39 partial-transaction state machine and the
 * narrow test API for the TX-lane seam (dsp54 refactor Unit 4).  Extracted
 * verbatim from mad2_dsp_c54x.c; the lane collector remains in cobba.c. */
#include "dsp54_bridge_txlanes.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "mad2/cobba.h"
#include "dct3_dsp54.h"
#include "gsm/l1/gsm_dl.h"

/* Common p3C/p39 block-code contract.  Keeping the transaction state machine
 * here (rather than duplicating its arithmetic in a test oracle) lets the
 * focused transport test include the transaction model without pulling in
 * the full MCU/DSP bridge. The normal build binds the commit callback to the
 * TX-lane collector: low-DARAM lane visibility is the explicit unresolved
 * exception retained until MAD2 documentation or hardware evidence disproves
 * HPI/peripheral sharing. */
void cobba_p39_reset_state(CobbaP39State *state)
{
    void (*block_commit_cb)(void *opaque) = state->block_commit_cb;
    void *block_commit_opaque = state->block_commit_opaque;
    memset(state, 0, sizeof *state);
    state->block_commit_cb = block_commit_cb;
    state->block_commit_opaque = block_commit_opaque;
}

/* FIRE parity: 40-bit LFSR as a masked uint64 (bit i = old reg[i]);
 * verified bit-exact against the former 40-byte shift-register form. */
#define FIRE_POLY40 ((1ull << 26) | (1ull << 23) | (1ull << 17) | \
                     (1ull << 3) | 1ull)
#define FIRE_MASK40 ((1ull << 40) - 1ull)
#define FIRE_CODE_BITS 224u
#define FIRE_BURST_MASK 0x7ffu

static uint64_t fire_shift(uint64_t state, unsigned bit)
{
    unsigned feedback = (unsigned)(state >> 39) ^ bit;
    state = (state << 1) & FIRE_MASK40;
    return state ^ (feedback ? FIRE_POLY40 : 0u);
}

void cobba_p39_fire_core(const uint8_t l2[23], uint8_t parity[5])
{
    uint64_t r = 0;
    for (unsigned k = 0; k < 184u; k++)
        r = fire_shift(r, (l2[k >> 3] >> (k & 7u)) & 1u);
    for (unsigned byte = 0; byte < 5u; byte++) {
        uint8_t out = 0;
        for (unsigned bit = 0; bit < 8u; bit++)
            out |= (uint8_t)((((r >> (39u - byte * 8u - bit)) & 1u) ^ 1u) << bit);
        parity[byte] = out;
    }
}

static uint64_t fire_unshift(uint64_t state)
{
    /* The constant term is one, so the low bit recovers the feedback. */
    uint64_t feedback = state & 1u;
    return ((state ^ (feedback ? FIRE_POLY40 : 0u)) >> 1) |
           (feedback << 39);
}

static void cobba_p39_fire_check(CobbaP39State *state)
{
    uint64_t syndrome = 0;
    /* The DSP sends data and the 40 already de-inverted parity bits in
     * ascending bit order, in 14 low-byte-first words. */
    for (unsigned bit = 0; bit < FIRE_CODE_BITS; bit++)
        syndrome = fire_shift(syndrome,
            (state->words[bit / 16u] >> (bit % 16u)) & 1u);
    if (syndrome == 0) {
        state->fire_result = COBBA_P39_FIRE_CLEAN;
        return;
    }

    state->fire_result = COBBA_P39_FIRE_BAD;
    /* Undo the 40-bit input alignment. Removing one trailing zero per
     * iteration exposes a single correctable burst of up to 11 bits. */
    for (unsigned i = 0; i < 40u; i++)
        syndrome = fire_unshift(syndrome);
    for (unsigned trailing = 0; trailing < FIRE_CODE_BITS; trailing++) {
        if ((syndrome & 1u) && syndrome <= FIRE_BURST_MASK) {
            unsigned span = 0;
            uint16_t mask = 0;
            for (uint64_t bits = syndrome; bits; bits >>= 1) {
                mask = (uint16_t)((mask << 1) | (bits & 1u));
                span++;
            }
            if (trailing + span <= FIRE_CODE_BITS) {
                unsigned start = FIRE_CODE_BITS - trailing - span;
                /* The DSP subtracts PA3A from 212 modulo 256 and XORs
                 * the PA3B mask starting at the resulting bit index. */
                state->fire_error_position = (uint8_t)(212u - start);
                state->fire_error_mask = mask;
                state->fire_result = COBBA_P39_FIRE_CORRECTABLE;
                return;
            }
        }
        syndrome = fire_unshift(syndrome);
    }
}

void cobba_p39_commit_core(CobbaP39State *state, int log_result)
{
    uint8_t l2[23];
    uint8_t parity[5];
    for (unsigned i = 0; i < 12u; i++) {
        l2[i * 2u] = (uint8_t)(state->words[i] & 0x00FFu);
        if (i * 2u + 1u < 23u)
            l2[i * 2u + 1u] = (uint8_t)(state->words[i] >> 8);
    }
    cobba_p39_fire_core(l2, parity);

    /* The ROM complements the three words read from port 39.  The first two
     * words carry parity bytes [0:1] and [2:3] low-byte first.  The final
     * byte is in the HIGH byte of x2: 7B1D..7B28 preserves that byte in the
     * 0x5A00 lane before 7B2A..7B2D serialise it as the final parity byte. */
    uint16_t x0 = (uint16_t)(parity[0] | ((uint16_t)parity[1] << 8));
    uint16_t x1 = (uint16_t)(parity[2] | ((uint16_t)parity[3] << 8));
    uint16_t x2 = (uint16_t)((uint16_t)parity[4] << 8);
    state->readback[0] = (uint16_t)~x0;
    state->readback[1] = (uint16_t)~x1;
    state->readback[2] = (uint16_t)~x2;
    state->read_index = 0;
    state->result_words = 3;
    if (state->block_commit_cb)
        state->block_commit_cb(state->block_commit_opaque);
    if (log_result)
        fprintf(stderr,
                "[cobba] P39-CODE words=12 l2=%02X%02X... parity=%02X%02X%02X%02X%02X "
                "reads=%04X/%04X/%04X\n",
                l2[0], l2[1], parity[0], parity[1], parity[2], parity[3],
                parity[4], state->readback[0], state->readback[1],
                state->readback[2]);
}

static void cobba_p39_cipher_commit(CobbaP39State *state)
{
    uint8_t kc[8];
    uint8_t stream[2][114];
    uint32_t count = (uint32_t)state->words[4] |
                     ((uint32_t)state->words[5] << 16);

    if (count >= (1u << 22))
        return;
    /* The DSP writes the four big-endian Kc words in reverse word order. */
    for (unsigned word = 0; word < 4; ++word) {
        uint16_t value = state->words[3u - word];
        kc[2u * word] = (uint8_t)(value >> 8);
        kc[2u * word + 1u] = (uint8_t)value;
    }

    /* The ROM consumes the downlink half from bit zero of the first
     * word and the uplink half from bit two of word seven. Its read
     * routine shifts the final port word right by twelve. */
    memset(state->readback, 0, sizeof state->readback);
    gsm_a5_1_keystream_pair(stream[0], stream[1], kc, count);
    for (unsigned half = 0; half < 2; ++half) {
        for (unsigned bit = 0; bit < sizeof stream[half]; ++bit) {
            unsigned position = half * sizeof stream[half] + bit;
            unsigned shift = position % 16u;
            if (position >= 224u)
                shift += 12u;
            state->readback[position / 16u] |=
                (uint16_t)(stream[half][bit] << shift);
        }
    }
    state->result_words = 15;
}

void cobba_p39_control_core(CobbaP39State *state, uint16_t val,
                                   int log_result)
{
    switch (val) {
    case 0x0003u:
        state->phase = 3u;
        state->write_count = 0;
        state->read_index = 0;
        state->fire_result = COBBA_P39_FIRE_NONE;
        state->fire_error_position = 0;
        state->fire_error_mask = 0;
        break;
    case 0x0005u:
        if (state->phase == 3u) {
            state->phase = 5u;
            state->write_count = 0;
            state->result_words = 0;
        } else {
            state->phase = 0u;
            state->write_count = 0;
        }
        break;
    case 0xFFFCu:
        if (state->phase == 5u) {
            if (state->write_count == 12u)
                cobba_p39_commit_core(state, log_result);
            else if (state->write_count == 14u)
                cobba_p39_fire_check(state);
            else if (state->write_count == 6u)
                cobba_p39_cipher_commit(state);
            state->phase = 0xFCu;
        }
        break;
    case 0x0007u:
        if (state->phase == 3u) {
            state->phase = 7u;
            state->read_index = 0;
        } else {
            state->phase = 0u;
        }
        break;
    case 0x0002u:
        state->phase = 2u;
        break;
    default:
        break;
    }
}

void cobba_p39_write_core(CobbaP39State *state, uint16_t val)
{
    if (state->phase != 5u)
        return;
    if (state->write_count < 14u)
        state->words[state->write_count] = val;
    state->write_count++;
}

int cobba_p39_read_core(CobbaP39State *state, uint16_t *value)
{
    if (state->phase != 7u || state->read_index >= state->result_words)
        return 0;
    *value = state->readback[state->read_index++];
    if (state->read_index == state->result_words)
        state->result_words = 0;
    return 1;
}
static int mad2_dsp_c54x_p39_unit_transaction_cb(
    const uint16_t *words, unsigned count, uint16_t readback[3],
    uint8_t parity[5], int reset_before_read,
    void (*block_commit_cb)(void *opaque), void *block_commit_opaque)
{
    CobbaP39State state = { 0 };
    cobba_p39_reset_state(&state);
    state.block_commit_cb = block_commit_cb;
    state.block_commit_opaque = block_commit_opaque;
    cobba_p39_control_core(&state, 0x0003u, 0);
    cobba_p39_control_core(&state, 0x0005u, 0);
    for (unsigned i = 0; i < count; i++)
        cobba_p39_write_core(&state, words[i]);
    cobba_p39_control_core(&state, 0xFFFCu, 0);
    if (state.phase != 0xFCu || state.result_words != 3u)
        return 0;
    if (reset_before_read)
        cobba_p39_reset_state(&state);
    cobba_p39_control_core(&state, 0x0003u, 0);
    cobba_p39_control_core(&state, 0x0007u, 0);
    for (unsigned i = 0; i < 3u; i++) {
        uint16_t value = 0;
        if (!cobba_p39_read_core(&state, &value))
            return 0;
        if (readback)
            readback[i] = value;
    }
    cobba_p39_control_core(&state, 0x0002u, 0);
    if (parity) {
        uint16_t x0 = (uint16_t)~readback[0];
        uint16_t x1 = (uint16_t)~readback[1];
        uint16_t x2 = (uint16_t)~readback[2];
        parity[0] = (uint8_t)x0;
        parity[1] = (uint8_t)(x0 >> 8);
        parity[2] = (uint8_t)x1;
        parity[3] = (uint8_t)(x1 >> 8);
        parity[4] = (uint8_t)(x2 >> 8);
    }
    return 1;
}

int mad2_dsp_c54x_p39_unit_transaction(const uint16_t *words, unsigned count,
                                      uint16_t readback[3], uint8_t parity[5],
                                      int reset_before_read)
{
    return mad2_dsp_c54x_p39_unit_transaction_cb(
        words, count, readback, parity, reset_before_read, NULL, NULL);
}

int mad2_dsp_c54x_p39_unit_transaction_with_cb(
    const uint16_t *words, unsigned count, uint16_t readback[3],
    uint8_t parity[5], int reset_before_read,
    void (*block_commit_cb)(void *opaque), void *block_commit_opaque)
{
    return mad2_dsp_c54x_p39_unit_transaction_cb(
        words, count, readback, parity, reset_before_read,
        block_commit_cb, block_commit_opaque);
}

void cobba_p39_block_commit(void *opaque)
{
    CobbaRfState *rf = (CobbaRfState *)opaque;
    /* The first complete native 12-word P39 transaction arms an ordinary
     * four-lane block.  Later P39 edges continue that immutable generation;
     * the lane collector validates their first-write frame before publishing. */
    if (!rf)
        return;
    cobba_rf_tx_lanes_p39_arm(&rf->bts, &rf->radio, &rf->observer);
}

int rf_capture_setup32_resolve(void)
{
    return dsp54_faithful("DSP54_RF_CAPTURE_SETUP32");
}

int rf_capture_setup32_trace_enabled(void)
{
    const char *e = getenv("DSP54_RF_CAPTURE_SETUP32_TRACE");
    return e && *e && strtol(e, NULL, 0) != 0;
}
