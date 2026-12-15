#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dsp54_bridge_txlanes.h"
#include "fixtures/xcch_si3.h"

extern uint16_t mad2_dsp_c54x_test_fcch_close_stage(
    uint16_t current_stage, int detector_terminal);
extern int mad2_dsp_c54x_test_fcch_refinement_complete(
    uint16_t epoch_stage, uint16_t p04, uint16_t active_p0f,
    int phasebank);

int test_c54x_fcch_lifecycle(void)
{
    uint16_t stage = 1u;
    int complete;

    /* The positive tuple is deliberately an acquisition profile other than
     * the two special P04 values excluded by the seam. */
    if (!mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x0834u, 0x3A98u, 0)) {
        fprintf(stderr, "FCCH refinement completion positive tuple rejected\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x0299u, 0x3A98u, 0)) {
        fprintf(stderr, "FCCH refinement completion accepted-profile tuple rejected\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_fcch_refinement_complete(
            2u, 0x08D4u, 0x3A98u, 0)) {
        fprintf(stderr, "FCCH READY refinement refresh tuple rejected\n");
        return 1;
    }

    /* READY retains an acquisition origin; idle and post-capture stages do
     * not claim another refinement close. */
    if (mad2_dsp_c54x_test_fcch_refinement_complete(
            0u, 0x0834u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            3u, 0x0834u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            4u, 0x0834u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            5u, 0x0834u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x3A98u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x0032u, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x0834u, 0x01F4u, 0) ||
        mad2_dsp_c54x_test_fcch_refinement_complete(
            1u, 0x0834u, 0x3A98u, 1)) {
        fprintf(stderr, "FCCH refinement completion admitted an invalid tuple\n");
        return 1;
    }

    complete = mad2_dsp_c54x_test_fcch_refinement_complete(
        stage, 0x0884u, 0x3A98u, 0);
    if (!complete ||
        (stage = mad2_dsp_c54x_test_fcch_close_stage(stage, complete)) != 2u ||
        (stage = mad2_dsp_c54x_test_fcch_close_stage(stage, 0)) != 2u ||
        !mad2_dsp_c54x_test_fcch_refinement_complete(
            stage, 0x08D4u, 0x3A98u, 0) ||
        (stage = mad2_dsp_c54x_test_fcch_close_stage(stage, 1)) != 2u) {
        fprintf(stderr, "FCCH READY refinement lifecycle mismatch\n");
        return 1;
    }
    return 0;
}

static void fire_reference(const uint8_t l2[23], uint8_t parity[5])
{
    uint8_t reg[40] = { 0 };
    static const unsigned taps[5] = { 26u, 23u, 17u, 3u, 0u };

    for (unsigned k = 0; k < 184u; k++) {
        uint8_t fb = (uint8_t)(reg[39] ^
                               ((l2[k >> 3] >> (k & 7u)) & 1u));
        memmove(reg + 1, reg, 39u);
        reg[0] = 0;
        if (fb) {
            for (unsigned t = 0; t < 5u; t++)
                reg[taps[t]] ^= 1u;
        }
    }
    for (unsigned byte = 0; byte < 5u; byte++) {
        uint8_t out = 0;
        for (unsigned bit = 0; bit < 8u; bit++)
            out |= (uint8_t)((reg[39u - byte * 8u - bit] ^ 1u) << bit);
        parity[byte] = out;
    }
}

static void p39_words_reference(const uint8_t l2[23], uint16_t words[14])
{
    uint8_t bytes[28] = { 0 };
    uint8_t parity[5];
    memcpy(bytes, l2, 23u);
    fire_reference(l2, parity);
    memcpy(bytes + 23u, parity, 5u);
    for (unsigned i = 0; i < 14u; i++)
        words[i] = (uint16_t)(bytes[i * 2u] |
                              ((uint16_t)bytes[i * 2u + 1u] << 8));
}

static void p39_check_block(CobbaP39State *state, const uint16_t words[14])
{
    cobba_p39_control_core(state, 3u, 0);
    cobba_p39_control_core(state, 5u, 0);
    for (unsigned i = 0; i < 14u; ++i)
        cobba_p39_write_core(state, words[i]);
    cobba_p39_control_core(state, 0xfffcu, 0);
    cobba_p39_control_core(state, 2u, 0);
}

static int p39_receive_fire_test(const uint16_t tx_words[14])
{
    static const uint16_t corrupt_page[14] = {
        0x7431, 0x5465, 0x0f4c, 0x4505, 0x4755, 0x8c44, 0x7e45,
        0xfe7e, 0x2b2b, 0x7e7d, 0x5e7e, 0xf939, 0x4e3d, 0x5a66,
    };
    CobbaP39State state = {0};
    p39_check_block(&state, corrupt_page);
    if (state.fire_result != COBBA_P39_FIRE_BAD || state.result_words) {
        fprintf(stderr, "p39 accepted corrupted 8890 page\n");
        return 1;
    }

    uint16_t clean[14];
    memcpy(clean, tx_words, sizeof clean);
    clean[11] ^= 0xff00u;
    clean[12] ^= 0xffffu;
    clean[13] ^= 0xffffu;
    p39_check_block(&state, clean);
    if (state.fire_result != COBBA_P39_FIRE_CLEAN || state.fire_error_mask) {
        fprintf(stderr, "p39 rejected clean receive codeword\n");
        return 1;
    }

    /* Sweep one asymmetric 11-bit error across data, parity, and every word
     * boundary, including the wrapped PA3A position at the end of parity. */
    const uint16_t mask = 0x0495u;
    for (unsigned start = 0; start + 11u <= 224u; ++start) {
        uint16_t damaged[14];
        memcpy(damaged, clean, sizeof damaged);
        unsigned word = start / 16u;
        uint32_t flags = (uint32_t)mask << (start % 16u);
        damaged[word] ^= (uint16_t)flags;
        if ((flags >> 16) != 0)
            damaged[word + 1u] ^= (uint16_t)(flags >> 16);
        p39_check_block(&state, damaged);
        if (state.fire_result != COBBA_P39_FIRE_CORRECTABLE ||
            state.fire_error_position != (uint8_t)(212u - start) ||
            state.fire_error_mask != mask || state.result_words) {
            fprintf(stderr, "p39 FIRE correction mismatch at bit %u\n", start);
            return 1;
        }
    }

    cobba_p39_control_core(&state, 3u, 0);
    if (state.fire_result != COBBA_P39_FIRE_NONE) {
        fprintf(stderr, "p39 new transaction leaked prior receive status\n");
        return 1;
    }
    return 0;
}

int test_c54x_p39_contract(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B
    };
    static const uint16_t sabm_words[14] = {
        0x3F01, 0x0549, 0x0008, 0xF000, 0xFF00, 0x23FE, 0x2908,
        0x1080, 0x0000, 0x0000, 0x2B10, 0x0F2B, 0x3CAA, 0x5AF3
    };
    static const uint16_t si3_words[14] = {
        0x0649, 0x001B, 0x0501, 0x10F5, 0x0100, 0x0000, 0x0000,
        0x0000, 0x0000, 0x2B00, 0x2B2B, 0x9B2B, 0xB09E, 0x464D
    };
    uint16_t words[14];
    uint8_t parity[5];

    fire_reference(sabm, parity);
    static const uint8_t sabm_parity[5] = { 0x0F, 0xAA, 0x3C, 0xF3, 0x5A };
    if (memcmp(parity, sabm_parity, sizeof parity) != 0) {
        fprintf(stderr, "p39 SABM FIRE oracle mismatch\n");
        return 1;
    }
    p39_words_reference(sabm, words);
    if (memcmp(words, sabm_words, sizeof words) != 0) {
        fprintf(stderr, "p39 SABM low/high word framing mismatch\n");
        return 1;
    }

    fire_reference(xcch_si3_l2, parity);
    static const uint8_t si3_parity[5] = { 0x9B, 0x9E, 0xB0, 0x4D, 0x46 };
    if (memcmp(parity, si3_parity, sizeof parity) != 0) {
        fprintf(stderr, "p39 SI3 FIRE oracle mismatch\n");
        return 1;
    }
    p39_words_reference(xcch_si3_l2, words);
    if (memcmp(words, si3_words, sizeof words) != 0) {
        fprintf(stderr, "p39 SI3 low/high word framing mismatch\n");
        return 1;
    }

    /* The fifth parity byte occupies x2.high, so raw x2 is A5FF. */
    uint16_t raw[3] = {
        (uint16_t)~(uint16_t)(sabm_parity[0] |
                              ((uint16_t)sabm_parity[1] << 8)),
        (uint16_t)~(uint16_t)(sabm_parity[2] |
                              ((uint16_t)sabm_parity[3] << 8)),
        (uint16_t)~(uint16_t)((uint16_t)sabm_parity[4] << 8)
    };
    static const uint16_t sabm_raw[3] = { 0x55F0, 0x0CC3, 0xA5FF };
    if (memcmp(raw, sabm_raw, sizeof raw) != 0) {
        fprintf(stderr, "p39 SABM readback mapping mismatch\n");
        return 1;
    }

    uint16_t production_raw[3] = { 0, 0, 0 };
    uint8_t production_parity[5] = { 0, 0, 0, 0, 0 };
    if (!mad2_dsp_c54x_p39_unit_transaction(sabm_words, 12u,
                                            production_raw,
                                            production_parity, 0)) {
        fprintf(stderr, "production p3C/p39 transaction rejected SABM\n");
        return 1;
    }
    if (memcmp(production_raw, sabm_raw, sizeof production_raw) != 0 ||
        memcmp(production_parity, sabm_parity, sizeof production_parity) != 0) {
        fprintf(stderr, "production p3C/p39 SABM readback mismatch\n");
        return 1;
    }
    uint16_t x0 = (uint16_t)~production_raw[0];
    uint16_t x1 = (uint16_t)~production_raw[1];
    uint16_t x2 = (uint16_t)~production_raw[2];
    static const uint8_t packed[6] = { 0x2B, 0x0F, 0xAA, 0x3C, 0xF3, 0x5A };
    uint8_t packed_actual[6] = {
        0x2B, (uint8_t)x0, (uint8_t)(x0 >> 8),
        (uint8_t)x1, (uint8_t)(x1 >> 8), (uint8_t)(x2 >> 8)
    };
    if (memcmp(packed_actual, packed, sizeof packed) != 0) {
        fprintf(stderr, "ROM p39 parity packing mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_p39_unit_transaction(sabm_words, 12u,
                                           production_raw,
                                           production_parity, 1)) {
        fprintf(stderr, "p39 reset leaked a stale readback\n");
        return 1;
    }
    if (mad2_dsp_c54x_p39_unit_transaction(sabm_words, 14u,
                                           production_raw,
                                           production_parity, 0)) {
        fprintf(stderr, "production p3C/p39 returned transmit parity for RX\n");
        return 1;
    }
    return p39_receive_fire_test(sabm_words);
}
