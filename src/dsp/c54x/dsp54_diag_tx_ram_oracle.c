/*
 * Finite ROM6 P39 coded-output RAM oracle.
 *
 * This helper only collects and decodes a verified RAM word transaction.
 * The C54 bridge adapter owns opt-in policy, current BTS assignment/timing,
 * and forwarding through the existing physical timed-air path. No clock or
 * RF state is read or changed here.
 */
#include "dsp54_diag_tx_ram_oracle.h"

#include <string.h>

#define ROM6_PROGRAM_BYTES 262144u /* two-page image, per dsp_image_catalog */

typedef struct Rom6TxSignatureWord {
    uint16_t address;
    uint16_t value;
} Rom6TxSignatureWord;

/* ROM6 P39/7FDC diagnostic layout v1. These BE16 PROM words identify the
 * native SABM coder/store path without hashing or reading arbitrary live DSP
 * memory. The selected catalog image and full image length are also required. */
static const Rom6TxSignatureWord k_rom6_tx_signature[] = {
    { 0x7CF3u, 0xF274u }, { 0x7CF4u, 0x807Fu },
    { 0x7EA7u, 0x448Au }, { 0x7EA8u, 0xF540u },
    { 0x7FDCu, 0xF074u }, { 0x7FDDu, 0x059Eu },
    { 0x7FF0u, 0x838Bu }, { 0x7FF1u, 0x818Bu },
    { 0x8047u, 0xF274u }, { 0x8048u, 0x807Fu },
};

static int policy_signature_valid(const Dsp54DiagTxRamOraclePolicy *policy)
{
    return policy && dsp54_diag_tx_ram_oracle_rom6_layout_signature(
        policy->program_data, policy->program_bytes);
}

void dsp54_diag_tx_ram_oracle_enable(Dsp54DiagTxRamOracleState *state)
{
    if (!state)
        return;
    dsp54_diag_tx_ram_oracle_reset(state);
    state->enabled = 1u;
}

int dsp54_diag_tx_ram_oracle_rom6_layout_signature(
    const uint8_t *program_data, size_t program_bytes)
{
    if (!program_data || program_bytes != ROM6_PROGRAM_BYTES)
        return 0;
    for (size_t i = 0u;
         i < sizeof k_rom6_tx_signature / sizeof k_rom6_tx_signature[0];
         ++i) {
        const Rom6TxSignatureWord *word = &k_rom6_tx_signature[i];
        size_t offset = (size_t)word->address * 2u;
        uint16_t actual;
        if (offset + 1u >= program_bytes)
            return 0;
        actual = (uint16_t)(((uint16_t)program_data[offset] << 8) |
                            program_data[offset + 1u]);
        if (actual != word->value)
            return 0;
    }
    return 1;
}

Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_configure(
    Dsp54DiagTxRamOracleState *state,
    const Dsp54DiagTxRamOraclePolicy *policy)
{
    if (!state || !policy)
        return DSP54_DIAG_TX_RAM_ORACLE_INVALID;
    dsp54_diag_tx_ram_oracle_reset(state);
    if (!policy->oracle_enabled)
        return DSP54_DIAG_TX_RAM_ORACLE_OFF;
    if (!policy->diagnostic_build || !policy->private_mutation_enabled ||
        policy->image_id != DSP54_IMAGE_ROM6_PROGRAM ||
        policy->protocol != DSP54_RF_PROTOCOL_ROM6 ||
        !policy_signature_valid(policy))
        return DSP54_DIAG_TX_RAM_ORACLE_REJECTED;
    state->enabled = 1u;
    return DSP54_DIAG_TX_RAM_ORACLE_WAITING;
}

static void reject_candidate(Dsp54DiagTxRamOracleState *state)
{
    state->word_count = 0u;
    state->next_address = 0u;
    state->collecting = 0u;
    state->ready = 0u;
    state->rejected = 1u;
}

static int captured_pad_is_zero(const uint16_t words[DSP54_DIAG_TX_RAM_ORACLE_WORDS])
{
    uint8_t reversed[DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u];
    for (unsigned bit = 0u; bit < DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u; ++bit) {
        unsigned source = DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u - 1u - bit;
        reversed[bit] = (uint8_t)((words[source / 16u] >>
            (15u - (source % 16u))) & 1u);
    }
    for (unsigned bit = DSP54_DIAG_TX_RAM_ORACLE_CODED_BITS;
         bit < DSP54_DIAG_TX_RAM_ORACLE_CODED_BITS +
              DSP54_DIAG_TX_RAM_ORACLE_PAD_BITS;
         ++bit) {
        if (reversed[bit] != 0u)
            return 0;
    }
    return 1;
}

static void interleave_xcch(const uint8_t coded[DSP54_DIAG_TX_RAM_ORACLE_CODED_BITS],
                            uint8_t lanes[DSP54_DIAG_TX_RAM_ORACLE_BURSTS]
                                         [DSP54_DIAG_TX_RAM_ORACLE_BURST_BITS])
{
    memset(lanes, 0, DSP54_DIAG_TX_RAM_ORACLE_BURSTS *
                    DSP54_DIAG_TX_RAM_ORACLE_BURST_BITS);
    for (unsigned k = 0u; k < DSP54_DIAG_TX_RAM_ORACLE_CODED_BITS; ++k) {
        unsigned burst = k % DSP54_DIAG_TX_RAM_ORACLE_BURSTS;
        unsigned position = 2u * ((49u * k) % 57u) + ((k % 8u) / 4u);
        lanes[burst][position] = coded[k];
    }
}

Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_data_write(
    Dsp54DiagTxRamOracleState *state, uint16_t address, uint16_t value)
{
    uint16_t slot;
    if (!state)
        return DSP54_DIAG_TX_RAM_ORACLE_INVALID;
    if (!state->enabled)
        return DSP54_DIAG_TX_RAM_ORACLE_OFF;
    /* Native 7FDC scratch writes at 0x0060/0x0061 can interleave this
     * descending destination stream. Only writes within the watched address
     * range participate in transaction ordering. */
    if (address < DSP54_DIAG_TX_RAM_ORACLE_LAST_ADDR ||
        address > DSP54_DIAG_TX_RAM_ORACLE_FIRST_ADDR)
        return DSP54_DIAG_TX_RAM_ORACLE_WAITING;

    if (address == DSP54_DIAG_TX_RAM_ORACLE_FIRST_ADDR) {
        if (state->ready)
            reject_candidate(state);
        state->word_count = 0u;
        state->next_address = DSP54_DIAG_TX_RAM_ORACLE_FIRST_ADDR;
        state->collecting = 1u;
        state->ready = 0u;
        state->rejected = 0u;
    }
    if (!state->collecting || address != state->next_address ||
        state->word_count >= DSP54_DIAG_TX_RAM_ORACLE_WORDS) {
        reject_candidate(state);
        return DSP54_DIAG_TX_RAM_ORACLE_REJECTED;
    }

    slot = state->word_count;
    state->words[slot] = value;
    ++state->word_count;
    if (address == DSP54_DIAG_TX_RAM_ORACLE_LAST_ADDR) {
        if (state->word_count != DSP54_DIAG_TX_RAM_ORACLE_WORDS ||
            !captured_pad_is_zero(state->words)) {
            reject_candidate(state);
            return DSP54_DIAG_TX_RAM_ORACLE_REJECTED;
        }
        state->collecting = 0u;
        state->ready = 1u;
        ++state->generation;
        if (state->generation == 0u)
            ++state->generation;
        return DSP54_DIAG_TX_RAM_ORACLE_READY;
    }
    state->next_address = (uint16_t)(address - 1u);
    return state->word_count == 1u ? DSP54_DIAG_TX_RAM_ORACLE_STARTED
                                   : DSP54_DIAG_TX_RAM_ORACLE_WORD;
}

Dsp54DiagTxRamOracleStatus dsp54_diag_tx_ram_oracle_take_lanes(
    Dsp54DiagTxRamOracleState *state,
    uint8_t lanes[DSP54_DIAG_TX_RAM_ORACLE_BURSTS]
                 [DSP54_DIAG_TX_RAM_ORACLE_BURST_BITS],
    uint32_t *generation)
{
    uint8_t reversed[DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u];
    if (!state || !lanes)
        return DSP54_DIAG_TX_RAM_ORACLE_INVALID;
    if (!state->enabled)
        return DSP54_DIAG_TX_RAM_ORACLE_OFF;
    if (!state->ready || state->word_count != DSP54_DIAG_TX_RAM_ORACLE_WORDS)
        return DSP54_DIAG_TX_RAM_ORACLE_WAITING;

    for (unsigned bit = 0u; bit < DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u; ++bit) {
        unsigned source = DSP54_DIAG_TX_RAM_ORACLE_WORDS * 16u - 1u - bit;
        reversed[bit] = (uint8_t)((state->words[source / 16u] >>
            (15u - (source % 16u))) & 1u);
    }
    interleave_xcch(reversed, lanes);
    if (generation)
        *generation = state->generation;
    state->ready = 0u;
    state->word_count = 0u;
    state->next_address = 0u;
    state->rejected = 0u;
    memset(state->words, 0, sizeof state->words);
    return DSP54_DIAG_TX_RAM_ORACLE_CONSUMED;
}

void dsp54_diag_tx_ram_oracle_reset(Dsp54DiagTxRamOracleState *state)
{
    if (state)
        memset(state, 0, sizeof *state);
}

void dsp54_diag_tx_ram_oracle_cancel_pending(
    Dsp54DiagTxRamOracleState *state)
{
    uint32_t generation;
    uint8_t enabled;
    if (!state)
        return;
    generation = state->generation;
    enabled = state->enabled;
    memset(state, 0, sizeof *state);
    state->generation = generation;
    state->enabled = enabled;
}
