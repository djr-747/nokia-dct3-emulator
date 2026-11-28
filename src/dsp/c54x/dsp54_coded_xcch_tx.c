/* Finite native DSP coded-xCCH DARAM transaction collector. */
#include "dsp54_coded_xcch_tx.h"

#include <string.h>

static void reject_candidate(Dsp54CodedXcchTxState *state)
{
    state->word_count = 0u;
    state->next_address = 0u;
    state->collecting = 0u;
    state->ready = 0u;
    state->rejected = 1u;
    memset(&state->stamp, 0, sizeof state->stamp);
}

static int captured_pad_is_zero(
    const uint16_t words[DSP54_CODED_XCCH_TX_WORDS])
{
    uint8_t reversed[DSP54_CODED_XCCH_TX_WORDS * 16u];
    unsigned bit;

    for (bit = 0u; bit < DSP54_CODED_XCCH_TX_WORDS * 16u; ++bit) {
        unsigned source = DSP54_CODED_XCCH_TX_WORDS * 16u - 1u - bit;
        reversed[bit] = (uint8_t)((words[source / 16u] >>
            (15u - (source % 16u))) & 1u);
    }
    for (bit = DSP54_CODED_XCCH_TX_CODED_BITS;
         bit < DSP54_CODED_XCCH_TX_CODED_BITS + DSP54_CODED_XCCH_TX_PAD_BITS;
         ++bit)
        if (reversed[bit] != 0u)
            return 0;
    return 1;
}

static void interleave_xcch(
    const uint8_t coded[DSP54_CODED_XCCH_TX_CODED_BITS],
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS])
{
    unsigned k;

    memset(lanes, 0, DSP54_CODED_XCCH_TX_LANES *
                    DSP54_CODED_XCCH_TX_LANE_BITS);
    for (k = 0u; k < DSP54_CODED_XCCH_TX_CODED_BITS; ++k) {
        unsigned lane = k % DSP54_CODED_XCCH_TX_LANES;
        unsigned position = 2u * ((49u * k) % 57u) + ((k % 8u) / 4u);
        lanes[lane][position] = coded[k];
    }
}

void dsp54_coded_xcch_tx_enable(Dsp54CodedXcchTxState *state)
{
    if (!state)
        return;
    dsp54_coded_xcch_tx_reset(state);
    state->enabled = 1u;
}

Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_data_write_stamped(
    Dsp54CodedXcchTxState *state, uint16_t address, uint16_t value,
    const Dsp54CodedXcchTxStamp *stamp)
{
    uint16_t slot;

    if (!state)
        return DSP54_CODED_XCCH_TX_INVALID;
    if (!state->enabled)
        return DSP54_CODED_XCCH_TX_OFF;
    if (address < DSP54_CODED_XCCH_TX_LAST_ADDR ||
        address > DSP54_CODED_XCCH_TX_FIRST_ADDR)
        return DSP54_CODED_XCCH_TX_WAITING;
    if (address == DSP54_CODED_XCCH_TX_FIRST_ADDR) {
        if (state->ready)
            reject_candidate(state);
        state->word_count = 0u;
        state->next_address = DSP54_CODED_XCCH_TX_FIRST_ADDR;
        state->collecting = 1u;
        state->ready = 0u;
        state->rejected = 0u;
        if (stamp)
            state->stamp = *stamp;
        else
            memset(&state->stamp, 0, sizeof state->stamp);
    }
    if (!state->collecting || address != state->next_address ||
        state->word_count >= DSP54_CODED_XCCH_TX_WORDS) {
        reject_candidate(state);
        return DSP54_CODED_XCCH_TX_REJECTED;
    }
    slot = state->word_count;
    state->words[slot] = value;
    ++state->word_count;
    if (address == DSP54_CODED_XCCH_TX_LAST_ADDR) {
        if (state->word_count != DSP54_CODED_XCCH_TX_WORDS ||
            !captured_pad_is_zero(state->words)) {
            reject_candidate(state);
            return DSP54_CODED_XCCH_TX_REJECTED;
        }
        state->collecting = 0u;
        state->ready = 1u;
        ++state->generation;
        if (state->generation == 0u)
            ++state->generation;
        return DSP54_CODED_XCCH_TX_READY;
    }
    state->next_address = (uint16_t)(address - 1u);
    return state->word_count == 1u ? DSP54_CODED_XCCH_TX_STARTED
                                   : DSP54_CODED_XCCH_TX_WORD;
}

Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_data_write(
    Dsp54CodedXcchTxState *state, uint16_t address, uint16_t value)
{
    return dsp54_coded_xcch_tx_data_write_stamped(state, address, value,
                                                  NULL);
}

Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_peek_lanes(
    const Dsp54CodedXcchTxState *state,
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS],
    uint32_t *generation)
{
    uint8_t reversed[DSP54_CODED_XCCH_TX_WORDS * 16u];
    unsigned bit;

    if (!state || !lanes)
        return DSP54_CODED_XCCH_TX_INVALID;
    if (!state->enabled)
        return DSP54_CODED_XCCH_TX_OFF;
    if (!state->ready || state->word_count != DSP54_CODED_XCCH_TX_WORDS)
        return DSP54_CODED_XCCH_TX_WAITING;
    for (bit = 0u; bit < DSP54_CODED_XCCH_TX_WORDS * 16u; ++bit) {
        unsigned source = DSP54_CODED_XCCH_TX_WORDS * 16u - 1u - bit;
        reversed[bit] = (uint8_t)((state->words[source / 16u] >>
            (15u - (source % 16u))) & 1u);
    }
    interleave_xcch(reversed, lanes);
    if (generation)
        *generation = state->generation;
    return DSP54_CODED_XCCH_TX_CONSUMED;
}

Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_commit_lanes(
    Dsp54CodedXcchTxState *state)
{
    if (!state)
        return DSP54_CODED_XCCH_TX_INVALID;
    if (!state->enabled)
        return DSP54_CODED_XCCH_TX_OFF;
    if (!state->ready || state->word_count != DSP54_CODED_XCCH_TX_WORDS)
        return DSP54_CODED_XCCH_TX_WAITING;
    state->ready = 0u;
    state->word_count = 0u;
    state->next_address = 0u;
    state->rejected = 0u;
    memset(&state->stamp, 0, sizeof state->stamp);
    memset(state->words, 0, sizeof state->words);
    return DSP54_CODED_XCCH_TX_CONSUMED;
}

Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_take_lanes(
    Dsp54CodedXcchTxState *state,
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS],
    uint32_t *generation)
{
    Dsp54CodedXcchTxStatus status =
        dsp54_coded_xcch_tx_peek_lanes(state, lanes, generation);
    return status == DSP54_CODED_XCCH_TX_CONSUMED
        ? dsp54_coded_xcch_tx_commit_lanes(state) : status;
}

void dsp54_coded_xcch_tx_reset(Dsp54CodedXcchTxState *state)
{
    if (state) {
        memset(state, 0, sizeof *state);
    }
}

void dsp54_coded_xcch_tx_cancel_pending(Dsp54CodedXcchTxState *state)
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
