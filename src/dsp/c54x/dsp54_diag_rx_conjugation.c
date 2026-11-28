#include "dsp54_diag_rx_conjugation.h"

#include <limits.h>
#include <string.h>

Dsp54DiagRxConjugationStatus dsp54_diag_rx_conjugation_configure(
    Dsp54DiagRxConjugationState *state,
    const Dsp54DiagRxConjugationPolicy *policy)
{
    if (!state || !policy)
        return DSP54_DIAG_RX_CONJUGATION_INVALID;
    memset(state, 0, sizeof *state);
    if (!policy->requested)
        return DSP54_DIAG_RX_CONJUGATION_OFF;
    if (policy->until_master_cycle != 0u &&
        policy->until_master_cycle <= policy->after_master_cycle)
        return DSP54_DIAG_RX_CONJUGATION_INVALID;
    if (!policy->diagnostic_build || !policy->private_mutation_enabled ||
        policy->image_id != DSP54_IMAGE_ROM6_PROGRAM ||
        policy->protocol != DSP54_RF_PROTOCOL_ROM6)
        return DSP54_DIAG_RX_CONJUGATION_REFUSED;
    state->after_master_cycle = policy->after_master_cycle;
    state->until_master_cycle = policy->until_master_cycle;
    state->enabled = 1u;
    return DSP54_DIAG_RX_CONJUGATION_ENABLED;
}

int dsp54_diag_rx_conjugation_apply(
    Dsp54DiagRxConjugationState *state,
    uint64_t master_cycle,
    int fifo, int provenance, int diagnostic,
    uint16_t source_arfcn, uint32_t source_pos,
    int16_t raw_value, int16_t *returned_value,
    int *conjugated, int *saturated)
{
    int16_t value = raw_value;
    int did_conjugate = 0;
    int did_saturate = 0;

    if (!state || !returned_value || !state->enabled ||
        master_cycle < state->after_master_cycle ||
        (state->until_master_cycle != 0u &&
         master_cycle >= state->until_master_cycle) || !fifo || !provenance ||
        diagnostic || source_arfcn == UINT16_MAX || source_pos == UINT32_MAX)
        return 0;

    ++state->eligible_samples;
    /* In the selected ordinary mode-0 stream, source_pos is the stable scalar
     * ordering: even is I and odd is Q. Lane labels are logged separately. */
    if ((source_pos & 1u) != 0u) {
        did_conjugate = 1;
        if (raw_value == INT16_MIN) {
            value = INT16_MAX;
            did_saturate = 1;
        } else {
            value = (int16_t)-raw_value;
        }
        ++state->conjugated_samples;
        if (did_saturate)
            ++state->saturated_samples;
    }
    *returned_value = value;
    if (conjugated)
        *conjugated = did_conjugate;
    if (saturated)
        *saturated = did_saturate;
    return 1;
}
