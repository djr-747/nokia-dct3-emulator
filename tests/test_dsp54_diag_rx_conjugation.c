#include "dsp/c54x/dsp54_diag_rx_conjugation.h"

#include <assert.h>
#include <limits.h>

static Dsp54DiagRxConjugationPolicy valid_policy(void)
{
    Dsp54DiagRxConjugationPolicy policy = {0};
    policy.diagnostic_build = 1;
    policy.private_mutation_enabled = 1;
    policy.requested = 1;
    policy.after_master_cycle = 119200000u;
    policy.image_id = DSP54_IMAGE_ROM6_PROGRAM;
    policy.protocol = DSP54_RF_PROTOCOL_ROM6;
    return policy;
}

static void test_policy_gates(void)
{
    Dsp54DiagRxConjugationState state = {0};
    Dsp54DiagRxConjugationPolicy policy = valid_policy();

    policy.requested = 0;
    assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
           DSP54_DIAG_RX_CONJUGATION_OFF);
    assert(!state.enabled);
    for (unsigned gate = 0; gate < 4; ++gate) {
        policy = valid_policy();
        switch (gate) {
        case 0: policy.diagnostic_build = 0; break;
        case 1: policy.private_mutation_enabled = 0; break;
        case 2: policy.image_id = DSP54_IMAGE_ROM4_PROGRAM; break;
        case 3: policy.protocol = DSP54_RF_PROTOCOL_ROM4; break;
        }
        assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
               DSP54_DIAG_RX_CONJUGATION_REFUSED);
        assert(!state.enabled);
    }
    policy = valid_policy();
    assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
           DSP54_DIAG_RX_CONJUGATION_ENABLED);
    assert(state.enabled);
    assert(state.after_master_cycle == UINT64_C(119200000));
    assert(state.until_master_cycle == 0u);
    assert(dsp54_diag_rx_conjugation_apply(&state, UINT64_C(9000000000),
        1, 1, 0, 1u, 625u, 100, &(int16_t){0}, NULL, NULL));

    policy.until_master_cycle = policy.after_master_cycle;
    assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
           DSP54_DIAG_RX_CONJUGATION_INVALID);
    assert(!state.enabled);
}

static void test_sample_selection_and_conjugation(void)
{
    Dsp54DiagRxConjugationState state = {0};
    Dsp54DiagRxConjugationPolicy policy = valid_policy();
    int16_t returned = 0x1234;
    int odd = -1, saturated = -1;

    assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
           DSP54_DIAG_RX_CONJUGATION_ENABLED);
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119199999u,
        1, 1, 0, 1u, 625u, 100, &returned, &odd, &saturated));
    assert(returned == 0x1234 && odd == -1 && saturated == -1);
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119200000u,
        0, 1, 0, 1u, 625u, 100, &returned, &odd, &saturated));
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119200000u,
        1, 0, 0, 1u, 625u, 100, &returned, &odd, &saturated));
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119200000u,
        1, 1, 1, 1u, 625u, 100, &returned, &odd, &saturated));
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119200000u,
        1, 1, 0, UINT16_MAX, 625u, 100, &returned, &odd, &saturated));
    assert(!dsp54_diag_rx_conjugation_apply(&state, 119200000u,
        1, 1, 0, 1u, UINT32_MAX, 100, &returned, &odd, &saturated));
    assert(returned == 0x1234 && state.eligible_samples == 0u);

    /* The observed mode-0 stream uses source_pos parity; lane labels are not
     * a universal parity signal and are intentionally absent from this API. */
    assert(dsp54_diag_rx_conjugation_apply(&state, 119200001u,
        1, 1, 0, 1u, 624u, -301, &returned, &odd, &saturated));
    assert(returned == -301 && odd == 0 && saturated == 0);
    assert(dsp54_diag_rx_conjugation_apply(&state, 119200002u,
        1, 1, 0, 1u, 625u, -301, &returned, &odd, &saturated));
    assert(returned == 301 && odd == 1 && saturated == 0);
    assert(dsp54_diag_rx_conjugation_apply(&state, 119200003u,
        1, 1, 0, 1u, 627u, INT16_MIN, &returned, &odd, &saturated));
    assert(returned == INT16_MAX && odd == 1 && saturated == 1);
    assert(state.eligible_samples == 3u);
    assert(state.conjugated_samples == 2u);
    assert(state.saturated_samples == 1u);
}

static void test_bounded_window(void)
{
    Dsp54DiagRxConjugationState state = {0};
    Dsp54DiagRxConjugationPolicy policy = valid_policy();
    int16_t returned = 0;

    policy.until_master_cycle = policy.after_master_cycle + 3u;
    assert(dsp54_diag_rx_conjugation_configure(&state, &policy) ==
           DSP54_DIAG_RX_CONJUGATION_ENABLED);
    assert(!dsp54_diag_rx_conjugation_apply(&state,
        policy.after_master_cycle - 1u, 1, 1, 0, 1u, 625u, 100,
        &returned, NULL, NULL));
    assert(dsp54_diag_rx_conjugation_apply(&state,
        policy.after_master_cycle, 1, 1, 0, 1u, 625u, 100,
        &returned, NULL, NULL));
    assert(returned == -100);
    assert(dsp54_diag_rx_conjugation_apply(&state,
        policy.until_master_cycle - 1u, 1, 1, 0, 1u, 625u, 101,
        &returned, NULL, NULL));
    assert(returned == -101);
    returned = 1234;
    assert(!dsp54_diag_rx_conjugation_apply(&state,
        policy.until_master_cycle, 1, 1, 0, 1u, 625u, 100,
        &returned, NULL, NULL));
    assert(returned == 1234);
}

int main(void)
{
    test_policy_gates();
    test_sample_selection_and_conjugation();
    test_bounded_window();
    return 0;
}
