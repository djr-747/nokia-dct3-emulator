#include "dsp/c54x/dsp54_descriptor_oracle.h"

#include <stdint.h>
#include <stdio.h>

static unsigned failures;

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: CHECK(%s) failed\n", \
                __FILE__, __LINE__, #expr); \
        ++failures; \
    } \
} while (0)

static Dsp54Rom6RequestRow row(uint16_t fill, uint16_t kind,
                               uint16_t parameter, uint16_t work,
                               unsigned valid)
{
    Dsp54Rom6RequestRow result = { fill, kind, parameter, work, valid };
    return result;
}

static void init_oracle(Dsp54DescriptorOracle *state, int enabled,
                        int image_bound, uint64_t first_word,
                        Dsp54OracleScenario scenario)
{
    Dsp54OracleConfig config = { scenario };
    dsp54_descriptor_oracle_init(state, enabled, image_bound, first_word,
                                 config);
}

static void test_invalid_rows_cannot_create_zero_or_arm(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow invalid_zero = row(0u, 1u, 1u, 0u, 0u);
    Dsp54Rom6RequestRow initial_one = row(1u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow invalid_one = row(1u, 1u, 1u, 0u, 0u);

    init_oracle(&state, 1, 1, 0x120u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &invalid_zero, 100u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &initial_one, 112u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &zero, 124u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_EDGE);
    dsp54_descriptor_oracle_observe(&state, &invalid_one, 136u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_EDGE);
    CHECK(state.deadline == 0u);
    CHECK(state.cursor == 0x120u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
}

static void test_profile_gate_and_invalid_binding(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow rise = row(1u, 1u, 1u, 0u, 1u);

    init_oracle(&state, 0, 1, 0x80u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    CHECK(state.state == DSP54_ORACLE_DISABLED);
    dsp54_descriptor_oracle_observe(&state, &zero, 0u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise, 12u, 12u);
    CHECK(state.state == DSP54_ORACLE_DISABLED);

    init_oracle(&state, 1, 0, 0x80u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    dsp54_descriptor_oracle_observe(&state, &zero, 0u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise, 12u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);

    init_oracle(&state, 1, 1, 0x81u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    init_oracle(&state, 1, 1, UINT64_MAX - 31u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    init_oracle(&state, 1, 1, 0x80u, (Dsp54OracleScenario)99);
    CHECK(state.state == DSP54_ORACLE_ERROR);
}

static void test_kind1_and_kind9_arm_one_bounded_window(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow kind1 = row(1u, 1u, 1u, 0xFFFFu, 1u);
    Dsp54Rom6RequestRow kind9 = row(1u, 9u, 4u, 0x1234u, 1u);

    init_oracle(&state, 1, 1, 0x200u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &kind1, 101u, 12u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    CHECK(state.deadline == 485u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 484u));
    CHECK(dsp54_descriptor_oracle_due(&state, 485u));
    /* Repeated identical rows cannot create another window while armed. */
    dsp54_descriptor_oracle_observe(&state, &kind1, 200u, 12u);
    CHECK(state.deadline == 485u);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 484u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 485u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 0x220u);
    CHECK(dsp54_descriptor_oracle_claim(&state, 485u));
    /* Async and shared-frame callers at the same boundary share one claim. */
    CHECK(!dsp54_descriptor_oracle_claim(&state, 485u));
    CHECK(!dsp54_descriptor_oracle_claim(&state, 486u));
    dsp54_descriptor_oracle_observe(&state, &zero, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &kind1, 501u, 12u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 0x220u);

    init_oracle(&state, 1, 1, 0x400u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    dsp54_descriptor_oracle_observe(&state, &zero, 10u, 8u);
    dsp54_descriptor_oracle_observe(&state, &kind9, 11u, 8u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    CHECK(state.deadline == 267u);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 267u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 0x420u);
    CHECK(dsp54_descriptor_oracle_claim(&state, 267u));
}

static void test_unsupported_edge_and_admission_failure_are_terminal(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow wrong_kind = row(1u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow kind1 = row(1u, 1u, 1u, 0u, 1u);
    unsigned i;
    const CobbaRfWindowAdmission admission_failures[] = {
        COBBA_RF_WINDOW_BUSY,
        COBBA_RF_WINDOW_INVALID,
        COBBA_RF_WINDOW_GENERATION_EXHAUSTED
    };

    init_oracle(&state, 1, 1, 0x600u,
                DSP54_ORACLE_SCENARIO_SINGLE);
    dsp54_descriptor_oracle_observe(&state, &zero, 20u, 12u);
    dsp54_descriptor_oracle_observe(&state, &wrong_kind, 21u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    CHECK(state.deadline == 0u);
    dsp54_descriptor_oracle_observe(&state, &kind1, 22u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);

    for (i = 0u; i < sizeof admission_failures / sizeof admission_failures[0]; ++i) {
        init_oracle(&state, 1, 1, 0x700u,
                    DSP54_ORACLE_SCENARIO_SINGLE);
        dsp54_descriptor_oracle_observe(&state, &zero, 30u, 12u);
        dsp54_descriptor_oracle_observe(&state, &kind1, 31u, 12u);
        CHECK(dsp54_descriptor_oracle_due(&state, 415u));
        dsp54_descriptor_oracle_finish(&state, admission_failures[i], 415u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 0x700u);
        CHECK(!dsp54_descriptor_oracle_claim(&state, 415u));
        /* A later repeated row/expiry cannot flush or retry this window. */
        dsp54_descriptor_oracle_observe(&state, &zero, 500u, 12u);
        dsp54_descriptor_oracle_observe(&state, &kind1, 501u, 12u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 0x700u);
    }
}

static void test_two_window_mode_has_one_diagnostic_claim(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow first = row(1u, 1u, 1u, 0x022Fu, 1u);
    Dsp54Rom6RequestRow changed_work = row(1u, 1u, 1u, 0xBEEFu, 1u);
    Dsp54Rom6RequestRow fill_done = row(0u, 1u, 1u, 0x022Fu, 1u);
    const uint64_t first_due = 485u;
    const uint64_t second_due = 1000u;

    init_oracle(&state, 1, 1, 0x200u,
                DSP54_ORACLE_SCENARIO_KIND1_PAIR);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    CHECK(!dsp54_descriptor_oracle_tracks_queue(&state));
    CHECK(state.admitted_windows == 0u);
    dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &first, 101u, 12u);
    dsp54_descriptor_oracle_observe(&state, &changed_work, 200u, 12u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    CHECK(state.deadline == first_due);
    CHECK(dsp54_descriptor_oracle_due(&state, first_due));
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, first_due);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.cursor == 0x220u);
    CHECK(state.admitted_windows == 1u);
    CHECK(dsp54_descriptor_oracle_claim(&state, first_due));
    CHECK(!dsp54_descriptor_oracle_claim(&state, first_due));

    /* The opaque work word is irrelevant. A changed request after the first
     * admission is terminal and cannot arm or reuse its first claim. */
    dsp54_descriptor_oracle_observe(&state,
        &(Dsp54Rom6RequestRow){ 1u, 9u, 4u, 0xA55Au, 1u }, 500u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 0x220u);
    CHECK(state.admitted_windows == 1u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 500u));

    /* A fresh controller demonstrates the supported raw-fill completion,
     * bounded second deadline, and a second admission with no second claim. */
    init_oracle(&state, 1, 1, 0x200u,
                DSP54_ORACLE_SCENARIO_KIND1_PAIR);
    dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &first, 101u, 12u);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, first_due);
    dsp54_descriptor_oracle_observe(&state, &first, 500u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    dsp54_descriptor_oracle_observe(&state, &fill_done, 616u, 12u);
    CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
    CHECK(state.deadline == second_due);
    CHECK(!dsp54_descriptor_oracle_due(&state, second_due - 1u));
    CHECK(dsp54_descriptor_oracle_due(&state, second_due));
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, second_due);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 0x240u);
    CHECK(state.admitted_windows == 2u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, second_due));
    dsp54_descriptor_oracle_observe(&state, &zero, second_due + 1u, 12u);
    dsp54_descriptor_oracle_observe(&state, &first, second_due + 2u, 12u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 0x240u);
    CHECK(state.admitted_windows == 2u);
}

static void test_two_window_admission_failures_do_not_retry(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow first = row(1u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow fill_done = row(0u, 1u, 1u, 0u, 1u);
    unsigned i;
    const CobbaRfWindowAdmission second_failures[] = {
        COBBA_RF_WINDOW_BUSY,
        COBBA_RF_WINDOW_INVALID
    };

    for (i = 0u; i < sizeof second_failures / sizeof second_failures[0]; ++i) {
        init_oracle(&state, 1, 1, 0x220u,
                    DSP54_ORACLE_SCENARIO_KIND1_PAIR);
        dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
        dsp54_descriptor_oracle_observe(&state, &first, 101u, 12u);
        dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 485u);
        dsp54_descriptor_oracle_observe(&state, &fill_done, 600u, 12u);
        CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
        CHECK(state.cursor == 0x240u);
        dsp54_descriptor_oracle_finish(&state, second_failures[i], 984u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 0x240u);
        CHECK(state.admitted_windows == 1u);
        CHECK(!dsp54_descriptor_oracle_claim(&state, 984u));
        dsp54_descriptor_oracle_observe(&state, &zero, 1000u, 12u);
        dsp54_descriptor_oracle_observe(&state, &first, 1012u, 12u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 0x240u);
    }
}

static void test_two_window_changed_request_is_terminal(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 0u, 0u, 0u, 1u);
    Dsp54Rom6RequestRow first = row(1u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow fill_done = row(0u, 1u, 1u, 0u, 1u);
    const Dsp54Rom6RequestRow changed_requests[] = {
        { 1u, 9u, 4u, 0u, 1u },
        { 1u, 1u, 2u, 0u, 1u },
        { 1u, 1u, 1u, 0u, 0u }
    };
    unsigned i;

    for (i = 0u; i < sizeof changed_requests / sizeof changed_requests[0]; ++i) {
        init_oracle(&state, 1, 1, 0x200u,
                    DSP54_ORACLE_SCENARIO_KIND1_PAIR);
        dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
        dsp54_descriptor_oracle_observe(&state, &first, 101u, 12u);
        dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 485u);
        dsp54_descriptor_oracle_observe(&state, &fill_done, 500u, 12u);
        CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
        dsp54_descriptor_oracle_observe(&state, &changed_requests[i], 501u, 12u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 0x220u);
        CHECK(state.admitted_windows == 1u);
        CHECK(!dsp54_descriptor_oracle_claim(&state, 501u));
    }
}

static void test_kind9_target_ignores_other_requests_and_latches_identity(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow initial_kind1 = row(1u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow initial_kind2 = row(1u, 2u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow known_zero = row(0u, 9u, 4u, 0x022Fu, 1u);
    Dsp54Rom6RequestRow target_fill = row(1u, 9u, 4u, 0x022Fu, 1u);
    Dsp54Rom6RequestRow target_done = row(0u, 9u, 4u, 0xBEEFu, 1u);
    Dsp54Rom6RequestRow changed_identity = row(0u, 9u, 3u, 0x022Fu, 1u);

    init_oracle(&state, 1, 1, 0u,
                DSP54_ORACLE_SCENARIO_KIND9_PAIR);
    CHECK(dsp54_descriptor_oracle_tracks_queue(&state));
    dsp54_descriptor_oracle_observe(&state, &initial_kind1, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &initial_kind2, 112u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    CHECK(state.deadline == 0u);
    CHECK(state.cursor == 0u);

    /* A known zero followed by initialized kind 9/parameter 4 is the only
     * accepted request edge for this target. The work field stays opaque. */
    dsp54_descriptor_oracle_observe(&state, &known_zero, 124u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_EDGE);
    dsp54_descriptor_oracle_observe(&state, &target_fill, 136u, 12u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    CHECK(state.accepted_kind == 9u);
    CHECK(state.accepted_parameter == 4u);
    CHECK(state.deadline == 520u);

    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 520u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 32u);
    CHECK(dsp54_descriptor_oracle_claim(&state, 520u));
    /* Native preclear can arrive before the fixture FIFO is drained. It is
     * accepted as the current row, but cannot arm while queued words remain. */
    dsp54_descriptor_oracle_observe(&state, &target_done, 521u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 32u);
    CHECK(state.deadline == 520u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 10000u));
    for (unsigned i = 0u; i < 31u; ++i)
        dsp54_descriptor_oracle_consume(&state);
    dsp54_descriptor_oracle_observe(&state, &target_done, 532u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 1u);
    dsp54_descriptor_oracle_consume(&state);
    CHECK(state.queued_words == 0u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    dsp54_descriptor_oracle_observe(&state, &target_done, 544u, 12u);
    CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
    CHECK(state.deadline == 928u);

    /* A new transaction identity while pending terminates the finite probe;
     * it cannot leak the first transaction's remaining fixture window. */
    dsp54_descriptor_oracle_observe(&state, &changed_identity, 556u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 556u));
}

static void test_kind9_target_admits_second_window_without_second_claim(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 9u, 4u, 0u, 1u);
    Dsp54Rom6RequestRow fill = row(1u, 9u, 4u, 0x022Fu, 1u);
    Dsp54Rom6RequestRow done = row(0u, 9u, 4u, 0x022Fu, 1u);

    init_oracle(&state, 1, 1, 0u,
                DSP54_ORACLE_SCENARIO_KIND9_PAIR);
    dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &fill, 112u, 12u);
    CHECK(state.deadline == 496u);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 496u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 32u);
    CHECK(dsp54_descriptor_oracle_claim(&state, 496u));
    /* A raw-fill preclear before the real queue drain must not start the next
     * deadline, even though the first window's old deadline has passed. */
    dsp54_descriptor_oracle_observe(&state, &done, 500u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 32u);
    CHECK(state.deadline == 496u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 10000u));
    for (unsigned i = 0u; i < 31u; ++i)
        dsp54_descriptor_oracle_consume(&state);
    dsp54_descriptor_oracle_observe(&state, &done, 600u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 1u);
    dsp54_descriptor_oracle_consume(&state);
    CHECK(state.queued_words == 0u);
    dsp54_descriptor_oracle_observe(&state, &done, 612u, 12u);
    CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
    CHECK(state.deadline == 996u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 995u));
    CHECK(dsp54_descriptor_oracle_due(&state, 996u));
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 996u);
    CHECK(state.state == DSP54_ORACLE_SECOND_QUEUED);
    CHECK(state.cursor == 64u);
    CHECK(state.admitted_windows == 2u);
    CHECK(state.queued_words == 32u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 996u));
    for (unsigned i = 0u; i < 32u; ++i)
        dsp54_descriptor_oracle_consume(&state);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.queued_words == 0u);
}

static void test_kind9_second_admission_failure_is_atomic(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero = row(0u, 9u, 4u, 0u, 1u);
    Dsp54Rom6RequestRow fill = row(1u, 9u, 4u, 0u, 1u);
    Dsp54Rom6RequestRow done = row(0u, 9u, 4u, 0u, 1u);

    init_oracle(&state, 1, 1, 0u,
                DSP54_ORACLE_SCENARIO_KIND9_PAIR);
    dsp54_descriptor_oracle_observe(&state, &zero, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &fill, 112u, 12u);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_OK, 496u);
    for (unsigned i = 0u; i < 32u; ++i)
        dsp54_descriptor_oracle_consume(&state);
    dsp54_descriptor_oracle_observe(&state, &fill, 508u, 12u);
    dsp54_descriptor_oracle_observe(&state, &done, 520u, 12u);
    CHECK(state.state == DSP54_ORACLE_SECOND_ARMED);
    dsp54_descriptor_oracle_finish(&state, COBBA_RF_WINDOW_INVALID, 904u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 904u));
    dsp54_descriptor_oracle_observe(&state, &zero, 916u, 12u);
    dsp54_descriptor_oracle_observe(&state, &fill, 928u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 32u);
}

static void finish_due_window(Dsp54DescriptorOracle *state,
                              uint64_t expected_due,
                              uint64_t expected_cursor,
                              unsigned expected_admissions);

static void test_kindc_single_requires_fresh_zero_and_rejects_retired_mode(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero_c4 = row(0u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow kind9_rise = row(1u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow kindc_rise = row(1u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow invalid_zero = row(0u, 12u, 4u, 1u, 0u);
    Dsp54Rom6RequestRow wrong_parameter = row(1u, 12u, 3u, 1u, 1u);
    Dsp54OracleConfig retired = { (Dsp54OracleScenario)4 };
    Dsp54OracleConfig kindc = { DSP54_ORACLE_SCENARIO_KINDC_SINGLE };

    CHECK(DSP54_ORACLE_SCENARIO_SINGLE == 0);
    CHECK(DSP54_ORACLE_SCENARIO_KIND1_PAIR == 1);
    CHECK(DSP54_ORACLE_SCENARIO_KIND9_PAIR == 2);
    CHECK(DSP54_ORACLE_SCENARIO_KIND9_REARM == 3);
    CHECK(DSP54_ORACLE_SCENARIO_KINDC_SINGLE == 5);
    CHECK(dsp54_oracle_window_limit(DSP54_ORACLE_SCENARIO_KINDC_SINGLE) == 1u);
    CHECK(dsp54_oracle_window_limit((Dsp54OracleScenario)4) == 0u);
    CHECK(!dsp54_oracle_config_valid(retired));

    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KINDC_SINGLE);
    CHECK(dsp54_oracle_config_valid(kindc));
    CHECK(dsp54_descriptor_oracle_tracks_queue(&state));

    /* A kind9 edge cannot claim this mode. Its following kind-C row still
     * needs a fresh valid zero; redacted zero and wrong parameter do not arm. */
    dsp54_descriptor_oracle_observe(&state, &zero_c4, 100u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_EDGE);
    dsp54_descriptor_oracle_observe(&state, &kind9_rise, 101u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &kindc_rise, 102u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &invalid_zero, 103u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
    dsp54_descriptor_oracle_observe(&state, &zero_c4, 104u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_EDGE);
    dsp54_descriptor_oracle_observe(&state, &wrong_parameter, 105u, 12u);
    CHECK(state.state != DSP54_ORACLE_ARMED);
    CHECK(state.cursor == 0u);
    CHECK(state.admitted_windows == 0u);
    CHECK(state.queued_words == 0u);
    CHECK(state.deadline == 0u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));

    /* The retired scenario number is rejected at configuration time and
     * cannot fall back to the legacy single-window behavior. */
    init_oracle(&state, 1, 1, 0u, (Dsp54OracleScenario)4);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    dsp54_descriptor_oracle_observe(&state, &zero_c4, 200u, 12u);
    dsp54_descriptor_oracle_observe(&state, &kindc_rise, 201u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 0u);
    CHECK(state.admitted_windows == 0u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_tracks_queue(&state));
}

static void run_kindc_single_first_window_style(
    const Dsp54Rom6RequestRow *first_pop,
    const Dsp54Rom6RequestRow *alternate_pop,
    Dsp54OracleFirstPopStyle expected_style)
{
    Dsp54DescriptorOracle state;
    Dsp54DescriptorOracle bad_preclear;
    Dsp54DescriptorOracle switched_poll;
    Dsp54DescriptorOracle switched_style;
    Dsp54Rom6RequestRow zero_c4 = row(0u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_c4 = row(1u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow transient = row(0u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow native_after_drain = row(2u, 12u, 4u, 1u, 1u);
    unsigned i;

    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KINDC_SINGLE);
    dsp54_descriptor_oracle_observe(&state, &zero_c4, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_c4, 101u, 12u);
    CHECK(state.state == DSP54_ORACLE_ARMED);
    CHECK(state.accepted_kind == 12u);
    CHECK(state.accepted_parameter == 4u);
    CHECK(state.deadline == 485u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 484u));
    CHECK(dsp54_descriptor_oracle_due(&state, 485u));
    finish_due_window(&state, 485u, 32u, 1u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(dsp54_descriptor_oracle_claim(&state, 485u));
    CHECK(!dsp54_descriptor_oracle_claim(&state, 485u));

    /* Native may briefly publish raw0/work1 before the uploaded-reader
     * preclear is complete. Polling can tolerate it; a real pop cannot. */
    dsp54_descriptor_oracle_observe(&state, &transient, 486u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    CHECK(state.queued_words == 32u);
    bad_preclear = state;
    CHECK(dsp54_descriptor_oracle_prepop(&bad_preclear, &transient) == -1);
    CHECK(bad_preclear.state == DSP54_ORACLE_ERROR);
    CHECK(bad_preclear.queued_words == 32u);
    CHECK(state.queued_words == 32u);

    /* The first validated P27 pop chooses one of the two proven native
     * lineages. Switching style mid-window fails before accounting a word. */
    CHECK(dsp54_descriptor_oracle_prepop(&state, first_pop) == 1);
    CHECK(state.first_pop_style == expected_style);
    switched_poll = state;
    dsp54_descriptor_oracle_observe(&switched_poll, alternate_pop, 487u, 12u);
    CHECK(switched_poll.state == DSP54_ORACLE_ERROR);
    CHECK(switched_poll.queued_words == 32u);
    switched_style = state;
    CHECK(dsp54_descriptor_oracle_prepop(&switched_style, alternate_pop) == -1);
    CHECK(switched_style.state == DSP54_ORACLE_ERROR);
    CHECK(switched_style.queued_words == 32u);
    CHECK(state.queued_words == 32u);
    dsp54_descriptor_oracle_consume(&state);
    for (i = 1u; i < 31u; ++i) {
        CHECK(dsp54_descriptor_oracle_prepop(&state, first_pop) == 1);
        dsp54_descriptor_oracle_consume(&state);
        CHECK(state.state == DSP54_ORACLE_WAIT_FILL_DONE);
    }
    CHECK(state.queued_words == 1u);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(dsp54_descriptor_oracle_prepop(&state, first_pop) == 1);
    dsp54_descriptor_oracle_consume(&state);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 0u);

    /* Native resident 2/work1 progress cannot reopen a completed singleton. */
    dsp54_descriptor_oracle_observe(&state, &native_after_drain, 500u, 12u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
    CHECK(!dsp54_descriptor_oracle_claim(&state, 500u));
}

static void test_kindc_single_locks_both_first_window_phases(void)
{
    Dsp54Rom6RequestRow resident = row(1u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow uploaded = row(0u, 12u, 4u, 2u, 1u);

    run_kindc_single_first_window_style(&resident, &uploaded,
        DSP54_ORACLE_FIRST_POP_RESIDENT_FILL);
    run_kindc_single_first_window_style(&uploaded, &resident,
        DSP54_ORACLE_FIRST_POP_UPLOADED_PROCESSING);
}

static void test_kindc_single_drain_clears_untaken_claim(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero_c4 = row(0u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_c4 = row(1u, 12u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow resident = row(1u, 12u, 4u, 1u, 1u);
    unsigned i;

    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KINDC_SINGLE);
    dsp54_descriptor_oracle_observe(&state, &zero_c4, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_c4, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);

    /* Leave the one-shot claim untaken while the queued window drains. */
    for (i = 0u; i < 32u; ++i) {
        CHECK(dsp54_descriptor_oracle_prepop(&state, &resident) == 1);
        dsp54_descriptor_oracle_consume(&state);
    }
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 32u);
    CHECK(state.admitted_windows == 1u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
    CHECK(!dsp54_descriptor_oracle_claim(&state, 485u));
}

static void consume_window(Dsp54DescriptorOracle *state,
                           const Dsp54Rom6RequestRow *prepop_row)
{
    unsigned i;

    CHECK(dsp54_descriptor_oracle_tracks_queue(state));
    CHECK(state->queued_words == 32u);
    for (i = 0u; i < 32u; ++i) {
        unsigned before = state->queued_words;
        CHECK(dsp54_descriptor_oracle_prepop(state, prepop_row) == 1);
        /* Validation is deliberately separate from accounting: a caller
         * cannot lose a word merely by checking the current request row. */
        CHECK(state->queued_words == before);
        dsp54_descriptor_oracle_consume(state);
        CHECK(state->queued_words == before - 1u);
    }
}

static void finish_due_window(Dsp54DescriptorOracle *state,
                              uint64_t expected_due,
                              uint64_t expected_cursor,
                              unsigned expected_admissions)
{
    CHECK(state->deadline == expected_due);
    CHECK(expected_due > 0u);
    CHECK(!dsp54_descriptor_oracle_due(state, expected_due - 1u));
    CHECK(dsp54_descriptor_oracle_due(state, expected_due));
    dsp54_descriptor_oracle_finish(state, COBBA_RF_WINDOW_OK, expected_due);
    CHECK(state->cursor == expected_cursor);
    CHECK(state->admitted_windows == expected_admissions);
    CHECK(state->queued_words == 32u);
}

static void test_kind9_rearm_rejects_bad_prepop_and_wrong_progress(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_94 = row(1u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow prepop_02_94 = row(0u, 9u, 4u, 2u, 1u);
    Dsp54Rom6RequestRow row_01_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow row_00_94 = row(0u, 9u, 4u, 0u, 1u);
    Dsp54Rom6RequestRow row_00_91 = row(0u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_50_91 = row(5u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_50_11 = row(5u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow wrong_work = row(5u, 9u, 1u, 1u, 1u);
    Dsp54Rom6RequestRow wrong_parameter = row(0u, 9u, 2u, 1u, 1u);

    /* A wrong actual pre-pop phase errors without accounting even one word. */
    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    CHECK(dsp54_descriptor_oracle_prepop(&state, &wrong_parameter) == -1);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.queued_words == 32u);
    CHECK(state.cursor == 32u);

    /* A later request edge cannot arm W3 while W2 is still queued. The
     * queue remains unconsumed and the changed tuple is terminal. */
    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    consume_window(&state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(&state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 501u, 12u);
    finish_due_window(&state, 885u, 64u, 2u);
    dsp54_descriptor_oracle_observe(&state, &row_50_91, 1000u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.admitted_windows == 2u);
    CHECK(state.queued_words == 32u);
    CHECK(state.cursor == 64u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));

    /* A valid lineage cannot be replaced by a different parameter or work
     * value while the completion sequence is progressing. */
    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    consume_window(&state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(&state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 501u, 12u);
    finish_due_window(&state, 885u, 64u, 2u);
    consume_window(&state, &row_01_94);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 1000u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_94, 1001u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_91, 1002u, 12u);
    dsp54_descriptor_oracle_observe(&state, &wrong_work, 1003u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.admitted_windows == 2u);
    CHECK(state.cursor == 64u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 1003u));

    /* Correct progress can arm W3, but a parameter change at its actual P27
     * boundary stops before the first word is accounted. */
    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    consume_window(&state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(&state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 501u, 12u);
    finish_due_window(&state, 885u, 64u, 2u);
    consume_window(&state, &row_01_94);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 1000u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_94, 1001u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_91, 1002u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_50_91, 1003u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_REARM_KIND);
    dsp54_descriptor_oracle_observe(&state, &row_50_11, 1004u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    finish_due_window(&state, 1388u, 96u, 3u);
    CHECK(dsp54_descriptor_oracle_prepop(&state, &wrong_parameter) == -1);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.queued_words == 32u);
    CHECK(state.cursor == 96u);
}

static void test_kind9_rearm_has_exact_aligned_finite_bound(void)
{
    Dsp54DescriptorOracle state;
    CHECK(dsp54_oracle_window_limit(DSP54_ORACLE_SCENARIO_KIND9_REARM) == 8u);
    init_oracle(&state, 1, 1, UINT64_MAX - 255u,
                DSP54_ORACLE_SCENARIO_KIND9_REARM);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    init_oracle(&state, 1, 1, UINT64_MAX - 257u,
                DSP54_ORACLE_SCENARIO_KIND9_REARM);
    CHECK(state.state == DSP54_ORACLE_WAIT_ZERO);
}

static void test_kind9_transition_waits_for_kind1_after_transient(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_94 = row(1u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow prepop_02_94 = row(0u, 9u, 4u, 2u, 1u);
    Dsp54Rom6RequestRow row_01_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow row_50_91 = row(5u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_50_11 = row(5u, 1u, 1u, 0u, 1u);

    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    consume_window(&state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(&state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 501u, 12u);
    finish_due_window(&state, 885u, 64u, 2u);
    consume_window(&state, &row_01_94);
    CHECK(state.state == DSP54_ORACLE_WAIT_REARM);

    /* The sampled kind9 tuple is only the transient before resident2427;
     * it must wait without a deadline. One later valid kind1 tuple suffices. */
    dsp54_descriptor_oracle_observe(&state, &row_50_91, 1000u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_REARM_KIND);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
    dsp54_descriptor_oracle_observe(&state, &row_50_11, 1012u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 1396u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 1395u));
    CHECK(dsp54_descriptor_oracle_due(&state, 1396u));
    CHECK(state.admitted_windows == 2u);
    CHECK(state.cursor == 64u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 1396u));
}

static void prepare_kind9_rearm_after_first_64(Dsp54DescriptorOracle *state)
{
    Dsp54Rom6RequestRow zero_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_94 = row(1u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow prepop_02_94 = row(0u, 9u, 4u, 2u, 1u);
    Dsp54Rom6RequestRow row_01_94 = row(0u, 9u, 4u, 1u, 1u);

    init_oracle(state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(state, &rise_94, 101u, 12u);
    finish_due_window(state, 485u, 32u, 1u);
    CHECK(dsp54_descriptor_oracle_claim(state, 485u));
    consume_window(state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(state, &row_01_94, 501u, 12u);
    finish_due_window(state, 885u, 64u, 2u);
    CHECK(!dsp54_descriptor_oracle_claim(state, 885u));
    consume_window(state, &row_01_94);
    CHECK(state->state == DSP54_ORACLE_WAIT_REARM);
    CHECK(state->cursor == 64u);
    CHECK(state->admitted_windows == 2u);
    CHECK(state->queued_words == 0u);
}

static void test_kind9_transition_to_kind1_is_eight_finite_windows(void)
{
    Dsp54DescriptorOracle state;
    Dsp54DescriptorOracle early_zero_copy;
    Dsp54Rom6RequestRow row_01_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow row_00_94 = row(0u, 9u, 4u, 0u, 1u);
    Dsp54Rom6RequestRow row_00_91 = row(0u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_50_91 = row(5u, 9u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_50_11 = row(5u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_40_11 = row(4u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_30_11 = row(3u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_20_11 = row(2u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_10_11 = row(1u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_00_11_zero = row(0u, 1u, 1u, 0u, 1u);
    Dsp54Rom6RequestRow row_00_11_opaque = row(0u, 1u, 1u, 0xFFFEu, 1u);
    Dsp54Rom6RequestRow row_00_11_other_work = row(0u, 1u, 1u, 0x0001u, 1u);
    const Dsp54Rom6RequestRow *fill_rows[] = {
        &row_50_11, &row_40_11, &row_30_11, &row_20_11
    };
    const Dsp54Rom6RequestRow *next_rows[] = {
        &row_40_11, &row_30_11, &row_20_11, &row_10_11
    };
    const uint64_t due_times[] = { 1674u, 2060u, 2446u };
    unsigned w;

    CHECK(dsp54_oracle_window_limit(DSP54_ORACLE_SCENARIO_KIND9_REARM) == 8u);
    prepare_kind9_rearm_after_first_64(&state);

    /* A kind9/raw5 completion row is the observed transient before resident
     * 2427 clears bit3. It waits and cannot create an early third deadline. */
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 900u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_94, 901u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_00_91, 902u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_50_91, 903u, 12u);
    CHECK(state.state == DSP54_ORACLE_WAIT_REARM_KIND);
    CHECK(state.cursor == 64u);
    CHECK(state.admitted_windows == 2u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));

    /* The actual kind1/1, raw5 tuple arms W3. The opaque word is not a
     * completion count or a substitute for the request identity. */
    dsp54_descriptor_oracle_observe(&state, &row_50_11, 904u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 1288u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 1287u));
    CHECK(dsp54_descriptor_oracle_due(&state, 1288u));
    finish_due_window(&state, 1288u, 96u, 3u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 1288u));
    consume_window(&state, &row_50_11);
    CHECK(state.state == DSP54_ORACLE_WAIT_REARM_PROGRESS);
    dsp54_descriptor_oracle_observe(&state, &row_50_11, 1289u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_40_11, 1290u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 1674u);

    /* W4..W6 each read the admission count on every pre-pop, then wait for
     * the post-drain one-step decrement before setting the next deadline. */
    for (w = 0u; w < 3u; ++w) {
        uint64_t now = due_times[w];
        uint64_t expected_due = due_times[w] + 386u;
        finish_due_window(&state, due_times[w], 128u + 32u * w, 4u + w);
        CHECK(!dsp54_descriptor_oracle_claim(&state, due_times[w]));
        consume_window(&state, fill_rows[w + 1u]);
        CHECK(state.state == DSP54_ORACLE_WAIT_REARM_PROGRESS);
        dsp54_descriptor_oracle_observe(&state, fill_rows[w + 1u], ++now, 12u);
        CHECK(state.state == DSP54_ORACLE_WAIT_REARM_PROGRESS);
        CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
        dsp54_descriptor_oracle_observe(&state, next_rows[w + 1u], ++now, 12u);
        CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
        CHECK(state.deadline == expected_due);
    }

    /* W7 remains a raw-fill read at count1. A zero observed before its last
     * pop rejects on a copy and leaves the real queued window untouched. */
    finish_due_window(&state, 2832u, 224u, 7u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 2832u));
    early_zero_copy = state;
    CHECK(dsp54_descriptor_oracle_prepop(&early_zero_copy,
                                         &row_00_11_opaque) == -1);
    CHECK(early_zero_copy.state == DSP54_ORACLE_ERROR);
    CHECK(early_zero_copy.cursor == 224u);
    CHECK(early_zero_copy.queued_words == 32u);
    CHECK(state.queued_words == 32u);
    consume_window(&state, &row_10_11);

    /* After W7 actually drains, raw0 arms W8. Work is opaque: it may carry
     * the copied 022E value and can change before any W8 pre-pop. */
    dsp54_descriptor_oracle_observe(&state, &row_00_11_zero, 2833u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 3217u);
    CHECK(state.cursor == 224u);
    CHECK(state.admitted_windows == 7u);
    CHECK(state.queued_words == 0u);
    dsp54_descriptor_oracle_observe(&state, &row_00_11_opaque, 2834u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 3217u);
    CHECK(!dsp54_descriptor_oracle_due(&state, 3216u));
    CHECK(state.cursor == 224u);
    CHECK(state.admitted_windows == 7u);
    CHECK(state.queued_words == 0u);
    finish_due_window(&state, 3217u, 256u, 8u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 3217u));
    consume_window(&state, &row_00_11_other_work);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 256u);
    CHECK(state.admitted_windows == 8u);
    CHECK(state.queued_words == 0u);
    CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
    CHECK(!dsp54_descriptor_oracle_claim(&state, 3217u));
    dsp54_descriptor_oracle_observe(&state, &row_00_11_opaque, 3218u, 12u);
    CHECK(state.state == DSP54_ORACLE_DONE);
    CHECK(state.cursor == 256u);
    CHECK(state.admitted_windows == 8u);
}

static void test_kind9_transition_requires_final_kind1_request(void)
{
    Dsp54DescriptorOracle state;
    Dsp54Rom6RequestRow zero_94 = row(0u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow rise_94 = row(1u, 9u, 4u, 1u, 1u);
    Dsp54Rom6RequestRow prepop_02_94 = row(0u, 9u, 4u, 2u, 1u);
    Dsp54Rom6RequestRow row_01_94 = row(0u, 9u, 4u, 1u, 1u);
    const Dsp54Rom6RequestRow bad_rows[] = {
        { 5u, 2u, 1u, 0u, 1u }, /* unrelated kind */
        { 5u, 1u, 2u, 0u, 1u }, /* wrong parameter */
        { 4u, 1u, 1u, 0u, 1u }, /* wrong raw-fill count */
        { 5u, 1u, 1u, 0u, 0u }  /* redacted rather than observed */
    };
    unsigned i;

    /* Even the final tuple cannot rearm while the second 32-word queue is
     * live. The request transition becomes eligible only after all64 pops. */
    init_oracle(&state, 1, 1, 0u, DSP54_ORACLE_SCENARIO_KIND9_REARM);
    dsp54_descriptor_oracle_observe(&state, &zero_94, 100u, 12u);
    dsp54_descriptor_oracle_observe(&state, &rise_94, 101u, 12u);
    finish_due_window(&state, 485u, 32u, 1u);
    consume_window(&state, &prepop_02_94);
    dsp54_descriptor_oracle_observe(&state, &prepop_02_94, 500u, 12u);
    dsp54_descriptor_oracle_observe(&state, &row_01_94, 501u, 12u);
    finish_due_window(&state, 885u, 64u, 2u);
    dsp54_descriptor_oracle_observe(&state,
        &(Dsp54Rom6RequestRow){ 5u, 1u, 1u, 0u, 1u }, 900u, 12u);
    CHECK(state.state == DSP54_ORACLE_ERROR);
    CHECK(state.cursor == 64u);
    CHECK(state.admitted_windows == 2u);
    CHECK(state.queued_words == 32u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 900u));

    /* A final kind1 tuple is sufficient immediately after the true 64-word
     * drain; tick sampling need not expose each intermediate native store. */
    prepare_kind9_rearm_after_first_64(&state);
    dsp54_descriptor_oracle_observe(&state,
        &(Dsp54Rom6RequestRow){ 5u, 1u, 1u, 0u, 1u }, 900u, 12u);
    CHECK(state.state == DSP54_ORACLE_REARM_ARMED);
    CHECK(state.deadline == 1284u);
    CHECK(state.cursor == 64u);
    CHECK(state.admitted_windows == 2u);
    CHECK(!dsp54_descriptor_oracle_claim(&state, 1284u));

    for (i = 0u; i < sizeof bad_rows / sizeof bad_rows[0]; ++i) {
        prepare_kind9_rearm_after_first_64(&state);
        dsp54_descriptor_oracle_observe(&state, &bad_rows[i], 900u, 12u);
        CHECK(state.state == DSP54_ORACLE_ERROR);
        CHECK(state.cursor == 64u);
        CHECK(state.admitted_windows == 2u);
        CHECK(state.queued_words == 0u);
        CHECK(!dsp54_descriptor_oracle_due(&state, UINT64_MAX));
        CHECK(!dsp54_descriptor_oracle_claim(&state, 900u));
    }
}

int main(void)
{
    test_invalid_rows_cannot_create_zero_or_arm();
    test_profile_gate_and_invalid_binding();
    test_kind1_and_kind9_arm_one_bounded_window();
    test_unsupported_edge_and_admission_failure_are_terminal();
    test_two_window_mode_has_one_diagnostic_claim();
    test_two_window_admission_failures_do_not_retry();
    test_two_window_changed_request_is_terminal();
    test_kind9_target_ignores_other_requests_and_latches_identity();
    test_kind9_target_admits_second_window_without_second_claim();
    test_kind9_second_admission_failure_is_atomic();
    test_kindc_single_requires_fresh_zero_and_rejects_retired_mode();
    test_kindc_single_locks_both_first_window_phases();
    test_kindc_single_drain_clears_untaken_claim();
    test_kind9_rearm_rejects_bad_prepop_and_wrong_progress();
    test_kind9_rearm_has_exact_aligned_finite_bound();
    test_kind9_transition_waits_for_kind1_after_transient();
    test_kind9_transition_to_kind1_is_eight_finite_windows();
    test_kind9_transition_requires_final_kind1_request();
    if (failures) {
        fprintf(stderr, "descriptor oracle: %u check(s) failed\n", failures);
        return 1;
    }
    puts("descriptor oracle: all checks passed");
    return 0;
}
