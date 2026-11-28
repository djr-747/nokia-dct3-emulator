#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dsp54_bridge_timed_output.h"

static unsigned failures;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        failures++; \
    } \
} while (0)

#define RTC_AT(tick) ((uint64_t)(tick) * UINT64_C(12))

static void setup_counter(Dsp54RfCounter *counter, uint32_t top,
                          uint32_t count, uint64_t anchor_tick)
{
    dsp54_rf_counter_init(counter);
    CHECK(dsp54_rf_counter_configure(counter, top, anchor_tick) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(counter, count, anchor_tick) ==
          DSP54_RF_COUNTER_OK);
}

static int same_output(const Dsp54BridgeTimedOutput *a,
                       const Dsp54BridgeTimedOutput *b)
{
    return a->staged_p30 == b->staged_p30 &&
           a->staged_p31 == b->staged_p31 &&
           a->staged_p32 == b->staged_p32 &&
           a->staged_valid_mask == b->staged_valid_mask &&
           a->target == b->target &&
           a->target_valid == b->target_valid &&
           a->pending == b->pending &&
           a->pending_valid_mask == b->pending_valid_mask &&
           a->pending_p30 == b->pending_p30 &&
           a->pending_p31 == b->pending_p31 &&
           a->pending_p32 == b->pending_p32 &&
           a->deadline_rtc_mono == b->deadline_rtc_mono &&
           a->generation == b->generation &&
           a->deadline_valid == b->deadline_valid &&
           a->schedule_status == b->schedule_status;
}

static int same_counter(const Dsp54RfCounter *a, const Dsp54RfCounter *b)
{
    return a->top == b->top &&
           a->loaded_count == b->loaded_count &&
           a->anchor_tick == b->anchor_tick &&
           a->configured == b->configured &&
           a->valid == b->valid;
}

static int same_event(const Dsp54BridgeTimedOutputEvent *a,
                      const Dsp54BridgeTimedOutputEvent *b)
{
    return a->target == b->target &&
           a->p30 == b->p30 &&
           a->p31 == b->p31 &&
           a->p32 == b->p32 &&
           a->valid_mask == b->valid_mask &&
           a->deadline_rtc_mono == b->deadline_rtc_mono &&
           a->delivery_rtc_mono == b->delivery_rtc_mono &&
           a->generation == b->generation;
}

static void stage_tuple(Dsp54BridgeTimedOutput *state,
                        uint16_t p30, uint16_t p31, uint16_t p32)
{
    CHECK(dsp54_bridge_timed_output_stage(state, 0x30u, p30));
    CHECK(dsp54_bridge_timed_output_stage(state, 0x31u, p31));
    CHECK(dsp54_bridge_timed_output_stage(state, 0x32u, p32));
}

static void test_equality_wrap_retained_tuple_and_one_shot(void)
{
    Dsp54RfCounter counter;
    Dsp54BridgeTimedOutput output;
    Dsp54BridgeTimedOutputEvent event;

    setup_counter(&counter, 7u, 6u, 100u);
    dsp54_bridge_timed_output_init(&output);
    stage_tuple(&output, 0x3030u, 0x3131u, 0x3232u);

    /* Current count equals the target, so this branch's include-current
     * policy makes the scheduled equality immediately eligible. */
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(100u), 6u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(100u));
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(100u) - 1u, &event));
    CHECK(output.pending && output.deadline_valid);
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(100u), &event));
    CHECK(event.target == 6u && event.valid_mask ==
          DSP54_TIMED_OUTPUT_TUPLE_VALID);
    CHECK(event.p30 == 0x3030u && event.p31 == 0x3131u &&
          event.p32 == 0x3232u);
    CHECK(event.deadline_rtc_mono == RTC_AT(100u) &&
          event.delivery_rtc_mono == RTC_AT(100u));
    CHECK(!output.pending && !output.deadline_valid);
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(100u), &event));

    /* A later P04 snapshots the retained port latches without new writes;
     * target 1 is reached three counter ticks after the wrap. */
    CHECK(output.staged_valid_mask == DSP54_TIMED_OUTPUT_TUPLE_VALID);
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(100u), 1u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(103u));
    CHECK(output.pending_p30 == 0x3030u && output.pending_p31 == 0x3131u &&
          output.pending_p32 == 0x3232u);
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(103u) - 1u, &event));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(103u), &event));
    CHECK(event.target == 1u && event.generation == 2u &&
          event.p30 == 0x3030u && event.p31 == 0x3131u &&
          event.p32 == 0x3232u);
}

static void test_pending_tuple_is_immutable_after_staging_changes(void)
{
    Dsp54RfCounter counter;
    Dsp54BridgeTimedOutput output;
    Dsp54BridgeTimedOutputEvent event;

    setup_counter(&counter, 9u, 0u, 20u);
    dsp54_bridge_timed_output_init(&output);
    stage_tuple(&output, 0x1010u, 0x1111u, 0x1212u);
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(20u), 3u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(23u));

    stage_tuple(&output, 0xa0a0u, 0xb1b1u, 0xc2c2u);
    CHECK(output.pending_p30 == 0x1010u &&
          output.pending_p31 == 0x1111u &&
          output.pending_p32 == 0x1212u);
    CHECK(output.staged_p30 == 0xa0a0u &&
          output.staged_p31 == 0xb1b1u &&
          output.staged_p32 == 0xc2c2u);
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(23u), &event));
    CHECK(event.p30 == 0x1010u && event.p31 == 0x1111u &&
          event.p32 == 0x1212u);
}

static void test_unmatchable_then_reprogram_and_incomplete_delivery(void)
{
    Dsp54RfCounter counter;
    Dsp54BridgeTimedOutput output;
    Dsp54BridgeTimedOutputEvent event;

    setup_counter(&counter, 7u, 0u, 0u);
    dsp54_bridge_timed_output_init(&output);
    stage_tuple(&output, 0x3030u, 0x3131u, 0x3232u);
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(0u), 8u) ==
          DSP54_TIMED_OUTPUT_UNMATCHABLE);
    CHECK(output.pending && output.target_valid && !output.deadline_valid);
    CHECK(output.target == 8u && output.pending_valid_mask ==
          DSP54_TIMED_OUTPUT_TUPLE_VALID);
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(100u), &event));

    /* A P04 with no fresh staging reuses the latched tuple and can replace an
     * unmatchable target with a target that the configured counter reaches. */
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(0u), 3u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(3u));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(3u), &event));
    CHECK(event.target == 3u && event.valid_mask ==
          DSP54_TIMED_OUTPUT_TUPLE_VALID);
    CHECK(event.p30 == 0x3030u && event.p31 == 0x3131u &&
          event.p32 == 0x3232u);

    /* A P04 with zero or partial staging still yields a scheduled event; the
     * consumer can inspect valid_mask and fault on an incomplete tuple. */
    dsp54_bridge_timed_output_init(&output);
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(0u), 2u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.pending_valid_mask == 0u &&
          output.deadline_rtc_mono == RTC_AT(2u));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(2u), &event));
    CHECK(event.valid_mask == 0u && event.target == 2u);

    CHECK(dsp54_bridge_timed_output_stage(&output, 0x31u, 0x3131u));
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(2u), 3u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output.pending_valid_mask == DSP54_TIMED_OUTPUT_P31_VALID);
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(3u), &event));
    CHECK(event.valid_mask == DSP54_TIMED_OUTPUT_P31_VALID &&
          event.p30 == 0u && event.p31 == 0x3131u && event.p32 == 0u);
}

static void test_pending_before_load_and_deadline_recomputed(void)
{
    Dsp54RfCounter counter;
    Dsp54BridgeTimedOutput output;
    Dsp54BridgeTimedOutputEvent event;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 7u, 100u) ==
          DSP54_RF_COUNTER_OK);
    dsp54_bridge_timed_output_init(&output);
    CHECK(dsp54_bridge_timed_output_stage(&output, 0x30u, 0x3030u));

    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(100u), 1u) ==
          DSP54_TIMED_OUTPUT_UNMATCHABLE);
    CHECK(output.pending && !output.deadline_valid &&
          output.pending_valid_mask == DSP54_TIMED_OUTPUT_P30_VALID);
    CHECK(dsp54_bridge_timed_output_counter_changed(
              &output, &counter, RTC_AT(100u)) ==
          DSP54_TIMED_OUTPUT_UNMATCHABLE);
    CHECK(output.pending && !output.deadline_valid);

    CHECK(dsp54_rf_counter_load(&counter, 4u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_timed_output_counter_changed(
              &output, &counter, RTC_AT(100u)) == DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(105u));

    /* At tick 102 the count is 6. Reprogramming inclusive top 7 to 6
     * preserves that count and recomputes target 1 for tick 104. */
    CHECK(dsp54_rf_counter_configure(&counter, 6u, 102u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_timed_output_counter_changed(
              &output, &counter, RTC_AT(102u)) == DSP54_TIMED_OUTPUT_OK);
    CHECK(output.deadline_rtc_mono == RTC_AT(104u));
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(104u) - 1u, &event));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(104u), &event));
    CHECK(event.valid_mask == DSP54_TIMED_OUTPUT_P30_VALID &&
          event.p30 == 0x3030u && event.target == 1u);
}

static void test_reset_cancels_pending_without_changing_counter(void)
{
    Dsp54RfCounter counter;
    Dsp54RfCounter counter_before;
    Dsp54BridgeTimedOutput output;
    Dsp54BridgeTimedOutputEvent event;

    setup_counter(&counter, 7u, 0u, 0u);
    dsp54_bridge_timed_output_init(&output);
    stage_tuple(&output, 1u, 2u, 3u);
    CHECK(dsp54_bridge_timed_output_program(
              &output, &counter, RTC_AT(0u), 4u) ==
          DSP54_TIMED_OUTPUT_OK);
    counter_before = counter;

    dsp54_bridge_timed_output_init(&output);
    CHECK(!output.pending && !output.target_valid &&
          !output.deadline_valid && output.generation == 0u);
    CHECK(same_counter(&counter, &counter_before));
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output, RTC_AT(4u), &event));
}

static void test_independent_outputs_query_and_snapshot_copy(void)
{
    Dsp54RfCounter counter;
    Dsp54RfCounter counter_copy;
    Dsp54BridgeTimedOutput output_a;
    Dsp54BridgeTimedOutput output_b;
    Dsp54BridgeTimedOutput output_copy;
    Dsp54BridgeTimedOutput output_a_before_query;
    Dsp54BridgeTimedOutput output_b_before_query;
    Dsp54BridgeTimedOutput output_b_before;
    Dsp54BridgeTimedOutputEvent event_a;
    Dsp54BridgeTimedOutputEvent event_b;
    Dsp54BridgeTimedOutputEvent event_copy;
    uint64_t query_tick = UINT64_MAX;

    setup_counter(&counter, 9u, 2u, 100u);
    dsp54_bridge_timed_output_init(&output_a);
    dsp54_bridge_timed_output_init(&output_b);
    stage_tuple(&output_a, 0xa030u, 0xa131u, 0xa232u);
    stage_tuple(&output_b, 0xb030u, 0xb131u, 0xb232u);
    CHECK(dsp54_bridge_timed_output_program(
              &output_a, &counter, RTC_AT(100u), 3u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(dsp54_bridge_timed_output_program(
              &output_b, &counter, RTC_AT(100u), 6u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(output_a.deadline_rtc_mono == RTC_AT(101u));
    CHECK(output_b.deadline_rtc_mono == RTC_AT(104u));

    /* The pure timer query supplies no delivery/re-arm side effect. */
    counter_copy = counter;
    output_a_before_query = output_a;
    output_b_before_query = output_b;
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 100u, 8u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &query_tick) == DSP54_RF_COUNTER_OK && query_tick == 106u);
    CHECK(same_counter(&counter, &counter_copy));
    CHECK(same_output(&output_a, &output_a_before_query));
    CHECK(same_output(&output_b, &output_b_before_query));

    /* A same-process raw snapshot of these pointer-free state values resumes
     * the same pending event; it does not alias the original objects. */
    memcpy(&output_copy, &output_b, sizeof output_copy);
    memcpy(&counter_copy, &counter, sizeof counter_copy);
    output_b_before = output_b;
    CHECK(dsp54_bridge_timed_output_take_due(
              &output_a, RTC_AT(101u), &event_a));
    CHECK(same_output(&output_b, &output_b_before));
    CHECK(!dsp54_bridge_timed_output_take_due(
              &output_b, RTC_AT(101u), &event_b));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output_b, RTC_AT(104u), &event_b));
    CHECK(dsp54_bridge_timed_output_take_due(
              &output_copy, RTC_AT(104u), &event_copy));
    CHECK(same_event(&event_b, &event_copy));
    CHECK(event_a.p30 == 0xa030u && event_a.p31 == 0xa131u &&
          event_a.p32 == 0xa232u);
    CHECK(event_b.p30 == 0xb030u && event_b.p31 == 0xb131u &&
          event_b.p32 == 0xb232u);
    CHECK(same_counter(&counter, &counter_copy));
}

int main(void)
{
    test_equality_wrap_retained_tuple_and_one_shot();
    test_pending_tuple_is_immutable_after_staging_changes();
    test_unmatchable_then_reprogram_and_incomplete_delivery();
    test_pending_before_load_and_deadline_recomputed();
    test_reset_cancels_pending_without_changing_counter();
    test_independent_outputs_query_and_snapshot_copy();
    if (failures == 0u)
        fprintf(stderr, "dsp54_timed_output PASS\n");
    return failures != 0u;
}
