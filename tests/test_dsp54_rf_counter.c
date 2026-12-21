#include <stdint.h>
#include <stdio.h>

#include "dsp54_rf_counter.h"

static unsigned failures;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        failures++; \
    } \
} while (0)

static int same_state(const Dsp54RfCounter *a, const Dsp54RfCounter *b)
{
    return a->top == b->top && a->coarse_top == b->coarse_top &&
           a->loaded_count == b->loaded_count &&
           a->loaded_rollovers == b->loaded_rollovers &&
           a->anchor_tick == b->anchor_tick &&
           a->epoch_generation == b->epoch_generation &&
           a->configured == b->configured &&
           a->valid == b->valid;
}

static void test_top4999_wrap_and_load_zero(void)
{
    Dsp54RfCounter counter;
    uint16_t value = 0xffffu;
    uint64_t tick = UINT64_MAX;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_UNLOADED);
    CHECK(dsp54_rf_counter_load(&counter, 0u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);
    CHECK(dsp54_rf_counter_read(&counter, 5099u, &value) ==
          DSP54_RF_COUNTER_OK && value == 4999u);
    CHECK(dsp54_rf_counter_read(&counter, 5100u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 5100u, 0u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 5100u);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 5100u, 0u, DSP54_RF_COUNTER_STRICTLY_FUTURE,
              &tick) == DSP54_RF_COUNTER_OK && tick == 10100u);
}

static void test_frame_targets_and_unreachable_target(void)
{
    Dsp54RfCounter counter;
    uint64_t tick = UINT64_MAX;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 10000u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 3700u, 10000u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 10000u, 2000u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 13300u);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 10000u, 3800u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 10100u);
    tick = 0x123456789abcdef0ULL;
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 10000u, 15000u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_NO_MATCH &&
          tick == 0x123456789abcdef0ULL);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 10000u, 3700u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 10000u);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 10000u, 3700u, DSP54_RF_COUNTER_STRICTLY_FUTURE,
              &tick) == DSP54_RF_COUNTER_OK && tick == 15000u);
}

/* The explicit signed-phase query is provisional and used by PA09 only.
 * Shared/P04 deadlines keep the legacy unsigned interpretation. */
static void test_provisional_signed_phase_targets(void)
{
    Dsp54RfCounter counter;
    uint64_t tick = UINT64_MAX;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 994u, 100u) ==
          DSP54_RF_COUNTER_OK);

    /* 0xF529 is -2775; within a 5000-QS cycle its phase is 2225.
     * From current phase 994 that is 1231 QS ahead. */
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xF529u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 1331u);

    /* Signed -1 and -period are the two accepted wrap boundaries. */
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xFFFFu, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 4105u);
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xEC78u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 4106u);

    /* -5001 is just outside this period and must not be wrapped repeatedly. */
    tick = 0x123456789abcdef0ULL;
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xEC77u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_NO_MATCH &&
          tick == 0x123456789abcdef0ULL);
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0x1388u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_NO_MATCH &&
          tick == 0x123456789abcdef0ULL);

    /* A target already on the current signed phase follows caller policy. */
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xF05Au, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 100u);
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xF05Au, DSP54_RF_COUNTER_STRICTLY_FUTURE,
              &tick) == DSP54_RF_COUNTER_OK && tick == 5100u);

    /* The unsigned P04 path does not reinterpret either an ordinary
     * negative-looking word or a small negative offset. PA09 opts into the
     * explicit signed-phase query in its bridge-port fixture. */
    tick = 0x123456789abcdef0ULL;
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 100u, 0xF529u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_NO_MATCH &&
          tick == 0x123456789abcdef0ULL);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 100u, 0xFFA4u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_NO_MATCH &&
          tick == 0x123456789abcdef0ULL);

    /* With full-width top, 0xF529 is an ordinary positive target, not a
     * signed offset; this keeps the legacy in-range interpretation intact. */
    CHECK(dsp54_rf_counter_configure(&counter, UINT16_MAX, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 994u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_next_signed_phase_equality_tick(
              &counter, 100u, 0xF529u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &tick) == DSP54_RF_COUNTER_OK && tick == 61867u);
}

static void test_reprogram_and_rejected_writes(void)
{
    Dsp54RfCounter counter;
    Dsp54RfCounter before;
    uint16_t value = 0u;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 3700u, 100u) ==
          DSP54_RF_COUNTER_OK);

    before = counter;
    CHECK(dsp54_rf_counter_load(&counter, 65536u, 100u) ==
          DSP54_RF_COUNTER_OUT_OF_RANGE && same_state(&counter, &before));
    CHECK(dsp54_rf_counter_configure(&counter, 65536u, 100u) ==
          DSP54_RF_COUNTER_OUT_OF_RANGE && same_state(&counter, &before));
    CHECK(dsp54_rf_counter_configure(&counter, 6000u, 99u) ==
          DSP54_RF_COUNTER_TIME_REWOUND && same_state(&counter, &before));
    CHECK(dsp54_rf_counter_load(&counter, 1u, 99u) ==
          DSP54_RF_COUNTER_TIME_REWOUND && same_state(&counter, &before));
    CHECK(dsp54_rf_counter_read(&counter, 99u, &value) ==
          DSP54_RF_COUNTER_TIME_REWOUND && same_state(&counter, &before));
    CHECK(dsp54_rf_counter_configure(&counter, 6000u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(counter.top == 6000u && counter.loaded_count == 3700u &&
          counter.anchor_tick == 100u && counter.valid);

    /* Bench B08: reducing top below the live count wraps the counter.
     * An above-top load is initially visible before normalization. */
    CHECK(dsp54_rf_counter_configure(&counter, 31u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(counter.top == 31u && counter.loaded_count == 0u);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_OK && value == 1u);
    CHECK(dsp54_rf_counter_load(&counter, 16u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 267u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_OK && value == 267u);
    CHECK(dsp54_rf_counter_read(&counter, 101u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);
    CHECK(dsp54_rf_counter_read(&counter, 102u, &value) ==
          DSP54_RF_COUNTER_OK && value == 1u);
    {
        uint64_t tick = 0u;
        CHECK(dsp54_rf_counter_next_equality_tick(
                  &counter, 100u, 0u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
                  &tick) == DSP54_RF_COUNTER_OK && tick == 101u);
        CHECK(dsp54_rf_counter_next_equality_tick(
                  &counter, 100u, 17u, DSP54_RF_COUNTER_STRICTLY_FUTURE,
                  &tick) == DSP54_RF_COUNTER_OK && tick == 118u);
    }
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 101u, &value) ==
          DSP54_RF_COUNTER_OK && value == 1u);
    CHECK(dsp54_rf_counter_load(&counter, 31u, 101u) ==
          DSP54_RF_COUNTER_OK);
    counter.loaded_rollovers = 511u;
    CHECK(dsp54_rf_counter_configure(&counter, 15u, 101u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 101u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);

    CHECK(dsp54_rf_counter_disable(&counter) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_DISABLED);
    CHECK(dsp54_rf_counter_load(&counter, 0u, 100u) ==
          DSP54_RF_COUNTER_DISABLED);
    CHECK(dsp54_rf_counter_configure(&counter, 2000u, 100u) ==
          DSP54_RF_COUNTER_OK && !counter.valid);
    CHECK(dsp54_rf_counter_read(&counter, 100u, &value) ==
          DSP54_RF_COUNTER_UNLOADED);
}

static void test_epoch_generation(void)
{
    Dsp54RfCounter counter;
    uint32_t epoch;

    dsp54_rf_counter_init(&counter);
    CHECK(counter.epoch_generation == 1u);
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 100u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 100u, 100u) ==
          DSP54_RF_COUNTER_OK);
    epoch = counter.epoch_generation;

    /* Same-phase P0D writes, including the one-tick hardware-edge
     * tolerance, preserve the queued timing epoch. */
    CHECK(dsp54_rf_counter_load(&counter, 101u, 100u) ==
          DSP54_RF_COUNTER_OK && counter.epoch_generation == epoch);
    CHECK(dsp54_rf_counter_load(&counter, 100u, 100u) ==
          DSP54_RF_COUNTER_OK && counter.epoch_generation == epoch);

    CHECK(dsp54_rf_counter_load(&counter, 200u, 100u) ==
          DSP54_RF_COUNTER_OK && counter.epoch_generation != epoch);
    epoch = counter.epoch_generation;
    CHECK(dsp54_rf_counter_configure(&counter, 4999u, 100u) ==
          DSP54_RF_COUNTER_OK && counter.epoch_generation == epoch);
    CHECK(dsp54_rf_counter_configure(&counter, 5999u, 100u) ==
          DSP54_RF_COUNTER_OK && counter.epoch_generation != epoch);

    counter.epoch_generation = UINT32_MAX;
    CHECK(dsp54_rf_counter_disable(&counter) == DSP54_RF_COUNTER_OK &&
          counter.epoch_generation == 1u);
}

static void test_boundary_period_and_overflow(void)
{
    Dsp54RfCounter counter;
    uint16_t value = 0u;
    uint64_t tick = 0u;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, UINT16_MAX, 7u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, UINT16_MAX, 7u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, 8u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, 8u, UINT16_MAX,
              DSP54_RF_COUNTER_INCLUDE_CURRENT, &tick) ==
          DSP54_RF_COUNTER_OK && tick == 65543u);
    CHECK(dsp54_rf_counter_load(&counter, 0u, UINT64_MAX) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_next_equality_tick(
              &counter, UINT64_MAX, 0u,
              DSP54_RF_COUNTER_STRICTLY_FUTURE, &tick) ==
          DSP54_RF_COUNTER_TIME_OVERFLOW);
    CHECK(dsp54_rf_counter_read(&counter, UINT64_MAX - 1u, &value) ==
          DSP54_RF_COUNTER_TIME_REWOUND);
}

static void test_rollover_readback(void)
{
    Dsp54RfCounter counter;
    uint16_t value = 0xffffu;

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 0u, &value) ==
          DSP54_RF_COUNTER_DISABLED && value == 0xffffu);
    CHECK(dsp54_rf_counter_configure(&counter, 15u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 1368u, &value) ==
          DSP54_RF_COUNTER_OK && value == 85u);
    CHECK(dsp54_rf_counter_load(&counter, 3u, 1368u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 1380u, &value) ==
          DSP54_RF_COUNTER_OK && value == 85u);
    CHECK(dsp54_rf_counter_configure(&counter, 31u, 1380u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 1397u, &value) ==
          DSP54_RF_COUNTER_OK && value == 86u);
    CHECK(dsp54_rf_counter_read(&counter, 1397u, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);

    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 1u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 1368u, &value) ==
          DSP54_RF_COUNTER_OK && value == 172u);
    /* Adding a nonzero phase to UINT64_MAX before division would lose a
     * P10 carry. Reprogramming must see the same pair as separate reads. */
    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 511u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 7u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read(&counter, UINT64_MAX, &value) ==
          DSP54_RF_COUNTER_OK && value == 6u);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, UINT64_MAX, &value) ==
          DSP54_RF_COUNTER_OK && value == 0u);
    CHECK(dsp54_rf_counter_configure(&counter, 5u, UINT64_MAX) ==
          DSP54_RF_COUNTER_OK);
    CHECK(counter.loaded_count == 0u && counter.loaded_rollovers == 1u);
    /* A period-one counter exercises quotient overflow without advancing
     * any external timer or wrapping the monotonic input timestamp. */
    dsp54_rf_counter_init(&counter);
    CHECK(dsp54_rf_counter_configure(&counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_load(&counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, UINT64_MAX, &value) ==
          DSP54_RF_COUNTER_OK && value == 511u);
    CHECK(dsp54_rf_counter_read_rollovers(&counter, 0u, NULL) ==
          DSP54_RF_COUNTER_INVALID_ARGUMENT);
}

/* Reference each predicted equality against a tick-by-tick walk. Include
 * loads outside either terminal, parked targets and period one. */
static void test_cascade(void)
{
    for (unsigned ft = 0; ft < 5; ++ft)
    for (unsigned ct = 0; ct < 6; ++ct)
    for (unsigned start = 0; start <= ft + 1; ++start)
    for (unsigned load = 0; load <= ct + 1; ++load)
    for (unsigned cmp = 0; cmp <= ct + 1; ++cmp) {
        Dsp54RfCounter c;
        uint64_t tick = 0;
        uint16_t fine = start, coarse = load;
        dsp54_rf_counter_init(&c);
        CHECK(c.coarse_top == 511u);
        CHECK(!dsp54_rf_counter_configure(&c, ft, 0));
        CHECK(!dsp54_rf_counter_load(&c, start, 9u));
        CHECK(!dsp54_rf_counter_write_coarse(&c, 9u, 1, ct));
        CHECK(!dsp54_rf_counter_write_coarse(&c, 9u, 0, load));
        Dsp54RfCounterStatus result = dsp54_rf_counter_next_coarse(
            &c, 9u, cmp, &tick);
        uint64_t first = 0;
        for (uint64_t t = 9u; t < 90u; ++t) {
            uint16_t v = 0;
            CHECK(!dsp54_rf_counter_read(&c, t, &v) && v == fine);
            CHECK(!dsp54_rf_counter_read_rollovers(&c, t, &v) && v == coarse);
            uint16_t previous = coarse;
            if (fine == ft)
                coarse = coarse >= ct ? 0 : coarse + 1;
            fine = fine >= ft ? 0 : fine + 1;
            if (!first && previous != coarse && coarse == cmp)
                first = t + 1u;
        }
        CHECK(result == (first ? DSP54_RF_COUNTER_OK : DSP54_RF_COUNTER_NO_MATCH));
        CHECK(tick == first);
    }
    Dsp54RfCounter c;
    uint64_t tick;
    dsp54_rf_counter_init(&c);
    CHECK(!dsp54_rf_counter_configure(&c, 4999, 0));
    CHECK(!dsp54_rf_counter_load(&c, 500, UINT64_MAX - 10));
    CHECK(dsp54_rf_counter_next_coarse(&c, UINT64_MAX, 1, &tick) ==
          DSP54_RF_COUNTER_TIME_OVERFLOW);
    CHECK(dsp54_rf_counter_write_coarse(&c, 0u, 1, 3) ==
          DSP54_RF_COUNTER_TIME_REWOUND);
    CHECK(c.coarse_top == 511u);
}

int main(void)
{
    test_top4999_wrap_and_load_zero();
    test_frame_targets_and_unreachable_target();
    test_provisional_signed_phase_targets();
    test_reprogram_and_rejected_writes();
    test_epoch_generation();
    test_boundary_period_and_overflow();
    test_rollover_readback();
    test_cascade();
    if (failures == 0u)
        fprintf(stderr, "dsp54_rf_counter PASS\n");
    return failures != 0u;
}
