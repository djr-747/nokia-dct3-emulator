/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef TEST_DSP54_BRIDGE_CLOCK_GRANTS_H
#define TEST_DSP54_BRIDGE_CLOCK_GRANTS_H

#include "dsp/c54x/mad2_dsp_c54x.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"


static void test_rom4_idle_requests(void)
{
    Dsp54BridgeCtx c = {0};
    MdiCursorSnapshot sample = { .valid = 1u, .snd_tail = 8u, .snd_head = 4u, .rcv_tail = 9u };
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c.selected_image_protocol_valid = 1u;
    c.cmdlevel_knob = 1;
    c.mdi_post_seen = 1u;
    c.mdi_post_tail = sample.snd_tail;
    c.sem.ring_fiq_snd = sample.snd_head;
    c.sem.ring_fiq_rcv = sample.rcv_tail;
    CHECK(dsp54_legacy_requests_quiet(&c, &sample));
    CHECK(!dsp54_legacy_requests_quiet(&c, NULL));
    sample.snd_tail++;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    sample.snd_tail--;
    sample.snd_head++;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    sample.snd_head--;
    sample.rcv_tail++;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    sample.rcv_tail--;
    c.requests.pending = 8u;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    c.requests.mask = 8u;
    CHECK(dsp54_legacy_requests_quiet(&c, &sample));
    c.serving3800_held = 1u;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    CHECK(c.requests.pending == 8u && !c.cmdlevel_state);
}

static void test_tick_ratio_clocks(void)
{
    uint64_t rem = 0;

    /* canonical 7/2 ratio: whole frames first */
    CHECK(dsp54_tick_ratio_clocks(2u, 7, 2, &rem) == 7 && rem == 0);

    /* fractional clock remainder carries into the next call:
     * 1 host cycle -> floor(7/2)=3, rem 1; next single cycle ->
     * (7+1)/2 = 4, rem 0.  Two cycles total: 3+4 = 7 = 2*7/2. */
    rem = 0;
    CHECK(dsp54_tick_ratio_clocks(1u, 7, 2, &rem) == 3 && rem == 1);
    CHECK(dsp54_tick_ratio_clocks(1u, 7, 2, &rem) == 4 && rem == 0);

    /* zero elapsed: a lone remainder bit is below one DSP clock --
     * budget 0, remainder preserved for the next call */
    rem = 1;
    CHECK(dsp54_tick_ratio_clocks(0u, 7, 2, &rem) == 0 && rem == 1);
    rem = 0;
    CHECK(dsp54_tick_ratio_clocks(0u, 7, 2, &rem) == 0 && rem == 0);

    test_rom4_idle_requests();

    /* Grants beyond the old 100,000-clock cap retain the full interval. */
    CHECK(dsp54_tick_ratio_clocks(28601u, 7, 2, &rem) == 100103u && rem == 1u);

    /* Exhaust the low range for both legal remainder states.  This catches
     * carries across the odd/even boundary and proves the shift/add path is
     * byte-for-byte equivalent to the reference, not merely long-run close. */
    {
        uint64_t elapsed;
        for (elapsed = 0; elapsed < 8192u; ++elapsed) {
            uint64_t expected_rem;
            uint64_t expected, actual;

            expected_rem = elapsed & 1u;
            expected = ratio_clocks_reference(elapsed, 7u, 2u,
                                              &expected_rem);
            rem = elapsed & 1u;
            actual = dsp54_tick_ratio_clocks(elapsed, 7u, 2u,
                                             &rem);
            CHECK(actual == expected && rem == expected_rem);

            expected_rem = (elapsed + 1u) & 1u;
            expected = ratio_clocks_reference(elapsed, 7u, 2u,
                                              &expected_rem);
            rem = (elapsed + 1u) & 1u;
            actual = dsp54_tick_ratio_clocks(elapsed, 7u, 2u,
                                             &rem);
            CHECK(actual == expected && rem == expected_rem);
        }
    }

    /* Probe the old cap boundary and multiplication-wrap edges. */
    {
        static const uint64_t values[] = {
            0u, 1u, 2u, 3u, 28571u, 28572u, 28573u,
            100000u, 0x100000000ull, 0x7FFFFFFFFFFFFFFFull,
            0x8000000000000000ull, 0xFFFFFFFFFFFFFF00ull,
            0xFFFFFFFFFFFFFFFEull, 0xFFFFFFFFFFFFFFFFull
        };
        size_t i;
        for (i = 0; i < sizeof values / sizeof values[0]; ++i) {
            uint64_t expected_rem, actual_rem;
            uint64_t expected, actual;

            expected_rem = 0u;
            expected = ratio_clocks_reference(values[i], 7u, 2u,
                                              &expected_rem);
            actual_rem = 0u;
            actual = dsp54_tick_ratio_clocks(values[i], 7u, 2u,
                                             &actual_rem);
            CHECK(actual == expected && actual_rem == expected_rem);

            /* Denominator-one is an optimized arbitrary-numerator fallback;
             * even a stale incoming remainder must be discarded exactly as
             * the reference modulo-1 operation does. */
            expected_rem = 37u;
            expected = ratio_clocks_reference(values[i], 13u, 1u,
                                              &expected_rem);
            actual_rem = 37u;
            actual = dsp54_tick_ratio_clocks(values[i], 13u, 1u,
                                             &actual_rem);
            CHECK(actual == expected && actual_rem == expected_rem);
        }
    }

    /* Non-canonical ratios continue through the original divide/modulo path;
     * exercise equivalent and unrelated pairs over a carried sequence. */
    {
        static const uint64_t num[] = { 14u, 35u, 3u, 17u };
        static const uint64_t den[] = { 4u, 10u, 5u, 9u };
        static const uint64_t elapsed[] = { 0u, 1u, 2u, 7u, 101u,
            1000000u, 0xFFFFFFFFFFFFFF00ull };
        size_t r, i;
        for (r = 0; r < sizeof num / sizeof num[0]; ++r) {
            uint64_t expected_rem = 0u;
            uint64_t actual_rem = 0u;
            for (i = 0; i < sizeof elapsed / sizeof elapsed[0]; ++i) {
                uint64_t expected = ratio_clocks_reference(elapsed[i], num[r],
                                                       den[r], &expected_rem);
                uint64_t actual = dsp54_tick_ratio_clocks(
                    elapsed[i], num[r], den[r], &actual_rem);
                CHECK(actual == expected && actual_rem == expected_rem);
            }
        }
    }
}

static void test_tick_mcu_issue_offset(void)
{
    static const uint64_t ratios[][2] = {
        {7, 2}, {14, 4}, {13, 1}, {3, 5}, {17, 9},
        {2, 2}, {8, 2}, {12, 2}, {14, 2},
    };
    for (size_t i = 0; i < sizeof ratios / sizeof ratios[0]; ++i) {
        uint64_t num = ratios[i][0], den = ratios[i][1];
        for (uint64_t start_rem = 0; start_rem < den; ++start_rem) {
            uint64_t rem = start_rem, used = 0;
            for (uint64_t tick = 1; tick <= 50; ++tick) {
                uint64_t clocks = dsp54_tick_ratio_clocks(1, num, den, &rem);
                for (uint64_t issued = 0; issued < clocks; ++issued)
                    CHECK(dsp54_tick_mcu_issue_offset(used + issued, num, den,
                                                     start_rem) == tick);
                used += clocks;
            }
        }
    }

    const uint64_t used[] = {UINT64_MAX / 2u, UINT64_MAX - 1u, UINT64_MAX};
    for (uint64_t rate = 1u; rate <= 16u; ++rate) {
        for (uint64_t rem = 0u; rem < 2u; ++rem) {
            for (size_t i = 0u; i < sizeof used / sizeof used[0]; ++i) {
                const uint64_t num = 2u * rate;
                __uint128_t before_issue = ((__uint128_t)used[i] + 1u) * 2u - rem - 1u;
                CHECK(dsp54_tick_mcu_issue_offset(used[i], num, 2u, rem) ==
                      (uint64_t)(before_issue / num + 1u));
            }
        }
    }
}

static void test_long_clock_grant(void)
{
    static const uint8_t idle2[] = { 0xf6, 0xe1 };
    static const struct {
        uint8_t switch_clocks[10];
        unsigned lock_clocks;
        unsigned rate;
    } modes[] = {
        {{0x77, 0x58, 0x31, 0x46, 0x77, 0x58, 0xff, 0xfd, 0xf6, 0xe1}, 324, 4},
        {{0x77, 0x58, 0x51, 0xee, 0x77, 0x58, 0x00, 0x00, 0xf6, 0xe1}, 492, 6},
    };
    Dct3Machine mach;
    DspDomain domain;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "inline", 1);
    setenv("DSP54_RATIO_NUM", "7", 1);
    setenv("DSP54_RATIO_DEN", "2", 1);
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem)
        return;
    mach.mad2.mem_mask = 0xfffffu;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *bridge = mach.mad2.dsp_backend;
    CHECK(bridge && bridge->dsp);
    if (!bridge || !bridge->dsp) {
        free(mach.mad2.mem);
        return;
    }
    dsp54_fixture_program(bridge->dsp, idle2, sizeof idle2);
    bridge->dsp_run = 1;
    dsp_domain_init(&domain, &mach, bridge);

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    mad2_dsp_c54x_collect_grant_stats(1);
#endif
    mach.mad2.rtc_mono += 28601u;
    dsp_domain_tick(&domain);
    CHECK(dsp54_elapsed_cycles(bridge->dsp) == 100103u);
    CHECK(dsp54_insn_count(bridge->dsp) == 1u);
    CHECK(bridge->dsp_cycle_remainder == 1u);
    ++mach.mad2.rtc_mono;
    dsp_domain_tick(&domain);
    CHECK(dsp54_elapsed_cycles(bridge->dsp) == 100107u);
    CHECK(bridge->dsp_cycle_remainder == 0u);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    const Dsp54GrantStats stats = mad2_dsp_c54x_grant_stats();
    CHECK(stats.grants == 2u);
    CHECK(stats.clocks_granted == 100107u && stats.clocks_elapsed == 100107u);
    CHECK(stats.instructions_retired == 1u && stats.hpi_stall_clocks == 0u);
    mad2_dsp_c54x_collect_grant_stats(0);
#endif

    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i) {
        dsp54_fixture_program(bridge->dsp, modes[i].switch_clocks,
                         sizeof modes[i].switch_clocks);
        dsp54_enable_mad2_clock(bridge->dsp);
        CHECK(dsp54_step_cycles(bridge->dsp, 2) == 1);
        dsp54_stall_cycles(bridge->dsp, (int)modes[i].lock_clocks -
                          (int)dsp54_elapsed_cycles(bridge->dsp));
        uint64_t start = dsp54_elapsed_cycles(bridge->dsp);
        bridge->dsp_cycle_remainder = 1u;
        mach.mad2.rtc_mono += 16u;
        dsp_domain_tick(&domain);
        /* One MCU clock at PLL rate, then fifteen at 1:2 with a half-clock carry. */
        CHECK(dsp54_elapsed_cycles(bridge->dsp) == start + modes[i].rate + 8u);
        CHECK(bridge->dsp_cycle_remainder == 0u);
        Dsp54Status status;
        dsp54_status(bridge->dsp, &status);
        CHECK(status.idle);
    }

    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
}

static void test_unassigned_rf_tail(Dsp54BridgeCtx *bridge, uint64_t rtc)
{
    static Dsp54RfRuntime runtime;
    CobbaRfState *rf = calloc(1, sizeof *rf);
    CHECK(rf != NULL);
    if (!rf)
        return;

    Dsp54RfRuntime *previous_runtime = bridge->sem.rf_runtime;
    bridge->sem.rf_runtime = &runtime;
    rf->bts_on = rf->radio.init = rf->observer.tx_trace_init = 1;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    CobbaRfTxScheduler *scheduler = &rf->radio.scheduler;
    CobbaRfTxTiming timing = {0};
    CHECK(c54x_native_tx_timing_or_service_empty(
              bridge, (Dsp54MachineStamp){rtc, 0u}, &owner, &timing) == 1);
    scheduler->have_timing = scheduler->have_last_service = 1;
    scheduler->last_timing_generation = timing.timing_generation;
    scheduler->last_anchor_generation = timing.anchor_generation;
    scheduler->last_service_cycle = rtc;
    scheduler->last_receive_cycle = rtc - 1u;
    rf->bts.clock.cycle = ++rtc;
    CHECK(c54x_native_tx_timing_or_service_empty(
              bridge, (Dsp54MachineStamp){rtc, 0u}, &owner, &timing) == 0);
    CHECK(scheduler->last_service_cycle == rtc);
    CHECK(!scheduler->have_receive_cycle && scheduler->last_receive_cycle == rtc - 2u);

    rf->bts.clock.cycle = ++rtc;
    rf->radio.rx_assignment.valid = 1;
    CHECK(c54x_native_tx_timing_or_service_empty(
              bridge, (Dsp54MachineStamp){rtc, 0u}, &owner, &timing) == 1);
    CHECK(scheduler->last_service_cycle == rtc - 1u);
    CHECK(!scheduler->have_receive_cycle && scheduler->last_receive_cycle == rtc - 3u);
    bridge->sem.rf_runtime = previous_runtime;
    free(rf);
}

/* A programmed scan timer may generate slot interrupts without becoming
 * the TX frame clock. Pending anchor changes belong to the next frame. */
static void test_scan_timing(Dsp54BridgeCtx *bridge, uint64_t now)
{
    Dsp54BridgeRfCounter saved = bridge->rf_frame_counter;
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    const uint32_t epoch = bridge->epoch.rf_anchor_epoch_seen;
    const uint64_t generation = bridge->epoch.unified_anchor_generation;
    CobbaRfTxTiming timing;
    const uint16_t tops[] = {1350u, 4998u, 5823u};
    for (unsigned i = 0; i < sizeof tops / sizeof tops[0]; ++i) {
        dsp54_bridge_rf_counter_init(fc);
        CHECK(dsp54_bridge_rf_counter_write_top(fc, tops[i], now) == DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(fc, 0u, now) == DSP54_RF_COUNTER_OK);
        dsp54_bridge_rf_counter_write_compare(fc, 12u);
        for (unsigned armed = 0; armed < 2; ++armed) {
            fc->compare_armed = (uint8_t)armed;
            CHECK(!mad2_dsp_c54x_test_native_tx_timing(bridge, now, 0u, &timing));
            CHECK(bridge->epoch.rf_anchor_epoch_seen == epoch);
            CHECK(bridge->epoch.unified_anchor_generation == generation);
        }
    }
    *fc = saved;
}

/* NPM-5 03.50 shortens a single frame with PA0E 4999 -> 4998 -> 4999
 * while the first two SACCH/F bursts are already on air. The next one
 * can land between halves of CONNECT. No counter reload occurred. */
static void test_live_tx_frame_trim(Dsp54BridgeCtx *bridge, uint64_t now)
{
    const Dsp54BridgeRfCounter saved = bridge->rf_frame_counter;
    const Dsp54CtsiEpoch epoch = bridge->epoch;
    const uint32_t periods[] = {GSM_QS_PER_FRAME - 1u, GSM_QS_PER_FRAME + 1u};
    CobbaRfState *rf = calloc(1, sizeof *rf);
    CHECK(rf != NULL);
    if (!rf)
        return;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    for (unsigned i = 0; i < sizeof periods / sizeof periods[0]; ++i) {
        const uint64_t duration = (uint64_t)periods[i] * GSM_QS_PER_MCU_CYCLE;
        CobbaRfTxTiming base = {0}, trimmed = {0}, next = {0};
        *fc = saved;
        bridge->epoch = epoch;
        memset(rf, 0, sizeof *rf);
        rf->bts_on = rf->radio.init = rf->observer.tx_trace_init = 1;
        CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, now, 0u, &base));
        CHECK(cobba_rf_tx_service(&owner, &base) == 1);
        CobbaRfTxLogicalBlock *sacch = &rf->radio.traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
        sacch->valid = 1u;
        sacch->generation = 32u;
        sacch->next_lane = 2u;

        CHECK(dsp54_bridge_rf_counter_write_top(fc, periods[i] - 1u, now) ==
              DSP54_RF_COUNTER_OK);
        CHECK(fc->counter.epoch_generation != saved.counter.epoch_generation);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, now, 0u, &trimmed));
        CHECK(trimmed.timing_generation != base.timing_generation);
        CHECK(trimmed.anchor_generation == base.anchor_generation);
        CHECK(trimmed.frame_period_cycles == duration);
        CHECK(trimmed.frame_wrap_cycle + base.frame_period_cycles ==
              base.frame_wrap_cycle + duration);
        CHECK(trimmed.compare_edge_cycle == base.compare_edge_cycle);
        if (duration < base.frame_period_cycles) {
            CobbaRfTxTiming invalid = trimmed;
            invalid.compare_valid = invalid.compare_armed = 0;
            CHECK(!rf_tx_timing_valid(&invalid));
            invalid = trimmed;
            --invalid.frame_period_cycles;
            CHECK(!rf_tx_timing_valid(&invalid));
        }
        CHECK(cobba_rf_tx_service(&owner, &trimmed) == 1);
        CHECK(sacch->valid && sacch->next_lane == 2u);

        CHECK(dsp54_bridge_rf_counter_write_top(fc, saved.counter.top, now + duration) ==
              DSP54_RF_COUNTER_OK);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, now + duration, 0u, &next));
        CHECK(next.anchor_generation == base.anchor_generation);
        CHECK(next.frame_period_cycles == base.frame_period_cycles);
        CHECK(next.compare_edge_cycle == base.compare_edge_cycle + duration);
        CHECK(cobba_rf_tx_service(&owner, &next) == 1);
        CHECK(sacch->valid && sacch->generation == 32u && sacch->next_lane == 2u);
        CHECK(rf->radio.scheduler.stats.timing_rejected == 0u);

        /* A real counter load must still retire the old assignment's bursts. */
        CHECK(dsp54_bridge_rf_counter_write_load(fc, 100u, now + duration) ==
              DSP54_RF_COUNTER_OK);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, now + duration, 0u, &next));
        CHECK(next.anchor_generation != base.anchor_generation);
        CHECK(cobba_rf_tx_service(&owner, &next) == 1);
        CHECK(!sacch->valid);
        CHECK(rf->radio.scheduler.stats.collector_last_reason == COBBA_RF_TX_REASON_STALE_ANCHOR);
    }
    /* A reduced terminal below the running count forces a rollover. */
    *fc = saved;
    bridge->epoch = epoch;
    CobbaRfTxTiming before = {0}, after = {0};
    CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, now, 0u, &before));
    const uint64_t last = before.frame_wrap_cycle - GSM_QS_PER_MCU_CYCLE;
    CHECK(dsp54_bridge_rf_counter_write_top(fc, saved.counter.top - 1u, last) ==
          DSP54_RF_COUNTER_OK);
    CHECK(!mad2_dsp_c54x_test_native_tx_timing(bridge, last, 0u, &after));
    CHECK(dsp54_bridge_rf_counter_write_top(fc, saved.counter.top, last) ==
          DSP54_RF_COUNTER_OK);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(bridge, last, 0u, &after));
    CHECK(after.anchor_generation != before.anchor_generation);
    *fc = saved;
    bridge->epoch = epoch;
    free(rf);
}

#endif /* TEST_DSP54_BRIDGE_CLOCK_GRANTS_H */
