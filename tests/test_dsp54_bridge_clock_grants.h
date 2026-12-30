/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef TEST_DSP54_BRIDGE_CLOCK_GRANTS_H
#define TEST_DSP54_BRIDGE_CLOCK_GRANTS_H

/* Independent uint64_t reference for the bridge clock conversion.  Unsigned
 * arithmetic intentionally wraps modulo 2^64, matching the production
 * accumulator's historical contract before the fixed-ratio fast path. */
static uint64_t ratio_clocks_reference(uint64_t elapsed, uint64_t num,
                                  uint64_t den, uint64_t *remainder)
{
    uint64_t scaled = elapsed * num + *remainder;
    uint64_t budget = scaled / den;
    *remainder = scaled % den;
    return budget;
}

#include "dsp/c54x/mad2_dsp_c54x.h"
#include "dsp/c54x/dsp54_rf_monitor_bridge.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"


static int tx_timing_at(Dsp54BridgeCtx *bridge, uint64_t rtc, CobbaRfTxTiming *out)
{
    return c54x_native_tx_timing(bridge, (Dsp54MachineStamp){rtc, 0u}, out);
}

static void test_rom4_idle_requests(void)
{
    Dsp54BridgeCtx c = {0};
    MdiCursorSnapshot sample = { .valid = 1u, .snd_tail = 8u, .snd_head = 4u, .rcv_tail = 9u };
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c.selected_image_protocol_valid = 1u;
    c.mdi_post_seen = 1u;
    c.mdi_post_tail = sample.snd_tail;
    c.sem.ring_fiq_snd = sample.snd_head;
    c.sem.ring_fiq_rcv = sample.rcv_tail;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    c.cmdlevel_sample_current = true;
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
    CHECK(c.requests.pending == 8u &&
          c.requests.line == DSP54_REQUEST_LINE_LOW);

    /* A status indication cannot drive an interrupt. The skip still
     * requires a known line that agrees with the current requests. */
    c.requests.mask = 0u;
    c.requests.pending = 0xE800u;
    CHECK(dsp54_legacy_requests_quiet(&c, &sample));
    c.requests.line = DSP54_REQUEST_LINE_UNKNOWN;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    c.requests.line = DSP54_REQUEST_LINE_HIGH;
    CHECK(!dsp54_legacy_requests_quiet(&c, &sample));
    c.requests.pending |= DSP54_REQUEST_TIMER;
    CHECK(dsp54_legacy_requests_quiet(&c, &sample));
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

/* CLKMD is the first instruction of the grant. The chip knows its
 * countdown only once that instruction has issued. Compare a grant
 * spanning the switch against one MCU clock at a time, with both phases. */
static void test_pll_selection(Dct3Machine *mach, DspDomain *domain,
                               Dsp54BridgeCtx *bridge)
{
    static const struct {
        uint16_t mode;
        unsigned lock, rate;
    } cases[] = {
        {0x3006u, 4u, 4u}, {0x500eu, 12u, 6u},
        {0x3146u, 324u, 4u}, {0x51eeu, 492u, 6u}
    };
    dsp54_enable_mad2_clock(bridge->dsp);
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const uint8_t program[] = {
            0x77, 0x58, (uint8_t)(cases[i].mode >> 8), (uint8_t)cases[i].mode,
            0xf6, 0xe1  /* IDLE 2 */
        };
        for (unsigned phase = 0; phase < 2; ++phase) {
            const unsigned host = 2u * cases[i].lock - phase + 33u;
            const unsigned expected = cases[i].lock + 33u * cases[i].rate;
            for (unsigned split = 0; split < 2; ++split) {
                dsp54_fixture_program(bridge->dsp, program, sizeof program);
                bridge->dsp_cycle_remainder = phase;
                const unsigned stride = split ? 1u : host;
                for (unsigned n = 0; n < host; n += stride) {
                    mach->mad2.rtc_mono += stride;
                    dsp_domain_tick(domain);
                }
                Dsp54ClockState clock = dsp54_clock_state(bridge->dsp);
                CHECK(clock.elapsed == expected);
                CHECK(clock.pll_rate == cases[i].rate);
                CHECK(bridge->dsp_cycle_remainder == 0u);
                CHECK(bridge->sem.dsp_advanced_cycle == mach->mad2.rtc_mono);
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

    test_pll_selection(&mach, &domain, bridge);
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
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    free(mach.mad2.mem);
}

/* The slot compare raises PA1 before the DSP grant. The long frame raises
 * INT0 after the grant. They share a timestamp but have independent owners. */
static void test_coincident_frame_and_compare(void)
{
    static const uint8_t idle[] = {0xf6, 0xe1};
    static Dct3Machine mach;
    CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    dsp54_fixture_program(c->dsp, idle, sizeof idle);
    c->dsp_run = 1;
    DspTickServices tick = machine_dsp_tick_services(&mach);
    dsp54_install_tick_services(c, &tick);

    c54x_port_write(c, 0x03u, 0x0154u);
    c54x_port_write(c, 0x04u, 0x0834u);
    c54x_port_write(c, 0x0eu, GSM_QS_PER_FRAME - 1u);
    c54x_port_write(c, 0x0du, 0u);
    c54x_port_write(c, 0x0fu, 32u);
    c54x_port_write(c, 1u, 0xffffu);
    c54x_port_write(c, 2u, (uint16_t)~DSP54_REQUEST_TIMER);
    const uint64_t first = 32u * GSM_QS_PER_MCU_CYCLE;
    const uint64_t frame = GSM_MCU_CYCLES_PER_FRAME;
    CHECK(c->rf_frame_counter.fine_deadline == first);
    c->frame_tick_next = first;
    c->frame_period_cycles = frame;
    Dsp54Status status;
    tick.clock.rtc_mono = first - 1u;
    c54x_native_tick_fast(c, &tick);
    dsp54_status(c->dsp, &status);
    CHECK(!(status.ifr & 3u) && !(c->requests.pending & DSP54_REQUEST_TIMER));
    CHECK(c->frame_tick_next == first && c->rf_frame_counter.fine_matches == 0u);
    tick.clock.rtc_mono = first;
    c54x_native_tick_fast(c, &tick);
    dsp54_status(c->dsp, &status);
    CHECK((status.ifr & 3u) == 3u && (c->requests.pending & DSP54_REQUEST_TIMER));
    CHECK(c->rf_frame_counter.fine_matches == 1u);
    CHECK(c->frame_tick_next == first + frame);
    CHECK(c->rf_frame_counter.fine_deadline == first + frame);
    CHECK(dsp54_elapsed_cycles(c->dsp) == first * 7u / 2u);

    /* A second service at equality must not replay either terminal. */
    dsp54_interrupt_clear(c->dsp, 16);
    dsp54_interrupt_clear(c->dsp, 17);
    c54x_native_tick_fast(c, &tick);
    dsp54_status(c->dsp, &status);
    CHECK(!(status.ifr & 3u) && c->rf_frame_counter.fine_matches == 1u);
    CHECK(c->frame_tick_next == first + frame);
    CHECK(dsp54_elapsed_cycles(c->dsp) == first * 7u / 2u);

    /* A withdrawn P03 window rolls the absolute grid silently, even when
     * several periods pass. Releasing the hold restores the next INT0. */
    c->rx.frame_hold = 1u;
    tick.clock.rtc_mono = first + 3u * frame + 17u;
    c54x_native_tick_fast(c, &tick);
    dsp54_status(c->dsp, &status);
    CHECK(!(status.ifr & 1u) && c->frame_tick_next == first + 4u * frame);
    c->rx.frame_hold = 0u;
    tick.clock.rtc_mono = first + 4u * frame;
    c54x_native_tick_fast(c, &tick);
    dsp54_status(c->dsp, &status);
    CHECK((status.ifr & 1u) && c->frame_tick_next == first + 5u * frame);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
/* A future compare bounds an idle offer. An acquisition that is already
 * active needs the next scalar tick, even before the compare is due. */
static void test_pa09_idle_boundary(Dsp54BridgeCtx *c, DspTickServices *svc)
{
    Dsp54Pa09CompareState *pa = &c->pa09_compare;
    uint8_t *active[] = {
        &pa->inflight, &pa->phase_capture_pending, &pa->phase_deferred,
        &pa->phase_queued, &pa->acquisition_origin_pending,
        &pa->acquisition_origin_valid, &pa->acquisition_replay_active,
        &pa->live_edge_state,
    };
    const uint64_t now = svc->clock.rtc_mono;
    uint64_t start = dsp54_elapsed_cycles(c->dsp);
    uint64_t deadline = pa->deadline_rtc_mono;

    CHECK(!pa->pending && !dsp54_pa09_busy(pa));
    for (unsigned i = 0; i < sizeof active / sizeof *active; ++i) {
        *active[i] = 1u;
        CHECK(!c54x_native_quiet_until(c, svc, now));
        svc->clock.rtc_mono = now + 1u;
        CHECK(!c54x_native_quiet_apply(c, svc));
        svc->clock.rtc_mono = now;
        *active[i] = 0u;
    }

    pa->pending = 1u;
    pa->deadline_rtc_mono = now + 16u;
    CHECK(c54x_native_quiet_until(c, svc, now) == pa->deadline_rtc_mono);
    svc->clock.rtc_mono = pa->deadline_rtc_mono;
    CHECK(!c54x_native_quiet_apply(c, svc));
    CHECK(dsp54_elapsed_cycles(c->dsp) == start);
    svc->clock.rtc_mono = now;

    pa->pending = 0u;
    pa->deadline_rtc_mono = deadline;
    CHECK(c54x_native_quiet_until(c, svc, now) > now + 16u);
}

/* The transmitter keeps both published queues until an assignment
 * makes the records eligible for service. The owner can change after
 * a quiet offer, so test both sides of that boundary. */
static void test_unassigned_tx_grant(Dsp54BridgeCtx *c, DspTickServices svc, CobbaRadio *radio)
{
    const uint64_t start = c->sem.dsp_advanced_cycle;
    CHECK(!radio->rx_assignment.valid);
    radio->lanes.published_count = 1u;
    radio->target.lanes.published_count = 1u;
    svc.clock.rtc_mono = start;
    CHECK(c54x_native_quiet_until(c, &svc, start) > start + 8u);
    svc.clock.rtc_mono += 8u;
    radio->rx_assignment.valid = 1u;
    CHECK(!c54x_native_quiet_apply(c, &svc));
    CHECK(c->sem.dsp_advanced_cycle == start);
    radio->rx_assignment.valid = 0u;
    CHECK(c54x_native_quiet_apply(c, &svc));
    CHECK(c->sem.dsp_advanced_cycle == start + 8u);
    CHECK(radio->lanes.published_count == 1u);
    CHECK(radio->target.lanes.published_count == 1u);
}

/* ROM4 has a working frame timer before the first synchronization
 * burst. Its free-running counter allows a quiet grant, while the
 * receive-block deadline and a change of timing provider still win. */
static void test_rom4_before_sch(const ModelProfile *model, const uint8_t *program,
                                  size_t size, bool scan, bool poll)
{
    static Dct3Machine mach;
    CHECK(machine_init(&mach, model) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    DspTickServices svc = machine_dsp_tick_services(&mach);
    dsp54_install_tick_services(c, &svc);
    if (poll)
        dsp54_fixture_hpi_write(c->dsp, DSP_FIXTURE_PC + 64u, 1u);
    dsp54_fixture_program(c->dsp, program, size);
    dsp54_enable_mad2_clock(c->dsp);
    c->dsp_run = 1;
    c->sem.cobba_loopback_done = 1;
    const uint16_t top = scan ? 1350u : GSM_QS_PER_FRAME - 1u;
    c54x_port_write(c, 0x0eu, top);
    c54x_port_write(c, 0x0du, 0u);
    c54x_port_write(c, 0x0fu, 100u);
    c->frame_period_cycles = (top + 1u) * GSM_QS_PER_MCU_CYCLE;
    c->frame_tick_next = c->frame_period_cycles;
    svc.clock.rtc_mono = 48u;
    c54x_native_tick_fast(c, &svc);
    CHECK(!c->sch_frame_origin && !dsp54_bridge_timed_output_selected(c));
    CHECK(dsp54_clock_state(c->dsp).pll_rate == 4u);
    const CobbaRfTxScheduler *tx = &mach.cobba_rf.radio.scheduler;
    CHECK(scan ? !tx->have_timing : tx->have_timing && tx->last_service_cycle == 48u);
    const uint64_t service = tx->last_service_cycle;
    const uint64_t rx = tx->last_receive_cycle;
    const uint64_t start = dsp54_elapsed_cycles(c->dsp);
    const uint64_t retired = dsp54_insn_count(c->dsp);
    /* Only the owner of the next block should stop the clock. A
     * retune can leave an old dwell in place after P09 takes over. */
    Dsp54Pa09CompareState *pa = &c->pa09_compare;
    pa->mode = DSP54_PA09_PROBE_DISABLED;
    c->rf_block_next = 96u;
    CHECK(c54x_native_quiet_until(c, &svc, 48u) == 96u);
    svc.clock.rtc_mono = 96u;
    CHECK(!c54x_native_quiet_apply(c, &svc));
    CHECK(dsp54_elapsed_cycles(c->dsp) == start);
    svc.clock.rtc_mono = 48u;
    dsp54_bridge_pa09_probe_configure(c, svc.radio.rf_topology);
    if (svc.radio.rf_topology == DSP54_RF_TOPOLOGY_UNKNOWN) {
        /* P03 owns the dwell. The local frame counter is independent
         * of receiver wiring and must not enable a P09 compare. */
        CHECK(!dsp54_bridge_pa09_scheduler_owned(c));
        CHECK(pa->mode == DSP54_PA09_PROBE_DISABLED && !pa->pending);
        svc.clock.rtc_mono = 72u;
        c->rf_block_next = 24u;
        CHECK(!c54x_native_quiet_apply(c, &svc));
        c->rf_block_next = 96u;
        CHECK(c54x_native_quiet_apply(c, &svc));
        CHECK(c->rf_block_next == 96u && !pa->pending);
    } else {
        CHECK(dsp54_bridge_pa09_scheduler_owned(c));
        c->rf_block_next = 24u;
        pa->pending = 1u;
        pa->deadline_rtc_mono = 96u;
        CHECK(c54x_native_quiet_until(c, &svc, 48u) == 96u);
        svc.clock.rtc_mono = 96u;
        CHECK(!c54x_native_quiet_apply(c, &svc));
        CHECK(dsp54_elapsed_cycles(c->dsp) == start);
        svc.clock.rtc_mono = 72u;
        pa->mode = DSP54_PA09_PROBE_DISABLED;
        CHECK(!c54x_native_quiet_apply(c, &svc));
        dsp54_bridge_pa09_probe_configure(c, svc.radio.rf_topology);
        CHECK(c54x_native_quiet_apply(c, &svc));
        CHECK(c->rf_block_next == 24u && pa->pending && pa->deadline_rtc_mono == 96u);
    }
    CHECK(tx->last_service_cycle == (scan ? service : 72u));
    CHECK(tx->last_receive_cycle == rx);
    CHECK(dsp54_elapsed_cycles(c->dsp) == start + 96u);

    /* Six clocks per SUB / delayed branch / load, or no work in IDLE. */
    CHECK(dsp54_insn_count(c->dsp) == retired + (poll ? 48u : 0u));
    Dsp54Status status;
    dsp54_status(c->dsp, &status);
    CHECK(!!status.idle == !poll);

    /* Switch the clock source without presenting a fresh scheduler sample. */
    c->sch_frame_origin = GSM_MCU_CYCLES_PER_FRAME;
    svc.clock.rtc_mono = 84u;
    CHECK(!c54x_native_quiet_apply(c, &svc));
    CHECK(c->sem.dsp_advanced_cycle == 72u);
    c->sch_frame_origin = 0;
    if (!scan)
        test_unassigned_tx_grant(c, svc, &mach.cobba_rf.radio);
    if (poll) {
        /* Redirect the load to a nonzero HPI word. The poll must exit. */
        dsp54_fixture_hpi_write(c->dsp, DSP_FIXTURE_PC + 8u, DSP_FIXTURE_PC + 64u);
        CHECK(!c54x_native_quiet_apply(c, &svc));
        /* The transmit check above issued eight more MCU clocks. */
        CHECK(dsp54_elapsed_cycles(c->dsp) == start + (scan ? 96u : 128u));
        c54x_native_tick_fast(c, &svc);
        dsp54_status(c->dsp, &status);
        CHECK(status.idle);
    }
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

/* With a settled PLL and no transmit projection the early idle path is
 * available. Measuring grants must block both a fresh offer and a span
 * offered just before the observer was enabled. */
static void test_early_idle_grants(void)
{
    /* CLKMD selects a 4x PLL with a four-clock lock delay, followed by IDLE 2. */
    static const uint8_t program[] = { 0x77, 0x58, 0x30, 0x06, 0xf6, 0xe1 };
    static Dct3Machine mach;
    /* boot_trace can request statistics before constructing the handset. */
    mad2_dsp_c54x_collect_grant_stats(1);
    CHECK(machine_init(&mach, &model_3310) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(dsp54_grant_stats_active());
    mad2_dsp_c54x_collect_grant_stats(0);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    DspTickServices svc = machine_dsp_tick_services(&mach);
    dsp54_install_tick_services(c, &svc);
    dsp54_fixture_program(c->dsp, program, sizeof program);
    dsp54_enable_mad2_clock(c->dsp);
    c->dsp_run = 1;
    c->sem.cobba_loopback_done = 1;
    c54x_port_write(c, 0x0eu, GSM_QS_PER_FRAME - 1u);
    c54x_port_write(c, 0x0du, 0u);
    c->frame_tick_next = GSM_MCU_CYCLES_PER_FRAME;
    c->frame_period_cycles = GSM_MCU_CYCLES_PER_FRAME;
    svc.clock.rtc_mono = 48u;
    c54x_native_tick_fast(c, &svc);
    CHECK(dsp54_clock_state(c->dsp).pll_rate == 4u);
    CHECK(c54x_native_quiet_until(c, &svc, 48u) > 64u);
    test_pa09_idle_boundary(c, &svc);
    uint64_t start = dsp54_elapsed_cycles(c->dsp);

    mad2_dsp_c54x_collect_grant_stats(1);
    CHECK(!c54x_native_quiet_until(c, &svc, 48u));
    svc.clock.rtc_mono = 64u;
    bool quiet = c54x_native_quiet_apply(c, &svc);
    CHECK(!quiet);
    if (!quiet)
        c54x_native_tick_fast(c, &svc);
    Dsp54GrantStats stats = mad2_dsp_c54x_grant_stats();
    CHECK(stats.grants == 1u);
    CHECK(stats.clocks_granted == 64u && stats.clocks_elapsed == 64u);
    CHECK(!stats.hpi_stall_clocks && !stats.instructions_retired);
    CHECK(dsp54_elapsed_cycles(c->dsp) == start + 64u);

    mad2_dsp_c54x_collect_grant_stats(0);
    CHECK(c54x_native_quiet_until(c, &svc, 64u) > 80u);
    svc.clock.rtc_mono = 80u;
    CHECK(c54x_native_quiet_apply(c, &svc));
    CHECK(dsp54_elapsed_cycles(c->dsp) == start + 128u);
    CHECK(c->sem.dsp_advanced_cycle == 80u);

    /* Ordinary MCU instructions stay visible during IDLE. Check a pair
     * of grants on either side of a BTS quarter-symbol. A due frame
     * must leave the clock-only path before that timestamp is committed. */
    const CobbaRfTxScheduler *tx = &mach.cobba_rf.radio.scheduler;
    const uint64_t previous_tx = tx->last_service_cycle;
    const uint64_t previous_rx = tx->last_receive_cycle;
    for (unsigned i = 1; i <= 2; ++i) {
        svc.clock = (DspClock){80u + i * 3u, mach.mad2.dsp_steps++};
        c54x_native_tick_fast(c, &svc);
        CHECK(c->sem.dsp_advanced_cycle == svc.clock.rtc_mono);
        CHECK(c->sem.host_cycle == svc.clock.rtc_mono);
        CHECK(c->tick_svc.clock.dsp_steps == mach.mad2.dsp_steps);
        CHECK(c->slice_rtc == svc.clock.rtc_mono - 3u);
        CHECK(dsp54_elapsed_cycles(c->dsp) == start + 128u + 12u * i);
        CHECK(mach.cobba_rf.bts.clock.cycle == svc.clock.rtc_mono);
        CHECK(mach.cobba_rf.bts.clock.qs == svc.clock.rtc_mono / GSM_QS_PER_MCU_CYCLE);
        CHECK(tx->last_service_cycle == previous_tx);
        CHECK(tx->last_receive_cycle == previous_rx);
    }
    c->frame_tick_next = 90u;
    svc.clock = (DspClock){90u, mach.mad2.dsp_steps++};
    CHECK(!c54x_native_quiet_apply(c, &svc));
    CHECK(c->sem.dsp_advanced_cycle == 86u);
    c54x_native_tick_fast(c, &svc);
    CHECK(c->frame_tick_next > svc.clock.rtc_mono);
    CHECK(c->sem.dsp_advanced_cycle == 90u);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));

    test_rom4_before_sch(&model_5110, program, sizeof program, false, false);
    test_rom4_before_sch(&model_5110, program, sizeof program, true, false);
    /* Same PLL. Compare two cleared DARAM words until the host changes code. */
    static const uint8_t poll[] = {
        0x77, 0x58, 0x30, 0x06,
        0x77, 0x12, 0x02, 0x40, /* STM #0240h, AR2 */
        0x08, 0x82,             /* SUB *AR2, A */
        0xfa, 0x45, 0x0e, 0x04, /* BCD 0e04h, AEQ */
        0x10, 0xf8, 0x02, 0x41, /* LD *(0241h), A */
        0xf6, 0xe1              /* IDLE 2 */
    };
    test_rom4_before_sch(&model_5110, poll, sizeof poll, true, true);

    extern const ModelProfile model_5130;
    CHECK(model_5130.rf_topology == DSP54_RF_TOPOLOGY_UNKNOWN);
    test_rom4_before_sch(&model_5130, program, sizeof program, false, false);
    test_rom4_before_sch(&model_5130, poll, sizeof poll, false, true);
}
#endif

/* ROM4 powers down its FIFO between bursts, then writes P04 for
 * the next window. The long frame still rolls, without a block IRQ. */
static void test_rom4_closed_receive(void)
{
    static const struct {
        uint16_t profile, compare, close_compare, next;
    } bursts[] = {
        {0x0299, 0x3a98, 0x3823, 0x0000}, /* gain capture */
        {0x0834, 0x01f4, 0x03e8, 0x3a98}, /* serving cell */
    };
    static Dct3Machine mach;
    CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    DspTickServices tick = machine_dsp_tick_services(&mach);
    dsp54_install_tick_services(c, &tick);
    mach.cobba_rf.radio.on = 1;
    CobbaRfOwner rf = cobba_rf_owner_from_state(&mach.cobba_rf);
    const uint64_t frame = GSM_MCU_CYCLES_PER_FRAME;
    c54x_port_write(c, 0x0e, GSM_QS_PER_FRAME - 1u);
    c54x_port_write(c, 0x0d, 0u);

    for (unsigned i = 0; i < sizeof bursts / sizeof bursts[0]; ++i) {
        c54x_port_write(c, 4, bursts[i].profile);
        c->rf_frame_counter.compare = bursts[i].compare;
        c->rx.compare_selected = 1;
        c54x_port_write(c, 3, 5);
        CHECK(c->sem.rxstream_on && c->rf_block_next);
        c->rf_frame_counter.compare = bursts[i].close_compare;
        c54x_port_write(c, 3, 4);
        c54x_port_write(c, 4, bursts[i].next);
        CHECK(!c->sem.rxstream_on && !c->rf_block_next && !c->rx.frame_hold);
        dsp54_interrupt_clear(c->dsp, 16);
        c->frame_period_cycles = frame;
        c->frame_tick_next = c->sem.host_cycle + frame;
        c->sem.host_cycle = c->tick_svc.clock.rtc_mono = c->frame_tick_next;
        const Dsp54MachineStamp due = {c->sem.host_cycle, 0};
        dsp54_bridge_frame_service(c, due, &rf, false);
        Dsp54Status status;
        dsp54_status(c->dsp, &status);
        CHECK(!(status.ifr & 1u) && c->frame_tick_next == due.mono_cycles + frame);

        /* A new measurement arm must be free to use frame INT0 again. */
        c54x_port_write(c, 4, 0x0032);
        c54x_port_write(c, 3, 5);
        CHECK(c->sem.rxstream_on && !c->rf_block_irq_owner);
        c->sem.host_cycle = c->tick_svc.clock.rtc_mono = c->frame_tick_next;
        dsp54_bridge_frame_service(c, (Dsp54MachineStamp){c->sem.host_cycle, 0}, &rf, false);
        dsp54_status(c->dsp, &status);
        CHECK(status.ifr & 1u);
        c54x_port_write(c, 3, 4);
    }
    /* Closing an initial or deferred hunt leaves frame INT0 available. */
    for (unsigned i = 0; i < 2; ++i) {
        c54x_port_write(c, 4, i ? 0x3a98 : 0);
        c->rf_frame_counter.compare = 0x3a98;
        c->rx.compare_selected = 0;
        c54x_port_write(c, 3, 0x105);
        CHECK(c->sem.rxstream_on && !c->rf_block_irq_owner);
        c54x_port_write(c, 3, 0x104);
        dsp54_interrupt_clear(c->dsp, 16);
        c->frame_period_cycles = frame;
        c->frame_tick_next = c->sem.host_cycle + frame;
        c->sem.host_cycle = c->tick_svc.clock.rtc_mono = c->frame_tick_next;
        dsp54_bridge_frame_service(c, (Dsp54MachineStamp){c->sem.host_cycle, 0}, &rf, false);
        Dsp54Status status;
        dsp54_status(c->dsp, &status);
        CHECK(status.ifr & 1u);
    }
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

/* At P29 handoff the 5130 can still be in the FCCH frame. Check
 * the actual fine-counter deadline as well as the next FIFO edge. */
static void test_sch_first_compare(void)
{
    static CobbaRfState rf;
    static Dsp54BridgeCtx c;
    const uint64_t scale = GSM_QS_PER_MCU_CYCLE;
    const uint64_t frame = GSM_QS_PER_FRAME;
    const uint64_t fcch = 10u * frame;
    const uint64_t sch = fcch + frame;
    const struct {
        Dsp54RfProtocol protocol;
        int stream, radio;
        uint16_t phase, compare;
        uint64_t expected;
    } cases[] = {
        {DSP54_RF_PROTOCOL_ROM4, 1, 1, 321, 500, sch + 500},
        {DSP54_RF_PROTOCOL_ROM4, 1, 1, 321, 4968, sch - 32},
        {DSP54_RF_PROTOCOL_ROM4, 1, 1, 680, 500, sch + 500},
        {DSP54_RF_PROTOCOL_ROM4, 1, 1, 321, 0x3a98, 0},
        {DSP54_RF_PROTOCOL_ROM4, 0, 1, 321, 500, fcch + 500},
        {DSP54_RF_PROTOCOL_ROM4, 1, 0, 321, 500, fcch + 500},
        {DSP54_RF_PROTOCOL_ROM6, 1, 1, 321, 500, fcch + 500},
        /* A pending block is already in TS0. Keep the earlier match. */
        {DSP54_RF_PROTOCOL_ROM4, 1, 1, 5148, 150, sch + 150},
    };
    dsp54_bridge_activate_ctx(&c);
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        memset(&c, 0, sizeof c);
        cobba_rf_bind_radio(&c.tick_svc.radio, &rf);
        c.tick_svc.radio.dsp_image_protocol = cases[i].protocol;
        rf.radio.on = cases[i].radio;
        c.port4_latch = 0x0299;
        c.sem.rxstream_on = cases[i].stream;
        uint64_t now = (fcch + cases[i].phase) * scale + 8u;
        c.rf_block_next = now + 252u;
        c.frame_tick_next = now + scale;
        Dsp54BridgeRfCounter *t = &c.rf_frame_counter;
        CHECK(dsp54_bridge_rf_counter_write_top(t, frame - 1u, now) == DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(t, 0, now) == DSP54_RF_COUNTER_OK);
        dsp54_bridge_rf_counter_write_compare(t, cases[i].compare);
        CHECK(ctsi_fcch_epoch_commit((Dsp54MachineStamp){now, 0}, fcch));
        CHECK(c.rx.origin_qs == sch);
        if (cases[i].stream && cases[i].radio && cases[i].protocol == DSP54_RF_PROTOCOL_ROM4)
            CHECK(c.rf_block_next == (cases[i].phase >= frame ? now + 252u : (sch - 32u) * scale));
        uint16_t count = 0;
        CHECK(dsp54_bridge_rf_counter_read(t, now, &count) == DSP54_RF_COUNTER_OK);
        CHECK(count == cases[i].phase % frame);
        CHECK(t->compare_armed == (cases[i].expected != 0));
        CHECK(t->fine_deadline == cases[i].expected * scale);
    }
    dsp54_bridge_activate_ctx(NULL);
}

/* The phase load is visible on a counter edge. One guest program must
 * see the same old and new values across ordinary and projected grants. */
static void test_rom4_counter_load(void)
{
    static const uint8_t program[] = {
        0x77, 0x58, 0x51, 0xee, /* STM #51eeh, CLKMD */
        0xf0, 0x70, 0x02, 0x57, 0xf4, 0x95, /* RPT #599 / NOP */
        0xf6, 0xbe, 0xea, 0x1a, /* RSBX CPL / LD #26, DP */
        0x76, 0x08, 0x03, 0xe8, /* ST #1000, @8 */
        0x77, 0x12, 0x0d, 0x10, /* STM #0d10h, AR2 */
        0x75, 0x08, 0x00, 0x0d, /* PORTW @8, P0D */
        0xec, 0x1f, 0x74, 0x92, 0x00, 0x0d, /* RPT #31 / PORTR P0D, *AR2+ */
        0xf6, 0xe1              /* IDLE 2 */
    };
    static const unsigned strides[] = {1, 7, 23, 127, 1200};
    uint16_t reference[32];
    for (unsigned i = 0; i < sizeof strides / sizeof strides[0]; ++i) {
        static Dct3Machine mach;
        CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
        mad2_dsp_c54x_ensure_init(&mach.mad2);
        Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
        CHECK(c && c->dsp);
        if (!c || !c->dsp)
            return;
        dsp54_fixture_program(c->dsp, program, sizeof program);
        c->dsp_run = 1;
        DspTickServices tick = machine_dsp_tick_services(&mach);
        dsp54_install_tick_services(c, &tick);
        c54x_port_write(c, 0x0e, 4999);
        c54x_port_write(c, 0x0d, 0);
        c54x_port_write(c, 0x0f, 1001);
        dsp54_enable_mad2_clock(c->dsp);
        for (unsigned t = 0; t < 1200;) {
            t += 1200 - t < strides[i] ? 1200 - t : strides[i];
            tick.clock.rtc_mono = t;
            c54x_native_tick_fast(c, &tick);
        }
        unsigned old = 0, at_load = 0;
        for (unsigned n = 0; n < 32; ++n) {
            uint16_t word = dsp54_data_peek(c->dsp, 0xd10 + n);
            if (!i)
                reference[n] = word;
            CHECK(word == reference[n]);
            old += word < 1000;
            at_load += word == 1000;
        }
        CHECK(old && old < 12 && at_load == 8);
        CHECK(c->rf_frame_counter.fine_matches == 1 && !c->rf_frame_counter.load_deadline);
        mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    }
}

/* NSE-3 v05.48, rx_ack, rx_retarget, rx_reopen and rx_wrap.
 * Use the guest ports throughout. No tuned carrier is needed. */
static Dsp54MachineStamp rom4_receiver_time(Dsp54BridgeCtx *c, uint64_t qs)
{
    uint64_t rtc = qs * GSM_QS_PER_MCU_CYCLE;
    c->tick_svc.clock.rtc_mono = c->sem.host_cycle = rtc;
    return (Dsp54MachineStamp){ rtc, 0u };
}

/* In the NSE-3 incoming call the TN1 prefix is ready at 681 and P09
 * raises INT0 at 716. The next block still belongs to that same bank. */
static void test_pa09_assigned_prefix(Dsp54BridgeCtx *c, CobbaRfOwner *rf)
{
    const uint64_t q = GSM_QS_PER_MCU_CYCLE;
    const uint64_t frame = 2u * GSM_QS_PER_FRAME;
    const CobbaRfBtsConfig cell = {
        .lac = 1, .cid = 1, .arfcn = 1, .bsic = 5,
        .agch_assignment_valid = 1, .agch_tn = 1, .agch_tsc = 5, .agch_arfcn = 1,
    };
    c54x_port_write(c, 0x03, 0x0104);
    cobba_rf_reconfigure_bts(rf, &cell);
    cobba_rf_receiver_tune(rf, 1);
    cobba_rf_align_sch(rf);
    CHECK(*rf->bts_locked && rf->bts->frozen && *rf->bts_phase_qs == 0u);
    rf->radio->rx_assignment = (GsmBtsRxAssignment){
        .valid = 1, .locked = 1, .config_frozen = 1, .config_epoch = rf->bts->epoch,
        .channel_type = 8, .tn = 1, .tsc = 5, .arfcn = 1, .bsic = 5,
        .generation = ++rf->bts->assignment_generation, .source_seq = 1, .transaction_seq = 1,
    };
    c->sem.synth.pll_valid = 1u;
    c->port4_latch = 0x0834u;
    c->rx.compare_selected = 1;
    c->rf_frame_counter.compare = 500;
    c->rf_frame_counter.fine_deadline = (frame + 709 + 500) * q;
    rom4_receiver_time(c, frame);
    cobba_rf_master_cycle(rf, frame * q);
    CHECK(dsp54_bridge_rf_counter_write_load(&c->rf_frame_counter, 4291, frame * q)
          == DSP54_RF_COUNTER_OK);
    c54x_port_write(c, 0x0c, 0x20);
    c54x_port_write(c, 0x09, 4897);
    c54x_port_write(c, 0x03, 0x0105);
    CHECK(c->pa09_compare.deadline_rtc_mono == (frame + 716) * q);
    uint32_t epoch = 0u;
    for (unsigned i = 0; i < 2; ++i) {
        const Dsp54MachineStamp now = rom4_receiver_time(c, frame + 716 + 32 * i);
        cobba_rf_master_cycle(rf, now.mono_cycles);
        dsp54_interrupt_clear(c->dsp, 16);
        Dsp54RfProducerResult result = dsp54_bridge_pa09_probe_service(
            c, now, now.mono_cycles, rf);
        CHECK(result.irq_requested && result.produced_words == 32u);
        if (i == 0) {
            CHECK(rf->radio->capture_streaming && rf->radio->capture_setup_pending);
            CHECK(rf->radio->capture_src_qs[64] == frame + 681);
            epoch = rf->radio->capture_epoch;
            c54x_port_write(c, 0x21, 0x0c00);
            for (unsigned word = 0; word < 32; ++word)
                (void)c54x_port_read(c, 0x27);
        } else {
            CHECK(epoch && rf->radio->capture_epoch == epoch);
            const unsigned head = rf->handset->fifo_head;
            CHECK(rf->handset->fifo_src_from_capture[head]);
            CHECK(rf->handset->fifo_src_qs[head] == frame + 681);
        }
    }
}

static void test_rom4_receiver_clock(void)
{
    static Dct3Machine mach;
    CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    DspTickServices tick = machine_dsp_tick_services(&mach);
    dsp54_install_tick_services(c, &tick);
    mach.cobba_rf.radio.on = 1;
    CobbaRfOwner rf = cobba_rf_owner_from_state(&mach.cobba_rf);
    Dsp54Pa09CompareState *pa = &c->pa09_compare;
    const uint64_t q = GSM_QS_PER_MCU_CYCLE;
    Dsp54Status status;
    rom4_receiver_time(c, 0);
    c54x_port_write(c, 0x0e, 4999);
    c54x_port_write(c, 0x0d, 0);
    c54x_port_write(c, 0x0c, 0x20);
    c54x_port_write(c, 0x09, 837);
    CHECK(!pa->pending);
    c54x_port_write(c, 0x03, 0x0105);
    CHECK(pa->pending && pa->deadline_rtc_mono == 947 * q);
    CHECK(!c->rf_block_next && !dsp54_bridge_timed_output_selected(c));

    /* Repeated level writes cannot rearm P09 or start a second clock. */
    const uint64_t armed = pa->generation;
    Dsp54MachineStamp due = rom4_receiver_time(c, 500);
    c54x_port_write(c, 0x03, 0x0105);
    CHECK(pa->generation == armed && pa->deadline_rtc_mono == 947 * q);
    CHECK(!c->rf_block_next && rf.handset->rx_enabled);
    /* A simultaneous frame expiry cannot fill or interrupt for P09. */
    c->frame_period_cycles = GSM_MCU_CYCLES_PER_FRAME;
    c->frame_tick_next = due.mono_cycles;
    dsp54_interrupt_clear(c->dsp, 16);
    dsp54_bridge_frame_service(c, due, &rf, false);
    dsp54_status(c->dsp, &status);
    CHECK(c->frame_tick_next == due.mono_cycles + GSM_MCU_CYCLES_PER_FRAME);
    CHECK(!(status.ifr & 1u) && !rf.handset->fifo_count && !c->rf_block_next);
    CHECK(pa->pending && pa->deadline_rtc_mono == 947 * q);

    /* Parking after the match leaves the whole train intact. */
    rom4_receiver_time(c, 900);
    c54x_port_write(c, 0x09, 15000);
    CHECK(pa->target == 15000 && pa->deadline_rtc_mono == 947 * q);
    uint32_t generation = rf.handset->fifo_block_generation;
    for (unsigned n = 0; n < 8; ++n) {
        Dsp54MachineStamp now = rom4_receiver_time(c, 947 + n * 32);
        CHECK(pa->pending && pa->deadline_rtc_mono == now.mono_cycles);
        dsp54_interrupt_clear(c->dsp, 16);
        Dsp54RfProducerResult result = dsp54_bridge_pa09_probe_service(
            c, now, now.mono_cycles, &rf);
        dsp54_status(c->dsp, &status);
        CHECK(result.irq_requested && (status.ifr & 1u));
        ++generation;
        CHECK(rf.handset->fifo_block_generation == generation);
        CHECK(rf.handset->fifo_count == 32u);
    }
    c54x_port_write(c, 0x03, 0x0104);
    dsp54_status(c->dsp, &status);
    CHECK(!pa->pending && (status.ifr & 1u));
    c54x_port_write(c, 0x03, 0x0104);
    dsp54_status(c->dsp, &status);
    CHECK(!rf.handset->rx_enabled && !pa->pending && (status.ifr & 1u));
    c54x_port_write(c, 0x03, 0x0105);
    CHECK(!pa->pending);
    dsp54_interrupt_clear(c->dsp, 16);

    /* Reopening after the match cannot finish the old transfer.
     * A future target still schedules correctly across frame wrap. */
    c54x_port_write(c, 0x09, 1300);
    CHECK(pa->pending && pa->match_rtc_mono == 1300 * q);
    /* A bank waiting for a prefix changes readiness, never the match.
     * A rewrite during fill must still leave this transfer in flight. */
    pa->deadline_rtc_mono += 200 * q;
    rom4_receiver_time(c, 1350);
    c54x_port_write(c, 0x09, 15000);
    CHECK(pa->pending && pa->deadline_rtc_mono == 1610 * q);
    c54x_port_write(c, 0x09, 1300);
    c54x_port_write(c, 0x03, 0x0104);
    rom4_receiver_time(c, 1360);
    c54x_port_write(c, 0x03, 0x0105);
    CHECK(pa->match_rtc_mono == 6300 * q && pa->deadline_rtc_mono == 6410 * q);
    c54x_port_write(c, 0x09, 4968);
    CHECK(pa->pending && pa->deadline_rtc_mono == 5078 * q);
    c54x_port_write(c, 0x0c, 0);
    Dsp54MachineStamp now = rom4_receiver_time(c, 5078);
    Dsp54RfProducerResult reset = dsp54_bridge_pa09_probe_service(c, now, now.mono_cycles, &rf);
    dsp54_status(c->dsp, &status);
    CHECK(!reset.irq_requested && !(status.ifr & 1u));
    CHECK(rf.handset->fifo_block_generation == generation);
    test_pa09_assigned_prefix(c, &rf);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void test_clock_grants(void)
{
    test_tick_ratio_clocks();
    test_tick_mcu_issue_offset();
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "inline", 1);
    setenv("DSP54_RATIO_NUM", "7", 1);
    setenv("DSP54_RATIO_DEN", "2", 1);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    run_fresh_contract_child("--early-idle-grants-child");
#endif
    test_long_clock_grant();
    test_coincident_frame_and_compare();
    test_rom4_counter_load();
    test_rom4_receiver_clock();
    test_rom4_closed_receive();
    test_sch_first_compare();
}

/* The SCH clock and the hardware compare clock share the same cursors.
 * Acquisition and a subsequent change of frame or anchor still require
 * full service. No receive cursor exists without a radio assignment. */
static void test_sch_empty_grant(Dsp54BridgeCtx *bridge, CobbaRfState *rf, uint64_t rtc)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    CobbaRfTxScheduler *tx = &rf->radio.scheduler;
    CobbaRfTxTiming timing;
    const uint64_t saved_origin = bridge->sch_frame_origin;
    const uint64_t saved_anchor = bridge->sem.rf_sync_generation;
    const uint64_t prior_rx = tx->last_receive_cycle;
    rf->radio.rx_assignment.valid = 0;
    bridge->sch_frame_origin = rtc;
    bridge->sem.rf_sync_generation = 3u;
    Dsp54MachineStamp now = {rtc, 1u};
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    CHECK(rf_tx_timing_valid(&timing));
    CHECK(!bridge->sem.rf_runtime->tail_until);
    tx->last_service_cycle = rtc;
    tx->last_anchor_generation = timing.anchor_generation;
    tx->last_timing_generation = timing.timing_generation;
    const uint64_t edge = timing.frame_next;

    now.mono_cycles = rf->bts.clock.cycle = rtc + 1u;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 0);
    CHECK(tx->last_service_cycle == rtc + 1u && tx->last_receive_cycle == prior_rx);
    ++bridge->sem.rf_sync_generation;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    tx->last_anchor_generation = timing.anchor_generation;
    rf->radio.air_count = 1u;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    rf->radio.air_count = 0u;
    now.mono_cycles = rf->bts.clock.cycle = edge - 1u;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 0);
    now.mono_cycles = rf->bts.clock.cycle = edge;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    CHECK(timing.frame_next > edge && tx->last_service_cycle == edge - 1u);
    CHECK(!tx->have_receive_cycle && tx->last_receive_cycle == prior_rx);
    /* The first assigned receive cycle and a backwards clock need real
     * service. A live, monotonic assignment can advance both cursors. */
    rf->bts.epoch = rf->bts.assignment_generation = rf->bts.frozen = 1;
    rf->radio.rx_assignment = (GsmBtsRxAssignment){
        .valid = 1, .locked = 1, .config_frozen = 1, .config_epoch = 1,
        .channel_type = 8, .tn = 1, .tsc = 5, .arfcn = 1, .bsic = 5,
        .generation = 1, .source_seq = 1, .transaction_seq = 1,
    };
    tx->last_timing_generation = timing.timing_generation;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    tx->have_receive_cycle = 1;
    tx->last_receive_cycle = edge + 1u;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    CHECK(tx->last_receive_cycle == edge + 1u && tx->last_service_cycle == edge - 1u);
    now.mono_cycles = rf->bts.clock.cycle = edge + 2u;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 0);
    CHECK(tx->last_receive_cycle == edge + 2u && tx->last_service_cycle == edge + 2u);
    rf->radio.lanes.published_count = 1;
    CHECK(c54x_native_tx_timing_or_service_empty(bridge, now, &owner, &timing) == 1);
    bridge->sem.rf_sync_generation = saved_anchor;
    bridge->sch_frame_origin = saved_origin;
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
    test_sch_empty_grant(bridge, rf, rtc);
    bridge->sem.rf_runtime = previous_runtime;
    free(rf);
}

/* A programmed scan timer may generate slot interrupts without becoming
 * the TX frame clock. Pending anchor changes belong to the next frame. */
static void test_scan_timing(Dsp54BridgeCtx *bridge, uint64_t now)
{
    Dsp54BridgeRfCounter saved = bridge->rf_frame_counter;
    Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
    CobbaRfTxTiming timing;
    const uint16_t tops[] = {1350u, 4998u, 5823u};
    for (unsigned i = 0; i < sizeof tops / sizeof tops[0]; ++i) {
        dsp54_bridge_rf_counter_init(fc);
        CHECK(dsp54_bridge_rf_counter_write_top(fc, tops[i], now) == DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(fc, 0u, now) == DSP54_RF_COUNTER_OK);
        dsp54_bridge_rf_counter_write_compare(fc, 12u);
        const uint32_t epoch = dsp54_bridge_rf_anchor_epoch(fc);
        const uint64_t generation = fc->timing_generation;
        for (unsigned armed = 0; armed < 2; ++armed) {
            fc->compare_armed = (uint8_t)armed;
            CHECK(!tx_timing_at(bridge, now, &timing));
            CHECK(dsp54_bridge_rf_anchor_epoch(fc) == epoch);
            CHECK(fc->timing_generation == generation);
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
        memset(rf, 0, sizeof *rf);
        rf->bts_on = rf->radio.init = rf->observer.tx_trace_init = 1;
        CHECK(tx_timing_at(bridge, now, &base));
        CHECK(cobba_rf_tx_service(&owner, &base) == 1);
        CobbaRfTxLogicalBlock *sacch = &rf->radio.traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
        sacch->valid = 1u;
        sacch->generation = 32u;
        sacch->next_lane = 2u;

        CHECK(dsp54_bridge_rf_counter_write_top(fc, periods[i] - 1u, now) ==
              DSP54_RF_COUNTER_OK);
        CHECK(fc->counter.epoch_generation != saved.counter.epoch_generation);
        CHECK(tx_timing_at(bridge, now, &trimmed));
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
        CHECK(tx_timing_at(bridge, now + duration, &next));
        CHECK(next.anchor_generation == base.anchor_generation);
        CHECK(next.frame_period_cycles == base.frame_period_cycles);
        CHECK(next.compare_edge_cycle == base.compare_edge_cycle + duration);
        CHECK(cobba_rf_tx_service(&owner, &next) == 1);
        CHECK(sacch->valid && sacch->generation == 32u && sacch->next_lane == 2u);
        CHECK(rf->radio.scheduler.stats.timing_rejected == 0u);

        /* A real counter load must still retire the old assignment's bursts. */
        CHECK(dsp54_bridge_rf_counter_write_load(fc, 100u, now + duration) ==
              DSP54_RF_COUNTER_OK);
        CHECK(tx_timing_at(bridge, now + duration, &next));
        CHECK(next.anchor_generation != base.anchor_generation);
        CHECK(cobba_rf_tx_service(&owner, &next) == 1);
        CHECK(!sacch->valid);
        CHECK(rf->radio.scheduler.stats.collector_last_reason == COBBA_RF_TX_REASON_STALE_ANCHOR);
    }
    /* A reduced terminal below the running count forces a rollover. */
    *fc = saved;
    CobbaRfTxTiming before = {0}, after = {0};
    CHECK(tx_timing_at(bridge, now, &before));
    const uint64_t last = before.frame_wrap_cycle - GSM_QS_PER_MCU_CYCLE;
    CHECK(dsp54_bridge_rf_counter_write_top(fc, saved.counter.top - 1u, last) ==
          DSP54_RF_COUNTER_OK);
    CHECK(!tx_timing_at(bridge, last, &after));
    CHECK(dsp54_bridge_rf_counter_write_top(fc, saved.counter.top, last) ==
          DSP54_RF_COUNTER_OK);
    CHECK(tx_timing_at(bridge, last, &after));
    CHECK(after.anchor_generation != before.anchor_generation);
    *fc = saved;
    free(rf);
}

#endif /* TEST_DSP54_BRIDGE_CLOCK_GRANTS_H */
