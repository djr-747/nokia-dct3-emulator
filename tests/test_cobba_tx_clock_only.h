/* Included after the real TX fixture helpers; compare all RF bytes and the
 * optional monitor against the unchanged full service, not a second model. */
#include "harness/diagnostics/tx_event_monitor.h"
#include "gsm/radio/gsm_radio_tx.h"

static int tx_clock_full(CobbaRfState *rf, const CobbaRfTxTiming *timing,
                         TxEventMonitor *monitor)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    /* The service needs only the projected fields. */
    owner.state = NULL;
    return cobba_rf_tx_service_observed(&owner, timing, monitor);
}

static void test_tx_clock_only(void)
{
    CobbaRfState *saved = malloc(sizeof *saved);
    CobbaRfState *seed = malloc(sizeof *seed);
    CobbaRfState *reference = malloc(sizeof *reference);
    CobbaRfState *candidate = malloc(sizeof *candidate);
    CobbaRfOwner owner;
    CobbaRfTxTiming timing;
    unsigned mode;
    assert(saved && seed && reference && candidate);
    memcpy(saved, &g_test_rf_state, sizeof *saved);
    (void)configure_traffic_receiver();
    publish_block();
    timing = timing_at(0u);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_service(&owner, &timing) == 1);
    assert(g_test_rf_state.radio.scheduler.count == 4u);
    memcpy(seed, &g_test_rf_state, sizeof *seed);
    assert(!cobba_rf_tx_try_clock_only(NULL, NULL, &timing));
    for (mode = 0u; mode < 23u; ++mode) {
        TxEventMonitor expected_monitor, actual_monitor;
        int handled, expected, actual;
        int want_handled = mode == 0u || mode == 1u ||
                           mode == 15u || mode == 17u || mode >= 19u;
        memcpy(candidate, seed, sizeof *candidate);
        timing = timing_at(100u);
        /* Periodic generation changes are clock-only, not a rephase. */
        timing.timing_generation = 2u;
        switch (mode) {
        case 1: candidate->radio.scheduler.count = 0u; break;
        case 2: candidate->radio.scheduler.pending[0].deadline_cycle = 100u; break;
        case 3:
            candidate->radio.scheduler.pending[0].deadline_cycle = 200u;
            candidate->radio.scheduler.pending[1].deadline_cycle = 100u;
            break;
        case 4:
            candidate->radio.target.scheduler.count = 1u;
            candidate->radio.target.scheduler.pending[0].deadline_cycle = 100u;
            break;
        case 5: candidate->radio.lanes.published_count = 1u; break;
        case 6: candidate->radio.target.lanes.published_count = 1u; break;
        case 7: candidate->radio.scheduler.last_service_cycle = 101u; break;
        case 8: ++timing.anchor_generation; break;
        case 9: timing.rephase = 1u; break;
        case 10: timing.phase_valid = 0u; break;
        case 11: candidate->radio.scheduler.have_timing = 0u; break;
        case 12: candidate->radio.scheduler.have_last_service = 0u; break;
        case 13: candidate->radio.init = 0; break;
        case 14: candidate->observer.tx_trace_init = 0; break;
        case 15: candidate->radio.air_count = 1u; break;
        case 16: candidate->radio.scheduler.pending[0].deadline_cycle = 0u; break;
        case 17: candidate->radio.rx_assignment.config_epoch = 0u; break;
        case 18:
            candidate->radio.target.scheduler.count = 2u;
            candidate->radio.target.scheduler.pending[0].deadline_cycle = 200u;
            candidate->radio.target.scheduler.pending[1].deadline_cycle = 100u;
            break;
        case 19:
        case 20:
            if (mode == 19u)
                candidate->radio.scheduler.count = 0u;
            candidate->radio.target.scheduler.count = 1u;
            candidate->radio.target.scheduler.pending[0].deadline_cycle = 200u;
            break;
        case 21:
        case 22:
            /* Without a channel the full service retains both queues.
             * Modes 5 and 6 exercise the same records with a channel. */
            candidate->radio.rx_assignment.valid = 0u;
            if (mode == 21u)
                candidate->radio.lanes.published_count = 1u;
            else
                candidate->radio.target.lanes.published_count = 1u;
            break;
        }
        memcpy(reference, candidate, sizeof *reference);
        tx_event_monitor_init(&expected_monitor);
        tx_event_monitor_enable(&expected_monitor, 1);
        actual_monitor = expected_monitor;
        handled = cobba_rf_tx_try_clock_only(&candidate->radio,
                                             &candidate->observer, &timing);
        if (handled != want_handled)
            fprintf(stderr, "clock-only case=%u handled=%d wanted=%d\n",
                    mode, handled, want_handled);
        assert(handled == want_handled);
        if (handled) {
            assert(candidate->radio.scheduler.last_service_cycle == timing.now_cycle);
            assert(candidate->radio.scheduler.last_timing_generation == timing.timing_generation);
            assert(candidate->radio.scheduler.last_anchor_generation == timing.anchor_generation);
            assert(candidate->radio.scheduler.stats.pending == candidate->radio.scheduler.count);
            assert(candidate->radio.target.scheduler.stats.pending == candidate->radio.target.scheduler.count);
        }
        if (!handled)
            assert(memcmp(candidate, reference, sizeof *reference) == 0);
        expected = tx_clock_full(reference, &timing, &expected_monitor);
        actual = handled ? 1 : tx_clock_full(candidate, &timing, &actual_monitor);
        assert(actual == expected);
        assert(memcmp(candidate, reference, sizeof *reference) == 0);
        assert(memcmp(&actual_monitor, &expected_monitor,
                      sizeof actual_monitor) == 0);
        if (mode == 17u) {
            /* A raw tuple change can be irrelevant while all bursts are
             * future, but must be revalidated when the deadline arrives. */
            timing.now_cycle = candidate->radio.scheduler.pending[0].deadline_cycle;
            assert(!cobba_rf_tx_try_clock_only(&candidate->radio,
                                               &candidate->observer, &timing));
            expected = tx_clock_full(reference, &timing, &expected_monitor);
            actual = tx_clock_full(candidate, &timing, &actual_monitor);
            assert(actual == expected);
            assert(memcmp(candidate, reference, sizeof *reference) == 0);
            assert(memcmp(&actual_monitor, &expected_monitor,
                          sizeof actual_monitor) == 0);
        }
    }
    memcpy(&g_test_rf_state, saved, sizeof *saved);
    free(candidate); free(reference); free(seed); free(saved);
    puts("TX clock-only: 23 full-state/monitor oracles PASS");
}
