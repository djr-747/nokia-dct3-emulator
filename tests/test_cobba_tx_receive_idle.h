/* CT1: the after-master receive service's idle predicate must agree
 * with the service itself — wherever it claims an exact no-op, running
 * the service must leave the whole RF state byte-identical, and every
 * state that owns a side effect (stale completions, queued air, a
 * stale receive cursor) must decline. Included after the real TX
 * fixture helpers, like the clock-only suite. */
#include "gsm/radio/gsm_radio_tx.h"

static void test_tx_receive_idle(void)
{
    CobbaRfState *saved = malloc(sizeof *saved);
    CobbaRfState *before = malloc(sizeof *before);
    CobbaRfOwner owner;
    CobbaRfTxTiming timing;

    assert(saved && before);
    memcpy(saved, &g_test_rf_state, sizeof *saved);
    (void)configure_traffic_receiver();
    timing = timing_at(g_test_rf_state.bts.clock.cycle);

    /* Live assignment, no air, no stale completions, cursor already
     * at the current master cycle: idle, and provably a no-op. */
    g_test_rf_state.radio.air_count = 0u;
    g_test_rf_state.radio.ul_initialized = 1;
    g_test_rf_state.radio.ul.completed_count = 0u;
    g_test_rf_state.radio.scheduler.have_receive_cycle = 1;
    g_test_rf_state.radio.scheduler.last_receive_cycle =
        g_test_rf_state.bts.clock.cycle;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 1);
    memcpy(before, &g_test_rf_state, sizeof *before);
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner, &timing, NULL, NULL);
    assert(!memcmp(before, &g_test_rf_state, sizeof *before));

    /* A stale cursor owns the reset/stat side effect: not idle. */
    g_test_rf_state.radio.scheduler.last_receive_cycle =
        g_test_rf_state.bts.clock.cycle + 12u;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 0);
    uint64_t rejected = g_test_rf_state.radio.scheduler.stats.timing_rejected;
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner, &timing, NULL, NULL);
    assert(!g_test_rf_state.radio.scheduler.have_receive_cycle);
    assert(g_test_rf_state.radio.scheduler.stats.timing_rejected == rejected + 1u);
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner, &timing, NULL, NULL);
    assert(g_test_rf_state.radio.scheduler.have_receive_cycle);
    assert(g_test_rf_state.radio.scheduler.last_receive_cycle == g_test_rf_state.bts.clock.cycle);
    g_test_rf_state.radio.scheduler.have_receive_cycle = 0;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 0);
    g_test_rf_state.radio.scheduler.have_receive_cycle = 1;
    g_test_rf_state.radio.scheduler.last_receive_cycle =
        g_test_rf_state.bts.clock.cycle;

    /* Stale completions retire before anything else: not idle. */
    g_test_rf_state.radio.ul.completed_count = 1u;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 0);
    g_test_rf_state.radio.ul.completed_count = 0u;

    /* Queued air work: not idle. */
    g_test_rf_state.radio.air_count = 1u;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 0);
    g_test_rf_state.radio.air_count = 0u;

    /* No live assignment: the cursor is never maintained, so the
     * service is a no-op however the cursor stands. */
    g_test_rf_state.radio.rx_assignment.valid = 0u;
    g_test_rf_state.radio.scheduler.have_receive_cycle = 0;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 1);

    /* BTS off takes the same no-assignment path. */
    memcpy(&g_test_rf_state, before, sizeof g_test_rf_state);
    g_test_rf_state.bts_on = 0;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 1);

    /* An invalid timing view ends the service after the drain. */
    memcpy(&g_test_rf_state, before, sizeof g_test_rf_state);
    timing.unified_valid = 0;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_tx_receive_idle_after_master(&owner, &timing) == 1);
    timing.unified_valid = 1;

    assert(!cobba_rf_tx_receive_idle_after_master(NULL, &timing));
    memcpy(&g_test_rf_state, saved, sizeof g_test_rf_state);
    free(saved);
    free(before);
}
