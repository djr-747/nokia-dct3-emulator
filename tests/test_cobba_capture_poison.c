#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ROM6 capture-poison guard: the DSP tunes ch1 (rx-tune), then commands a
 * tuple that resolves NO_MATCH (e.g. 4546/4400) before the MCU drains the
 * 80/33 readout.  The drain is live FIFO service — no P04 capture is in
 * flight for these BCCH windows — so the incoherent gate and the
 * on-carrier branch checks substitute noise for the on-cell burst and the
 * DSP demodulates garbage.  While the receiver holds a validated lock on
 * the frozen serving cell, the live drain must keep serving the on-cell
 * burst through the transient NO_MATCH tune.  Live the model-side lock may
 * already have decayed while the DSP keeps dwelling; the departure-latched
 * dwell holdover then carries the drain instead. */

static CobbaRfState g_test_rf_state;

#define POISON_BTS_PHASE_QS 17u
#define POISON_WORDS 672u

static uint64_t poison_cycle_for(uint64_t scheduled_qs)
{
    assert(scheduled_qs >= POISON_BTS_PHASE_QS);
    return (scheduled_qs - POISON_BTS_PHASE_QS) * 12u;
}

static CobbaRfBtsConfig poison_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

struct poison_provider_log {
    unsigned count;
    unsigned bcch;
    unsigned noise;
    unsigned by_provider[12];
    uint8_t providers[POISON_WORDS];
    uint32_t first_fn;
    uint32_t first_pos;
    unsigned first_provider;
};

static void poison_producer_observe(void *opaque,
                                    const CobbaRfProducerDecision *event)
{
    struct poison_provider_log *log = opaque;

    assert(log != NULL && event != NULL);
    if (log->count == 0u) {
        log->first_fn = event->fn;
        log->first_pos = event->pos;
        log->first_provider = event->provider;
    }
    if (log->count >= POISON_WORDS)
        return;
    log->providers[log->count++] = event->provider;
    if (event->provider < 12u)
        log->by_provider[event->provider]++;
    if (event->provider == COBBA_RF_PRODUCER_BCCH)
        log->bcch++;
    else if (event->provider == COBBA_RF_PRODUCER_NOISE)
        log->noise++;
}

/* Advance air to just past a B-burst on TS0: frame 9182
 * (9182 % 51 == 2) carries BCCH.  The served window ends at air, so the
 * bulk of a 672-word service is the on-cell BCCH burst when the tune
 * admits it.  Master history is identical for every test; only the tune
 * at clock time varies. */
static void poison_advance_to_airframe(uint32_t frame)
{
    const uint64_t air = (uint64_t)frame * 5000u + 700u;

    CobbaRfOwner cycle_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&cycle_owner, poison_cycle_for(air), NULL);
}

static void poison_advance_to_burst(void)
{
    /* 9182 % 51 == 2: BCCH frame 2 of a TC0 block. */
    poison_advance_to_airframe(9182u);
}

static void poison_clock_live(struct poison_provider_log *log,
                              uint16_t cell_arfcn)
{
    CobbaRfSampleObserverContext context;

    memset(log, 0, sizeof *log);
    cobba_rf_sample_observer_context_init(&context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(&context, poison_producer_observe,
                                          log);
    /* Rewind the emission cursor so the served window is identical on every
     * run: the master history is shared, but a previous clock service
     * leaves the cursor past the reseed point. */
    g_test_rf_state.bts_emit_qs = 0u;
    CobbaRfOwner clock_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    clock_owner.producer_observer = &context;
    cobba_rf_clock_block(&clock_owner, cell_arfcn, POISON_WORDS);
    assert(log->count == POISON_WORDS);
}

/* Serve on-cell air past the dwell-streak trip point (a multiframe of
 * cumulative on-cell serve): one clock_block call serves a 672-word
 * window, so 380 calls clear 255000 words. */
static void poison_dwell_serve(void)
{
    static struct poison_provider_log dwell;
    unsigned i;

    for (i = 0u; i < 380u; i++)
        poison_clock_live(&dwell, 1u);
}

/* Serve a sustained run on a concrete other carrier so the dwell streak
 * resets (genuine departure): same 380-call shape as the dwell. */
static void poison_away_serve(void)
{
    static struct poison_provider_log away;
    unsigned i;

    for (i = 0u; i < 380u; i++)
        poison_clock_live(&away, 512u);
}

static void poison_camp(int locked)
{
    CobbaRfBtsConfig cfg = poison_bts();

    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&owner);
    CobbaRfOwner install_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&install_owner, &cfg);
    if (locked) {
        CobbaRfOwner align_owner =
            cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_align_sch(&align_owner);
    }
    /* Direct synth set: no retune choreography on the initial tune. */
    g_test_rf_state.handset.synth_arfcn = 1u;
}

/* The 80/33 drain: a locked receiver that retunes ch1 -> NO_MATCH ahead of
 * the readout must keep serving the on-cell burst. */
static void test_live_drain_survives_no_match_retune(void)
{
    static struct poison_provider_log ref, poisoned;

    poison_camp(1);
    poison_advance_to_burst();
    poison_clock_live(&ref, 1u);
    assert(ref.bcch >= 600u);

    poison_camp(1);
    poison_advance_to_burst();
    /* ROM6 pipeline overlap: the 4546/4400 tune lands before the drain.
     * The excursion suspends (lock survives) since the receiver leaves
     * validated on-cell timing with no dedicated assignment. */
    CobbaRfOwner retune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&retune_owner, COBBA_RF_ARFCN_NO_MATCH);
    assert(g_test_rf_state.bts_locked == 1);
    poison_clock_live(&poisoned, COBBA_RF_ARFCN_NO_MATCH);
    if (poisoned.bcch < 600u || memcmp(ref.providers, poisoned.providers,
                                       sizeof ref.providers) != 0) {
        fprintf(stderr, "poison: ref bcch=%u noise=%u drained bcch=%u noise=%u\n",
                ref.bcch, ref.noise, poisoned.bcch, poisoned.noise);
        for (unsigned p = 0u; p < 12u; p++)
            fprintf(stderr, "  prov%u ref=%u drained=%u\n", p,
                    ref.by_provider[p], poisoned.by_provider[p]);
        fprintf(stderr, "  first ref fn=%u pos=%u prov=%u drained fn=%u pos=%u prov=%u\n",
                ref.first_fn, ref.first_pos, ref.first_provider,
                poisoned.first_fn, poisoned.first_pos,
                poisoned.first_provider);
        assert(poisoned.bcch >= 600u);
        assert(memcmp(ref.providers, poisoned.providers,
                      sizeof ref.providers) == 0);
    }

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

/* A genuine off-carrier tune still hears no serving-cell content: the
 * fallback keys on NO_MATCH only, never on a concrete carrier.  Tuned via
 * the receiver API (as live) so the departure disarms any holdover. */
static void test_live_drain_real_off_carrier_stays_quiet(void)
{
    static struct poison_provider_log off;

    poison_camp(1);
    poison_advance_to_burst();
    CobbaRfOwner tune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner, 512u);
    poison_clock_live(&off, 512u);
    assert(off.bcch == 0u);

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

/* An unlocked receiver (the hunt, which parks unmodeled counts) keeps
 * honest noise under NO_MATCH: with no on-cell serve history the dwell
 * streak is empty.  Tuned via the receiver API (as live). */
static void test_live_drain_unlocked_no_match_stays_quiet(void)
{
    static struct poison_provider_log hunt;

    poison_camp(0);
    poison_advance_to_burst();
    /* Never camped: no lock and no dwell serves. */
    g_test_rf_state.bts_locked = 0;
    CobbaRfOwner tune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner, COBBA_RF_ARFCN_NO_MATCH);
    assert(g_test_rf_state.bts_locked == 0);
    poison_clock_live(&hunt, COBBA_RF_ARFCN_NO_MATCH);
    assert(hunt.bcch == 0u);

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

/* Live shape: the model-side serving lock was never built on the
 * timed-output path even though the DSP dwelled for thousands of frames,
 * so the NO_MATCH tune cannot suspend — yet the demonstrated dwell must
 * still carry the drain. */
static void test_live_drain_decayed_lock_no_match_serves(void)
{
    static struct poison_provider_log drained;

    poison_camp(1);
    poison_advance_to_burst();
    /* The lock bit is gone (never built live); the dwell serves below
     * are what the live DSP accumulated before departing. */
    g_test_rf_state.bts_locked = 0;
    poison_dwell_serve();
    CobbaRfOwner tune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner, COBBA_RF_ARFCN_NO_MATCH);
    /* The reset path ran (no suspend without the lock). */
    assert(g_test_rf_state.bts_locked == 0);
    poison_clock_live(&drained, COBBA_RF_ARFCN_NO_MATCH);
    if (drained.bcch < 600u) {
        fprintf(stderr, "decayed-lock: drained bcch=%u noise=%u\n",
                drained.bcch, drained.noise);
        assert(drained.bcch >= 600u);
    }

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

/* The holdover spans the drain window, not the dwell: 204 frames past the
 * last on-cell word (+4 multiframes, same burst phase) the NO_MATCH
 * episode is stale and the drain must hear honest noise again.
 * Standalone (builds its own dwell) so no cross-test latch state leaks. */
static void test_live_drain_holdover_expires(void)
{
    static struct poison_provider_log stale;

    poison_camp(1);
    poison_advance_to_burst();
    g_test_rf_state.bts_locked = 0;
    poison_dwell_serve();
    CobbaRfOwner tune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner, COBBA_RF_ARFCN_NO_MATCH);
    /* Same burst phase 204 frames later: 9386 % 51 == 9182 % 51 == 2. */
    poison_advance_to_airframe(9386u);
    poison_clock_live(&stale, COBBA_RF_ARFCN_NO_MATCH);
    assert(stale.bcch == 0u);

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

/* A sustained run off the serving carrier clears the dwell: a genuine
 * departure resets the streak, so a later NO_MATCH episode hears honest
 * noise.  Also proves no cross-test streak leak (the 512 tune alone does
 * not clear it — only sustained serves do). */
static void test_live_drain_off_cell_departure_stays_quiet(void)
{
    static struct poison_provider_log away;

    poison_camp(1);
    poison_advance_to_burst();
    g_test_rf_state.bts_locked = 0;
    CobbaRfOwner tune_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner, 512u);
    poison_away_serve();
    CobbaRfOwner tune_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&tune_owner2, COBBA_RF_ARFCN_NO_MATCH);
    poison_clock_live(&away, COBBA_RF_ARFCN_NO_MATCH);
    assert(away.bcch == 0u);

    CobbaRfOwner reset_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&reset_owner);
}

int main(void)
{
    cobba_rf_state_init(&g_test_rf_state);
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);
    test_live_drain_survives_no_match_retune();
    test_live_drain_real_off_carrier_stays_quiet();
    test_live_drain_unlocked_no_match_stays_quiet();
    test_live_drain_decayed_lock_no_match_serves();
    test_live_drain_holdover_expires();
    test_live_drain_off_cell_departure_stays_quiet();
    puts("cobba_capture_poison: live NO_MATCH drain serves on-cell burst PASS");
    return 0;
}
