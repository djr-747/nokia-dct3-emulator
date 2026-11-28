/* Compare the bridge entry with the unchanged full public service. */
#include "gsm/bts/gsm_bts_ports.h"

static void rach_clock_bridge(CobbaRfState *rf)
{
    CobbaRfOwner o = cobba_rf_owner_from_state(rf);
    GsmRfRachServiceContext ctx = {
        o.bts, o.radio, o.handset, o.observer, o.bts_on, o.bts_phase_qs,
        o.ctsi_oracle, o.ctsi_bcch_sch, o.log_on, o.lcg, o.bts_locked,
        o.bts_emit_qs, o.ctsi_sync_pending, o.ctsi_release_resync,
        o.bts_lock_fn, o.bts_lock_read, NULL
    };
    cobba_rf_rach_service_ctx(&ctx);
}

static void rach_clock_full(CobbaRfState *rf)
{
    CobbaRfOwner o = cobba_rf_owner_from_state(rf);
    cobba_rf_rach_service(&o);
}

static void rach_clock_compare(CobbaRfState *reference, CobbaRfState *candidate)
{
    rach_clock_full(reference);
    rach_clock_bridge(candidate);
    assert(memcmp(reference, candidate, sizeof *reference) == 0);
}

static void test_rach_clock_only(void)
{
    CobbaRfState *seed = malloc(sizeof *seed);
    CobbaRfState *reference = malloc(sizeof *reference);
    CobbaRfState *candidate = malloc(sizeof *candidate);
    CobbaRfState *clock_only = malloc(sizeof *clock_only);
    CobbaRfBtsConfig cfg = test_cobba_rach_canonical_bts();
    assert(seed && reference && candidate && clock_only);
    cobba_rf_state_init(seed);
    CobbaRfOwner owner = cobba_rf_owner_from_state(seed);
    cobba_rf_install_bts_config(&owner, &cfg);
    cobba_rf_master_cycle(&owner, 0u, NULL);
    cobba_rf_align_sch(&owner);
    assert(seed->radio.init && seed->observer.tx_trace_init && seed->bts.epoch);
    assert(seed->radio.acquisition.rpf == 5000);
    cobba_rf_rach_service_ctx(NULL);
    for (unsigned mode = 0; mode < 26u; ++mode) {
        memcpy(candidate, seed, sizeof *seed);
        candidate->bts.clock.qs = 10000u;
        candidate->observer.rach_prev_service_s = 99u;
        candidate->observer.rach_prev_service_valid = mode != 0;
        switch (mode) {
        case 1: candidate->observer.rach_prev_service_s = 20000u; break;
        case 2: candidate->bts.facch_dl.valid = 1u; break;
        case 3:
            candidate->bts.facch_dl_staged.valid = 1u;
            candidate->bts.facch_dl_staged.pub.pending = 1u;
            break;
        case 4: candidate->bts.facch_dl.pub.pending = 1u; break;
        case 5: candidate->bts_on = 0; break;
        case 6: candidate->bts_phase_qs = 37u; break;
        case 23: candidate->bts.facch_dl.pub.air_pending = 1u; break;
        case 24: candidate->observer.rach_prev_service_s = 10017u; break;
        case 25:
            candidate->bts.ua.history_valid = 1u;
            candidate->bts.facch_dl.pub.history_valid = 1u;
            candidate->radio.ua_history_valid = 1;
            break;
        }
        if (mode >= 7u && mode < 23u) {
            unsigned producer = (mode - 7u) / 2u;
            int air = (mode - 7u) & 1u;
            candidate->bts_on = 0;
#define RACH_CLOCK_FLAG(name) do { \
    if (air) candidate->bts.name.air_pending = 1u; \
    else candidate->bts.name.pending = 1u; \
} while (0)
            switch (producer) {
            case 0: RACH_CLOCK_FLAG(rach); break;
            case 1: RACH_CLOCK_FLAG(page); break;
            case 2: RACH_CLOCK_FLAG(ua); break;
            case 3:
                candidate->bts.facch_dl.valid = 1u;
                RACH_CLOCK_FLAG(facch_dl.pub);
                break;
            case 4: RACH_CLOCK_FLAG(lu_accept); break;
            case 5: RACH_CLOCK_FLAG(release); break;
            case 6: RACH_CLOCK_FLAG(disc); break;
            case 7: RACH_CLOCK_FLAG(agch); break;
            }
#undef RACH_CLOCK_FLAG
        }
        memcpy(reference, candidate, sizeof *reference);
        memcpy(clock_only, candidate, sizeof *clock_only);
        clock_only->observer.rach_prev_service_s =
            clock_only->bts.clock.qs + clock_only->bts_phase_qs;
        clock_only->observer.rach_prev_service_valid = 1;
        rach_clock_compare(reference, candidate);
        assert(candidate->observer.rach_prev_service_s ==
               candidate->bts.clock.qs + candidate->bts_phase_qs);
        assert(candidate->observer.rach_prev_service_valid);
        /* Every individual active guard must preserve a functional service
         * effect beyond the two clock fields, even without a due air edge. */
        if (mode >= 7u && mode < 23u)
            assert(memcmp(reference, clock_only, sizeof *reference) != 0);
        else
            assert(memcmp(reference, clock_only, sizeof *reference) == 0);
    }

    memcpy(reference, seed, sizeof *seed);
    memcpy(candidate, seed, sizeof *seed);
    /* Queue after an empty interval immediately before TS0; the first
     * subsequent service must have the previous clock needed to emit. */
    static const uint64_t before[] = {0u, 1u, 1u, 113u, 24970u};
    for (unsigned i = 0; i < sizeof before / sizeof before[0]; ++i) {
        CobbaRfOwner a = cobba_rf_owner_from_state(reference);
        CobbaRfOwner b = cobba_rf_owner_from_state(candidate);
        cobba_rf_master_cycle(&a, before[i] * 12u, NULL);
        cobba_rf_master_cycle(&b, before[i] * 12u, NULL);
        rach_clock_compare(reference, candidate);
    }
    CobbaRfOwner a = cobba_rf_owner_from_state(reference);
    CobbaRfOwner b = cobba_rf_owner_from_state(candidate);
    assert(cobba_rf_rach_request(&a, 0x0400u, 0u, 2u, 3u) == 1);
    assert(cobba_rf_rach_request(&b, 0x0400u, 0u, 2u, 3u) == 1);
    assert(reference->bts.rach.target_fn == 5u);
    cobba_rf_master_cycle(&a, 25010u * 12u, NULL);
    cobba_rf_master_cycle(&b, 25010u * 12u, NULL);
    rach_clock_compare(reference, candidate);
    assert(candidate->bts.rach.air_pending && candidate->bts.rach.emitted == 1u);
    cobba_rf_master_cycle(&a, 25625u * 12u, NULL);
    cobba_rf_master_cycle(&b, 25625u * 12u, NULL);
    rach_clock_compare(reference, candidate);
    assert(!candidate->bts.rach.air_pending);
    free(clock_only); free(candidate); free(reference); free(seed);
    puts("RACH clock-only: 26 whole-RF cases and queued crossing PASS");
}
