/* Compare the bridge entry with the unchanged full public service. */
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio.h"

static void rach_clock_bridge(CobbaRfState *rf)
{
    CobbaRfOwner o = cobba_rf_owner_from_state(rf);
    GsmRfRachServiceContext ctx = {
        o.bts, o.radio, o.handset, o.observer, o.bts_on, o.bts_phase_qs,
        o.ctsi_oracle, o.ctsi_bcch_sch, o.log_on, o.lcg, o.bts_locked,
        o.bts_emit_qs, o.ctsi_sync_pending, o.ctsi_release_resync,
        o.bts_lock_fn, o.bts_lock_read, NULL
    };
    cobba_rf_rach_service_ctx(&ctx, &o);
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

/* Exercise the radio scheduler's exclusive PCH boundary against the full
 * service. The unchanged BTS produces the page at the same frame. */
static void test_queued_page_wait(CobbaRfState *rf, CobbaRfState *reference)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    GsmBtsState *b = owner.bts;
    CobbaRadio *r = owner.radio;
    const uint32_t phase = *owner.bts_phase_qs;
    assert(cobba_rf_bts_queue_page(b, r, owner.handset, *owner.bts_on,
               *owner.bts_locked, phase, "262014123456789") == 1);
    const uint64_t air = (b->page.block_start_qs - phase) * 12u;
    assert(air > 240u);
    cobba_rf_master_cycle(&owner, air - 240u, NULL);
    rach_clock_full(rf);
    assert(b->page.pending && !b->page.air_pending);
    assert(rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air));
    assert(!rf_can_advance_quiet_frame(b, r, 0, phase, air - 1u));
    ++b->page.cfg_epoch;
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    --b->page.cfg_epoch;
    b->ua.pending = 1;
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    b->ua.pending = 0;
    b->agch.air_pending = 1;
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    b->agch.air_pending = 0;
    memcpy(reference, rf, sizeof *rf);
    /* A contention response can wait for TS0 only on its own grant. */
    const GsmBtsPage page = b->page;
    b->page.pending = 0;
    b->assignment_generation = 9u;
    b->ua = (GsmBtsUa){ .pending = 1, .cfg_epoch = b->epoch,
        .assignment_generation = 9u, .block_start_qs = page.block_start_qs };
    r->rx_assignment = (GsmBtsRxAssignment){ .config_frozen = 1, .valid = 1, .locked = 1,
        .generation = 9u, .config_epoch = b->epoch };
    assert(rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air));
    b->ua.subslot = 1u;
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    b->ua.subslot = 0;
    ++r->rx_assignment.generation;
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air - 1u));
    memcpy(rf, reference, sizeof *rf);
    CobbaRfOwner full = cobba_rf_owner_from_state(reference);
    cobba_rf_master_cycle(&full, air - 1u, NULL);
    rach_clock_full(reference);
    rf_advance_quiet_frame(b, r, owner.observer, phase, owner.rf_master_service_qs, air - 1u);
    assert(owner.observer->rach_prev_service_s == full.observer->rach_prev_service_s);
    assert(!memcmp(&b->page, &full.bts->page, sizeof b->page));
    cobba_rf_master_cycle(&full, air, NULL);
    cobba_rf_master_cycle(&owner, air, NULL);
    rach_clock_full(reference);
    rach_clock_bridge(rf);
    assert(b->page.air_pending && !b->page.pending);
    assert(!rf_can_advance_quiet_frame(b, r, 1, phase, air + 12u));
    assert(!memcmp(&b->page, &full.bts->page, sizeof b->page));
    assert(!memcmp(r->page_history_wave, full.radio->page_history_wave,
                   sizeof r->page_history_wave));
    const uint64_t end = (b->page.block_slot_end_qs - phase) * 12u;
    cobba_rf_master_cycle(&full, end, NULL);
    cobba_rf_master_cycle(&owner, end, NULL);
    rach_clock_full(reference);
    rach_clock_bridge(rf);
    assert(b->page.delivered == 1u && !b->page.air_pending);
    assert(!memcmp(&b->page, &full.bts->page, sizeof b->page));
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
    cobba_rf_rach_service_ctx(NULL, NULL);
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
    memcpy(candidate, seed, sizeof *seed);
    test_queued_page_wait(candidate, reference);
    free(clock_only); free(candidate); free(reference); free(seed);
    puts("RACH clock-only: 26 whole-RF cases and queued crossing PASS");
}
