#include "mad2/cobba.h"
#include "harness/p1_stream.h"
#include "gsm/bts/gsm_bts_ports.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int rf_bts_sacch_dl_sample(GsmBtsState *bts, CobbaRadio *radio,
                           CobbaObserverState *obs, int bts_on, int bts_locked,
                           uint64_t air_qs, uint32_t fn, uint32_t pos,
                           uint16_t arfcn, int16_t *direct_sample);

static CobbaRfState rf;

void test_p1_agch_done_queue(void);
void test_p1_facch_done_queue(void);
void test_p1_ul_bind_sdcch_era(void);
void test_p1_ul_bind_sdcch_era_idempotent_repost(void);

static void master_cycle_qs(uint64_t qs)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_master_cycle(&cobba_owner, qs * 12u, NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_rach_service(&cobba_owner2);
}

static int p1_pop(CobbaRfP1Event *event)
{
    static CobbaRfState before;
    int ready = cobba_rf_p1_has_work(&rf.bts, &rf.radio);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
    if (!ready)
        memcpy(&before, &rf, sizeof before);
    int rc = cobba_rf_p1_stream_pop(&owner, event);
    if (!ready) {
        assert(rc == 0);
        assert(memcmp(&before, &rf, sizeof before) == 0);
    }
    return rc;
}

static void acquisition_reset(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_reset_acquisition(&cobba_owner);
}

static void setup_cell(void)
{
    CobbaRfBtsConfig cfg = {0};

    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    cobba_rf_state_init(&rf);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    acquisition_reset();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_align_sch(&cobba_owner2);
    assert(rf.bts_locked);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_p1_stream_baseline(&cobba_owner3);
}

static GsmBtsPage queue_and_complete_page(void)
{
    GsmBtsPage page;

    assert(cobba_rf_bts_queue_page(
        &rf.bts, &rf.radio, &rf.handset, rf.bts_on, rf.bts_locked,
        rf.bts_phase_qs, "262014123456789") == 1);
    page = rf.bts.page;
    assert(page.pending && !page.air_pending);
    assert(page.block_start_qs > 20u);

    master_cycle_qs(page.block_start_qs - 20u);
    master_cycle_qs(page.block_start_qs + 20u);
    master_cycle_qs(page.block_slot_end_qs + 20u);
    assert(!rf.bts.page.pending && !rf.bts.page.air_pending);
    assert(rf.bts.page.delivered == page.delivered + 1u);
    return page;
}

static void test_page_overflow_baseline(void)
{
    GsmBtsPage completed[GSM_BTS_DONE_RING_CAPACITY + 1u];
    GsmBtsPage fresh;
    CobbaRfP1Event event;
    uint64_t clock_cycle, clock_qs, page_seq, page_requests, emit_seq;
    uint32_t radio_fn;

    setup_cell();
    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY + 1u; ++i)
        completed[i] = queue_and_complete_page();

    assert(rf.bts.page_done_count == GSM_BTS_DONE_RING_CAPACITY);
    assert(rf.bts.page_done_dropped == 1u);
    for (unsigned i = 0u; i < GSM_BTS_DONE_RING_CAPACITY; ++i) {
        const GsmBtsPage *done = &rf.bts.page_done_ring[
            (rf.bts.page_done_head + i) % GSM_BTS_DONE_RING_CAPACITY];
        assert(done->seq == completed[i].seq);
        assert(done->block_fn == completed[i].block_fn);
        assert(done->block_start_qs == completed[i].block_start_qs);
    }
    assert(p1_pop(&event) == 0);
    assert(rf.radio.p1_stream.poisoned);

    /* Acquisition reset preserves immutable completions and the unacknowledged
     * producer loss.  It cannot turn a dropped event into a complete stream. */
    acquisition_reset();
    assert(rf.bts.page_done_count == GSM_BTS_DONE_RING_CAPACITY);
    assert(rf.bts.page_done_dropped == 1u);
    assert(p1_pop(&event) == 0);
    assert(rf.radio.p1_stream.poisoned);

    clock_cycle = rf.bts.clock.cycle;
    clock_qs = rf.bts.clock.qs;
    page_seq = rf.bts.page.seq;
    page_requests = rf.bts.page.request_count;
    emit_seq = rf.radio.p1_stream.emit_seq;
    radio_fn = rf.radio.fn;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(rf));
    cobba_rf_p1_stream_baseline(&cobba_owner);

    assert(rf.bts.page_done_count == 0u);
    assert(rf.radio.p1_stream.page_done_dropped_seen ==
           rf.bts.page_done_dropped);
    assert(!rf.radio.p1_stream.poisoned);
    assert(rf.bts.clock.cycle == clock_cycle && rf.bts.clock.qs == clock_qs);
    assert(rf.bts.page.seq == page_seq &&
           rf.bts.page.request_count == page_requests);
    assert(rf.radio.p1_stream.emit_seq == emit_seq && rf.radio.fn == radio_fn);
    assert(p1_pop(&event) == 0);

    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(rf));
    cobba_rf_align_sch(&cobba_owner2);
    assert(rf.bts_locked);
    fresh = queue_and_complete_page();
    assert(p1_pop(&event) == 1);
    assert(event.type == COBBA_RF_P1_PAGE && event.valid);
    assert(event.sequence == emit_seq + 1u);
    assert(event.block_fn == fresh.block_fn &&
           event.timing_qs == fresh.block_start_qs);
    assert(p1_pop(&event) == 0);
}

/* Only the BTS clock advances SACCH; reading the publication or
 * polling P1 before the clock runs cannot arm or retire a transmission. */
static void test_sacch_poll_service_and_snapshot(void)
{
    static CobbaRfState initial_rf, expected_rf;
    for (unsigned mode = 0; mode < 7u; ++mode) {
        setup_cell();
        GsmBtsRxAssignment *a = &rf.radio.rx_assignment;
        *a = (GsmBtsRxAssignment){.valid=1, .locked=1, .config_frozen=1,
            .generation=7, .config_epoch=rf.bts.epoch, .source_seq=11,
            .transaction_seq=11, .arfcn=1, .bsic=5, .channel_type=1,
            .tn=1, .tsc=5};
        rf.bts.assignment_generation = a->generation;
        rf.radio.p1_stream.assignment_generation = a->generation;
        GsmBtsSacchDlState *s = &rf.bts.sacch_dl;
        memset(s, 0, sizeof *s);
        s->valid = s->wave_valid = mode != 0;
        s->pub = (GsmBtsSacchDl){.seq=9, .source_seq=11,
            .cfg_epoch=a->config_epoch, .assignment_generation=a->generation,
            .arfcn=a->arfcn, .bsic=a->bsic, .channel_type=1, .tn=1, .tsc=5,
            .uplink_block_fn=17, .block_fn=25, .burst_fn={25,51,77,103},
            .block_start_qs=1000, .capture_deadline_qs=3000};
        for (unsigned i = 0; i < sizeof s->pub.l2; ++i)
            s->pub.l2[i] = (uint8_t)(0x41u + i);
        uint64_t now = mode == 1 ? 999u : mode == 2 ? 1001u : 4000u;
        s->pub.pending = mode >= 1 && mode <= 3;
        s->pub.air_pending = mode >= 4;
        s->pub.sampled_burst_mask = mode == 5 ? 0xFu : 0u;
        if (mode == 6) ++s->pub.cfg_epoch;
        rf.bts.clock.qs = now - rf.bts_phase_qs;
        rf.bts.clock.cycle = rf.bts.clock.qs * 12u;
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
        initial_rf = rf;
        CobbaRfP1Event event, untouched;
        memset(&event, 0xA5, sizeof event);
        untouched = event;
        cobba_rf_sacch_dl_ledger(&owner, NULL);
        int16_t sample = 0;
        (void)rf_bts_sacch_dl_sample(&rf.bts, &rf.radio, &rf.observer,
                                     1, 1, now, 0, 0, a->arfcn, &sample);
        assert(p1_pop(&event) == 0);
        assert(memcmp(&event, &untouched, sizeof event) == 0);
        assert(memcmp(s, &initial_rf.bts.sacch_dl, sizeof *s) == 0);
        rf.rf_master_service_dirty = 1;
        cobba_rf_master_cycle(&owner, rf.bts.clock.cycle, NULL);
        if (mode == 1) assert(s->pub.pending == 1u);
        if (mode == 2) assert(s->pub.emitted == 1u && s->pub.air_pending);
        if (mode == 3) assert(s->pub.missed_count == 1u && !s->pub.pending);
        if (mode == 6) assert(!s->valid && s->pub.invalidated_count == 1u);
        expected_rf = rf;
        int rc = p1_pop(&event);
        assert(memcmp(s, &expected_rf.bts.sacch_dl, sizeof *s) == 0);
        if (mode != 4 && mode != 5) {
            assert(rc == 0 && memcmp(&event, &untouched, sizeof event) == 0);
        } else {
            assert(rc == 1 && event.type == COBBA_RF_P1_SACCH_DL && event.valid);
            assert(s->pub.sampled_burst_mask == (mode == 4 ? 0u : 0xFu));
            assert(s->pub.delivered == 1u);
            assert(s->pub.missed_count == 0u && s->pub.rejected_count == 0u);
            assert(event.block_fn == 25u && event.delivery_fn == 103u &&
                   event.timing_qs == 1000u && event.ul.meta.source_seq == 11u);
            assert(memcmp(event.ul.l2, expected_rf.bts.sacch_dl.pub.l2,
                          sizeof s->pub.l2) == 0);
            expected_rf.radio.p1_stream.sacch_dl = s->pub.delivered;
            ++expected_rf.radio.p1_stream.emit_seq;
            assert(p1_pop(&event) == 0); /* Completion is acknowledged once. */
        }
        assert(memcmp(&rf, &expected_rf, sizeof rf) == 0);
    }
    puts("cobba_p1_done: SACCH clock deadlines, read-only poll, completion snapshot PASS");
}

int main(void)
{
    test_page_overflow_baseline();
    puts("cobba_p1_done: PAGE overflow and baseline PASS");
    test_p1_agch_done_queue();
    puts("cobba_p1_done: AGCH overflow and baseline PASS");
    test_p1_ul_bind_sdcch_era();
    puts("cobba_p1_done: UL SDCCH era bind PASS");
    test_p1_ul_bind_sdcch_era_idempotent_repost();
    puts("cobba_p1_done: UL SDCCH era idempotent repost PASS");
    test_p1_facch_done_queue();
    puts("cobba_p1_done: FACCH overflow and baseline PASS");
    test_sacch_poll_service_and_snapshot();
    return 0;
}
