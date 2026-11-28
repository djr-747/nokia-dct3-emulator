#include "mad2/cobba.h"
#include "harness/p1_stream.h"
#include "gsm/bts/gsm_bts_ports.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static CobbaRfState rf;

static void setup_cell(void)
{
    CobbaRfBtsConfig cfg = {0};

    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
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
    {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
        cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    }
    {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
        cobba_rf_reset_acquisition(&cobba_owner);
    }
    {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);
        cobba_rf_align_sch(&cobba_owner);
    }
    assert(rf.bts_locked);
    assert(rf.bts_on);
    /* White-box air control: frame = clock.qs / rpf, zero phase. */
    rf.radio.acquisition.rpf = 5000;
    rf.bts_phase_qs = 0u;
    rf.handset.rx_enabled = 1;
}

static void set_air(uint64_t qs)
{
    rf.bts.clock.qs = qs;
    rf.bts_emit_qs = qs;
}

static GsmRadioCaptureGeometry zero_geometry(void)
{
    GsmRadioCaptureGeometry geometry;
    geometry.ordinary_lead_qs = 0u;
    geometry.assigned_lead_qs = 0u;
    geometry.start_alignment_qs = 0u;
    return geometry;
}

/* Latch latched_fn via the P04 path at a post-burst position. */
static void latch_frame(uint64_t latched_fn)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);

    set_air(latched_fn * 5000u + 4000u);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == latched_fn);
    assert(rf.radio.capture_count == 672u);
}

/* Mark the published image fully drained, as the serve path leaves it
 * (cursor at end, ownership cleared). */
static void mark_exhausted(void)
{
    rf.radio.capture_cursor = rf.radio.capture_count;
    rf.radio.capture_valid = 0;
    rf.radio.capture_active = 0;
}

/* Exhausted-image advance: a fully drained image under an early BCCH/CCCH
 * edge publishes the next frame instead of re-publishing the consumed
 * bank. This is the early-reader (read-before-strobe) case: the P04 edge
 * at frame*5000+38 selects frame-1 under the completion rule, which the
 * readout already drained. Frames 100 (C) and 104 (B) cover both types. */
static void test_exhausted_early_advances(void)
{
    static const uint64_t frames[] = { 100u, 104u }; /* C, B */
    unsigned i;

    for (i = 0u; i < sizeof frames / sizeof frames[0]; i++) {
        uint64_t frame = frames[i];
        CobbaRfOwner cobba_owner;

        setup_cell();
        latch_frame(frame);
        mark_exhausted();
        set_air((frame + 1u) * 5000u + 38u);
        cobba_owner = cobba_rf_owner_from_state(&rf);
        assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u,
                                           zero_geometry()) ==
               COBBA_RF_LATCH_PUBLISHED);
        assert(rf.radio.capture_frame == frame + 1u);
        assert(rf.radio.capture_src_fn[0] == frame + 1u);
    }
    puts("cobba_bcch_catchup: exhausted early B/C advances PASS");
}

/* In-phase reader: the edge selects one past the last-drained frame, so
 * the ordinary selection is kept exactly. */
static void test_in_phase_no_advance(void)
{
    uint64_t frame = 100u;
    CobbaRfOwner cobba_owner;

    setup_cell();
    latch_frame(frame);
    mark_exhausted();
    set_air((frame + 1u) * 5000u + 4000u);
    cobba_owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame + 1u);
    puts("cobba_bcch_catchup: in-phase edge keeps selection PASS");
}

/* An early strobe can select a new completed frame after the prior image
 * was drained. Keep all four CCCH bursts consecutive, including the first
 * readout after a long idle interval. Drain state alone must not skip one. */
static void test_early_completed_frames_stay_consecutive(void)
{
    const uint64_t first = 51u * 480u + 12u;
    CobbaRfOwner owner;
    uint64_t last_source = 0u;

    setup_cell();
    owner = cobba_rf_owner_from_state(&rf);
    latch_frame(first - 100u);
    mark_exhausted();
    for (unsigned i = 0u; i < 4u; ++i) {
        set_air((first + i + 1u) * 5000u + 5u);
        assert(cobba_rf_latch_frame_capture(&owner, 1u, zero_geometry()) ==
               COBBA_RF_LATCH_PUBLISHED);
        assert(rf.radio.capture_frame == first + i);
        assert(rf.radio.capture_src_fn[0] == first + i);
        if (i)
            assert(rf.radio.capture_src_qs[0] - last_source == 5000u);
        last_source = rf.radio.capture_src_qs[0];
        mark_exhausted();
    }
    puts("cobba_bcch_catchup: early completed CCCH frames consecutive PASS");
}

/* A fresh (unclaimed or in-flight) image never advances, even when the
 * edge selects its frame. */
static void test_fresh_or_inflight_no_advance(void)
{
    uint64_t frame = 100u;
    CobbaRfOwner cobba_owner;

    /* Fresh image, never activated: still owned, not exhausted. */
    setup_cell();
    latch_frame(frame - 1u);
    set_air(frame * 5000u + 38u);
    cobba_owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame - 1u);

    /* Partially drained in-flight image: ownership held, drain continues. */
    setup_cell();
    latch_frame(frame - 1u);
    rf.radio.capture_valid = 0;
    rf.radio.capture_active = 1;
    rf.radio.capture_cursor = 300u;
    set_air(frame * 5000u + 38u);
    cobba_owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame - 1u);
    puts("cobba_bcch_catchup: fresh/in-flight image never advances PASS");
}

/* An early P04 edge must not regress a newer image already published.
 * Live role: the duplicate same-frame edge after an exhausted-image
 * advance (its selection is now older than the published frame). */
static void test_p04_monotonic_no_regress(void)
{
    uint64_t frame = 100u; /* C */
    CobbaRfOwner cobba_owner;
    uint32_t epoch_before;

    setup_cell();
    latch_frame(frame);
    mark_exhausted();
    /* First edge advances past the consumed frame. */
    set_air((frame + 1u) * 5000u + 38u);
    cobba_owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame + 1u);
    epoch_before = rf.radio.capture_epoch;
    /* Duplicate same-frame edge selects the older bank; it must keep the
     * newer image instead of regressing. */
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame + 1u);
    assert(rf.radio.capture_epoch == epoch_before);
    puts("cobba_bcch_catchup: early P04 keeps newer image PASS");
}

/* Release coast: when the BTS assignment goes invalid, the P04 content
 * origin must coast lockstep (+rpf per edge, same sub-burst phase, same
 * 'D' stream) instead of stepping to the ordinary base. A step under a
 * reader that never reprogrammed spikes the DSP AFC/sync (ROM4 leg-4
 * one-early: +4375 qs at the release edge -> 17A9=0x1117, 17AD=+1, dfn+1
 * forever, leg-4 UA window one early). Tokens stay honest (gen-0). */
static void install_sdcch_tn1(uint32_t generation)
{
    GsmBtsRxAssignment *assignment = &rf.radio.rx_assignment;

    rf.bts.assignment_generation = generation;
    rf.bts.epoch = 3u;
    rf.bts.frozen = 1;
    memset(assignment, 0, sizeof *assignment);
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->generation = generation;
    assignment->config_epoch = 3u;
    assignment->channel_type = 8u;
    assignment->tn = 1u;
    assignment->subslot = 0u;
    assignment->tsc = 5u;
    assignment->arfcn = 1u;
    assignment->bsic = 5u;
    rf.handset.synth_arfcn = 1u;
}

static uint64_t latch_and_origin(uint64_t frame)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&rf);

    set_air(frame * 5000u + 4000u);
    assert(cobba_rf_latch_frame_capture(&cobba_owner, 1u, zero_geometry()) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(rf.radio.capture_frame == frame);
    assert(rf.radio.capture_count == 672u);
    return rf.radio.capture_first_air_qs;
}

static void test_release_coast_origin_lockstep(void)
{
    uint64_t origins[7];
    unsigned i;

    setup_cell();
    install_sdcch_tn1(7u);
    /* Assigned TN1: slot starts frame*5000+625, zero lead. */
    for (i = 0u; i < 3u; i++) {
        origins[i] = latch_and_origin(200u + i);
        assert(rf.radio.capture_src_burst[0] == 'D');
        assert(rf.radio.capture_token_assignment_generation == 7u);
        if (i > 0u)
            assert(origins[i] - origins[i - 1u] == 5000u);
    }
    /* Establish the real P03 arm history before the network releases it.
     * Merely seeing an assigned P04 image does not create a receiver owner. */
    CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_latched_capture_setup_arm(&owner) == 1);
    assert(rf.radio.capture_armed_epoch != 0u);
    mark_exhausted();
    /* Release: assignment invalid. Origin must coast (+5000/edge), the
     * 'D' stream persists, tokens go gen-0. */
    rf.radio.rx_assignment.valid = 0u;
    for (i = 3u; i < 6u; i++) {
        origins[i] = latch_and_origin(200u + i);
        assert(rf.radio.capture_src_burst[0] == 'D');
        assert(rf.radio.capture_token_assignment_generation == 0u);
        assert(origins[i] - origins[i - 1u] == 5000u);
    }
    /* A DSP readout ends the coast: idle readers get fresh ordinary
     * content (paging/SI), not the stale dedicated stream. */
    assert(cobba_rf_latched_capture_setup_arm(&owner) == 1);
    mark_exhausted();
    origins[6] = latch_and_origin(206u);
    assert(rf.radio.capture_src_burst[0] != 'D');
    assert(rf.radio.capture_token_assignment_generation == 0u);
    assert(origins[6] == 206u * 5000u);
    /* Revalidation on the same TN1: honored step back to assigned. */
    install_sdcch_tn1(9u);
    {
        uint64_t revalidated = latch_and_origin(207u);
        assert(rf.radio.capture_src_burst[0] == 'D');
        assert(rf.radio.capture_token_assignment_generation == 9u);
        assert(revalidated - origins[6] == 5625u);
    }
    puts("cobba_bcch_catchup: release coast origin lockstep PASS");
}

/* With no P03 arm history, equal zero epochs must not create a dedicated
 * coast. Sparse ordinary observations always select the current air frame. */
static void test_unarmed_origin_follows_air(void)
{
    const uint64_t frame = 50000116u;

    setup_cell();
    (void)latch_and_origin(200u);
    assert(rf.radio.capture_armed_epoch == 0u);
    assert(rf.radio.capture_coast_armed_epoch == 0u);
    assert(latch_and_origin(frame) == frame * 5000u);
    assert(rf.radio.capture_src_fn[0] == frame);
    assert(rf.radio.capture_src_burst[0] != 'D');
    puts("cobba_bcch_catchup: unarmed ordinary origin follows air PASS");
}

static void test_idle_control_while_network_release_pending(void)
{
    const CobbaRfNativeChannelConfig idle = { .logical_channel = 0x60u, .arfcn = 1u };
    CobbaRfOwner owner;
    GsmBtsRxAssignment allocated;
    uint32_t native_epoch;
    uint64_t clock_qs;

    setup_cell();
    install_sdcch_tn1(7u);
    allocated = rf.radio.rx_assignment;
    (void)latch_and_origin(200u);
    clock_qs = rf.bts.clock.qs;
    owner = cobba_rf_owner_from_state(&rf);
    assert(cobba_rf_native_channel_configure(&owner, &idle) == 1);
    native_epoch = rf.radio.native_channel.generation;
    assert(!rf.radio.native_channel.valid);
    assert(rf.radio.native_channel_ext.logical_channel == 0x60u);
    assert(!memcmp(&allocated, &rf.radio.rx_assignment, sizeof allocated));
    assert(rf.bts.assignment_generation == 7u && rf.bts.clock.qs == clock_qs);
    assert(cobba_rf_native_channel_configure(&owner, &idle) == 1);
    assert(rf.radio.native_channel.generation == native_epoch);

    assert(latch_and_origin(201u) == 201u * 5000u);
    assert(rf.radio.capture_src_burst[0] != 'D');
    assert(rf.radio.capture_token_assignment_generation == 0u);
    assert(!strcmp(cobba_rf_latched_capture_setup_arm_reason(&owner), "ok"));
    assert(cobba_rf_latched_capture_setup_arm(&owner) == 1);
    puts("cobba_bcch_catchup: idle receiver independent of BTS release PASS");
}

int main(void)
{
    test_exhausted_early_advances();
    test_in_phase_no_advance();
    test_early_completed_frames_stay_consecutive();
    test_fresh_or_inflight_no_advance();
    test_p04_monotonic_no_regress();
    test_release_coast_origin_lockstep();
    test_unarmed_origin_follows_air();
    test_idle_control_while_network_release_pending();
    puts("cobba_bcch_catchup: ALL PASS");
    return 0;
}
