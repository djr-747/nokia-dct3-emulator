/* Receiver search, dwell, capture and P27 contracts. */
#ifndef TEST_DSP54_RECEIVER_SCAN_H
#define TEST_DSP54_RECEIVER_SCAN_H

#include "dsp54_rf_monitor_binding.h"

static CobbaRfState searchdwell_rf;

static void searchdwell_attach_rf(Dsp54BridgeCtx *c, uint16_t arfcn)
{
    /* A valid AGCH allocation advertises the cell's carrier. The receiver
     * has no dedicated assignment until the network sends one. */
    CobbaRfBtsConfig inst = {
        .lac = 1, .cid = 1, .arfcn = arfcn, .bsic = 5,
        .lab_carrier_override = arfcn,
        .agch_assignment_valid = 1,
        .agch_tn = GSM_AGCH_FIXED_TN,
        .agch_subslot = GSM_AGCH_FIXED_SUBSLOT,
        .agch_tsc = GSM_AGCH_FIXED_TSC,
        .agch_arfcn = arfcn,
    };
    setenv("DSP54_RF_CELLS", "600:-60,650:-70", 1);
    cobba_rf_state_init(&searchdwell_rf);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&searchdwell_rf);
    cobba_rf_install_bts_config(&owner, &inst);
    CHECK(searchdwell_rf.bts_on);
    CHECK(searchdwell_rf.bts.cfg.arfcn == arfcn);
    CHECK(searchdwell_rf.bts.cfg.agch_assignment_valid);
    CHECK(searchdwell_rf.bts.cfg.agch_arfcn == arfcn);
    CHECK(!searchdwell_rf.radio.rx_assignment.valid);
    cobba_rf_bind_radio(&c->tick_svc.radio, &searchdwell_rf);
}

/* A P03 deadline at the end of a multi-cycle grant owns the entire
 * preceding 32-QS interval. With one stale air tick this used to leave
 * word 671 in the live capture and displace the next burst. */
static void check_streaming_block_grant(uint16_t paging_profile)
{
    Dct3Machine mach;
    CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    mad2_write(&mach, 0, 0x20002u, 1, 1u);
    CHECK(c->dsp_run && c->cosim_active);
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 1u);
    CobbaRfState *rf = bridge_test_radio(c);
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    rf->radio.on = rf->handset.rx_enabled = 1u;
    c->sem.rf_sync_generation = 1u;
    c->sem.rxstream_on = 1u;
    c->port3_latch = 0x0155u;
    c->port4_latch = 0x0834u;
    const uint64_t end_qs = 1289u;
    const uint64_t due = 12u * end_qs;
    c->rf_block_next = due;
    rf->radio.capture_active = rf->radio.capture_streaming = 1u;
    rf->radio.capture_count = RF_CAPTURE_WORDS;
    rf->radio.capture_cursor = RF_CAPTURE_WORDS - 32u;
    for (unsigned i = 0; i < RF_CAPTURE_WORDS; ++i)
        rf->radio.capture_src_qs[i] = end_qs - RF_CAPTURE_WORDS + i;
    c->sem.dsp_advanced_cycle = due - 4u;
    DspTickServices tick = c->tick_svc;
    for (unsigned edge = 0; edge < 2; ++edge) {
        const uint64_t now = edge ? due : due - 3u;
        c->sem.host_cycle = tick.clock.rtc_mono = tick.clock.dsp_steps = now;
        c54x_tick(c, &tick);
        CHECK(rf->bts.clock.qs == now / 12u);
        CHECK(cobba_rf_fifo_count(&owner) == (edge ? 32u : 0u));
        CHECK(rf->radio.capture_active == !edge);
        CHECK(rf->radio.capture_cursor == RF_CAPTURE_WORDS - (edge ? 0u : 32u));
        CHECK(c->rf_block_next == due + (edge ? 384u : 0u));
    }
    /* P03 opens before the next TS0. Its setup interval gates the
     * FIFO, but P04 already selected the completed common-channel bank.
     * A second capture here used to replace the unread BCCH frame. */
    const uint64_t slot = 10000u;
    const uint64_t arm = (slot - 200u) * 12u;
    c->port4_latch = paging_profile;
    rf->bts_locked = 1;
    rf->handset.synth_arfcn = rf->bts.cfg.arfcn;
    rf->radio.acquisition.rpf = 5000;
    rf->bts.clock.qs = arm / 12u;
    rf->radio.capture_frame = 1u;
    rf->radio.capture_valid = 1u;
    rf->radio.capture_cursor = 0u;
    rf->radio.capture_streaming = 0u;
    /* Preserve the previous acquisition bank, including its 8-QS lead. */
    for (unsigned i = 0; i < RF_CAPTURE_WORDS; ++i)
        rf->radio.capture_src_qs[i] = 4992u + i;
    c->rf_frame_counter.compare = 0x01F4u;
    c->rx.compare_selected = 1u;
    c->rf_frame_counter.fine_deadline = (slot + 500u) * 12u;
    c->sem.host_cycle = c->tick_svc.clock.rtc_mono = arm;
    Dsp54MachineStamp stamp = { arm, c->tick_svc.clock.dsp_steps };
    c->sem.rxstream_on = 0u;
    c54x_port_write(c, 0x03u, 0x0155u);
    const uint64_t first = c->rf_block_next;
    const uint32_t generation = c->rf_block_generation;
    /* Once locked, both the initial and subsequent paging bursts
     * start at TS0. The two 32-word setup blocks are ready at +64. */
    CHECK(first == (slot + 64u) * GSM_QS_PER_MCU_CYCLE);
    Dsp54Status irq;
    dsp54_interrupt_clear(c->dsp, 16);
    c->sem.host_cycle = c->tick_svc.clock.rtc_mono = stamp.mono_cycles = first - 1u;
    rf->bts.clock.qs = stamp.mono_cycles / 12u;
    CHECK(!ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_ASYNC));
    CHECK(c->rf_block_next == first);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) && !(irq.ifr & 1u));
    c->sem.host_cycle = c->tick_svc.clock.rtc_mono = stamp.mono_cycles = first;
    rf->bts.clock.qs = first / 12u;
    CobbaRfSampleObserverContext tap = {0};
    owner.producer_observer = &tap;
    CHECK(!ctsi_rx_block_service(stamp, NULL, DSP54_RF_BLOCK_SERVICE_ASYNC));
    CHECK(c->rf_block_next == first && c->rf_block_generation == generation);
    CHECK(ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_ASYNC) == 1u);
    CHECK(owner.producer_observer == &tap);
    owner.producer_observer = NULL;
    CHECK(rf->radio.capture_frame == 1u && !rf->radio.capture_streaming);
    CHECK(rf->radio.capture_src_qs[0] == 4992u);
    CHECK(c->rf_block_generation == generation + 1u);
    CHECK(c->rf_block_next == first + 384u);
    dsp54_status(c->dsp, &irq);
    CHECK(irq.ifr_known & irq.ifr & 1u);
    dsp54_interrupt_clear(c->dsp, 16);
    CHECK(!ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_TICK));
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) && !(irq.ifr & 1u));
    CHECK(c->rf_block_generation == generation + 1u);
    CHECK(c->rf_block_next == first + 384u);

    /* Gate service, keeping the same armed deadline across three
     * edges. A physical close below must instead retire the deadline. */
    rf->radio.on = 0u;
    stamp.mono_cycles = first + 3u * 384u;
    c->sem.host_cycle = c->tick_svc.clock.rtc_mono = stamp.mono_cycles;
    CHECK(!ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_ASYNC));
    CHECK(c->rf_block_next == first + 384u);
    rf->radio.on = 1u;
    rf->bts.clock.qs = stamp.mono_cycles / 12u;
    CHECK(ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_TICK) == 3u);
    dsp54_status(c->dsp, &irq);
    CHECK(irq.ifr_known & irq.ifr & 1u);
    CHECK(c->rf_block_next == first + 4u * 384u);
    CHECK(c->rf_block_generation == generation + 2u);
    CHECK(!ctsi_rx_block_service(stamp, &owner, DSP54_RF_BLOCK_SERVICE_ASYNC));
    c54x_port_write(c, 0x03u, 0x0154u);
    CHECK(!c->rf_block_next);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) && !(irq.ifr & 1u));

    /* The frame counter can also have period 32. P04=0032 selects
     * shared measurement, so a numerically identical P0E reload must
     * not arm the independent P03 producer. */
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0155u);
    CHECK(c->sem.rxstream_on && !c->rf_block_next);
    c54x_port_write(c, 0x0Eu, 31u);
    c54x_port_write(c, 0x0Du, 0u);
    c->frame_tick_next = stamp.mono_cycles + 384u;
    c->frame_period_cycles = 384u;
    tick = c->tick_svc;
    tick.clock.rtc_mono = tick.clock.dsp_steps = c->frame_tick_next;
    c->sem.host_cycle = c->sem.dsp_advanced_cycle = c->frame_tick_next;
    c54x_tick(c, &tick);
    CHECK(c->frame_tick_next == stamp.mono_cycles + 768u);
    CHECK(!c->rf_block_next);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void test_streaming_block_grant(void)
{
    check_streaming_block_grant(0x0299u);
    check_streaming_block_grant(0x0834u);
}

/* Live projection probes: production projects these predicates from the
 * owning tick-services radio port, so the contract checks project from the
 * attached live rf the same way (a detached NULL port keeps reading
 * false), rather than reaching the shared static directly. */
static int searchdwell_profile_live(Dsp54BridgeCtx *c)
{
    const CobbaRfState *rf = bridge_test_radio(c);
    return rf != NULL &&
        ctsi_rx_search_dwell_profile_active(rf->bts_locked,
                                            rf->handset.synth_arfcn);
}

static int searchdwell_audible_live(Dsp54BridgeCtx *c, uint16_t channel)
{
    const CobbaRfState *rf = bridge_test_radio(c);
    return rf != NULL &&
        ctsi_rx_search_audible_dwell_active(channel, rf->bts.cfg.arfcn,
                                            &rf->radio,
                                            rf->observer.noise_dbm);
}

static int searchdwell_verify_live(Dsp54BridgeCtx *c)
{
    const CobbaRfState *rf = bridge_test_radio(c);
    return rf != NULL &&
        ctsi_rx_search_verify_dwell_active(rf->handset.synth_arfcn);
}

static const ModelProfile *const search_controls[] = {
    &model_3210, &model_5110, &model_6150, &model_7110,
};
enum { SEARCH_CONTROLS = sizeof search_controls / sizeof search_controls[0] };

static Dsp54BridgeCtx *searchdwell_start(Dct3Machine *mach,
                                          const ModelProfile *model,
                                          uint16_t carrier, bool synthetic)
{
    machine_init(mach, model);
    Mad2 *m = &mach->mad2;
    Dsp54BridgeCtx *c = m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return NULL;
    if (synthetic)
        dsp54_bridge_bind_synthetic_rom4_contract(mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c->dsp != NULL);
    if (!c->dsp) {
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
        return NULL;
    }
    c->tick_svc = machine_dsp_tick_services(mach);
    searchdwell_attach_rf(c, carrier);
    return c;
}

static void searchdwell_stop(Dct3Machine *mach)
{
    Mad2 *m = &mach->mad2;
    Dsp54BridgeCtx *c = m->dsp_backend;
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* Clock a block on channel 600, then retune before reading it.
 * P27 reports both the producer's channel and the current read-time tap.
 * A zero channel, an invalid selection and an unprogrammed PLL are distinct. */
static void save_tap(void *opaque, const CobbaRfSampleEvent *event)
{
    *(CobbaRfSampleEvent *)opaque = *event;
}

static void test_p27_read_tap(void)
{
    static Dct3Machine mach;
    Dsp54BridgeCtx *c = searchdwell_start(&mach, &model_5130, 600u, true);
    if (!c)
        return;
    CobbaRfState *rf = bridge_test_radio(c);
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    CobbaRfSampleEvent event = {0};
    CobbaRfSampleObserverContext observer;
    Dsp54RfMonitorBinding binding = {0};
    cobba_rf_sample_observer_context_init(&observer, save_tap, &event);
    observer.rf = rf;
    CHECK(dsp54_rf_monitor_attach(c, c->dsp, rf, &binding, &observer, NULL));

    rf->radio.on = rf->handset.rx_enabled = 1u;
    rf->handset.synth_arfcn = 600u;
    c->sem.rxstream_on = 1;
    c->rx.epoch = FCCH_EPOCH_READY;
    c->port4_latch = 0x0834u;
    rf->bts.clock.qs = 32;
    cobba_rf_clock_block(&owner, 600u, 32u);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);

    const uint16_t taps[] = { UINT16_MAX, 0u, COBBA_RF_ARFCN_NO_MATCH, 650u };
    for (unsigned i = 0; i < 4; ++i) {
        rf->handset.synth_arfcn = taps[i];
        uint16_t word = rf->handset.fifo[rf->handset.fifo_head];
        CHECK(c54x_port_read(&binding, 0x27) == word);
        CHECK(event.sequence == i + 1u && event.reason == COBBA_RF_SAMPLE_REASON_FIFO);
        CHECK(event.source_arfcn == 600u && (uint16_t)event.value == word);
        CHECK(event.arfcn == taps[i]);
        CHECK(cobba_rf_fifo_count(&owner) == 31u - i);
    }
    dsp54_rf_monitor_detach(&binding);
    searchdwell_stop(&mach);
}

static void test_search_dwell_serves_cell_tone(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;

    /* Reproduce the production search choreography on NSK (5130): one
     * P04=0032 publication, then per-channel pa31/32 tunes + P03
     * open/FIFO-read/close with no per-dwell P04 rewrite. The close
     * consumes the timing latch, exactly as on hardware. */
    /* BTS camps on 1 while the search scans 600: the production
     * off-channel condition, where the timed path serves exact zeros. */
    c = searchdwell_start(&mach, &model_5130, 1u, true);
    if (!c)
        return;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0021u));
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(c->port4_latch == 0u);
    CHECK(!ctsi_rx_scan_block_profile_active());
    c54x_port_write(c, 0x31u, 0x3417u);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 600u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
    CHECK(tag == 'P');
    CHECK(peak > 1000);
    CHECK(searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);

    /* Locked receivers keep the timed path even with a consumed latch. */
    searchdwell_rf.bts_locked = 1;
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_rf.bts_locked = 0;
    searchdwell_stop(&mach);

    /* Legacy models keep the timed path under the same latch state. */
    c = searchdwell_start(&mach, &model_5110, 1u, false);
    if (!c)
        return;
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(c->port4_latch == 0u);
    c54x_port_write(c, 0x31u, 0x2727u);
    c54x_port_write(c, 0x32u, 0x0030u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(bridge_test_read_window(c, 1u, &tag, &peak));
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_stop(&mach);

    /* Unprogrammed synthesizer: pre-tune blocks keep the timed path. */
    c = searchdwell_start(&mach, &model_5130, 1u, false);
    if (!c)
        return;
    CHECK(searchdwell_rf.handset.synth_arfcn == 0xFFFFu);
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_stop(&mach);
}

/* Search dwell keeps BTS air running. The FIFO still serves the scan-block
 * carrier tone every block, but the emission cursor and frame schedule must
 * advance exactly as on the timed path. Regression: the dwell early return
 * used to bypass the per-word BTS service, freezing frame generation for
 * the whole search (64 vs 1761 [rf] frame lines on a 5130 120M COSIM run,
 * epoch_gen=0, no op83 commits). */
static void test_search_dwell_keeps_bts_air(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;
    uint64_t emit0;
    uint32_t fn0;

    c = searchdwell_start(&mach, &model_5130, 1u, true);
    if (!c)
        return;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0021u));
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x31u, 0x3417u);
    c54x_port_write(c, 0x32u, 0x0030u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_profile_live(c));
    emit0 = searchdwell_rf.bts_emit_qs;
    fn0 = searchdwell_rf.radio.fn;
    /* 200 dwell blocks = 6400 qs > one 5000-qs frame: tone every block while
     * the air cursor crosses a frame boundary underneath. */
    for (unsigned k = 0; k < 200u; k++) {
        CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
        CHECK(tag == 'P');
        CHECK(peak > 1000);
    }
    CHECK(searchdwell_rf.bts_emit_qs == emit0 + 200u * 32u);
    CHECK(searchdwell_rf.radio.fn > fn0);
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_stop(&mach);

    /* Controls: models outside the NSK/NSB gate never enter the dwell arm
     * under the same latch choreography, so their timed path is untouched. */
    {
        for (size_t mi = 0; mi < SEARCH_CONTROLS; ++mi) {
            c = searchdwell_start(&mach, search_controls[mi], 1u, true);
            if (!c)
                return;
            c54x_port_write(c, 0x04u, 0x0032u);
            c54x_port_write(c, 0x03u, 0x0105u);
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(bridge_test_read_window(c, 1u, &tag, &peak));
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            searchdwell_stop(&mach);
        }
    }
}

/* Out-of-sequence verify dwell serves timed burst context. Production
 * NSK/NSB searches revisit the nominated channel out of sweep order after
 * the op8B vector nominates it (observed 5130: ...885, 600, 512... once per
 * 120M run, right after the round that posts op8A NO_PSW_FOUND on 600).
 * First-visit sequential power dwells off the serving cell read the
 * scan-block producer: 'P'-tagged words with frozen fn/pos — the
 * nomination input (tone power WITHOUT burst timing). A dwell on the
 * serving cell itself (tuned == BTS cfg, audible) takes the timed
 * live-air producer once it persists past the power-scan bound (the
 * hunt): schedule-burst tags with real advancing fn/pos/qs, the commit
 * input the ROM sync hunt locks onto (without it the nominated-600 hunt
 * reads tone with frozen fn and posts op8A). Brief serving dwells keep
 * tone so ranking is undisturbed. The out-of-sequence revisit of an
 * off-serving channel takes live air via the walk window at once. It is
 * the regression net for the op83-commit contract: power (peak) AND
 * timing (fn/pos/burst) are both required to nominate ch600 and reach
 * FCCH hunt. */
static void test_search_dwell_verify_serves_burst_context(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;

    /* NSK (5130) verify choreography, production-shaped: the BTS camps on
     * the nominated 600 while the search power-sweeps it (tone), walks on
     * to 512 (tone), then jumps back out of sequence to 600 (the observed
     * ...885,600,512... revisit). The revisit must serve timed live-air
     * burst context; first-visit power dwells keep the tone. */
    c = searchdwell_start(&mach, &model_5130, 600u, true);
    if (!c)
        return;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0021u));
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    /* Serving-cell power dwell on the nominated 600 (BTS camps here):
     * still tone — the brief dwell is a ranking input, and the serving
     * arm only takes air once the dwell persists (the hunt). The serving
     * predicate already selects it; persistence has not matured. */
    c54x_port_write(c, 0x31u, 0x3417u);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 600u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_profile_live(c));
    CHECK(searchdwell_audible_live(c, 600u));
    CHECK(!searchdwell_verify_live(c));
    CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
    CHECK(tag == 'P');
    CHECK(peak > 1000);
    c54x_port_write(c, 0x03u, 0x0104u);
    /* Walk on to 512: still a first visit, still tone. */
    c54x_port_write(c, 0x31u, 0x333Fu);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 512u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(bridge_test_read_window(c, 512u, &tag, &peak));
    CHECK(tag == 'P');
    CHECK(searchdwell_profile_live(c));
    CHECK(!searchdwell_verify_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    /* Out-of-sequence revisit of the nominated cell: timed live-air burst
     * context — schedule-burst tags with real advancing fn/pos/qs across
     * consecutive blocks, the commit input the ROM sync verify needs
     * (both the serving arm and the walk arm agree here). */
    c54x_port_write(c, 0x31u, 0x3417u);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 600u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_audible_live(c, 600u));
    {
        CobbaRfState *rf = bridge_test_radio(c);
        unsigned n = 0u;
        int saw_p = 0;
        uint32_t fn_lo = 0xFFFFFFFFu, fn_hi = 0u;
        uint32_t pos_lo = 0xFFFFFFFFu, pos_hi = 0u;
        uint64_t qs_lo = 0xFFFFFFFFFFFFFFFFull, qs_hi = 0u;
        peak = 0;
        CHECK(searchdwell_profile_live(c));
        CHECK(searchdwell_verify_live(c));
        /* 200 blocks = 6400 qs > one 5000-qs frame: the air cursor must
         * cross a frame boundary underneath the dwell. */
        CobbaRfOwner window = cobba_rf_owner_from_state(rf);
        for (unsigned k = 0u; k < 200u; k++) {
            unsigned guard = 0u;
            dsp54_bridge_rf_produce_window(
                &window, 600u, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
            CHECK(cobba_rf_fifo_count(&window) == 32u);
            while (cobba_rf_fifo_count(&window) > 0u && guard++ < 128u) {
                int16_t w = (int16_t)cobba_rf_sample(&window, 600u);
                int a = w < 0 ? -w : w;
                uint32_t fn, pos;
                uint64_t qs;
                if (a > peak)
                    peak = a;
                if (rf->handset.last_sample_src_burst == 'P')
                    saw_p = 1;
                fn = rf->handset.last_sample_src_fn;
                pos = rf->handset.last_sample_src_pos;
                qs = rf->handset.last_sample_src_qs;
                if (fn < fn_lo)
                    fn_lo = fn;
                if (fn > fn_hi)
                    fn_hi = fn;
                if (pos < pos_lo)
                    pos_lo = pos;
                if (pos > pos_hi)
                    pos_hi = pos;
                if (qs < qs_lo)
                    qs_lo = qs;
                if (qs > qs_hi)
                    qs_hi = qs;
                n++;
            }
        }
        CHECK(n > 0u);
        CHECK(!saw_p);
        CHECK(peak > 0);
        /* Contiguous live air: the quarter-symbol cursor advances every
         * block and the frame/position context advances with it — never
         * the frozen fn/pos = 0 tone signature. */
        CHECK(qs_hi > qs_lo);
        CHECK(fn_hi > fn_lo || pos_hi > pos_lo);
    }
    c54x_port_write(c, 0x03u, 0x0104u);
    /* The revisit rule is channel-walk based, not cell based: a revisit
     * of 512 takes the timed producer too (off-channel live air). */
    c54x_port_write(c, 0x31u, 0x333Fu);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 512u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_verify_live(c));
    CHECK(bridge_test_read_window(c, 512u, &tag, &peak));
    CHECK(tag != 'P');
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_stop(&mach);

    /* Controls: models outside the NSK/NSB gate never enter the dwell arm,
     * even across repeated dwells, so their timed path is untouched. */
    {
        for (size_t mi = 0; mi < SEARCH_CONTROLS; ++mi) {
            c = searchdwell_start(&mach, search_controls[mi], 1u, true);
            if (!c)
                return;
            c54x_port_write(c, 0x04u, 0x0032u);
            c54x_port_write(c, 0x03u, 0x0105u);
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_verify_live(c));
            CHECK(bridge_test_read_window(c, 1u, &tag, &peak));
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_verify_live(c));
            CHECK(bridge_test_read_window(c, 1u, &tag, &peak));
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            searchdwell_stop(&mach);
        }
    }
}

/* Serving-cell hunt after a full sweep (the op8A=0258 regression pin).
 * Production 5130 sweeps 512..885 (374 tunes) before hunting the
 * nominated 600 with P03 open and P04 never published. By hunt time 600
 * has fallen out of the 256-entry walk window, so the walk arm cannot
 * route it to air — yet the hunt must still read live bursts, not scan
 * tone (tone carries frozen fn and no FCCH/SCH; the ROM times out and
 * posts op8A). The serving arm keys on tuned == BTS cfg + audibility
 * instead of walk recency: it holds across the full sweep. Pre-fix this
 * fails on the audible CHECK and the census reads all-'P' with frozen
 * fn; post-fix the hunt gets schedule-burst tags with advancing fn. */
static void test_search_hunt_serves_live_air(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;

    /* BTS camps on the nominated 600 (production post-nomination shape). */
    c = searchdwell_start(&mach, &model_5130, 600u, true);
    if (!c)
        return;
    /* Full 512..885 power sweep through real pa31/32 (NSK N=6079+ch):
     * 374 tunes evict 600 from the 256-entry walk window. */
    for (unsigned ch = 512u; ch <= 885u; ch++) {
        unsigned nn = 6079u + ch;
        uint16_t lo = (uint16_t)(((nn >> 6) << 7) | (nn & 63u));
        c54x_port_write(c, 0x31u, lo);
        c54x_port_write(c, 0x32u, 0x0030u);
        c54x_port_write(c, 0x03u, 0x0105u);
        c54x_port_write(c, 0x03u, 0x0104u);
    }
    CHECK(bridge_test_radio(c)->handset.synth_arfcn == 885u);
    CHECK(c->search_dwell_hist_n == 374u);
    /* Hunt: retune the nominated cell, P03 open, P04 never published. */
    {
        unsigned nn = 6079u + 600u;
        uint16_t lo = (uint16_t)(((nn >> 6) << 7) | (nn & 63u));
        c54x_port_write(c, 0x31u, lo);
        c54x_port_write(c, 0x32u, 0x0030u);
    }
    CHECK(bridge_test_radio(c)->handset.synth_arfcn == 600u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_profile_live(c));
    CHECK(!searchdwell_verify_live(c));
    CHECK(searchdwell_audible_live(c, 600u));
    CHECK(!searchdwell_audible_live(c, 512u));
    /* Impersistent head: the first blocks still serve tone. */
    CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
    CHECK(tag == 'P');
    {
        CobbaRfState *rf = bridge_test_radio(c);
        unsigned n = 0u;
        int saw_p = 0;
        uint32_t fn_lo = 0xFFFFFFFFu, fn_hi = 0u;
        /* Drain past the persistence bound; the census below must cross
         * a frame boundary (200 blocks = 6400 qs > one 5000-qs frame),
         * proving live air rather than frozen tone. */
        for (unsigned k = 0u; k < 80u; k++)
            CHECK(bridge_test_read_window(c, 600u, &tag, &peak));
        peak = 0;
        CobbaRfOwner window = cobba_rf_owner_from_state(rf);
        for (unsigned k = 0u; k < 200u; k++) {
            unsigned guard = 0u;
            dsp54_bridge_rf_produce_window(
                &window, 600u, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
            CHECK(cobba_rf_fifo_count(&window) == 32u);
            while (cobba_rf_fifo_count(&window) > 0u && guard++ < 128u) {
                int16_t w = (int16_t)cobba_rf_sample(&window, 600u);
                int a = w < 0 ? -w : w;
                uint32_t fn;
                if (a > peak)
                    peak = a;
                if (rf->handset.last_sample_src_burst == 'P')
                    saw_p = 1;
                fn = rf->handset.last_sample_src_fn;
                if (fn < fn_lo)
                    fn_lo = fn;
                if (fn > fn_hi)
                    fn_hi = fn;
                n++;
            }
        }
        CHECK(n > 0u);
        CHECK(!saw_p);
        CHECK(peak > 0);
        CHECK(fn_hi > fn_lo);
    }
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_stop(&mach);

    /* Controls: models outside the NSK/NSB gate never enter the serving
     * arm under identical gates. */
    {
        for (size_t mi = 0; mi < SEARCH_CONTROLS; ++mi) {
            c = searchdwell_start(&mach, search_controls[mi], 600u, true);
            if (!c)
                return;
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_audible_live(c, 600u));
            c54x_port_write(c, 0x03u, 0x0104u);
            searchdwell_stop(&mach);
        }
    }
}

static void check_lab_carrier(const ModelProfile *model, uint16_t arfcn, int dbm)
{
    Dct3Machine mach;
    machine_init(&mach, model);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&mach.cobba_rf);
    CHECK(cobba_rf_enabled(&owner));
    CHECK(owner.radio->ncells == 1);
    CHECK(owner.radio->cell_arfcn[0] == arfcn);
    CHECK(owner.radio->cell_dbm[0] == dbm);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

/* The level table follows the profile's installed carrier unless the
 * caller explicitly supplies a different list of cells. */
static void test_lab_carrier_audible_cells_default(void)
{
    static const ModelProfile *const camp_models[] = {
        &model_5130, &model_6130, &model_5190, &model_6190,
    };
    unsetenv("DSP54_RF_CELLS");
    for (size_t i = 0; i < sizeof camp_models / sizeof camp_models[0]; ++i)
        check_lab_carrier(camp_models[i], 600u, -60);
    for (size_t i = 0; i < SEARCH_CONTROLS; ++i)
        check_lab_carrier(search_controls[i], 1u, -60);
    setenv("DSP54_RF_CELLS", "42:-65", 1);
    check_lab_carrier(&model_5130, 42u, -65);
}

#endif
