/* ---- snapshot envelope schema (Unit 10 slice 1) ----------------------- */

/* The in-process envelope accepts the current native layout only.
 * Use a complete candidate so each rejection exercises the intended field. */
static void test_snapshot_rejection(Dsp54BridgeCtx *c, uint8_t *snapshot,
                                    size_t len, const DspHostServices *svc)
{
    uint32_t version;
    memcpy(&version, snapshot + 8, sizeof version);
    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x3333u);
    CHECK(c54x_snapshot_compare(NULL, snapshot, len) != 0);
    CHECK(c54x_snapshot_compare(c, snapshot, len - 1) != 0);
    CHECK(c54x_snapshot_compare(c, snapshot, len) != 0);
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, len - 1, svc) != 0);
    const uint32_t incompatible[] = { 4, 48, 53, 59, 60, version - 1, version + 1 };
    for (unsigned i = 0; i < sizeof incompatible / sizeof incompatible[0]; ++i) {
        memcpy(snapshot + 8, &incompatible[i], sizeof version);
        CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, len, svc) != 0);
    }
    memcpy(snapshot + 8, &version, sizeof version);
    const size_t invalid[] = {
        offsetof(Dsp54BridgeCtx, accessory.link.reply_next),
        offsetof(Dsp54BridgeCtx, accessory.link.reply_end),
        offsetof(Dsp54BridgeCtx, accessory.link.startup_phase),
        offsetof(Dsp54BridgeCtx, accessory.link.powerup_next),
        offsetof(Dsp54BridgeCtx, accessory.link.keys.head),
        offsetof(Dsp54BridgeCtx, accessory.controller.board),
        offsetof(Dsp54BridgeCtx, accessory.external),
        offsetof(Dsp54BridgeCtx, accessory.infrared),
        offsetof(Dsp54BridgeCtx, accessory.ir_fitted),
        offsetof(Dsp54BridgeCtx, accessory.ir_shutdown),
        offsetof(Dsp54BridgeCtx, accessory.control),
        offsetof(Dsp54BridgeCtx, accessory.tx_low_due),
    };
    for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        uint8_t *field = snapshot + 16u + invalid[i];
        const uint8_t saved = *field;
        *field = 0xffu;
        CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, len, svc) != 0);
        CHECK(!c->accessory.controller.board && c->accessory.link.frame_words == 1u);
        *field = saved;
    }
    /* A valid bridge header can still enclose the wrong device image.
     * Both rejection and cancellation leave the current HPI state alone. */
    DspSnapshotRestore restore = {0};
    const size_t device = len - dsp54_device_state_size();
    snapshot[device] ^= 1;
    CHECK(mad2_dsp_c54x.snapshot_prepare(c, snapshot, len, svc, &restore) != 0);
    CHECK(!restore.data && !restore.install);
    snapshot[device] ^= 1;
    CHECK(mad2_dsp_c54x.snapshot_prepare(c, snapshot, len, svc, &restore) == 0);
    dsp_snapshot_discard(&restore);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x3333u);
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, len, svc) == 0);
    CHECK(c54x_snapshot_compare(c, snapshot, len) == 0);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x2222u);
}

static void test_snapshot_schema_and_observer_contracts(void)
{
    setenv("DSP54_COSIM", "1", 1);
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    machine_init(&mach, &model_3310); m = &mach.mad2;
    Dsp54BridgeCtx* c = (Dsp54BridgeCtx*)m->dsp_backend;
    CHECK(c != 0);
    CHECK(mach.dsp_image.error == DSP54_IMAGE_RESOLVE_OK);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    CHECK(mach.dsp_svc_cache.radio.dsp_image_protocol ==
          (uint8_t)DSP54_RF_PROTOCOL_ROM6);

    /* no core image in the unit harness: size reports unsupported (0) and
     * save refuses. */
    DspHostServices svc = machine_dsp_services(&mach);
    CHECK(mad2_dsp_c54x.snapshot_size(c) == 0);
    uint8_t buf[64];
    CHECK(mad2_dsp_c54x.snapshot_save(c, buf, sizeof buf) != 0);

    /* load rejects bad magic, short buffers, and wrong versions without
     * touching the context. */
    uint8_t bad[32];
    memset(bad, 0, sizeof bad);
    memcpy(bad, "XXXXXXXX", 8);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);

    memcpy(bad, "D54SNAP\0", 8);
    uint32_t ver = 99;
    memcpy(bad + 8, &ver, 4);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);

    /* The appended ROM6 counter registers and selected-image binding travel
     * in the raw D54SNAP context with the existing per-machine timer state. */
    c->dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
    c->state = c->dsp ? 1 : 0;
    CHECK(c->dsp != NULL);
    if (c->dsp) {
        uint64_t expected_deadline = 0u;
        size_t snap_len;
        uint8_t *snap;

        c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
        c->selected_image_protocol_valid = 1u;
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 4999u, 1200u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, 1200u) ==
              DSP54_RF_COUNTER_OK);
        /* Nonzero coarse state must survive even where the field occupies
         * padding in an older raw-context schema. */
        c->rf_frame_counter.counter.loaded_rollovers = 0x1a5u;
        dsp54_bridge_rf_counter_write_compare(&c->rf_frame_counter, 3800u);
        CHECK(dsp54_bridge_rf_counter_deadline(
                  &c->rf_frame_counter, 1200u,
                  DSP54_RF_COUNTER_INCLUDE_CURRENT,
                  &expected_deadline) == DSP54_RF_COUNTER_OK);
        c->rf_frame_counter.compare_armed = 1u;
        c->rf_frame_counter.fine_deadline = expected_deadline;
        dsp54_bridge_timed_output_init(&c->timed_output);
        CHECK(dsp54_bridge_timed_output_stage(
                  &c->timed_output, 0x30u, 0x0100u));
        CHECK(dsp54_bridge_timed_output_stage(
                  &c->timed_output, 0x31u, 0x47BEu));
        CHECK(dsp54_bridge_timed_output_stage(
                  &c->timed_output, 0x32u, 0x4400u));
        CHECK(dsp54_bridge_timed_output_program(
                  &c->timed_output, &c->rf_frame_counter.counter,
                  1200u, 3800u) == DSP54_TIMED_OUTPUT_OK);
        CHECK(c->timed_output.pending != 0u);
        CHECK(c->timed_output.deadline_rtc_mono == expected_deadline);
        Dsp54BridgeRequestEdge request_edge;
        Dsp54Status irq_status;
        Dsp54Rom6SynthResult gain_result;
        uint16_t previous_request;
        /* Seed a valid delivered gain state through the chip command API so
         * this context snapshot round-trips the newly serialized fields. */
        CHECK(dsp54_rf_synth_rom6_deliver(&c->sem.synth.rom6,
                  0x0024u, 0x4680u, &gain_result) == 1);
        CHECK(c->sem.synth.rom6.gain_present == 1u);
        CHECK(c->sem.synth.rom6.gain_valid == 1u);
        CHECK(c->sem.synth.rom6.gain_index == 1u);
        CHECK(c->sem.synth.rom6.gain_q15 == 4096u);
        CHECK(dsp54_rf_synth_rom6_deliver(&c->sem.synth.rom6,
                  0x801Eu, 0x4680u, &gain_result) == 1);
        CHECK(dsp54_rf_synth_rom6_gain_phase(&c->sem.synth.rom6) ==
              DSP54_ROM6_GAIN_COMPANION);
        /* Save a reachable known-low baseline first, so the same real
         * bridge/core snapshot path also pins known IFR2 round-tripping. */
        dsp54_bridge_requests_init(&c->requests);
        request_edge = dsp54_bridge_requests_sample(
            &c->requests, DSP54_REQUEST_MESSAGES).int2;
        CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
        dsp54_status(c->dsp, &irq_status);
        CHECK((irq_status.ifr_known & (1u << 2)) != 0u);
        CHECK((irq_status.ifr & (1u << 2)) == 0u);
        c->pa09_compare.acquisition_detector_generation =
            0x1122334455667788ull;
        c->pa09_compare.acquisition_origin_valid = 1u;
        c->pa09_compare.acquisition_origin_qs = 0x123400u;
        c->pa09_compare.acquisition_words = 5u * 32u;
        c->pa09_compare.acquisition_last_source_qs = 0x123400u + 5u * 32u - 1u;
        c->pa09_compare.acquisition_last_block_generation = 5u;
        c->pa09_compare.match_rtc_mono = 1001u;
        c->pa09_compare.deadline_rtc_mono = 3001u;
        c->pa09_compare.acquisition_window_count = 992u;
        c->pa09_compare.acquisition_replay_active = 1u;
        c->pa09_compare.acquisition_replay_offset = 960u;
        CHECK(dsp54_accif_transmit(&c->accessory.serial, 1200u, 2257u, 0x1e28u));
        dsp54_mu4_link_transmitted(&c->accessory.link, 0u, 0x1e28u);
        c->accessory.link.powerup_due = MU4_POWERUP_RTC;
        c->accessory.link.startup_phase = MU4_STARTUP_REGISTRATION;
        snap_len = mad2_dsp_c54x.snapshot_size(c);
        snap = snap_len ? (uint8_t *)malloc(snap_len) : NULL;
        CHECK(snap != NULL);
        if (snap) {
            CHECK(mad2_dsp_c54x.snapshot_save(c, snap, snap_len) == 0);
            CHECK(dsp54_snapshot_bindings_contract_test(c, snap, snap_len, &svc) == 0);
            c->pa09_compare.match_rtc_mono = 0;
            c->pa09_compare.deadline_rtc_mono = 0;

            CHECK(dsp54_rf_synth_rom6_deliver(&c->sem.synth.rom6,
                      0x004Cu, 0x4680u, &gain_result) == 1);
            CHECK(c->sem.synth.rom6.gain_index == 2u);
            CHECK(c->sem.synth.rom6.gain_q15 == 8192u);

            /* Reach UNKNOWN through the production sampler: with no PA2
             * write, asserted PA1.0 has a possible rising edge. */
            CHECK(dsp54_bridge_requests_state_assert(
                      &c->requests, 0x0001u, &previous_request) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            request_edge = dsp54_bridge_requests_sample(
                &c->requests, DSP54_REQUEST_MESSAGES).int2;
            CHECK(request_edge == DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_host_interrupt_evidence(c->dsp, 18,
                                          DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);

            /* The live bus and observation budget belong to the receiver.
             * A different call-trace start must survive the restore. */
            Dsp54BridgeBus bindings = c->trace.policy.bus;
            CHECK(bindings.read && bindings.write);
            c->trace.policy.bus.call_start = bindings.call_start + 7u;
            /* Restore the earlier real known-low bridge/core/context image. */
            c->accessory.serial = (Dsp54Accif){0};
            c->accessory.link = (Dsp54Mu4Link){0};
            CHECK(mad2_dsp_c54x.snapshot_load(
                      c, snap, snap_len, &svc) == 0);
            CHECK(c->trace.policy.bus.call_start == bindings.call_start + 7u);
            CHECK(c->trace.policy.bus.read == bindings.read);
            CHECK(c->trace.policy.bus.write == bindings.write);
            c->trace.policy.bus.call_start = bindings.call_start;
            CHECK(dsp54_accif_deadline(&c->accessory.serial) == 3457u);
            Dsp54AccifEvents serial = dsp54_accif_service(&c->accessory.serial, 3457u);
            CHECK(serial.requests == DSP54_ACCIF_P1_TX);
            CHECK(serial.transmitted == 0x1e28u);
            CHECK(c->accessory.link.frame_words == 1u);
            CHECK(c->accessory.link.frame_xor == 0x1e28u);
            CHECK(c->accessory.link.powerup_due == MU4_POWERUP_RTC);
            CHECK(c->accessory.link.startup_phase == MU4_STARTUP_REGISTRATION);
            CHECK(c->sem.synth.rom6.gain_word == 0x801Eu);
            CHECK(c->sem.synth.rom6.gain_present == 1u);
            CHECK(c->sem.synth.rom6.gain_valid == 1u);
            CHECK(c->sem.synth.rom6.gain_index == 1u);
            CHECK(c->sem.synth.rom6.gain_q15 == 4096u);
            CHECK(dsp54_rf_synth_rom6_gain_phase(&c->sem.synth.rom6) ==
                  DSP54_ROM6_GAIN_COMPANION);
            CHECK(c->requests.pending == 0u);
            CHECK(c->requests.line_sample_valid == 1u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) != 0u);
            CHECK((irq_status.ifr & (1u << 2)) == 0u);
            CHECK(c->pa09_compare.acquisition_detector_generation ==
                  0x1122334455667788ull);
            CHECK(c->pa09_compare.match_rtc_mono == 1001u);
            CHECK(c->pa09_compare.deadline_rtc_mono == 3001u);
            CHECK(c->pa09_compare.acquisition_words == 5u * 32u);
            CHECK(c->pa09_compare.acquisition_last_block_generation == 5u);
            CHECK(c->pa09_compare.acquisition_replay_active == 1u);
            CHECK(c->pa09_compare.acquisition_replay_offset == 960u);

            /* Reach and save the unknown-mask state through the same APIs. */
            CHECK(dsp54_bridge_requests_state_assert(
                      &c->requests, 0x0001u, &previous_request) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            request_edge = dsp54_bridge_requests_sample(
                &c->requests, DSP54_REQUEST_MESSAGES).int2;
            CHECK(request_edge == DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_host_interrupt_evidence(c->dsp, 18,
                                          DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
        }
        if (snap) {
            CHECK(mad2_dsp_c54x.snapshot_save(c, snap, snap_len) == 0);
            {
                uint32_t current_schema, future_schema;

                /* Restore the header actually produced by save. Rewriting it
                 * to an old hardcoded "current" version makes all subsequent
                 * protocol/clock restoration checks exercise a corrupt blob. */
                memcpy(&current_schema, snap + 8, sizeof current_schema);
                CHECK(current_schema >= 51u && current_schema < 1024u);
                for (uint32_t prior = 0u; prior < 48u; ++prior) {
                    memcpy(snap + 8, &prior, sizeof prior);
                    CHECK(mad2_dsp_c54x.snapshot_load(
                              c, snap, snap_len, &svc) != 0);
                }
                future_schema = current_schema + 1u;
                memcpy(snap + 8, &future_schema, sizeof future_schema);
                CHECK(mad2_dsp_c54x.snapshot_load(
                          c, snap, snap_len, &svc) != 0);
                memcpy(snap + 8, &current_schema, sizeof current_schema);
                CHECK(c->requests.pending == 0x0001u);
                CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
                dsp54_status(c->dsp, &irq_status);
                CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            }
            c->selected_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_UNKNOWN;
            c->selected_image_protocol_valid = 0u;
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            dsp54_bridge_timed_output_init(&c->timed_output);
            CHECK(c->rf_frame_counter.fine_deadline == 0u);
            mach.dsp_image.protocol = DSP54_RF_PROTOCOL_ROM4;
            mach.dsp_svc_cache.radio.dsp_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_ROM4;
            svc.radio.dsp_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_ROM4;
            CHECK(mad2_dsp_c54x.snapshot_load(
                      c, snap, snap_len, &svc) != 0);
            CHECK(c->selected_image_protocol ==
                  (uint8_t)DSP54_RF_PROTOCOL_UNKNOWN);
            CHECK(c->selected_image_protocol_valid == 0u);
            CHECK(c->rf_frame_counter.counter.configured == 0u);
            CHECK(c->timed_output.pending == 0u);
            CHECK(c->rf_frame_counter.fine_deadline == 0u);
            CHECK(c->requests.pending == 0x0001u);
            CHECK(c->requests.mask == 0u);
            CHECK(c->requests.mask_valid == 0u);
            CHECK(c->requests.line_sample_valid == 1u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0001u);
            CHECK(c->requests.sampled_mask == 0u);
            CHECK(c->requests.sampled_mask_valid == 0u);
            mach.dsp_image.protocol = DSP54_RF_PROTOCOL_ROM6;
            mach.dsp_svc_cache.radio.dsp_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_ROM6;
            svc.radio.dsp_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_ROM6;
            CHECK(mad2_dsp_c54x.snapshot_load(
                      c, snap, snap_len, &svc) == 0);
            CHECK(c->selected_image_protocol ==
                  (uint8_t)DSP54_RF_PROTOCOL_ROM6);
            CHECK(c->selected_image_protocol_valid == 1u);
            CHECK(c->rf_frame_counter.counter.configured == 1u);
            CHECK(c->rf_frame_counter.counter.valid == 1u);
            CHECK(c->rf_frame_counter.counter.loaded_rollovers == 0x1a5u);
            CHECK(c->rf_frame_counter.compare == 3800u);
            CHECK(c->rf_frame_counter.compare_valid == 1u);
            CHECK(c->rf_frame_counter.compare_armed == 1u);
            CHECK(c->rf_frame_counter.fine_deadline == expected_deadline);
            CHECK(c->timed_output.pending != 0u);
            CHECK(c->timed_output.target == 3800u);
            CHECK(c->timed_output.pending_valid_mask ==
                  DSP54_TIMED_OUTPUT_TUPLE_VALID);
            CHECK(c->timed_output.pending_p30 == 0x0100u);
            CHECK(c->timed_output.pending_p31 == 0x47BEu);
            CHECK(c->timed_output.pending_p32 == 0x4400u);
            CHECK(c->timed_output.deadline_rtc_mono == expected_deadline);
            CHECK(c->requests.pending == 0x0001u);
            CHECK(c->requests.mask == 0u);
            CHECK(c->requests.mask_valid == 0u);
            CHECK(c->requests.line_sample_valid == 1u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0001u);
            CHECK(c->requests.sampled_mask == 0u);
            CHECK(c->requests.sampled_mask_valid == 0u);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            request_edge = dsp54_bridge_requests_sample(
                &c->requests, DSP54_REQUEST_MESSAGES).int2;
            CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0001u);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            {
                Dsp54BridgeTimedOutputEvent event;
                CHECK(!dsp54_bridge_timed_output_take_due(
                          &c->timed_output, expected_deadline - 1u,
                          &event));
                CHECK(c->timed_output.pending != 0u);
                CHECK(dsp54_bridge_timed_output_take_due(
                          &c->timed_output, expected_deadline, &event));
                CHECK(event.target == 3800u);
                CHECK(event.p30 == 0x0100u);
                CHECK(event.p31 == 0x47BEu);
                CHECK(event.p32 == 0x4400u);
                CHECK(event.deadline_rtc_mono == expected_deadline);
                CHECK(event.delivery_rtc_mono == expected_deadline);
                CHECK(c->timed_output.pending == 0u);
            }

            /* Snapshot saves at successive states must pair each current core
             * payload with that same save's request-context state. */
            {
                size_t snap2_len = mad2_dsp_c54x.snapshot_size(c);
                uint8_t *snap2 = snap2_len
                               ? (uint8_t *)malloc(snap2_len) : NULL;
                CHECK(snap2 != NULL);
                if (snap2) {
                    /* Move from the restored reachable unknown state to a
                     * known-low baseline, then create a real known source-2
                     * edge for the first paired save. */
                    CHECK(dsp54_bridge_requests_state_ack(
                              &c->requests, 0x0001u) == 0x0001u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFFu);
                    request_edge = dsp54_bridge_requests_sample(
                        &c->requests, DSP54_REQUEST_MESSAGES).int2;
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x1111u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFDu);
                    CHECK(dsp54_bridge_requests_state_assert(
                              &c->requests, 0x0002u, &previous_request) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    request_edge = dsp54_bridge_requests_sample(
                        &c->requests, DSP54_REQUEST_MESSAGES).int2;
                    CHECK(request_edge == DSP54_REQUEST_EDGE_DEFINITE);
                    dsp54_host_interrupt_evidence(c->dsp, 18,
                                                  DSP54_REQUEST_EDGE_DEFINITE);
                    CHECK(mad2_dsp_c54x.snapshot_save(
                              c, snap, snap_len) == 0);

                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x2222u);
                    CHECK(dsp54_bridge_requests_state_ack(
                              &c->requests, 0x0002u) == 0x0002u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFFu);
                    request_edge = dsp54_bridge_requests_sample(
                        &c->requests, DSP54_REQUEST_MESSAGES).int2;
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    CHECK(dsp54_bridge_requests_state_assert(
                              &c->requests, 0x0001u, &previous_request) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    request_edge = dsp54_bridge_requests_sample(
                        &c->requests, DSP54_REQUEST_MESSAGES).int2;
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    CHECK(mad2_dsp_c54x.snapshot_save(
                              c, snap2, snap2_len) == 0);

                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x3333u);
                    dsp54_bridge_requests_init(&c->requests);
                    CHECK(mad2_dsp_c54x.snapshot_load(
                              c, snap2, snap2_len, &svc) == 0);
                    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x2222u);
                    CHECK(c->requests.pending == 0x0001u);
                    CHECK(c->requests.mask == 0xFFFFu);
                    CHECK(c->requests.mask_valid == 1u);
                    CHECK(c->requests.line_sample_valid == 1u);
                    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
                    CHECK(c->requests.sampled_pending == 0x0001u);
                    CHECK(c->requests.sampled_mask == 0xFFFFu);
                            CHECK(c->requests.sampled_mask_valid == 1u);
                    /* The post-write MCU FIQ acknowledgement is routed to the
                     * restored context, not stale pre-load request state. */
                    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0200u);
                    CHECK(c->requests.pending == DSP54_REQUEST_MESSAGES);
                    CHECK(c->requests.mask == 0xFFFFu);
                    CHECK(c->requests.mask_valid == 1u);
                    test_snapshot_rejection(c, snap2, snap2_len, &svc);
                    free(snap2);
                }
            }
            free(snap);
        }
    }

    CHECK(m->dsp_backend == c && dsp54_snapshot_observer_contract_test() == 0);
    CHECK(dsp54_core_buffer_contract_test(c->dsp) == 0);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}
