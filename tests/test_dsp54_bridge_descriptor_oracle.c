#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static int write_all_file(const char *path, const void *data, size_t bytes)
{
    FILE *f = fopen(path, "wb");
    int ok;
    if (!f)
        return 0;
    ok = fwrite(data, 1u, bytes, f) == bytes;
    if (fclose(f) != 0)
        ok = 0;
    return ok;
}

static FILE *descriptor_oracle_tmpfile(void)
{
    return dsp54_test_tmpfile("oracle-trace");
}

static int make_oracle_fixture(char *dir, size_t dir_size,
                               char *raw_path, size_t raw_size,
                               char *manifest_path, size_t manifest_size,
                               int malformed_digest_line,
                               unsigned long long first_word)
{
    static const char digest[] =
        "7081ba3d8887be22551f56b5f50da675bda7dd02f40e9fcb150ac84fccbe387f";
    uint8_t raw[1184] = { 0 };
    char manifest[256];
    int n;

    if (dsp54_test_tmp_dir(dir, dir_size, "oracle-test") != 0)
        return 0;
    if (snprintf(raw_path, raw_size, "%s/input.raw", dir) >= (int)raw_size ||
        snprintf(manifest_path, manifest_size, "%s/input.native", dir) >=
            (int)manifest_size ||
        !write_all_file(raw_path, raw, sizeof raw))
        return 0;
    if (malformed_digest_line) {
        n = snprintf(manifest, sizeof manifest,
                     "DCT3_IQ_FIXTURE_V1\n%s592\n592 1 1 %llu 65535 Z\n",
                     digest, first_word);
    } else {
        n = snprintf(manifest, sizeof manifest,
                     "DCT3_IQ_FIXTURE_V1\n%s\n592 1 1 %llu 65535 Z\n",
                     digest, first_word);
    }
    return n > 0 && (size_t)n < sizeof manifest &&
           write_all_file(manifest_path, manifest, (size_t)n);
}

static Dct3Machine *descriptor_guard_exit_machine;

typedef enum DescriptorOracleTestTarget {
    DESCRIPTOR_ORACLE_TARGET_DEFAULT = 0,
    DESCRIPTOR_ORACLE_TARGET_KIND9,
    DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT,
    DESCRIPTOR_ORACLE_TARGET_KINDC_UPLOADED
} DescriptorOracleTestTarget;

static void descriptor_guard_exit_report(void)
{
    CobbaRfOwner owner;
    CobbaRfDiagnosticQueueStatus queue;
    if (!descriptor_guard_exit_machine)
        return;
    owner = cobba_rf_owner_from_state(&descriptor_guard_exit_machine->cobba_rf);
    if (!cobba_rf_diagnostic_queue_status(&owner, &queue))
        return;
    fprintf(stderr,
        "O3B-QUEUE count=%u provider=%u window=%u offset=%llu generation=%u\n",
        queue.count, queue.provider_id, queue.window_id,
        (unsigned long long)queue.word_offset, queue.generation);
}

static void descriptor_oracle_store_request(Dsp54 *core, unsigned raw_fill,
    unsigned kind, unsigned parameter, unsigned work)
{
    CHECK(dsp54_fixture_guest_store(core, 0x022Au, (uint16_t)raw_fill));
    CHECK(dsp54_fixture_guest_store(core, 0x022Cu, (uint16_t)kind));
    CHECK(dsp54_fixture_guest_store(core, 0x022Du, (uint16_t)parameter));
    CHECK(dsp54_fixture_guest_store(core, 0x022Fu, (uint16_t)work));
}

static void descriptor_oracle_poll(Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    Dsp54MachineStamp *now)
{
    bridge->tick_svc.clock.rtc_mono = now->mono_cycles;
    dsp54_bridge_descriptor_oracle_service(bridge, *now, owner, 12u);
}

static void descriptor_oracle_check_head(Dct3Machine *mach,
    CobbaRfOwner *owner, unsigned window, unsigned offset,
    unsigned generation)
{
    CobbaHandset *handset = &mach->cobba_rf.handset;
    unsigned head = handset->fifo_head;
    CHECK(cobba_rf_fifo_count(owner) == 32u);
    CHECK(handset->fifo_block_generation == generation);
    CHECK(handset->fifo_src_block[head] == generation);
    CHECK(handset->fifo_diagnostic_provider[head] == 1u);
    CHECK(handset->fifo_diagnostic_window[head] == window);
    CHECK(handset->fifo_diagnostic_offset[head] == offset);
}

static void descriptor_oracle_check_public_head(CobbaRfOwner *owner,
    unsigned count, unsigned window, unsigned offset, unsigned generation)
{
    CobbaRfDiagnosticQueueStatus queue;
    CHECK(cobba_rf_diagnostic_queue_status(owner, &queue) != 0);
    CHECK(queue.count == count);
    CHECK(queue.generation == generation);
    CHECK(queue.head_generation == generation);
    CHECK(queue.provider_id == 1u);
    CHECK(queue.window_id == window);
    CHECK(queue.word_offset == offset);
}

static void descriptor_oracle_check_public_empty(CobbaRfOwner *owner,
    unsigned generation)
{
    CobbaRfDiagnosticQueueStatus queue;
    CHECK(cobba_rf_diagnostic_queue_status(owner, &queue) != 0);
    CHECK(queue.count == 0u);
    CHECK(queue.generation == generation);
    CHECK(queue.head_generation == 0u);
    CHECK(queue.provider_id == 0u && queue.window_id == 0u);
    CHECK(queue.word_offset == 0u);
}

static void descriptor_oracle_drain_window(Dct3Machine *mach,
    Dsp54 *core, CobbaRfOwner *owner, unsigned raw_fill, unsigned work)
{
    CHECK(dsp54_data_peek(core, 0x022Au) == raw_fill);
    CHECK(dsp54_data_peek(core, 0x022Fu) == work);
    for (unsigned i = 0u; i < 32u; ++i) {
        CHECK(c54x_port_read((Dsp54BridgeCtx *)mach->mad2.dsp_backend,
                             0x27u) == 0u);
        CHECK(cobba_rf_fifo_count(owner) == 31u - i);
    }
    CHECK(cobba_rf_fifo_count(owner) == 0u);
}

static void test_descriptor_oracle_runtime_child(unsigned windows,
    DescriptorOracleTestTarget target, int stop_mode)
{
    char fixture_dir[1024], fixture_raw[1100], fixture_manifest[1100];
    uint8_t *program = NULL;
    size_t program_size = 0u, snap_size;
    FILE *program_file = NULL, *trace = NULL;
    Dct3Machine mach;
    Mad2 *m = NULL;
    Dsp54BridgeCtx *c = NULL;
    Dsp54 *core = NULL;
    DspHostServices services;
    CobbaRfOwner owner;
    Dsp54MachineStamp now = { 1200u, 0u };
    Dsp54Status status;
    uint8_t *snapshot = NULL;
    int saved_stderr = -1;
    int snapshot_save_rc;
    char trace_text[32768] = { 0 };
    size_t trace_len = 0u;
    unsigned descriptor_edges = 0u, rf_edges = 0u, fifo_tail;
    uint32_t diagnostic_fifo_generation;
    uint64_t due, air_clock_before;
    int kindc_target =
        target == DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT ||
        target == DESCRIPTOR_ORACLE_TARGET_KINDC_UPLOADED;

    if (!make_oracle_fixture(fixture_dir, sizeof fixture_dir,
                             fixture_raw, sizeof fixture_raw,
                             fixture_manifest, sizeof fixture_manifest, 0,
                             windows >= 2u || kindc_target ? 0u : 32u)) {
        CHECK(0);
        goto done;
    }
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_CTSI_INT0_SOURCE_TRACE", "1", 1);
    setenv("DSP54_CTSI_RX_BLOCK_CLOCK", "1", 1);
    setenv("DSP54_CTSI_RX_BLOCK_ASYNC", "1", 1);
    setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE", fixture_raw, 1);
    setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_MANIFEST", fixture_manifest, 1);
    if (kindc_target)
        setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_WINDOWS", "1", 1);
    else if (windows == 2u || windows == 8u)
        setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_WINDOWS",
               windows == 8u ? "8" : "2", 1);
    else
        unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_WINDOWS");
    if (kindc_target)
        setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_REQUEST", "kindc-4", 1);
    else if (windows == 8u)
        setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_REQUEST", "kind9-rearm", 1);
    else if (target == DESCRIPTOR_ORACLE_TARGET_KIND9)
        setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_REQUEST", "kind9-4", 1);
    else
        unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_REQUEST");

    program_file = fopen("firmware/dsp/rom6/program.be16", "rb");
    CHECK(program_file != NULL);
    if (!program_file || fseek(program_file, 0, SEEK_END) != 0)
        goto done;
    {
        long size = ftell(program_file);
        CHECK(size > 0);
        if (size <= 0 || fseek(program_file, 0, SEEK_SET) != 0)
            goto done;
        program_size = (size_t)size;
    }
    program = (uint8_t *)malloc(program_size);
    CHECK(program != NULL);
    if (!program)
        goto done;
    if (fread(program, 1u, program_size, program_file) != program_size) {
        CHECK(0);
        goto done;
    }
    fclose(program_file);
    program_file = NULL;

    machine_init(&mach, &model_3310);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto done;
    /* Use the exact ROM6 program bytes that the adapter verifies. This direct
     * fixture saves a real device image before the opt-in bind. */
    core = dsp54_open_image(dsp54_image_spec(DSP54_IMAGE_ROM6_PROGRAM),
                            program, program_size, NULL);
    CHECK(core != NULL);
    if (!core)
        goto done;
    c->dsp = core;
    c->state = 1u;
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    c->slottimer_scale = 12;
    dsp54_warm_reset(core, 0xFF80u);
    c->tick_svc = machine_dsp_tick_services(&mach);
    dsp54_bridge_activate_ctx(c);

    snap_size = mad2_dsp_c54x.snapshot_size(c);
    CHECK(snap_size > 0u);
    snapshot = snap_size ? (uint8_t *)malloc(snap_size) : NULL;
    CHECK(snapshot != NULL);
    if (!snapshot)
        goto done;
    snapshot_save_rc = mad2_dsp_c54x.snapshot_save(c, snapshot, snap_size);
    CHECK(snapshot_save_rc == 0);
    if (snapshot_save_rc != 0)
        goto done;
    services = machine_dsp_services(&mach);

    c54x_backend_bind_descriptor_oracle(c, core, program, program_size, 1);
    CHECK(dsp54_descriptor_oracle_active(c));
    CHECK(mad2_dsp_c54x.snapshot_size(c) == 0u);
    CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, snap_size) != 0);
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, snap_size, &services) != 0);
    dsp54_descriptor_oracle_retire(c);
    CHECK(!dsp54_descriptor_oracle_active(c));
    CHECK(mad2_dsp_c54x.snapshot_size(c) > 0u);
    CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, snap_size) == 0);
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, snap_size, &services) == 0);

    /* Reset the same bridge/core pair. The host oracle must be rebound from
     * the preserved program identity, while the core's DARAM/API stay live. */
    CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0x5A5Au));
    dsp54_fixture_hpi_write(core, 0x0900u, 0xA55Au);
    {
        DspTickServices tick_services = machine_dsp_tick_services(&mach);
        Dsp54MachineStamp stamp = {mach.mad2.rtc_mono,
                                   mach.mad2.dsp_steps};
        c54x_backend_warm_reset(c, &tick_services, stamp, 0xFF80u);
    }
    CHECK(dsp54_descriptor_oracle_active(c));
    CHECK(dsp54_data_peek(core, 0x022Au) == 0x5A5Au);
    CHECK(dsp54_data_peek(core, 0x0900u) == 0xA55Au);

    /* Bind again for one real DARAM-row -> admission -> normal INT0 sequence.
     * Invalid/redacted input is covered separately by the pure state tests. */
    CHECK(test_deliver_rom6_receiver(c));
    c54x_backend_bind_descriptor_oracle(c, core, program, program_size, 1);
    CHECK(dsp54_descriptor_oracle_active(c));
    owner = cobba_rf_owner_from_state(&mach.cobba_rf);
    if (stop_mode == 0) {
        trace = descriptor_oracle_tmpfile();
        CHECK(trace != NULL);
        if (!trace)
            goto done;
        saved_stderr = dup(STDERR_FILENO);
        CHECK(saved_stderr >= 0);
        CHECK(dup2(fileno(trace), STDERR_FILENO) >= 0);
        /* hot_env_lazy() is process-cached and this child may inherit an
         * earlier suite's env snapshot across fork; force this observer on
         * for the exact INT0 rows counted below. */
        hot_env_lazy();
        g_hot_env.ctsi_int0_source_trace = 1;
        g_hot_env.ctsi_int0_source_trace_after = 0u;
    }

    dsp54_bridge_activate_ctx(c);
    air_clock_before = mach.cobba_rf.bts.clock.qs;
    c->tick_svc.clock.rtc_mono = now.mono_cycles;
    if (target == DESCRIPTOR_ORACLE_TARGET_KIND9) {
        /* Initial kind-1 and kind-2 fills are unrelated. Only a known zero
         * followed by initialized kind-9/parameter-4 may start this target. */
        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 1u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 1u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Du, 1u));
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 2u));
        now.mono_cycles += 12u;
        c->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 9u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Du, 4u));
        now.mono_cycles += 12u;
        c->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        if (windows == 8u)
            CHECK(dsp54_fixture_guest_store(core, 0x022Fu, 1u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 1u));
        now.mono_cycles += 12u;
        c->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
    } else if (target == DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT ||
               target == DESCRIPTOR_ORACLE_TARGET_KINDC_UPLOADED) {
        /* Kind C begins from a known empty request and C/4 initialized fill.
         * The first 32 real P27 reads then lock resident or uploaded phase. */
        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 0u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Du, 0u));
        descriptor_oracle_poll(c, &owner, &now);
        descriptor_oracle_store_request(core, 1u, 12u, 4u, 1u);
        now.mono_cycles += 12u;
        descriptor_oracle_poll(c, &owner, &now);
    } else {
        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 0u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Du, 0u));
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        CHECK(dsp54_fixture_guest_store(core, 0x022Au, 1u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 1u));
        CHECK(dsp54_fixture_guest_store(core, 0x022Du, 1u));
        now.mono_cycles += 12u;
        c->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
    }
    CHECK(mach.cobba_rf.bts.clock.qs == air_clock_before);
    due = now.mono_cycles + 32u * 12u;
    now.mono_cycles += 12u; /* A repeated row does not move the deadline. */
    c->tick_svc.clock.rtc_mono = now.mono_cycles;
    dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
    now.mono_cycles = due;
    c->tick_svc.clock.rtc_mono = due;
    dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
    dsp54_status(core, &status);
    CHECK((status.ifr_known & 1u) != 0u);
    CHECK((status.ifr & 1u) != 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(mach.cobba_rf.bts.clock.qs == air_clock_before);
    diagnostic_fifo_generation =
        mach.cobba_rf.handset.fifo_block_generation;
    CHECK(mach.cobba_rf.handset.fifo_src_block[
              mach.cobba_rf.handset.fifo_head] == diagnostic_fifo_generation);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
              mach.cobba_rf.handset.fifo_head] != 0u);

    /* The first actual async deadline consumes the one-shot ownership claim
     * and suppresses only its physical refill/INT0. */
    mach.cobba_rf.radio.on = 1u;
    c->sem.rxstream_on = 1u;
    g_hot_env.ctsi_rx_block_clock = 1;
    g_hot_env.ctsi_rx_block_async = 1;
    c->rf_block_next = due;
    c->tick_svc.clock.rtc_mono = due;
    ctsi_rx_block_async_service(now, &mach.cobba_rf);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(c->rf_block_next == due + 32u * 12u);
    CHECK(mach.cobba_rf.handset.fifo_block_generation ==
          diagnostic_fifo_generation);
    CHECK(mach.cobba_rf.bts.clock.qs == air_clock_before);
    if (windows == 1u && !kindc_target) {
        /* Preserve the O2 one-window contract: no relatch on repeat, then a
         * normal physical deadline runs after the claim has been consumed. */
        dsp54_status(core, &status);
        CHECK((status.ifr & 1u) != 0u);
        dsp54_interrupt_clear(core, 16);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);
        c->tick_svc.clock.rtc_mono = due;
        now.mono_cycles = due;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        ctsi_rx_block_async_service(now, &mach.cobba_rf);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

        due += 32u * 12u;
        now.mono_cycles = due;
        c->tick_svc.clock.rtc_mono = due;
        ctsi_rx_block_async_service(now, &mach.cobba_rf);
        CHECK(c->rf_block_next == due + 32u * 12u);
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation + 1u);
        fifo_tail = (mach.cobba_rf.handset.fifo_head +
                     mach.cobba_rf.handset.fifo_count - 1u) % RF_FIFO_WORDS;
        CHECK(mach.cobba_rf.handset.fifo_src_block[fifo_tail] ==
              diagnostic_fifo_generation + 1u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[fifo_tail] == 0u);
        dsp54_status(core, &status);
        CHECK((status.ifr & 1u) != 0u);
    } else if (kindc_target) {
        /* KINDC_SINGLE: W1's only diagnostic IRQ/claim is already consumed.
         * Exercise either resident or uploaded processing on real P27. */
        unsigned first_raw =
            target == DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT ? 1u : 0u;
        unsigned first_work =
            target == DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT ? 1u : 2u;
        if (stop_mode == 4) {
            descriptor_guard_exit_machine = &mach;
            CHECK(atexit(descriptor_guard_exit_report) == 0);
            /* First pop locks the resident phase. Switching afterward must
             * stop before the next word, preserving the remaining head. */
            CHECK(c54x_port_read(c, 0x27u) == 0u);
            descriptor_oracle_check_public_head(&owner, 31u, 1u, 1u,
                diagnostic_fifo_generation);
            descriptor_oracle_store_request(core, 0u, 12u, 4u, 2u);
            (void)c54x_port_read(c, 0x27u);
            CHECK(0); /* Typed phase mismatch must not return. */
            goto done;
        }
        descriptor_oracle_check_public_head(&owner, 32u, 1u, 0u,
            diagnostic_fifo_generation);
        if (target == DESCRIPTOR_ORACLE_TARGET_KINDC_UPLOADED)
            descriptor_oracle_store_request(core, 0u, 12u, 4u, 2u);
        descriptor_oracle_drain_window(&mach, core, &owner,
                                       first_raw, first_work);
        descriptor_oracle_check_public_empty(&owner,
            diagnostic_fifo_generation);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) != 0u);
        dsp54_interrupt_clear(core, 16);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

        /* The native 19A1 result can leave raw-fill=2 after this sole 32-word
         * window. DONE is terminal: it must neither admit another window nor
         * relatch the diagnostic IRQ/producer claim. */
        descriptor_oracle_store_request(core, 2u, 12u, 4u, 1u);
        descriptor_oracle_poll(c, &owner, &now);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation);
        descriptor_oracle_check_public_empty(&owner,
            diagnostic_fifo_generation);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

        /* A later async deadline is no longer claimed by the diagnostic
         * controller; normal physical refill and IRQ service continue. */
        due += 32u * 12u;
        now.mono_cycles = due;
        c->tick_svc.clock.rtc_mono = due;
        ctsi_rx_block_async_service(now, &mach.cobba_rf);
        CHECK(c->rf_block_next == due + 32u * 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 32u);
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation + 1u);
        fifo_tail = (mach.cobba_rf.handset.fifo_head +
                     mach.cobba_rf.handset.fifo_count - 1u) % RF_FIFO_WORDS;
        CHECK(mach.cobba_rf.handset.fifo_src_block[fifo_tail] ==
              diagnostic_fifo_generation + 1u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[fifo_tail] == 0u);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) != 0u);

        /* This status API reports the shared handset FIFO. Confirm its
         * physical head metadata before and after the terminal controller
         * poll; an ordinary refill is not an empty queue. */
        {
            CobbaRfDiagnosticQueueStatus queue;
            CHECK(cobba_rf_diagnostic_queue_status(&owner, &queue) != 0);
            CHECK(queue.count == 32u);
            CHECK(queue.generation == diagnostic_fifo_generation + 1u);
            CHECK(queue.head_generation == diagnostic_fifo_generation + 1u);
            CHECK(queue.provider_id == 0u && queue.window_id == 0u);
            CHECK(queue.word_offset == 0u);
        }
        /* DONE is finite: another poll cannot create a diagnostic window. */
        descriptor_oracle_poll(c, &owner, &now);
        CHECK(cobba_rf_fifo_count(&owner) == 32u);
        {
            CobbaRfDiagnosticQueueStatus queue;
            CHECK(cobba_rf_diagnostic_queue_status(&owner, &queue) != 0);
            CHECK(queue.count == 32u);
            CHECK(queue.generation == diagnostic_fifo_generation + 1u);
            CHECK(queue.head_generation == diagnostic_fifo_generation + 1u);
            CHECK(queue.provider_id == 0u && queue.window_id == 0u);
            CHECK(queue.word_offset == 0u);
        }
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation + 1u);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) != 0u);
    } else {
        /* Native kind-9 preclears raw-fill while the first fixture window is
         * still queued. That current row cannot arm window two until all 32
         * real P27 reads consume the first window. */
        if (target == DESCRIPTOR_ORACLE_TARGET_KIND9) {
            CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0u));
            CHECK(dsp54_fixture_guest_store(core, 0x022Fu, 2u));
        }
        now.mono_cycles = due;
        c->tick_svc.clock.rtc_mono = due;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        if (target == DESCRIPTOR_ORACLE_TARGET_KIND9) {
            CHECK(cobba_rf_fifo_count(&owner) == 32u);
            dsp54_status(core, &status);
            CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) != 0u);
        }

        /* Drain first admission through the guarded real P27 dispatcher. */
        for (unsigned i = 0u; i < 32u; ++i) {
            CHECK(c54x_port_read(c, 0x27u) == 0u);
            CHECK(cobba_rf_fifo_count(&owner) == 31u - i);
        }
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        /* Default-target coverage retains its earlier post-drain clear. For
         * kind 9 the preclear above remains current; warm reset must not
         * rewind the host-side cursor or lose the pending continuation. */
        if (target == DESCRIPTOR_ORACLE_TARGET_DEFAULT) {
            CHECK(dsp54_fixture_guest_store(core, 0x022Au, 0u));
            CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 1u));
            CHECK(dsp54_fixture_guest_store(core, 0x022Du, 1u));
        } else if (windows == 8u) {
            /* Native completion advances work from 2 to 1 before W2. */
            CHECK(dsp54_fixture_guest_store(core, 0x022Fu, 1u));
        }
        dsp54_warm_reset(core, 0xFF80u);
        now.mono_cycles = due;
        c->tick_svc.clock.rtc_mono = due;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);
        dsp54_interrupt_clear(core, 16);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

        due += 32u * 12u;
        now.mono_cycles = due;
        c->tick_svc.clock.rtc_mono = due;
        dsp54_bridge_descriptor_oracle_service(c, now, &owner, 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 32u);
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation + 1u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
                  mach.cobba_rf.handset.fifo_head] != 0u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_window[
                  mach.cobba_rf.handset.fifo_head] == 2u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_offset[
                  mach.cobba_rf.handset.fifo_head] == 32u);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

        if (stop_mode == 1) {
            descriptor_guard_exit_machine = &mach;
            CHECK(atexit(descriptor_guard_exit_report) == 0);
            /* The guard runs before the diagnostic FIFO pop. A changed
             * transaction must stop here without cursor/FIFO advancement. */
            CHECK(dsp54_fixture_guest_store(core, 0x022Cu, 1u));
            CHECK(dsp54_fixture_guest_store(core, 0x022Du, 1u));
            (void)c54x_port_read(c, 0x27u);
            CHECK(0); /* The typed diagnostic stop must not return. */
            goto done;
        }

        /* Drain the second diagnostic window through real P27. The due
         * physical producer remains pending until this owned window is gone. */
        for (unsigned i = 0u; i < 32u; ++i) {
            CHECK(c54x_port_read(c, 0x27u) == 0u);
            CHECK(cobba_rf_fifo_count(&owner) == 31u - i);
        }
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        /* The second admission did not create another IRQ/producer claim.
         * After its drain, the ordinary physical deadline runs and delivers
         * its normal refill and INT0. */
        ctsi_rx_block_async_service(now, &mach.cobba_rf);
        CHECK(c->rf_block_next == due + 32u * 12u);
        CHECK(cobba_rf_fifo_count(&owner) == 32u);
        CHECK(mach.cobba_rf.handset.fifo_block_generation ==
              diagnostic_fifo_generation + 2u);
        fifo_tail = (mach.cobba_rf.handset.fifo_head +
                     mach.cobba_rf.handset.fifo_count - 1u) % RF_FIFO_WORDS;
        CHECK(mach.cobba_rf.handset.fifo_src_block[fifo_tail] ==
              diagnostic_fifo_generation + 2u);
        CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[fifo_tail] == 0u);
        dsp54_status(core, &status);
        CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) != 0u);

        if (windows == 8u) {
            /* Preserve the ordinary producer opportunity after W2. It owns
             * the FIFO before any O3f rearm; its 32 physical reads do not
             * advance the diagnostic cursor or admission count. The explicit
             * BUSY child below leaves this same block queued at the W3 gate. */
            if (stop_mode != 3) {
                unsigned physical_generation = diagnostic_fifo_generation + 2u;
                CHECK(mach.cobba_rf.handset.fifo_count == 32u);
                CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
                          mach.cobba_rf.handset.fifo_head] == 0u);
                for (unsigned i = 0u; i < 32u; ++i) {
                    (void)c54x_port_read(c, 0x27u);
                    CHECK(cobba_rf_fifo_count(&owner) == 31u - i);
                }
                CHECK(cobba_rf_fifo_count(&owner) == 0u);
                CHECK(mach.cobba_rf.handset.fifo_block_generation ==
                      physical_generation);
                dsp54_interrupt_clear(core, 16);
                dsp54_status(core, &status);
                CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);
            }

            /* After 64 actual diagnostic pops, the native 9/1 row with
             * raw-fill 5 is transitional and cannot arm W3. The following
             * 1/1 row with the same fill arms a finite kind-1 continuation. */
            descriptor_oracle_store_request(core, 5u, 9u, 1u, 0u);
            descriptor_oracle_poll(c, &owner, &now);
            CHECK(cobba_rf_fifo_count(&owner) ==
                  (stop_mode == 3 ? 32u : 0u));
            CHECK(mach.cobba_rf.handset.fifo_block_generation ==
                  diagnostic_fifo_generation + 2u);
            if (stop_mode == 3) {
                CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
                          mach.cobba_rf.handset.fifo_head] == 0u);
            } else {
                dsp54_status(core, &status);
                CHECK((status.ifr_known & 1u) != 0u &&
                      (status.ifr & 1u) == 0u);
            }
            descriptor_oracle_store_request(core, 5u, 1u, 1u, 0u);
            descriptor_oracle_poll(c, &owner, &now);
            now.mono_cycles += 32u * 12u;
            if (stop_mode == 3) {
                descriptor_guard_exit_machine = &mach;
                CHECK(atexit(descriptor_guard_exit_report) == 0);
            }
            descriptor_oracle_poll(c, &owner, &now);

            if (stop_mode == 3) {
                /* A real physical FIFO head blocks W3 admission. The typed
                 * stop must happen before P27 and preserve that head. */
                (void)c54x_port_read(c, 0x27u);
                CHECK(0); /* BUSY must stop; no physical fallback/pop. */
                goto done;
            }

            for (unsigned window = 3u; window <= 8u; ++window) {
                unsigned raw = window <= 7u ? 8u - window : 0u;
                unsigned work = 0u;
                descriptor_oracle_check_head(&mach, &owner, window,
                    (window - 1u) * 32u,
                    diagnostic_fifo_generation + window);
                if (window == 8u) {
                    /* Work is opaque to this finite continuation, including
                     * while the final real P27 window is queued. */
                    descriptor_oracle_store_request(core, 0u, 1u, 1u, 2u);
                    descriptor_oracle_poll(c, &owner, &now);
                    CHECK(cobba_rf_fifo_count(&owner) == 32u);
                    work = 2u;
                }
                if (stop_mode == 2 && window == 3u) {
                    descriptor_guard_exit_machine = &mach;
                    CHECK(atexit(descriptor_guard_exit_report) == 0);
                    descriptor_oracle_store_request(core, raw, 9u, 1u, work);
                    (void)c54x_port_read(c, 0x27u);
                    CHECK(0); /* Changed request must stop before the pop. */
                    goto done;
                }

                descriptor_oracle_drain_window(&mach, core, &owner, raw, work);
                CHECK(dsp54_data_peek(core, 0x022Au) == raw);
                CHECK(dsp54_data_peek(core, 0x022Fu) == work);
                dsp54_status(core, &status);
                CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);

                if (window < 7u) {
                    raw -= 1u;
                    descriptor_oracle_store_request(core, raw, 1u, 1u, 0u);
                } else if (window == 7u) {
                    /* No kind-9 preclear: W8 is armed by the native 0 fill. */
                    descriptor_oracle_store_request(core, 0u, 1u, 1u, 1u);
                }
                if (window < 8u) {
                    descriptor_oracle_poll(c, &owner, &now);
                    now.mono_cycles += 32u * 12u;
                    descriptor_oracle_poll(c, &owner, &now);
                }
            }
            CHECK(cobba_rf_fifo_count(&owner) == 0u);
            CHECK(mach.cobba_rf.handset.fifo_block_generation ==
                  diagnostic_fifo_generation + 8u);
            CHECK(dsp54_data_peek(core, 0x022Au) == 0u);
            CHECK(dsp54_data_peek(core, 0x022Fu) == 2u);
            dsp54_status(core, &status);
            CHECK((status.ifr_known & 1u) != 0u && (status.ifr & 1u) == 0u);
        }
    }

    fflush(stderr);
    if (saved_stderr >= 0) {
        (void)dup2(saved_stderr, STDERR_FILENO);
        close(saved_stderr);
        saved_stderr = -1;
    }
    rewind(trace);
    trace_len = fread(trace_text, 1u, sizeof trace_text - 1u, trace);
    trace_text[trace_len] = '\0';
    for (char *p = trace_text; (p = strstr(p, "source=descriptor-oracle-UNFAITHFULL")) != NULL; ++p)
        ++descriptor_edges;
    for (char *p = trace_text; (p = strstr(p, "source=rf-block")) != NULL; ++p)
        ++rf_edges;
    CHECK(descriptor_edges == 1u);
    CHECK(rf_edges == 1u);
    dsp54_descriptor_oracle_retire(c);
    CHECK(!dsp54_descriptor_oracle_active(c));
    CHECK(dsp54_bridge_rf_produce_window(&mach.cobba_rf, 586u, 32u,
              DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE) ==
          DSP54_RF_PRODUCER_PHYSICAL);
    CHECK(mad2_dsp_c54x.snapshot_size(c) > 0u);
    CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, snap_size) == 0);

done:
    if (saved_stderr >= 0) {
        (void)dup2(saved_stderr, STDERR_FILENO);
        close(saved_stderr);
    }
    if (trace) {
        fflush(trace);
        rewind(trace);
        trace_len = fread(trace_text, 1u, sizeof trace_text - 1u, trace);
        trace_text[trace_len] = '\0';
        if (failures && trace_len != 0u) {
            fputs("descriptor-oracle child captured stderr:\n", stderr);
            fwrite(trace_text, 1u, trace_len, stderr);
            if (trace_text[trace_len - 1u] != '\n')
                fputc('\n', stderr);
        }
    }
    if (program_file)
        fclose(program_file);
    if (trace)
        fclose(trace);
    if (c && dsp54_descriptor_oracle_active(c))
        dsp54_descriptor_oracle_retire(c);
    if (m && m->dsp_backend)
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    free(snapshot);
    free(program);
    if (failures)
        _exit(EXIT_FAILURE);
    _exit(EXIT_SUCCESS);
}

static void descriptor_oracle_malformed_manifest_exec_child(void)
{
    char fixture_dir[1024], fixture_raw[1100], fixture_manifest[1100];
    uint8_t *program = NULL;
    FILE *f = NULL;
    long size;
    if (!make_oracle_fixture(fixture_dir, sizeof fixture_dir,
                             fixture_raw, sizeof fixture_raw,
                             fixture_manifest, sizeof fixture_manifest, 1, 32u))
        _exit(2);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE", fixture_raw, 1);
    setenv("DSP54_ROM6_DESCRIPTOR_ORACLE_MANIFEST", fixture_manifest, 1);
    f = fopen("firmware/dsp/rom6/program.be16", "rb");
    if (!f || fseek(f, 0, SEEK_END) != 0)
        _exit(2);
    size = ftell(f);
    if (size <= 0 || fseek(f, 0, SEEK_SET) != 0)
        _exit(2);
    program = (uint8_t *)malloc((size_t)size);
    if (!program || fread(program, 1u, (size_t)size, f) != (size_t)size)
        _exit(2);
    (void)dsp54_descriptor_oracle_host_fixture(program, (size_t)size);
    _exit(0); /* Malformed digest/count concatenation must be rejected. */
}

static void test_descriptor_oracle_malformed_manifest_child(void)
{
    pid_t pid;
    int status = 0;
    int report_pipe[2] = { -1, -1 };
    char report[512] = { 0 };
    ssize_t report_len;

    CHECK(pipe(report_pipe) == 0);
    if (report_pipe[0] < 0 || report_pipe[1] < 0)
        return;
    pid = fork();
    CHECK(pid >= 0);
    if (pid < 0) {
        close(report_pipe[0]);
        close(report_pipe[1]);
        return;
    }
    if (pid == 0) {
        close(report_pipe[0]);
        if (dup2(report_pipe[1], STDERR_FILENO) < 0)
            _exit(2);
        close(report_pipe[1]);
        execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
              "--descriptor-oracle-malformed-child", (char *)NULL);
        _exit(127);
    }
    close(report_pipe[1]);
    report_len = read(report_pipe[0], report, sizeof report - 1u);
    close(report_pipe[0]);
    if (report_len > 0)
        report[report_len] = '\0';
    if (waitpid(pid, &status, 0) != pid) {
        CHECK(0);
        return;
    }
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_FAILURE);
    CHECK(strstr(report, "error=invalid-manifest") != NULL);
}

static void run_descriptor_oracle_runtime_child(unsigned windows,
    DescriptorOracleTestTarget target, int stop_mode)
{
    pid_t pid;
    int status = 0;
    if (stop_mode == 0) {
        pid = fork();
        CHECK(pid >= 0);
        if (pid < 0)
            return;
        if (pid == 0) {
            char windows_arg[16], target_arg[16];
            snprintf(windows_arg, sizeof windows_arg, "%u", windows);
            snprintf(target_arg, sizeof target_arg, "%u", (unsigned)target);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--descriptor-oracle-child", windows_arg, target_arg, "0",
                  (char *)NULL);
            _exit(127);
        }
        if (waitpid(pid, &status, 0) != pid) {
            CHECK(0);
            return;
        }
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
    } else {
        int report_pipe[2] = { -1, -1 };
        char report[8192] = { 0 };
        size_t report_len = 0u;
        ssize_t nread;
        CHECK(pipe(report_pipe) == 0);
        if (report_pipe[0] < 0 || report_pipe[1] < 0)
            return;
        pid = fork();
        CHECK(pid >= 0);
        if (pid < 0) {
            close(report_pipe[0]);
            close(report_pipe[1]);
            return;
        }
        if (pid == 0) {
            close(report_pipe[0]);
            if (dup2(report_pipe[1], STDERR_FILENO) < 0)
                _exit(2);
            close(report_pipe[1]);
            char windows_arg[16], target_arg[16], stop_arg[16];
            snprintf(windows_arg, sizeof windows_arg, "%u", windows);
            snprintf(target_arg, sizeof target_arg, "%u", (unsigned)target);
            snprintf(stop_arg, sizeof stop_arg, "%d", stop_mode);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--descriptor-oracle-child", windows_arg, target_arg,
                  stop_arg, (char *)NULL);
            _exit(127);
        }
        close(report_pipe[1]);
        while (report_len + 1u < sizeof report &&
               (nread = read(report_pipe[0], report + report_len,
                             sizeof report - report_len - 1u)) > 0)
            report_len += (size_t)nread;
        close(report_pipe[0]);
        report[report_len] = '\0';
        if (waitpid(pid, &status, 0) != pid) {
            CHECK(0);
            return;
        }
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_FAILURE);
        CHECK(strstr(report, "DESCRIPTOR-ORACLE UNFAITHFULL state=5") != NULL);
        if (stop_mode == 1) {
            CHECK(strstr(report, "cursor=64 admission=1") != NULL);
            CHECK(strstr(report,
                  "O3B-QUEUE count=32 provider=1 window=2 offset=32 generation=2") != NULL);
        } else if (stop_mode == 2) {
            CHECK(strstr(report, "cursor=96 admission=1") != NULL);
            CHECK(strstr(report,
                  "O3B-QUEUE count=32 provider=1 window=3 offset=64 generation=4") != NULL);
        } else if (stop_mode == 3) {
            CHECK(strstr(report, "cursor=64 admission=2") != NULL);
            CHECK(strstr(report,
                  "O3B-QUEUE count=32 provider=0 window=0 offset=0 generation=3") != NULL);
        } else {
            CHECK(stop_mode == 4);
            CHECK(strstr(report, "cursor=32 admission=1") != NULL);
            CHECK(strstr(report,
                  "O3B-QUEUE count=31 provider=1 window=1 offset=1 generation=1") != NULL);
        }
    }
}

static void test_descriptor_oracle_runtime(void)
{
    run_descriptor_oracle_runtime_child(1u, DESCRIPTOR_ORACLE_TARGET_DEFAULT, 0);
    run_descriptor_oracle_runtime_child(2u, DESCRIPTOR_ORACLE_TARGET_DEFAULT, 0);
    run_descriptor_oracle_runtime_child(2u, DESCRIPTOR_ORACLE_TARGET_KIND9, 0);
    run_descriptor_oracle_runtime_child(2u, DESCRIPTOR_ORACLE_TARGET_KIND9, 1);
    run_descriptor_oracle_runtime_child(8u, DESCRIPTOR_ORACLE_TARGET_KIND9, 0);
    run_descriptor_oracle_runtime_child(8u, DESCRIPTOR_ORACLE_TARGET_KIND9, 2);
    run_descriptor_oracle_runtime_child(8u, DESCRIPTOR_ORACLE_TARGET_KIND9, 3);
    run_descriptor_oracle_runtime_child(1u, DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT, 0);
    run_descriptor_oracle_runtime_child(1u, DESCRIPTOR_ORACLE_TARGET_KINDC_UPLOADED, 0);
    run_descriptor_oracle_runtime_child(1u, DESCRIPTOR_ORACLE_TARGET_KINDC_RESIDENT, 4);
    test_descriptor_oracle_malformed_manifest_child();
}


int dsp54_bridge_descriptor_oracle_contract_tests(void)
{
    test_descriptor_oracle_runtime();
    return failures;
}

int dsp54_bridge_descriptor_oracle_child_dispatch(int argc, char **argv)
{
    if (argc == 5 && !strcmp(argv[1], "--descriptor-oracle-child")) {
        unsigned windows = (unsigned)strtoul(argv[2], NULL, 0);
        DescriptorOracleTestTarget target =
            (DescriptorOracleTestTarget)strtoul(argv[3], NULL, 0);
        int stop_mode = (int)strtol(argv[4], NULL, 0);
        test_descriptor_oracle_runtime_child(windows, target, stop_mode);
        return EXIT_FAILURE;
    }
    if (argc == 2 &&
        !strcmp(argv[1], "--descriptor-oracle-malformed-child")) {
        descriptor_oracle_malformed_manifest_exec_child();
        return EXIT_FAILURE;
    }
    return -1;
}
