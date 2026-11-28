#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static void test_rom6_request_source_rejection(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    Dsp54MachineStamp now = { 48000u, 4000u };
    unsigned before;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    dsp54_bridge_requests_init(&c->requests);

    dsp54_rf_edge_fault_test_termination(1, 1);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0008u) == 0u);
    CHECK(c->requests.pending == 0x0008u);

    /* An unsupported source faults before mutating any supported pending
     * source; mixed masks are rejected atomically rather than partially set. */
    before = dsp54_rf_edge_fault_test_termination_count();
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0020u) == 0x0008u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before + 1u);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0022u) == 0x0008u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before + 2u);

    /* A supported request still asserts after the rejected attempts. */
    CHECK(dsp54_bridge_requests_ack(c, 0x0008u) == 0x0008u);
    CHECK(c->requests.pending == 0u);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0002u) == 0u);
    CHECK(c->requests.pending == 0x0002u);

    dsp54_rf_edge_fault_test_termination(0, 1);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void test_unknown_pa2_guest_read_fatal(Dsp54BridgeCtx *ctx)
{
    int diag_pipe[2], sentinel_pipe[2];
    pid_t child;
    int status = 0;
    struct rlimit no_core = { 0, 0 };
    char log[1024];
    size_t used = 0u;
    char sentinel;
    ssize_t nread;

    if (pipe(diag_pipe) != 0) {
        CHECK(0 && "PA2 fatal diagnostic pipe");
        return;
    }
    if (pipe(sentinel_pipe) != 0) {
        close(diag_pipe[0]);
        close(diag_pipe[1]);
        CHECK(0 && "PA2 fatal sentinel pipe");
        return;
    }
    child = fork();
    CHECK(child >= 0);
    if (child < 0)
        return;
    if (child == 0) {
        close(diag_pipe[0]);
        close(sentinel_pipe[0]);
        if (setrlimit(RLIMIT_CORE, &no_core) != 0 ||
            dup2(diag_pipe[1], STDERR_FILENO) < 0)
            _exit(90);
        close(diag_pipe[1]);
        dsp54_rf_edge_fault_test_termination(1, 1);
        (void)c54x_port_read(ctx, 0x02u);
        if (write(sentinel_pipe[1], "R", 1u) != 1)
            _exit(91);
        _exit(99);
    }

    close(diag_pipe[1]);
    close(sentinel_pipe[1]);
    memset(log, 0, sizeof log);
    while (used + 1u < sizeof log &&
           (nread = read(diag_pipe[0], log + used,
                         sizeof log - used - 1u)) > 0)
        used += (size_t)nread;
    close(diag_pipe[0]);
    CHECK(waitpid(child, &status, 0) == child);
    nread = read(sentinel_pipe[0], &sentinel, 1u);
    close(sentinel_pipe[0]);
    CHECK(nread == 0); /* guest read never returned to its caller */
    CHECK(WIFEXITED(status));
    if (WIFEXITED(status))
        CHECK(WEXITSTATUS(status) == EXIT_FAILURE);
    CHECK(strstr(log,
          "CTSI-REQUEST-FAULT reason=pa2-mask-uninitialized") != NULL);
    CHECK(strstr(log, "pending=0008 source=0000") != NULL);
}

static void test_rom6_request_bridge_paths(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    Dsp54BridgeCtx other = {0};
    Dsp54MachineStamp now;
    Dsp54HotEnv saved_hot_env = g_hot_env;
    unsigned before;
    DspFiqAckEvent ack_event = { 0x02u, 0x00u };

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    /* First real MCU bus write: generic C54x write dispatch binds the
     * catalog-selected image before the post-write IO_FIQ_ACT callback. */
    CHECK(c->dsp == NULL);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    dsp54_bridge_requests_init(&c->requests);
    dsp54_rf_edge_fault_test_termination(1, 1);
    before = dsp54_rf_edge_fault_test_termination_count();
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0002u);
    CHECK(c->dsp != NULL);
    CHECK(c->selected_image_protocol_valid == 1u);
    CHECK(c->selected_image_protocol == (uint8_t)DSP54_RF_PROTOCOL_ROM6);
    CHECK(c->requests.pending == 0x0002u);
    CHECK(c->requests.mask_valid == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(c->dsp != NULL);
    if (!c->dsp) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    /* The first cold strobe is retained through DSP hold. CMDLEVEL is inert
     * while held; after release its first unknown-mask sample is possible. */
    mad2_write(&mach, 0u, 0x00020002u, 2, 0x0000u);
    CHECK(c->requests.pending == 0x0002u);
    CHECK(c->requests.mask_valid == 0u);
    cmdlevel_eval(mach.mad2.dsp_steps);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->requests.pending == 0x0002u);
    mad2_write(&mach, 0u, 0x00020002u, 2, 0x0001u);
    c->tick_svc = machine_dsp_tick_services(&mach);
    dsp54_bridge_activate_ctx(c);
    before = dsp54_rf_edge_fault_test_termination_count();
    cmdlevel_eval(mach.mad2.dsp_steps);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->requests.pending == 0x0002u);
    CHECK(c->requests.mask_valid == 0u);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
    c54x_port_write(c, 0x02u, 0xFFFFu);
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0u);
    CHECK(c->requests.mask_valid == 1u);
    dsp54_rf_edge_fault_test_termination(0, 1);

    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    c->dsp_run = 1;
    c->slottimer_knob = 1;
    dsp54_bridge_activate_ctx(c);
    dsp54_bridge_requests_init(&c->requests);
    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x840Au);
    dsp54_hpi_write(c->dsp, 0x000100AAu, 0xA55Au);

    /* A pending request before PA2 initialization remains a possible line
     * edge. Sampling it is safe; a guest PORT read of unknown PA2 is still a
     * contract fault because the read requires a concrete value. */
    now = dsp54_machine_stamp(&mach.mad2);
    before = dsp54_rf_edge_fault_test_termination_count();
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0008u) == 0u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    before = dsp54_rf_edge_fault_test_termination_count();
    cmdlevel_eval(now.dsp_steps);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->cmdlevel_state == 0);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
    {
        Dsp54Status status;
        dsp54_status(c->dsp, &status);
        CHECK((status.ifr_known & (1u << 1)) == 0u);
    }
    test_unknown_pa2_guest_read_fatal(c);
    CHECK(c->requests.mask_valid == 0u);
    CHECK(c->requests.pending == 0x0008u);

    /* Regression for the ROM6 timer's old aggregate-line repulse shortcut.
     * Reach a held HIGH line after unknown IFR2, then fire the actual counter
     * expiry twice. Repeated compare delivery must preserve both uncertainty
     * and a non-resident PMST; after real W1C, another expiry must not relatch. */
    {
        static const uint8_t pmst_store[] = { 0x77u, 0x1Du, 0x05u, 0x98u };
        Dsp54Status status;
        CobbaRfState *rf = c->tick_svc.radio.rf;
        uint64_t first_due = 0u;
        uint64_t fires_before;
        uint64_t edges_before;

        dsp54_load_block(c->dsp, 0x3000u, pmst_store,
                         sizeof pmst_store);
        dsp54_set_pc(c->dsp, 0x3000u);
        CHECK(dsp54_step(c->dsp, 1) == 1);
        dsp54_status(c->dsp, &status);
        CHECK(status.pmst == 0x0598u);
        CHECK(status.idle == 0);
        CHECK(status.st1 & 0x0800u);

        g_hot_env.init = 1;
        c->cmdlevel_knob = 1;
        c->slottimer_knob = 1;
        dsp54_bridge_activate_ctx(c);
        c54x_port_write(c, 0x02u, 0xFFF7u);
        CHECK(c->requests.pending == 0x0008u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
        dsp54_status(c->dsp, &status);
        CHECK((status.ifr_known & (1u << 1)) == 0u);
        CHECK(status.pmst == 0x0598u);
        edges_before = c->cmdlevel_edges;

        CHECK(rf != NULL);
        if (rf) {
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            CHECK(dsp54_bridge_rf_counter_write_top(
                      &c->rf_frame_counter, 4999u, 1200u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_bridge_rf_counter_write_load(
                      &c->rf_frame_counter, 0u, 1200u) ==
                  DSP54_RF_COUNTER_OK);
            dsp54_bridge_rf_counter_write_compare(&c->rf_frame_counter,
                                                  3800u);
            CHECK(dsp54_bridge_rf_counter_deadline(
                      &c->rf_frame_counter, 1200u,
                      DSP54_RF_COUNTER_INCLUDE_CURRENT,
                      &first_due) == DSP54_RF_COUNTER_OK);
            c->rf_frame_counter.compare_armed = 1u;
            c->slottimer_deadline = first_due;
            c->slottimer_qs = 5000u;
            fires_before = c->slottimer_fires;
            now.mono_cycles = first_due;
            now.dsp_steps = first_due;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before + 1u);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
            CHECK(c->cmdlevel_edges == edges_before);
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) == 0u);
            CHECK(status.pmst == 0x0598u);

            dsp54_interrupt_clear(c->dsp, 17) /* INT1: bench-pinned ROM6 route */;
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) != 0u);
            CHECK((status.ifr & (1u << 1)) == 0u);
            fires_before = c->slottimer_fires;
            now.mono_cycles = c->slottimer_deadline;
            now.dsp_steps = now.mono_cycles;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before + 1u);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
            CHECK(c->cmdlevel_edges == edges_before);
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) != 0u);
            CHECK((status.ifr & (1u << 1)) == 0u);
            CHECK(status.pmst == 0x0598u);
        }
    }

    /* Drive the selected-ROM6 release through real counter/codec ports. A
     * complete buffer must survive nonmatching expiry and unsupported image
     * identity, then retire once at the matching counter deadline. */
    {
        static const uint16_t words[15] = {
            0xB9FFu, 0xFA4Bu, 0x33FDu, 0x0AB3u, 0x7078u,
            0x1E27u, 0x4DE3u, 0x03C4u, 0xFFFEu, 0x1FFFu,
            0xFFFFu, 0x1FFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu,
        };
        CobbaRfState *rf = c->tick_svc.radio.rf;
        uint64_t due, fires_before;

        CHECK(rf != NULL);
        if (rf) {
            timed_output_test_clock(c, 120000u);
            c54x_port_write(c, 0x0Eu, 4999u);
            c54x_port_write(c, 0x0Du, 0u);
            c54x_port_write(c, 0x0Fu, 0x01F4u);
            c54x_port_write(c, 0x0Fu, 0x03E8u);
            c54x_port_write(c, 0x0Fu, 0x0604u);
            c54x_port_write(c, 0x0Fu, 0x09C4u);
            CHECK(c->rf_frame_counter.compare_armed != 0u);
            CHECK(c->rf_frame_counter.compare == 0x09C4u);
            CHECK(c->ctsi_port0f_active_value == 0x09C4u);
            c54x_port_write(c, 0x21u, 0x0A00u);
            for (unsigned i = 0u; i < 15u; ++i)
                c54x_port_write(c, 0x27u, words[i]);
            c54x_port_write(c, 0x21u, 0x0600u);
            CHECK(c->p27_tx.active == 2u && c->p27_tx_request_valid == 1u);
            CHECK(c->p27_tx_request_cycle == 120000u);
            CHECK(!memcmp(c->p27_tx.words, words, sizeof words));

            c54x_port_write(c, 0x0Fu, 0x0BB8u);
            due = c->slottimer_deadline;
            CHECK(due > 120000u);
            fires_before = c->slottimer_fires;
            now.mono_cycles = due - 1u;
            now.dsp_steps = due - 1u;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before && c->p27_tx.active == 2u);
            now.mono_cycles = now.dsp_steps = due;
            c->selected_image_protocol_valid = 0u;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before && c->p27_tx.active == 2u);
            c->selected_image_protocol_valid = 1u;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before + 1u);
            CHECK(c->p27_tx.active == 2u && c->p27_tx_request_valid == 1u);
            CHECK(c->requests.pending & 0x0008u);

            timed_output_test_clock(c, due + 12u);
            c54x_port_write(c, 0x0Fu, 0x09C4u);
            due = c->slottimer_deadline;
            fires_before = c->slottimer_fires;
            now.mono_cycles = now.dsp_steps = due;
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before + 1u);
            CHECK(c->p27_tx.active == 0u && !c->p27_tx_request_valid);
            CHECK(c->p27_tx_request_cycle == 0u);
            CHECK(!memcmp(c->p27_tx.words, words, sizeof words));
            CHECK(c->rf_frame_counter.compare_armed != 0u);
            CHECK(c->slottimer_deadline > due);
            dsp54_ctsi_test_service_slottimer(now, rf);
            CHECK(c->slottimer_fires == fires_before + 1u);
            CHECK(c->p27_tx.active == 0u);
        }
    }

    /* PA2 has no guessed reset value: a firmware PORTW establishes the mask.
     * A fully masked pending timer request remains latched, with CMDLEVEL low. */
    c54x_port_write(c, 0x02u, 0xFFFFu);
    CHECK(c->requests.mask_valid == 1u);
    CHECK(c->requests.mask == 0xFFFFu);
    CHECK(c54x_port_read(c, 0x02u) == 0xFFFFu);
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);
    cmdlevel_eval(now.dsp_steps);
    CHECK(c->cmdlevel_state == 0);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Exercise the production MCU HPI wrapper with the timer knob enabled.
     * The prior API payload has bit 3 set, but the new arbitrary payload must
     * not inherit it or mutate the independent request latch. */
    dsp54_mcu_hpi_write(0x000100A8u, 0x8402u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);

    /* Unmask the request through the real PA2 port path. */
    c54x_port_write(c, 0x02u, 0xFFF5u);
    CHECK(c->requests.mask == 0xFFF5u);
    CHECK(c54x_port_read(c, 0x02u) == 0xFFF5u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Peripheral status, comparator, and DSP ACK use the independent latch;
     * the arbitrary API payload (including bit 3) stays byte-for-byte. */
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    cmdlevel_eval(now.dsp_steps);
    CHECK(c->cmdlevel_state == 1);
    c54x_port_write(c, 0x01u, 0x001Cu);
    CHECK(c->requests.pending == 0u);
    CHECK(c->cmdlevel_state == 0);
    CHECK(c54x_port_read(c, 0x01u) == 0u);

    /* Reciprocal-latch experiment. Even with no pending request or FIQ1 bit,
     * a DSP PA1 bit1 write raises FIQ1 (bootstrap/strobe candidate). The MCU
     * W1C write then posts request bit1, including when FIQ1 was already clear. */
    mach.mad2.fiq_pending &= (uint8_t)~0x02u;
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    mach.mad2.fiq_mask |= 0x02u;
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) != 0u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0002u);
    CHECK(c->requests.pending == 0x0002u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0002u);
    CHECK(c->requests.pending == 0x0002u); /* repeated strobe coalesces */
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) != 0u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0002u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(c->requests.pending == 0x0002u);

    /* An activated but non-current bridge can retain its own peripheral
     * request without driving the active context's CMDLEVEL comparator. */
    dsp54_bridge_requests_ack(c, 0x0002u);
    cmdlevel_eval(now.dsp_steps);
    dsp54_bridge_requests_init(&other.requests);
    other.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    other.selected_image_protocol_valid = 1u;
    dsp54_bridge_activate_ctx(&other);
    dsp54_bridge_requests_mcu_fiq_ack(c, now, &ack_event);
    CHECK(c->requests.pending == 0x0002u);
    CHECK(other.requests.pending == 0u);
    dsp54_bridge_activate_ctx(c);
    dsp54_bridge_requests_ack(c, 0x0002u);
    cmdlevel_eval(now.dsp_steps);

    dsp54_mcu_hpi_write(0x000100A8u, 0x840Au);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x840Au);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    cmdlevel_eval(now.dsp_steps);
    CHECK(c->cmdlevel_state == 0);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x840Au);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Cursor movement alone is not a ROM6 request or FIQ1 source. Exercise
     * the ordinary command-level evaluation and tick sampling around an empty
     * baseline, an MCU tail advance, then a DSP head advance. */
    {
        DspTickServices cursor_svc = machine_dsp_tick_services(&mach);
        c->tick_svc = cursor_svc;
        dsp54_bridge_activate_ctx(c);
        mach.mad2.fiq_pending &= (uint8_t)~0x02u;
        /* The API cell is ordinary payload. A cursor-only store must not
         * set its bit1 behind the firmware's back either. */
        dsp54_hpi_write(c->dsp, 0x000100A8u, 0x8408u);
        dsp54_mcu_hpi_write(0x000100A4u, 0x0010u);
        dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0010u);
        cmdlevel_eval(mach.mad2.dsp_steps);
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);

        dsp54_mcu_hpi_write(0x000100A4u, 0x0014u);
        cmdlevel_eval(mach.mad2.dsp_steps);
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);

        dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0014u);
        cmdlevel_eval(mach.mad2.dsp_steps);
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);
    }

    dsp54_rf_edge_fault_test_termination(0, 1);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    g_hot_env = saved_hot_env;
}

/* ---- ROM6 unknown-mask concrete oracle ---------------------------------
 *
 * Keep this oracle independent of the bridge representation.  It enumerates
 * the four concrete reset masks for the two owned sources, retaining pending
 * state, the previously sampled aggregate line, and the CPU IFR2 latch.  The
 * production sampler can then be checked against the join of these concrete
 * outcomes without making an unknown reset mask look like a guessed value.
 */
#define ORACLE_ROM6_SOURCE_FIQ1 0x0002u
#define ORACLE_ROM6_SOURCE_TIMER 0x0008u
#define ORACLE_ROM6_SOURCE_MASK \
    (ORACLE_ROM6_SOURCE_FIQ1 | ORACLE_ROM6_SOURCE_TIMER)

typedef struct Rom6RequestOracleState {
    uint16_t mask;
    uint16_t pending;
    uint8_t mask_valid;
    uint8_t line_prev;
    uint8_t ifr2;
} Rom6RequestOracleState;

typedef enum Rom6RequestOracleEdge {
    ORACLE_EDGE_NONE = 0,
    ORACLE_EDGE_POSSIBLE,
    ORACLE_EDGE_DEFINITE
} Rom6RequestOracleEdge;

static void oracle_make_unknown_masks(Rom6RequestOracleState state[4])
{
    static const uint16_t masks[4] = { 0x0000u, 0x0002u, 0x0008u, 0x000Au };
    size_t i;

    for (i = 0; i < 4u; i++) {
        memset(&state[i], 0, sizeof state[i]);
        state[i].mask = masks[i];
        state[i].mask_valid = 1u; /* each enumerated concrete state is known */
    }
}

static void oracle_write_pa2(Rom6RequestOracleState *state, uint16_t mask)
{
    state->mask = mask;
    state->mask_valid = 1u;
}

static void oracle_assert_source(Rom6RequestOracleState *state,
                                 uint16_t source_bits)
{
    state->pending |= (uint16_t)(source_bits & ORACLE_ROM6_SOURCE_MASK);
}

static void oracle_ack_source(Rom6RequestOracleState *state,
                              uint16_t source_bits)
{
    state->pending &= (uint16_t)~(source_bits & ORACLE_ROM6_SOURCE_MASK);
}

static Rom6RequestOracleEdge oracle_sample(
    Rom6RequestOracleState *state)
{
    uint8_t line = 0u;
    uint8_t edge;

    if (state->mask_valid)
        line = (uint8_t)((state->pending & ORACLE_ROM6_SOURCE_MASK &
                          (uint16_t)~state->mask) != 0u);
    edge = (uint8_t)(!state->line_prev && line);
    state->line_prev = line;
    if (edge)
        state->ifr2 = 1u;
    return edge ? ORACLE_EDGE_DEFINITE : ORACLE_EDGE_NONE;
}

static Rom6RequestOracleEdge oracle_join_sample(
    Rom6RequestOracleState *state, size_t count)
{
    size_t i;
    size_t edges = 0u;

    for (i = 0; i < count; i++)
        edges += oracle_sample(&state[i]) == ORACLE_EDGE_DEFINITE;
    if (edges == 0u)
        return ORACLE_EDGE_NONE;
    return edges == count ? ORACLE_EDGE_DEFINITE : ORACLE_EDGE_POSSIBLE;
}

static int oracle_ifr_known(const Rom6RequestOracleState *state,
                            size_t count, uint8_t *value)
{
    size_t i;

    if (!count || !value)
        return 0;
    *value = state[0].ifr2;
    for (i = 1u; i < count; i++)
        if (state[i].ifr2 != *value)
            return 0;
    return 1;
}

static void oracle_w1c_ifr2(Rom6RequestOracleState *state)
{
    state->ifr2 = 0u;
}

static void oracle_cpu_reset(Rom6RequestOracleState *state)
{
    /* CPU reset clears the CPU latch, but does not reset peripheral history. */
    state->ifr2 = 0u;
}

typedef struct Rom6IrqValidityPair {
    Rom6RequestOracleState concrete[4];
    Dsp54BridgeRequests requests;
    Dsp54 *dsp;
    uint16_t expected_pmst;
} Rom6IrqValidityPair;

static void rom6_irq_validity_compare(Rom6IrqValidityPair *pair)
{
    Dsp54Status status;
    uint8_t expected;
    size_t i;
    const uint16_t bit = 1u << 2; /* facade vector 18 -> IFR2 */

    dsp54_status(pair->dsp, &status);
    CHECK(status.pmst == pair->expected_pmst);
    if (status.ifr_known & bit) {
        for (i = 0; i < 4u; i++)
            CHECK(((status.ifr & bit) != 0u) ==
                  (pair->concrete[i].ifr2 != 0u));
        CHECK(oracle_ifr_known(pair->concrete, 4u, &expected));
        CHECK(((status.ifr & bit) != 0u) == (expected != 0u));
    }
}

static void rom6_irq_validity_expect(Rom6IrqValidityPair *pair, int value)
{
    Dsp54Status status;
    const uint16_t bit = 1u << 2;

    dsp54_status(pair->dsp, &status);
    CHECK((status.ifr_known & bit) != 0u);
    CHECK(((status.ifr & bit) != 0u) == (value != 0));
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_sample(Rom6IrqValidityPair *pair)
{
    Dsp54BridgeRequestEdge actual;
    Rom6RequestOracleEdge joined = oracle_join_sample(pair->concrete, 4u);
    Dsp54BridgeRequestsResult result =
        dsp54_bridge_requests_state_sample_line(&pair->requests,
                                                ORACLE_ROM6_SOURCE_MASK,
                                                &actual);

    CHECK(result == DSP54_BRIDGE_REQUESTS_OK);
    if (joined == ORACLE_EDGE_DEFINITE)
        CHECK(actual == DSP54_REQUEST_EDGE_DEFINITE);
    if (actual == DSP54_REQUEST_EDGE_DEFINITE)
        CHECK(joined == ORACLE_EDGE_DEFINITE);
    if (actual == DSP54_REQUEST_EDGE_POSSIBLE)
        dsp54_host_interrupt_evidence(pair->dsp, 18,
                                      C54X_IRQ_EDGE_POSSIBLE);
    else if (actual == DSP54_REQUEST_EDGE_DEFINITE)
        dsp54_host_interrupt_evidence(pair->dsp, 18,
                                      C54X_IRQ_EDGE_DEFINITE);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_assert(Rom6IrqValidityPair *pair,
                                     uint16_t bits)
{
    uint16_t previous;
    size_t i;

    CHECK(dsp54_bridge_requests_state_assert(&pair->requests, bits,
              &previous) == DSP54_BRIDGE_REQUESTS_OK);
    for (i = 0; i < 4u; i++)
        oracle_assert_source(&pair->concrete[i], bits);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_ack(Rom6IrqValidityPair *pair,
                                  uint16_t bits)
{
    size_t i;

    (void)dsp54_bridge_requests_state_ack(&pair->requests, bits);
    for (i = 0; i < 4u; i++)
        oracle_ack_source(&pair->concrete[i], bits);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_mask(Rom6IrqValidityPair *pair, uint16_t mask)
{
    size_t i;

    dsp54_bridge_requests_state_write_pa2(&pair->requests, mask);
    for (i = 0; i < 4u; i++)
        oracle_write_pa2(&pair->concrete[i], mask);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_w1c(Rom6IrqValidityPair *pair)
{
    size_t i;

    dsp54_interrupt_clear(pair->dsp, 18);
    for (i = 0; i < 4u; i++)
        oracle_w1c_ifr2(&pair->concrete[i]);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_cpu_reset(Rom6IrqValidityPair *pair)
{
    size_t i;

    dsp54_warm_reset(pair->dsp, 0xFF80u);
    pair->expected_pmst = 0xFFA8u;
    for (i = 0; i < 4u; i++)
        oracle_cpu_reset(&pair->concrete[i]);
    rom6_irq_validity_compare(pair);
}

static void test_rom6_request_concrete_oracle(void)
{
    Rom6IrqValidityPair pair;
    uint8_t image[(0x3002u) * 2u];

    memset(&pair, 0, sizeof pair);
    memset(image, 0, sizeof image);
    /* Guest STM #0x0598, PMST at 0x3000. The instruction sits beyond the
     * reset OVLY window, so fetch uses the real program image. */
    image[0x3000u * 2u] = 0x77u;
    image[0x3000u * 2u + 1u] = 0x1Du;
    image[0x3001u * 2u] = 0x05u;
    image[0x3001u * 2u + 1u] = 0x98u;
    oracle_make_unknown_masks(pair.concrete);
    dsp54_bridge_requests_init(&pair.requests);
    pair.dsp = dsp54_create(image, sizeof image);
    CHECK(pair.dsp != NULL);
    if (!pair.dsp)
        return;
    dsp54_set_pc(pair.dsp, 0x3000u);
    CHECK(dsp54_step(pair.dsp, 1) == 1);
    {
        Dsp54Status status;
        dsp54_status(pair.dsp, &status);
        CHECK(status.pmst == 0x0598u);
        CHECK(status.idle == 0);
        CHECK(status.st1 & 0x0800u); /* INTM remains set */
    }
    pair.expected_pmst = 0x0598u;
    rom6_irq_validity_expect(&pair, 0);

    /* All three systems start from a sampled low line and an awake CPU with
     * INTM set, so evidence changes typed IFR state without vectoring. */
    rom6_irq_validity_sample(&pair);
    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* post 2 */
    rom6_irq_validity_sample(&pair); /* repeated signature */
    rom6_irq_validity_w1c(&pair);    /* real facade W1C */
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair);

    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_TIMER);
    rom6_irq_validity_sample(&pair); /* post 8 while 2 is still pending */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* source 8 retains the asserted line */

    rom6_irq_validity_mask(&pair, 0xFFFFu);
    rom6_irq_validity_sample(&pair); /* known-low convergence */
    rom6_irq_validity_mask(&pair, 0xFFF7u);
    rom6_irq_validity_sample(&pair); /* known source-8 rising edge */
    rom6_irq_validity_expect(&pair, 1);
    rom6_irq_validity_w1c(&pair);
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair); /* W1C does not re-edge held-high line */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_TIMER);
    rom6_irq_validity_sample(&pair);

    rom6_irq_validity_mask(&pair, 0xFFF5u);
    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_FIQ1 |
                                    ORACLE_ROM6_SOURCE_TIMER);
    rom6_irq_validity_sample(&pair); /* known both-source edge */
    rom6_irq_validity_expect(&pair, 1);
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* 8 remains high; no synthetic edge */
    CHECK(pair.requests.pending == ORACLE_ROM6_SOURCE_TIMER);

    rom6_irq_validity_cpu_reset(&pair);
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair); /* CPU reset preserved peripheral history */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_TIMER);
    rom6_irq_validity_sample(&pair);
    dsp54_destroy(pair.dsp);
}

static Dsp54 *make_guest_pmst_fixture(void)
{
    static const uint8_t pmst_store[] = { 0x77u, 0x1Du, 0x05u, 0x98u };
    Dsp54 *dsp = dsp54_create(NULL, 0u);

    if (!dsp)
        return NULL;
    dsp54_load_block(dsp, 0x3000u, pmst_store, sizeof pmst_store);
    dsp54_set_pc(dsp, 0x3000u);
    if (dsp54_step(dsp, 1) != 1) {
        dsp54_destroy(dsp);
        return NULL;
    }
    return dsp;
}

static void test_rom6_native_interrupt_router(void)
{
    Dsp54BridgeCtx rom6 = {0};
    Dsp54BridgeCtx rom4 = {0};
    Dsp54 *rom6_dsp = make_guest_pmst_fixture();
    Dsp54 *rom4_dsp = make_guest_pmst_fixture();
    Dsp54 *legacy_dsp = make_guest_pmst_fixture();
    Dsp54 *nmi_dsp = make_guest_pmst_fixture();
    Dsp54Status status, legacy_status, before_nmi, after_nmi;

    CHECK(rom6_dsp && rom4_dsp && legacy_dsp && nmi_dsp);
    if (!rom6_dsp || !rom4_dsp || !legacy_dsp || !nmi_dsp)
        goto done;

    rom6.dsp = rom6_dsp;
    rom6.selected_image_protocol_valid = 1u;
    rom6.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    rom4.dsp = rom4_dsp;
    rom4.selected_image_protocol_valid = 1u;
    rom4.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;

    /* Both protocol adapters and the public host-input facade preserve
     * vector placement selected by the guest program. */
    dsp54_bridge_interrupt(&rom6, 18);
    dsp54_status(rom6_dsp, &status);
    CHECK(status.pmst == 0x0598u);
    CHECK((status.ifr_known & (1u << 2)) != 0u);
    CHECK((status.ifr & (1u << 2)) != 0u);

    dsp54_bridge_interrupt(&rom4, 18);
    dsp54_host_interrupt(legacy_dsp, 18);
    dsp54_status(rom4_dsp, &status);
    dsp54_status(legacy_dsp, &legacy_status);
    CHECK(status.pmst == legacy_status.pmst);
    CHECK(status.ifr == legacy_status.ifr);
    CHECK(status.ifr_known == legacy_status.ifr_known);
    CHECK(status.pmst == 0x0598u);

    /* A ROM6-routed native vec1 NMI bypasses INTM while retaining the exact
     * known/unknown IFR2 evidence established by the possible vec18 edge. */
    rom6.dsp = nmi_dsp;
    dsp54_host_interrupt_evidence(nmi_dsp, 18, C54X_IRQ_EDGE_POSSIBLE);
    dsp54_status(nmi_dsp, &before_nmi);
    CHECK((before_nmi.ifr_known & (1u << 2)) == 0u);
    CHECK(before_nmi.pmst == 0x0598u);
    dsp54_bridge_interrupt(&rom6, 1);
    dsp54_status(nmi_dsp, &after_nmi);
    CHECK(after_nmi.pmst == 0x0598u);
    CHECK(after_nmi.ifr == before_nmi.ifr);
    CHECK(after_nmi.ifr_known == before_nmi.ifr_known);
    CHECK(after_nmi.pc == 0x0584u);

done:
    dsp54_destroy(rom6_dsp);
    dsp54_destroy(rom4_dsp);
    dsp54_destroy(legacy_dsp);
    dsp54_destroy(nmi_dsp);
}

/* Exercise the production request sampler against the concrete mask cases
 * above.  The first empty sample establishes a LOW baseline; a later source
 * assertion is therefore definite only when the corresponding PA2 bit is
 * known to be unmasked.  Unknown mask history remains possible and repeated
 * identical signatures are idempotent. */
static void test_rom6_request_sampler_contract(void)
{
    static const uint16_t masks[] = { 0x0000u, 0x0002u, 0x0008u, 0x000Au };
    const uint16_t dispatch = 0x000Au;
    Dsp54BridgeRequests state;
    Dsp54BridgeRequestEdge edge;
    Dsp54BridgeRequestsResult result;
    uint16_t previous;
    size_t i;

    CHECK(dsp54_bridge_requests_state_sample_line(NULL, dispatch, &edge) ==
          DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT);
    CHECK(dsp54_bridge_requests_state_sample_line(&state, dispatch, NULL) ==
          DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT);

    for (i = 0u; i < sizeof masks / sizeof masks[0]; i++) {
        dsp54_bridge_requests_init(&state);
        dsp54_bridge_requests_state_write_pa2(&state, masks[i]);
        result = dsp54_bridge_requests_state_sample_line(
            &state, dispatch, &edge);
        CHECK(result == DSP54_BRIDGE_REQUESTS_OK);
        CHECK(edge == DSP54_REQUEST_EDGE_NONE);
        CHECK(state.line_sample_valid == 1u &&
              state.line == DSP54_REQUEST_LINE_LOW);
        CHECK(dsp54_bridge_requests_state_assert(
                  &state, 0x0002u, &previous) ==
              DSP54_BRIDGE_REQUESTS_OK);
        CHECK(previous == 0u);
        CHECK(dsp54_bridge_requests_state_sample_line(
                  &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
        if ((masks[i] & 0x0002u) == 0u) {
            CHECK(edge == DSP54_REQUEST_EDGE_DEFINITE);
            CHECK(state.line == DSP54_REQUEST_LINE_HIGH);
        } else {
            CHECK(edge == DSP54_REQUEST_EDGE_NONE);
            CHECK(state.line == DSP54_REQUEST_LINE_LOW);
        }
        CHECK(dsp54_bridge_requests_state_sample_line(
                  &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
        CHECK(edge == DSP54_REQUEST_EDGE_NONE);
    }

    /* No PA2 write means the pending edge is possible, then idempotent. */
    dsp54_bridge_requests_init(&state);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, 0x0002u, &previous) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_POSSIBLE &&
          state.line == DSP54_REQUEST_LINE_UNKNOWN);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE);

    /* A changed mask is still only possible while the prior line was
     * UNKNOWN; after a known-low sample, the same source is definite. */
    dsp54_bridge_requests_state_write_pa2(&state, 0xFFFDu);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_POSSIBLE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(&state, 0x0002u) == 0x0002u);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, 0x0002u, &previous) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_DEFINITE &&
          state.line == DSP54_REQUEST_LINE_HIGH);

    /* Source ACK changes only pending state; an unrelated source keeps the
     * line high until it too is acknowledged. */
    dsp54_bridge_requests_state_write_pa2(&state, 0xFFF5u);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, 0x0008u, &previous) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(&state, 0x0002u) == 0x000Au);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(&state, 0x0008u) == 0x0008u);
    CHECK(dsp54_bridge_requests_state_sample_line(
              &state, dispatch, &edge) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);
}

/* Clock one 32-word block through the production RX source and report the
 * last consumed word's provenance tag. Scan windows tag 'P'; live air tags
 * the scheduled burst letter. */

static void mailbox_history_sample(Dsp54BridgeCtx *ctx)
{
    dsp54_bridge_activate_ctx(ctx);
    cmdlevel_eval(ctx->tick_svc.clock.dsp_steps);
}

static void test_legacy_mailbox_notification_lifecycle(const ModelProfile *model)
{
    Dct3Machine first, second;
    Dsp54BridgeCtx *a, *b;
    DspHostServices services;
    uint8_t *snapshot = NULL;
    size_t size;

    setenv("DSP54_COSIM", "1", 1);
    dsp54_test_use_local_snapshot_stage();
    machine_init(&first, model);
    mad2_dsp_c54x_ensure_init(&first.mad2);
    machine_init(&second, model);
    mad2_dsp_c54x_ensure_init(&second.mad2);
    a = first.mad2.dsp_backend;
    b = second.mad2.dsp_backend;
    CHECK(a && a->dsp && b && b->dsp);
    if (!a || !a->dsp || !b || !b->dsp)
        goto done;
    a->dsp_run = b->dsp_run = 1;
    a->cmdlevel_knob = b->cmdlevel_knob = 1;
    a->tick_svc = machine_dsp_tick_services(&first);
    b->tick_svc = machine_dsp_tick_services(&second);

    /* Distinct initial ring contents establish each machine's baseline. */
    dsp54_bridge_activate_ctx(a);
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0010u);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    dsp54_bridge_activate_ctx(b);
    dsp54_hpi_write(b->dsp, 0x000100A4u, 0x0030u);
    c54x_port_write(b, 0x01u, 0x0002u);
    mailbox_history_sample(b);
    CHECK(!(c54x_port_read(b, 0x01u) & 0x0002u));
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));

    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0014u);
    mailbox_history_sample(a);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    dsp54_hpi_write(a->dsp, a->sem.port1_addr, 0x9623u);
    dsp54_bridge_requests_assert(a, (Dsp54MachineStamp){0}, 0x0008u);
    c54x_port_write(a, 0x02u, 0xFFFFu);
    services = machine_dsp_services(&first);
    size = mad2_dsp_c54x.snapshot_size(a);
    CHECK(size > 0u);
    snapshot = size ? malloc(size) : NULL;
    CHECK(snapshot != NULL);
    if (!snapshot)
        goto done;
    CHECK(mad2_dsp_c54x.snapshot_save(a, snapshot, size) == 0);
    c54x_port_write(a, 0x01u, 0x0008u);
    dsp54_hpi_write(a->dsp, a->sem.port1_addr, 0x1234u);

    /* Work after the save cannot manufacture a post after loading it. */
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0018u);
    mailbox_history_sample(a);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    uint32_t current_version, old_version = 45u;
    memcpy(&current_version, snapshot + 8, sizeof current_version);
    CHECK(current_version == 46u);
    memcpy(snapshot + 8, &old_version, sizeof old_version);
    CHECK(mad2_dsp_c54x.snapshot_load(a, snapshot, size, &services) != 0);
    CHECK(dsp54_hpi_read(a->dsp, a->sem.port1_addr) == 0x1234u);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    memcpy(snapshot + 8, &current_version, sizeof current_version);
    CHECK(mad2_dsp_c54x.snapshot_load(a, snapshot, size, &services) == 0);
    CHECK(c54x_port_read(a, 0x01u) == 0x0008u);
    CHECK(dsp54_hpi_read(a->dsp, a->sem.port1_addr) == 0x9623u);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0018u);
    mailbox_history_sample(a);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);

    /* Reset retains API RAM but starts a new notification baseline. */
    c54x_port_write(a, 0x01u, 0x0002u);
    DspTickServices ticks = machine_dsp_tick_services(&first);
    c54x_backend_warm_reset(a, &ticks, (Dsp54MachineStamp){0}, 0xFF80u);
    a->dsp_run = 1;
    mailbox_history_sample(b);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));

done:
    free(snapshot);
    mad2_dsp_backend_destroy(&first.mad2, mad2_active_dsp(&first.mad2));
    mad2_dsp_backend_destroy(&second.mad2, mad2_active_dsp(&second.mad2));
}

int dsp54_bridge_rom6_request_contract_tests(void)
{
    test_legacy_mailbox_notification_lifecycle(&model_5110);
    test_rom6_request_source_rejection();
    test_rom6_request_bridge_paths();
    test_rom6_request_concrete_oracle();
    test_rom6_native_interrupt_router();
    test_rom6_request_sampler_contract();
    return failures;
}
