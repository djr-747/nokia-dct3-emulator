#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

void timed_output_test_clock(Dsp54BridgeCtx *c, uint64_t rtc_mono)
{
    c->tick_svc.clock.rtc_mono = rtc_mono;
    c->tick_svc.clock.dsp_steps = rtc_mono;
}

/* Producer-path tests need a real selected receiver. Deliver the same public
 * ROM6 config/PLL word families used by the bridge, without arming a physical
 * producer or bypassing its receiver guard. */
int test_deliver_rom6_receiver(Dsp54BridgeCtx *c)
{
    Dsp54Rom6SynthResult result;
    c54x_port_write(c, 0x0Cu, 0x0030u);
    if (dsp54_rf_synth_timed_output_apply(c, 0x0100u, 0x0C22u, 0x4A80u,
                                         &result) != 1)
        return 0;
    if (dsp54_rf_synth_timed_output_apply(c, 0x0100u, 0x48C8u, 0x4400u,
                                         &result) != 1)
        return 0;
    DspRadioReceiver rx;
    return result.status == DSP54_ROM6_SYNTH_RESOLVED && result.channel == 1u &&
           dsp_radio_read_receiver(&c->tick_svc.radio, &rx) && rx.channel == 1u;
}

/* Deliver one complete ROM6 word pair only at its real P04 compare. This
 * keeps no-match integration assertions on the guest-visible transport path. */
static int test_deliver_rom6_tuple_p04(Dsp54BridgeCtx *c, uint16_t lo,
                                       uint16_t hi, uint64_t now)
{
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    dsp54_bridge_timed_output_init(&c->timed_output);
    if (dsp54_bridge_rf_counter_write_top(&c->rf_frame_counter, 7u, now) !=
            DSP54_RF_COUNTER_OK ||
        dsp54_bridge_rf_counter_write_load(&c->rf_frame_counter, 0u, now) !=
            DSP54_RF_COUNTER_OK)
        return 0;
    timed_output_test_clock(c, now);
    c54x_port_write(c, 0x0Eu, 7u);
    c54x_port_write(c, 0x0Du, 0u);
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x31u, lo);
    c54x_port_write(c, 0x32u, hi);
    c54x_port_write(c, 0x04u, 3u);
    if (!c->timed_output.pending)
        return 0;
    timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
    c54x_port_write(c, 0x31u, lo); /* services the due P04 before staging */
    return c->timed_output.pending == 0u;
}

static void rom6_unresolved_p27_child(int unknown_gain)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    if (!c)
        _exit(2);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    if (!c->dsp)
        _exit(2);
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    dsp54_bridge_activate_ctx(c);
    rf = bridge_test_radio(c);
    if (!rf)
        _exit(2);

    /* Exercise malformed commands on a live digitiser. */
    c54x_port_write(c, 0x0Cu, 0x0030u);
    if (unknown_gain) {
        if (!test_deliver_rom6_tuple_p04(c, 0x48C8u, 0x4400u, 1200u) ||
            !test_deliver_rom6_tuple_p04(c, 0x0C22u, 0x4A80u, 1250u) ||
            !test_deliver_rom6_tuple_p04(c, 0x1234u, 0x4680u, 1300u))
            _exit(2);
        if (!c->sem.synth.rom6.gain_present ||
            c->sem.synth.rom6.gain_valid ||
            c->sem.synth.rom6.status != DSP54_ROM6_SYNTH_UNKNOWN_GAIN ||
            rf->handset.synth_arfcn != 1u)
            _exit(2);
    } else {
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        dsp54_bridge_timed_output_init(&c->timed_output);
        if (dsp54_bridge_rf_counter_write_top(
                &c->rf_frame_counter, 7u, 1200u) != DSP54_RF_COUNTER_OK ||
            dsp54_bridge_rf_counter_write_load(
                &c->rf_frame_counter, 0u, 1200u) != DSP54_RF_COUNTER_OK)
            _exit(2);
        timed_output_test_clock(c, 1200u);
        c54x_port_write(c, 0x30u, 0x0100u);
        c54x_port_write(c, 0x31u, 0x1422u);
        c54x_port_write(c, 0x32u, 0x4A80u);
        c54x_port_write(c, 0x04u, 3u);
        timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
        c54x_port_write(c, 0x31u, 0x1422u);
        if (c->sem.synth.rom6.rx_path != DSP54_ROM6_RX_UNKNOWN ||
            rf->handset.synth_arfcn != COBBA_RF_ARFCN_UNTUNED)
            _exit(2);
    }
    c54x_port_write(c, 0x03u, 0x0105u);
    if (!rf->handset.rx_enabled || rf->handset.fifo_clocked)
        _exit(2);

    /* A fresh physical P27 request with no valid delivered receiver state
     * must terminate before direct sampling or a BTS/last-channel fallback. */
    dsp54_rf_edge_fault_test_termination(0, 1);
    (void)c54x_port_read(c, 0x27u);
    _exit(99);
}

static void expect_rom6_unresolved_p27_is_terminal(int unknown_gain)
{
    int pipefd[2] = { -1, -1 };
    char output[16384];
    char chunk[1024];
    size_t used = 0u;
    ssize_t got;
    pid_t child;
    int status = 0;

    CHECK(pipe(pipefd) == 0);
    if (pipefd[0] < 0 || pipefd[1] < 0)
        return;
    child = fork();
    CHECK(child >= 0);
    if (child == 0) {
        close(pipefd[0]);
        if (dup2(pipefd[1], STDERR_FILENO) < 0)
            _exit(2);
        close(pipefd[1]);
        rom6_unresolved_p27_child(unknown_gain);
    }
    close(pipefd[1]);
    if (child < 0) {
        close(pipefd[0]);
        return;
    }
    while ((got = read(pipefd[0], chunk, sizeof chunk)) > 0) {
        size_t chunk_size = (size_t)got;
        size_t keep = sizeof output - 1u;

        if (used + chunk_size > keep) {
            size_t discard = used + chunk_size - keep;
            memmove(output, output + discard, used - discard);
            used -= discard;
        }
        memcpy(output + used, chunk, chunk_size);
        used += chunk_size;
    }
    close(pipefd[0]);
    output[used] = '\0';
    if (child > 0) {
        CHECK(waitpid(child, &status, 0) == child);
        CHECK(WIFEXITED(status));
        CHECK(WEXITSTATUS(status) == 1);
        CHECK(strstr(output, "ROM6-RF-CONSUMPTION-FAULT") != NULL);
        CHECK(strstr(output, "boundary=p27-direct") != NULL);
        if (unknown_gain)
            CHECK(strstr(output, "resolution=unmodeled-gain") != NULL);
        {
            const char *fault = strstr(output, "ROM6-RF-CONSUMPTION-FAULT");
            const char *fault_end = fault ? strchr(fault, '\n') : NULL;
            const char *target = fault ? strstr(fault, "target=") : NULL;
            CHECK(target == NULL || (fault_end && target > fault_end));
        }
    }
}

static void test_rom6_unresolved_p27_is_terminal(void)
{
    expect_rom6_unresolved_p27_is_terminal(0);
    expect_rom6_unresolved_p27_is_terminal(1);
}

static void test_rom6_output_report(Dct3Machine *mach, Dsp54BridgeCtx *c)
{
    /* A1 NSM-3 v5.31 M1.orderOn. With P0C low the cold transfer
     * does not set PA1.12, even with PA2.12 already unmasked. */
    timed_output_test_clock(c, 720u);
    c54x_port_write(c, 0x0Cu, 0u);
    c54x_port_write(c, 0x0Eu, 0x3a98u);
    c54x_port_write(c, 0x0Du, 0u);
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x03u, 0x0100u);
    c54x_port_write(c, 0x01u, 0x1000u);
    c54x_port_write(c, 0x02u, 0xefffu);
    c54x_port_write(c, 0x31u, 0x81c0u);
    c54x_port_write(c, 0x32u, 0x4000u);
    c54x_port_write(c, 0x04u, 0x012cu);
    uint64_t due = c->timed_output.deadline_rtc_mono;
    CHECK(c->timed_output.pending && due == 4320u);
    timed_output_test_clock(c, due);
    /* An enable at equality is too late for this transfer. */
    c54x_port_write(c, 0x0Cu, 0x20u);
    CHECK(!c->timed_output.pending);
    CHECK(c54x_port_read(c, 0x01u) == 0u);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);

    /* Reprogram while disabled. The replacement must not inherit
     * the old output's enable, nor does the band bit qualify it. */
    c54x_port_write(c, 0x04u, 301u);
    c54x_port_write(c, 0x0Cu, 0x10u);
    c54x_port_write(c, 0x04u, 302u);
    timed_output_test_clock(c, due + 24u);
    c54x_port_write(c, 0x31u, 0x81c0u);
    CHECK(!c->timed_output.pending);
    CHECK(c54x_port_read(c, 0x01u) == 0u);

    /* Stock firmware raises P0C.5 after programming P04 at startup.
     * An established transfer can also outlast a falling edge. */
    c54x_port_write(c, 0x04u, 303u);
    timed_output_test_clock(c, due + 25u);
    c54x_port_write(c, 0x0Cu, 0x30u);
    timed_output_test_clock(c, due + 36u);
    c54x_port_write(c, 0x31u, 0x81c0u);
    CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
    c54x_port_write(c, 0x01u, 0x1000u);
    c54x_port_write(c, 0x04u, 304u);
    timed_output_test_clock(c, due + 37u);
    c54x_port_write(c, 0x0Cu, 0x10u);
    CHECK(c54x_port_read(c, 0x01u) == 0u);
    DspHostServices services = machine_dsp_services(mach);
    size_t size = mad2_dsp_c54x.snapshot_size(c);
    void *snapshot = size ? malloc(size) : NULL;
    CHECK(snapshot != NULL);
    if (snapshot) {
        CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, size) == 0);
        c54x_port_write(c, 0x04u, 305u);
        CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
        free(snapshot);
        c->tick_svc = machine_dsp_tick_services(mach);
    }
    timed_output_test_clock(c, due + 48u);
    c54x_port_write(c, 0x31u, 0x81c0u);
    CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
    c54x_port_write(c, 0x01u, 0x1000u);
}

static void test_rom6_timed_output_bridge_contracts(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    Dsp54HotEnv saved_hot_env = g_hot_env;
    const char *old_cosim_value = getenv("DSP54_COSIM");
    char *old_cosim = old_cosim_value ? strdup(old_cosim_value) : NULL;
    uint64_t pa15_deadline = UINT64_C(0x123456789);
    uint16_t opaque_synth_before;
    int have_machine = 0;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    have_machine = 1;
    CHECK(c != NULL);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    if (!c)
        goto cleanup;

    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    rf = bridge_test_radio(c);
    CHECK(rf != NULL);
    if (!rf)
        goto cleanup;

    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    dsp54_bridge_timed_output_init(&c->timed_output);
    c->sem.rxstream_on = 0u;
    /* Leave the dwell deadline empty so an unintended legacy reseed is
     * observable even with the live lock and closed stream below. */
    c->rf_block_next = 0u;
    c->rf_block_generation = 42u;
    c->rf_frame_counter.fine_deadline = pa15_deadline;
    rf->radio.on = 1u;
    rf->radio.rx_assignment.valid = 0u;
    rf->bts_locked = 1u;
    rf->bts_lock_fn = 7u;
    rf->bts_lock_read = 1u;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;

    timed_output_test_clock(c, 1200u);
    c54x_port_write(c, 0x0Cu, 0x20u); /* initialized serial output */
    c54x_port_write(c, 0x0Eu, 0xc007u);
    CHECK(c54x_port_read(c, 0x0Eu) == 7u);
    c54x_port_write(c, 0x0Du, 0xc001u);
    CHECK(c54x_port_read(c, 0x0Du) == 1u);
    c54x_port_write(c, 0x0Du, 0xc000u); /* load count zero */
    c->rf_frame_counter.fine_deadline = pa15_deadline;
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x31u, 0x47BEu);
    c54x_port_write(c, 0x32u, 0x4400u);
    c54x_port_write(c, 0x04u, 3u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending != 0u);
    CHECK(c->timed_output.pending_p31 == 0x47BEu);
    CHECK(c->timed_output.deadline_rtc_mono == 1236u);

    /* A later staging write cannot change the already-programmed tuple. */
    timed_output_test_clock(c, 1235u);
    c54x_port_write(c, 0x31u, 0x47BFu);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending_p31 == 0x47BEu);
    timed_output_test_clock(c, 1236u);
    c54x_port_write(c, 0x31u, 0x47BFu);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending == 0u);

    /* Equality with the current counter value delivers on this P04 write. */
    c54x_port_write(c, 0x04u, 3u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending == 0u);

    /* A future compare snapshots the currently staged DCS 701 tuple. */
    c54x_port_write(c, 0x04u, 6u);
    CHECK(c->timed_output.pending != 0u);
    CHECK(c->timed_output.pending_p31 == 0x47BFu);
    CHECK(c->timed_output.deadline_rtc_mono == 1272u);

    /* Change staging while DCS 701 is pending. P04 at its exact deadline
     * delivers that tuple before replacing it with staged DCS 700. */
    c54x_port_write(c, 0x31u, 0x47BEu);
    c54x_port_write(c, 0x32u, 0x4400u);
    timed_output_test_clock(c, 1272u);
    c54x_port_write(c, 0x04u, 7u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending != 0u);
    CHECK(c->timed_output.pending_p31 == 0x47BEu);
    CHECK(c->timed_output.target == 7u);
    CHECK(c->timed_output.deadline_rtc_mono == 1284u);
    timed_output_test_clock(c, 1283u);
    c54x_port_write(c, 0x31u, 0x47BFu);
    timed_output_test_clock(c, 1284u);
    c54x_port_write(c, 0x32u, 0x1234u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->timed_output.pending == 0u);
    CHECK(c->rf_frame_counter.fine_deadline == pa15_deadline);
    CHECK(c->rf_block_next == 0u);
    CHECK(c->rf_block_generation == 42u);

    /* A closed, unassigned stream with a live BTS lock does not inherit the
     * ROM4 synth-reseed side effect from ROM6 PLL-only timed outputs. */
    rf->bts_locked = 1u;
    rf->bts_lock_fn = 7u;
    rf->bts_lock_read = 1u;
    c->rf_block_next = 0u;
    c->rf_block_generation = 42u;
    c54x_port_write(c, 0x31u, 0x47BFu);
    c54x_port_write(c, 0x32u, 0x4400u);
    c54x_port_write(c, 0x04u, 1u);
    CHECK(c->timed_output.deadline_rtc_mono == 1308u);
    timed_output_test_clock(c, 1308u);
    CHECK(rf->bts_locked != 0u);
    CHECK(rf->bts_lock_fn == 7u);
    CHECK(rf->bts_lock_read == 1u);
    c54x_port_write(c, 0x30u, 0x0100u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->rf_block_next == 0u);
    CHECK(c->rf_block_generation == 42u);

    /* A partial tuple is retained by P04 and faults only at delivery. */
    dsp54_bridge_timed_output_init(&c->timed_output);
    timed_output_test_clock(c, 1308u);
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x31u, 0x48C8u);
    c54x_port_write(c, 0x04u, 4u);
    CHECK(c->timed_output.pending != 0u);
    CHECK(c->timed_output.pending_valid_mask ==
          (DSP54_TIMED_OUTPUT_P30_VALID | DSP54_TIMED_OUTPUT_P31_VALID));
    dsp54_rf_edge_fault_test_termination(1, 1);
    timed_output_test_clock(c, 1344u);
    c54x_port_write(c, 0x32u, 0x4400u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == 1u);
    CHECK(c->timed_output.pending == 0u);

    /* E2 transports every complete 0100 tuple and posts 1000 even when the
     * payload remains opaque. The initial incomplete tuple above still
     * faults; these complete payloads must not add faults or RF effects. */
    {
        static const uint16_t unsupported_p32[] = {
            0x4000u, 0x4100u, 0x4200u
        };
        size_t i;
        dsp54_bridge_requests_init(&c->requests);
        opaque_synth_before = rf->handset.synth_arfcn;
        for (i = 0u; i < sizeof unsupported_p32 / sizeof unsupported_p32[0];
             ++i) {
            Dsp54Rom6SynthState synth_before = c->sem.synth.rom6;
            timed_output_test_clock(c, 1344u);
            c54x_port_write(c, 0x30u, 0x0100u);
            c54x_port_write(c, 0x31u, 0x1054u);
            c54x_port_write(c, 0x32u, unsupported_p32[i]);
            c54x_port_write(c, 0x04u, 4u);
            CHECK(c->timed_output.pending == 0u);
            CHECK(c->timed_output.pending_p30 == 0x0100u);
            CHECK(c->timed_output.pending_p31 == 0x1054u);
            CHECK(c->timed_output.pending_p32 == unsupported_p32[i]);
            CHECK(dsp54_rf_edge_fault_test_termination_count() == 1u);
            CHECK(c->requests.pending == 0x1000u);
            CHECK(rf->handset.synth_arfcn == opaque_synth_before);
            CHECK(memcmp(&c->sem.synth.rom6, &synth_before,
                         sizeof synth_before) == 0);
            (void)dsp54_bridge_requests_ack(c, 0x1000u);
            CHECK(c->requests.pending == 0u);
        }
    }

    /* P30 is a retained output-control bitfield, not a finite opcode set.
     * ROM6's table walker emits 53DC and a later three-word path deliberately
     * retains it for 4546/4400.  A complete nonzero-control tuple clocks and
     * completes even when its payload has no modeled RF effect. */
    timed_output_test_clock(c, 1344u);
    opaque_synth_before = rf->handset.synth_arfcn;
    c54x_port_write(c, 0x30u, 0x53DCu);
    c54x_port_write(c, 0x31u, 0x4546u);
    c54x_port_write(c, 0x32u, 0x4400u);
    c54x_port_write(c, 0x04u, 4u);
    CHECK(c->timed_output.pending == 0u);
    CHECK(c->timed_output.pending_p30 == 0x53DCu);
    CHECK(c->timed_output.pending_p31 == 0x4546u);
    CHECK(c->timed_output.pending_p32 == 0x4400u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == 1u);
    CHECK(c->requests.pending == 0x1000u);
    CHECK(rf->handset.synth_arfcn == opaque_synth_before);
    (void)dsp54_bridge_requests_ack(c, 0x1000u);
    CHECK(c->requests.pending == 0u);

    /* An ambiguous complete payload is transported without choosing a
     * channel; it still posts the same completion request. */
    timed_output_test_clock(c, 1344u);
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x31u, 0x48C8u); /* GSM 1 / DCS 838 collision */
    c54x_port_write(c, 0x32u, 0x4400u);
    c54x_port_write(c, 0x04u, 4u); /* current count: include-current due */
    CHECK(c->timed_output.pending == 0u);
    CHECK(c->timed_output.pending_p30 == 0x0100u);
    CHECK(c->timed_output.pending_p31 == 0x48C8u);
    CHECK(c->timed_output.pending_p32 == 0x4400u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == 1u);
    CHECK(c->requests.pending == 0x1000u);
    CHECK(rf->handset.synth_arfcn == opaque_synth_before);
    CHECK(c->sem.synth.rom6.pll_valid == 1u);
    CHECK(c->sem.synth.rom6.pll_lo == 0x48C8u);
    CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_NO_CONFIG);
    dsp54_rf_edge_fault_test_termination(0, 1);

    /* A delivered receiver-path command resolves an earlier PLL word. Merely
     * staging the command leaves the receiver untouched until its P04 edge. */
    {
        dsp54_bridge_timed_output_init(&c->timed_output);
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, 1500u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, 1500u) ==
              DSP54_RF_COUNTER_OK);
        timed_output_test_clock(c, 1500u);
        c54x_port_write(c, 0x30u, 0x0100u);
        c54x_port_write(c, 0x31u, 0x0C22u);
        c54x_port_write(c, 0x32u, 0x4A80u);
        c54x_port_write(c, 0x04u, 3u);
        CHECK(c->sem.synth.rom6.config_valid == 0u);
        CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
        CHECK(c->timed_output.pending != 0u);

        timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
        c54x_port_write(c, 0x31u, 0x0C22u); /* services due config first */
        CHECK(c->timed_output.pending == 0u);
        CHECK(c->sem.synth.rom6.config_valid == 1u);
        CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_GSM900);
        CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_RESOLVED);
        CHECK(c->sem.synth.rom6.channel == 1u);
        CHECK(rf->handset.synth_arfcn == 1u);

        /* The same retained PLL word re-resolves when a DCS config is later
         * delivered; staging alone still leaves the GSM receiver selected. */
        dsp54_bridge_timed_output_init(&c->timed_output);
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, 1600u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, 1600u) ==
              DSP54_RF_COUNTER_OK);
        timed_output_test_clock(c, 1600u);
        c54x_port_write(c, 0x30u, 0x0100u);
        c54x_port_write(c, 0x31u, 0x2018u);
        c54x_port_write(c, 0x32u, 0x4A80u);
        c54x_port_write(c, 0x04u, 3u);
        CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_GSM900);
        CHECK(rf->handset.synth_arfcn == 1u);
        timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
        c54x_port_write(c, 0x31u, 0x2018u); /* due P04 delivery first */
        CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_DCS1800);
        CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_RESOLVED);
        CHECK(c->sem.synth.rom6.channel == 838u);
        CHECK(rf->handset.synth_arfcn == 838u);

        /* P31 gain is committed only by the timed P04 edge. Delivery changes
         * future ADC amplitude, not the selected channel or active RF clock. */
        {
            CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
            uint32_t reads_before = rf->radio.nreads;
            uint32_t fifo_before = cobba_rf_fifo_count(&owner);
            uint32_t generation_before = c->rf_block_generation;
            uint64_t next_before = c->rf_block_next;
            uint64_t master_before = rf->bts.clock.qs;
            uint64_t emit_before = rf->bts_emit_qs;
            uint16_t channel_before = rf->handset.synth_arfcn;

            CHECK(c->sem.synth.rom6.gain_present == 0u);
            CHECK(rf->handset.rx_gain_valid == 0u);
            CHECK(cobba_rf_receiver_gain_q15(&rf->handset) == 32768u);
            dsp54_bridge_timed_output_init(&c->timed_output);
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            CHECK(dsp54_bridge_rf_counter_write_top(
                      &c->rf_frame_counter, 7u, 1650u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_bridge_rf_counter_write_load(
                      &c->rf_frame_counter, 0u, 1650u) ==
                  DSP54_RF_COUNTER_OK);
            timed_output_test_clock(c, 1650u);
            c54x_port_write(c, 0x30u, 0x0100u);
            c54x_port_write(c, 0x31u, 0x0024u);
            c54x_port_write(c, 0x32u, 0x4680u);
            c54x_port_write(c, 0x04u, 3u);
            CHECK(c->timed_output.pending != 0u);
            CHECK(c->sem.synth.rom6.gain_present == 0u);
            CHECK(rf->handset.rx_gain_valid == 0u);
            CHECK(cobba_rf_receiver_gain_q15(&rf->handset) == 32768u);
            timed_output_test_clock(c, c->timed_output.deadline_rtc_mono - 1u);
            CHECK(c->timed_output.pending != 0u);
            CHECK(c->sem.synth.rom6.gain_present == 0u);
            timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
            c54x_port_write(c, 0x31u, 0x0024u);
            CHECK(c->timed_output.pending == 0u);
            CHECK(c->sem.synth.rom6.gain_present == 1u);
            CHECK(c->sem.synth.rom6.gain_valid == 1u);
            CHECK(c->sem.synth.rom6.gain_word == 0x0024u);
            CHECK(c->sem.synth.rom6.gain_index == 1u);
            CHECK(c->sem.synth.rom6.gain_q15 == 4096u);
            CHECK(cobba_rf_receiver_gain_q15(&rf->handset) == 4096u);
            CHECK(rf->handset.synth_arfcn == channel_before);
            CHECK(rf->radio.nreads == reads_before);
            CHECK(cobba_rf_fifo_count(&owner) == fifo_before);
            CHECK(c->rf_block_generation == generation_before);
            CHECK(c->rf_block_next == next_before);
            CHECK(rf->bts.clock.qs == master_before);
            CHECK(rf->bts_emit_qs == emit_before);

            /* Delivering the same gain again changes no receiver identity or
             * dwell/FIFO state; it is not a retune or acquisition reset. */
            dsp54_bridge_timed_output_init(&c->timed_output);
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            CHECK(dsp54_bridge_rf_counter_write_top(
                      &c->rf_frame_counter, 7u, 1690u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_bridge_rf_counter_write_load(
                      &c->rf_frame_counter, 0u, 1690u) ==
                  DSP54_RF_COUNTER_OK);
            timed_output_test_clock(c, 1690u);
            c54x_port_write(c, 0x30u, 0x0100u);
            c54x_port_write(c, 0x31u, 0x0024u);
            c54x_port_write(c, 0x32u, 0x4680u);
            c54x_port_write(c, 0x04u, 3u);
            timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
            c54x_port_write(c, 0x31u, 0x0024u);
            CHECK(rf->handset.synth_arfcn == channel_before);
            CHECK(rf->radio.nreads == reads_before);
            CHECK(cobba_rf_fifo_count(&owner) == fifo_before);
            CHECK(c->rf_block_generation == generation_before);
            CHECK(c->rf_block_next == next_before);
            CHECK(cobba_rf_receiver_gain_q15(&rf->handset) == 4096u);
        }

        /* A FIFO block already captured under the resolved DCS path keeps its
         * original samples if a later config command invalidates tuning. */
        {
            uint16_t captured[32];
            CobbaRfOwner owner;
            uint32_t source_block;
            unsigned head, i;
            c54x_port_write(c, 0x03u, 0x0105u);
            owner = cobba_rf_owner_from_state(rf);
            cobba_rf_clock_block(&owner, 838u, 32u);
            CHECK(cobba_rf_fifo_count(&owner) == 32u);
            head = rf->handset.fifo_head;
            source_block = rf->handset.fifo_src_block[head];
            for (i = 0u; i < 32u; ++i)
                captured[i] = rf->handset.fifo[(head + i) % RF_FIFO_WORDS];

            /* Control phases retain the selected gain and this already
             * captured block, without a receiver tune or replacement. */
            {
                static const uint16_t controls[] = {0x001Eu, 0x801Eu, 0x003Cu};
                for (unsigned phase = 0u; phase < 3u; ++phase) {
                    CHECK(test_deliver_rom6_tuple_p04(c, controls[phase],
                              0x4680u, 1800u + 100u * phase));
                    CHECK(c->sem.synth.rom6.gain_word == controls[phase]);
                    CHECK(c->sem.synth.rom6.gain_valid == 1u);
                    CHECK(c->sem.synth.rom6.gain_index == 1u);
                    CHECK(c->sem.synth.rom6.gain_q15 == 4096u);
                    CHECK(cobba_rf_receiver_gain_q15(&rf->handset) == 4096u);
                    CHECK(rf->handset.synth_arfcn == 838u);
                    CHECK(cobba_rf_fifo_count(&owner) == 32u);
                    CHECK(rf->handset.fifo_head == head);
                    for (i = 0u; i < 32u; ++i)
                        CHECK(rf->handset.fifo[(head + i) % RF_FIFO_WORDS] == captured[i]);
                }
            }
            dsp54_bridge_timed_output_init(&c->timed_output);
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            CHECK(dsp54_bridge_rf_counter_write_top(
                      &c->rf_frame_counter, 7u, 2400u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_bridge_rf_counter_write_load(
                      &c->rf_frame_counter, 0u, 2400u) ==
                  DSP54_RF_COUNTER_OK);
            timed_output_test_clock(c, 2400u);
            c54x_port_write(c, 0x30u, 0x0100u);
            c54x_port_write(c, 0x31u, 0x1422u);
            c54x_port_write(c, 0x32u, 0x4A80u);
            c54x_port_write(c, 0x04u, 3u);
            CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_DCS1800);
            CHECK(rf->handset.synth_arfcn == 838u);
            timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
            c54x_port_write(c, 0x31u, 0x1422u);
            CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_UNKNOWN);
            CHECK(c->sem.synth.rom6.status ==
                  DSP54_ROM6_SYNTH_UNKNOWN_CONFIG);
            CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

            for (i = 0u; i < 32u; ++i) {
                uint32_t got_block = 0u;
                CHECK(c54x_port_read(c, 0x27u) == captured[i]);
                CHECK(cobba_rf_last_sample_from_fifo(&owner));
                CHECK(cobba_rf_last_sample_source(
                          &owner, NULL, NULL, NULL, NULL, NULL,
                          &got_block));
                CHECK(got_block == source_block);
            }
            CHECK(cobba_rf_fifo_count(&owner) == 0u);
        }

        CHECK(c->sem.synth.rom6.channel == UINT16_MAX);
    }

    /* A supported delivered mode/path with no standard-channel candidate is
     * a known-unmatched receiver, not an unresolved chip. Verify it only after
     * the guest-visible P04 deadline and allow an active P27 request. */
    CHECK(test_deliver_rom6_tuple_p04(c, 0x48C8u, 0x4400u, 3000u));
    CHECK(test_deliver_rom6_tuple_p04(c, 0x0C22u, 0x4A80u, 4000u));
    CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_RESOLVED);
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(test_deliver_rom6_tuple_p04(c, 0x9044u, 0x4400u, 5000u));
    CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_NO_MATCH);
    CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_GSM900);
    CHECK(c->sem.synth.rom6.channel == UINT16_MAX);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_NO_MATCH);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(rf->handset.rx_enabled != 0u);
    {
        CobbaRfOwner owner;
        uint32_t generation = rf->handset.fifo_block_generation;
        unsigned i;
        owner = cobba_rf_owner_from_state(rf);
        CHECK(dsp54_bridge_rf_produce_window(
                  &owner, COBBA_RF_ARFCN_NO_MATCH, 0u,
                  DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE) ==
              DSP54_RF_PRODUCER_PHYSICAL);
        CHECK(cobba_rf_fifo_count(&owner) == 32u);
        CHECK(rf->handset.fifo_block_generation == generation + 1u);
        for (i = 0u; i < 32u; ++i) {
            unsigned head = rf->handset.fifo_head;
            uint16_t expected = rf->handset.fifo[head];
            CHECK(rf->handset.fifo_src_arfcn[head] ==
                  COBBA_RF_ARFCN_NO_MATCH);
            CHECK(rf->handset.fifo_src_block[head] == generation + 1u);
            CHECK(c54x_port_read(c, 0x27u) == expected);
        }
        CHECK(cobba_rf_fifo_count(&owner) == 0u);
    }
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_NO_MATCH);

    test_rom6_unresolved_p27_is_terminal();

    /* ROM6 bypasses the legacy block-deadline scheduler, but each actual
     * P03 RX-enable edge still belongs to the same physical service ledger.
     * Rewrites and closes are not new service; an unassigned receiver is
     * also ineligible. This observation must not arm the legacy clock. */
    {
        GsmBtsRxAssignment saved_assignment = rf->radio.rx_assignment;
        uint32_t saved_epoch = rf->bts.epoch;
        uint32_t saved_generation = rf->bts.assignment_generation;
        uint8_t saved_frozen = rf->bts.frozen;
        int saved_bts_on = rf->bts_on;
        int saved_locked = rf->bts_locked;
        uint64_t seq = rf->bts.traffic_svc.seq;
        uint64_t block_next = c->rf_block_next;
        uint32_t block_generation = c->rf_block_generation;
        GsmBtsRxAssignment *a = &rf->radio.rx_assignment;

        c54x_port_write(c, 0x03u, 0x0154u);
        memset(a, 0, sizeof *a);
        a->valid = a->locked = a->config_frozen = 1u;
        a->generation = rf->bts.assignment_generation = 22u;
        a->config_epoch = rf->bts.epoch = 11u;
        a->source_seq = a->transaction_seq = 7u;
        a->channel_type = 1u;
        a->arfcn = 1u;
        a->bsic = a->tsc = 5u;
        a->tn = 1u;
        rf->bts.frozen = 1u;
        rf->bts_on = rf->bts_locked = 1;
        c54x_port_write(c, 0x03u, 0x0155u);
        CHECK(rf->bts.traffic_svc.seq == seq + 1u);
        CHECK(rf->bts.traffic_svc.assignment_generation == 22u);
        c54x_port_write(c, 0x03u, 0x0155u);
        c54x_port_write(c, 0x03u, 0x0154u);
        CHECK(rf->bts.traffic_svc.seq == seq + 1u);
        c54x_port_write(c, 0x03u, 0x0155u);
        CHECK(rf->bts.traffic_svc.seq == seq + 2u);
        c54x_port_write(c, 0x03u, 0x0154u);
        a->valid = 0u;
        c54x_port_write(c, 0x03u, 0x0155u);
        CHECK(rf->bts.traffic_svc.seq == seq + 2u);
        CHECK(c->rf_block_next == block_next);
        CHECK(c->rf_block_generation == block_generation);
        rf->radio.rx_assignment = saved_assignment;
        rf->bts.epoch = saved_epoch;
        rf->bts.assignment_generation = saved_generation;
        rf->bts.frozen = saved_frozen;
        rf->bts_on = saved_bts_on;
        rf->bts_locked = saved_locked;
    }

    /* Exercise the output-complete request through the guest-visible PA1
     * port surface. ECE7 unmasks bit 12; only an actual PA1 W1C write should
     * clear it, and this source must not borrow the FIQ1/bit-1 route. */
    {
        int saved_dsp_run = c->dsp_run;
        mad2_dsp_c54x_ensure_init(m);
        CHECK(c->dsp != NULL);
        if (!c->dsp)
            goto cleanup;
        mad2_write(&mach, 0u, 0x00020002u, 2, 0x0001u);
        c->tick_svc = machine_dsp_tick_services(&mach);
        dsp54_bridge_activate_ctx(c);
        dsp54_bridge_requests_init(&c->requests);
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        dsp54_bridge_timed_output_init(&c->timed_output);
        test_rom6_output_report(&mach, c);
        c54x_port_write(c, 0x0Cu, 0x30u);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, 2200u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, 2200u) ==
              DSP54_RF_COUNTER_OK);
        dsp54_bridge_activate_ctx(c);
        mach.mad2.fiq_pending &= (uint8_t)~0x02u;
        timed_output_test_clock(c, 2200u);
        c54x_port_write(c, 0x0Eu, 7u);
        c54x_port_write(c, 0x0Du, 0u);
        c54x_port_write(c, 0x02u, 0xECE7u);
        c54x_port_write(c, 0x30u, 0x0100u);
        c54x_port_write(c, 0x31u, 0x1054u);
        c54x_port_write(c, 0x32u, 0x4100u);
        c54x_port_write(c, 0x04u, 3u);
        CHECK(c->timed_output.pending != 0u);
        CHECK(c54x_port_read(c, 0x01u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        timed_output_test_clock(c, c->timed_output.deadline_rtc_mono - 1u);
        CHECK(c54x_port_read(c, 0x01u) == 0u);
        timed_output_test_clock(c, c->timed_output.deadline_rtc_mono);
        c54x_port_write(c, 0x31u, 0x1054u); /* services old P04 tuple first */
        CHECK(c->timed_output.pending == 0u);
        CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        c54x_port_write(c, 0x02u, 0xFFFFu);
        CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);

        DspHostServices services = machine_dsp_services(&mach);
        size_t size = mad2_dsp_c54x.snapshot_size(c);
        void *snapshot = size ? malloc(size) : NULL;
        CHECK(snapshot != NULL);
        if (snapshot) {
            CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, size) == 0);
            c54x_port_write(c, 0x01u, 0x1000u);
            CHECK(c54x_port_read(c, 0x01u) == 0u);
            CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
            free(snapshot);
            CHECK(c54x_port_read(c, 0x02u) == 0xFFFFu);
            CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
        }

        c54x_port_write(c, 0x02u, 0xECE7u);
        CHECK(c54x_port_read(c, 0x01u) == 0x1000u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
        c54x_port_write(c, 0x01u, 0x1000u); /* guest-visible PA1 W1C */
        CHECK(c54x_port_read(c, 0x01u) == 0u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        timed_output_test_clock(c, 1332u);
        c->dsp_run = saved_dsp_run;
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, 1200u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, 1200u) ==
              DSP54_RF_COUNTER_OK);
    }

    /* A complete P30=0 tuple is a timed serial-shift disable. It retires at
     * the compare without applying the deliberately visible DCS payload or
     * posting a second output-complete request; unrelated request state stays
     * latched. The following ordinary P30=0100 target-zero compare still
     * resolves normally. */
    {
        const uint64_t now0 = 1800u;
        const uint64_t disable_at = 2000u;
        Dsp54MachineStamp request_now = { 1900u, 1900u };
        Dsp54Rom6SynthState synth_before;
        Dsp54BridgeRequestLine line_before;
        uint64_t cmdlevel_edges_before;
        uint64_t dspint_edges_before;
        uint64_t rf_block_next_before;
        uint32_t rf_block_generation_before;
        uint32_t fifo_generation_before;
        uint16_t handset_arfcn_before;
        unsigned fifo_head_before, fifo_count_before;
        uint8_t rx_enabled_before, fifo_clocked_before, fiq2_before;
        CobbaRfOwner owner;
        uint64_t deadline;

        /* A real completed tuple establishes the active GSM receiver sink. */
        CHECK(test_deliver_rom6_tuple_p04(c, 0x48C8u, 0x4400u, now0));
        CHECK(test_deliver_rom6_tuple_p04(c, 0x0C22u, 0x4A80u,
                                          now0 + 40u));
        CHECK(rf->handset.synth_arfcn == 1u);
        CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_GSM900);
        CHECK(dsp54_bridge_requests_ack(c, 0x1000u) == 0x1000u);
        CHECK(c->requests.pending == 0u);

        /* Keep a distinct valid request pending across the disabled compare. */
        CHECK(dsp54_bridge_requests_assert(c, request_now, 0x0008u) == 0u);
        CHECK(c->requests.pending == 0x0008u);
        line_before = c->requests.line;
        cmdlevel_edges_before = c->trace.cmdlevel_edges;
        dspint_edges_before = c->trace.dspint_edges;
        fiq2_before = (uint8_t)(mach.mad2.fiq_pending & 0x02u);

        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        dsp54_bridge_timed_output_init(&c->timed_output);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, disable_at) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, disable_at) ==
              DSP54_RF_COUNTER_OK);
        timed_output_test_clock(c, disable_at);
        c54x_port_write(c, 0x0Eu, 7u);
        c54x_port_write(c, 0x0Du, 0u);
        c54x_port_write(c, 0x30u, 0x0000u);
        c54x_port_write(c, 0x31u, 0x2018u); /* Would switch GSM -> DCS. */
        c54x_port_write(c, 0x32u, 0x4A80u);
        c54x_port_write(c, 0x04u, 3u);
        CHECK(c->timed_output.pending != 0u);
        CHECK(c->timed_output.pending_valid_mask ==
              DSP54_TIMED_OUTPUT_TUPLE_VALID);
        CHECK(c->timed_output.pending_p30 == 0x0000u);
        CHECK(c->timed_output.pending_p31 == 0x2018u);
        CHECK(c->timed_output.pending_p32 == 0x4A80u);
        deadline = c->timed_output.deadline_rtc_mono;
        CHECK(deadline > disable_at);

        synth_before = c->sem.synth.rom6;
        owner = cobba_rf_owner_from_state(rf);
        handset_arfcn_before = rf->handset.synth_arfcn;
        rx_enabled_before = rf->handset.rx_enabled;
        fifo_clocked_before = rf->handset.fifo_clocked;
        fifo_head_before = rf->handset.fifo_head;
        fifo_generation_before = rf->handset.fifo_block_generation;
        fifo_count_before = cobba_rf_fifo_count(&owner);
        rf_block_next_before = c->rf_block_next;
        rf_block_generation_before = c->rf_block_generation;

        /* The due edge is one-shot: no early mutation, then disable retires. */
        timed_output_test_clock(c, deadline - 1u);
        c54x_port_write(c, 0x31u, 0x2018u);
        CHECK(c->timed_output.pending != 0u);
        CHECK(memcmp(&c->sem.synth.rom6, &synth_before,
                     sizeof synth_before) == 0);
        CHECK(rf->handset.synth_arfcn == handset_arfcn_before);
        timed_output_test_clock(c, deadline);
        c54x_port_write(c, 0x32u, 0x4A80u); /* Services old compare first. */
        CHECK(c->timed_output.pending == 0u);
        CHECK(c->timed_output.deadline_valid == 0u);
        CHECK(memcmp(&c->sem.synth.rom6, &synth_before,
                     sizeof synth_before) == 0);
        CHECK(rf->handset.synth_arfcn == handset_arfcn_before);
        CHECK(rf->handset.rx_enabled == rx_enabled_before);
        CHECK(rf->handset.fifo_clocked == fifo_clocked_before);
        CHECK(rf->handset.fifo_head == fifo_head_before);
        CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
        owner = cobba_rf_owner_from_state(rf);
        CHECK(cobba_rf_fifo_count(&owner) == fifo_count_before);
        CHECK(c->rf_block_next == rf_block_next_before);
        CHECK(c->rf_block_generation == rf_block_generation_before);
        CHECK(c->requests.pending == 0x0008u);
        CHECK(c->requests.line == line_before);
        CHECK(c->trace.cmdlevel_edges == cmdlevel_edges_before);
        CHECK(c->trace.dspint_edges == dspint_edges_before);
        CHECK((mach.mad2.fiq_pending & 0x02u) == fiq2_before);

        /* P30=0 did not poison retained staging or the next valid target 0. */
        CHECK(dsp54_bridge_requests_ack(c, 0x0008u) == 0x0008u);
        CHECK(c->requests.pending == 0u);
        dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
        dsp54_bridge_timed_output_init(&c->timed_output);
        timed_output_test_clock(c, deadline + 4u);
        CHECK(dsp54_bridge_rf_counter_write_top(
                  &c->rf_frame_counter, 7u, deadline + 4u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
                  &c->rf_frame_counter, 0u, deadline + 4u) ==
              DSP54_RF_COUNTER_OK);
        c54x_port_write(c, 0x0Eu, 7u);
        c54x_port_write(c, 0x0Du, 0u);
        c54x_port_write(c, 0x30u, 0x0100u);
        c54x_port_write(c, 0x31u, 0x2018u);
        c54x_port_write(c, 0x32u, 0x4A80u);
        c54x_port_write(c, 0x04u, 0u); /* Include-current target zero. */
        CHECK(c->timed_output.pending == 0u);
        CHECK(c->sem.synth.rom6.status == DSP54_ROM6_SYNTH_RESOLVED);
        CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_DCS1800);
        CHECK(c->sem.synth.rom6.channel == 838u);
        CHECK(rf->handset.synth_arfcn == 838u);
        CHECK(c->requests.pending == 0x1000u);
        CHECK(dsp54_bridge_requests_ack(c, 0x1000u) == 0x1000u);
    }

    /* The production reset clears an armed output envelope. */
    dsp54_bridge_timed_output_init(&c->timed_output);
    CHECK(dsp54_bridge_timed_output_stage(
              &c->timed_output, 0x30u, 0x0100u));
    CHECK(dsp54_bridge_timed_output_stage(
              &c->timed_output, 0x31u, 0x47BEu));
    CHECK(dsp54_bridge_timed_output_stage(
              &c->timed_output, 0x32u, 0x4400u));
    CHECK(dsp54_bridge_timed_output_program(
              &c->timed_output, &c->rf_frame_counter.counter,
              c->tick_svc.clock.rtc_mono, 4u) ==
          DSP54_TIMED_OUTPUT_OK);
    CHECK(c->timed_output.pending != 0u);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(m));
    CHECK(c->timed_output.pending == 0u);
    CHECK(c->timed_output.generation == 0u);
    CHECK(c->sem.synth.rom6.pll_valid == 0u);
    CHECK(c->sem.synth.rom6.config_valid == 0u);
    CHECK(c->sem.synth.rom6.rx_path == DSP54_ROM6_RX_UNKNOWN);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    have_machine = 0;

    /* A direct-only ROM4 configuration ignores timed outputs. */
    {
        Dct3Machine rom4;
        Mad2 *m4;
        Dsp54BridgeCtx *c4;
        CobbaRfState *rf4;
        Dsp54MachineStamp now = { 1200u, 0u };

        ModelProfile direct = model_5110;
        direct.rf_timed_divider = 0;
        machine_init(&rom4, &direct);
        m4 = &rom4.mad2;
        c4 = (Dsp54BridgeCtx *)m4->dsp_backend;
        CHECK(c4 != NULL);
        CHECK(rom4.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM4);
        if (c4) {
            c4->tick_svc = machine_dsp_tick_services(&rom4);
            c4->selected_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_ROM4;
            c4->selected_image_protocol_valid = 1u;
            rf4 = bridge_test_radio(c4);
            CHECK(rf4 != NULL);
            dsp54_bridge_rf_counter_init(&c4->rf_frame_counter);
            dsp54_bridge_timed_output_init(&c4->timed_output);
            CHECK(dsp54_rf_counter_configure(
                      &c4->rf_frame_counter.counter, 7u, 100u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_rf_counter_load(
                      &c4->rf_frame_counter.counter, 0u, 100u) ==
                  DSP54_RF_COUNTER_OK);
            if (rf4)
                rf4->handset.synth_arfcn = 77u;
            CHECK(dsp54_bridge_timed_output_stage(
                      &c4->timed_output, 0x30u, 0x0100u));
            CHECK(dsp54_bridge_timed_output_stage(
                      &c4->timed_output, 0x31u, 0x48C8u));
            CHECK(dsp54_bridge_timed_output_stage(
                      &c4->timed_output, 0x32u, 0x4400u));
            CHECK(dsp54_bridge_timed_output_program(
                      &c4->timed_output, &c4->rf_frame_counter.counter,
                      1200u, 3u) == DSP54_TIMED_OUTPUT_OK);
            CHECK(!dsp54_bridge_timed_output_port_write(
                      c4, 0x31u, 0x48CAu, now, 0u));
            now.mono_cycles = 1236u;
            dsp54_bridge_timed_output_service(c4, now, 0u);
            CHECK(c4->timed_output.pending != 0u);
            CHECK(!rf4 || rf4->handset.synth_arfcn == 77u);
        }
        mad2_dsp_backend_destroy(m4, mad2_active_dsp(m4));
    }

cleanup:
    if (have_machine)
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
    dsp54_rf_edge_fault_test_termination(0, 1);
    g_hot_env = saved_hot_env;
    if (old_cosim) {
        setenv("DSP54_COSIM", old_cosim, 1);
        free(old_cosim);
    } else {
        unsetenv("DSP54_COSIM");
    }
}


static void test_summa_retained_compare(void)
{
    Dct3Machine mach;
    ModelProfile board = *model_by_name("3210");
    const char *old = getenv("DSP54_COSIM");
    char *saved = old ? strdup(old) : NULL;
    setenv("DSP54_COSIM", "1", 1);
    board.dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM;
    CHECK(machine_init(&mach, &board) == DSP54_IMAGE_RESOLVE_OK);
    Dsp54BridgeCtx *c = mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto cleanup;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = mach.dsp_image.protocol;
    c->selected_image_protocol_valid = 1u;
    CHECK(dsp54_bridge_summa_selected(c));
    CobbaRfState *rf = bridge_test_radio(c);
    rf->radio.on = 1u;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    dsp54_bridge_timed_output_init(&c->timed_output);
    timed_output_test_clock(c, 1200u);
    c54x_port_write(c, 0x0Eu, 7u);
    c54x_port_write(c, 0x0Du, 0u);
    /* SUMMA does not use the HAGAR reset connection. */
    c54x_port_write(c, 0x0Cu, 0x10u);
    c54x_port_write(c, 0x30u, 0x00B8u);
    c54x_port_write(c, 0x31u, 0x0400u);
    c54x_port_write(c, 0x32u, 0x8001u);
    CHECK(!c->timed_output.pending && !c->sem.synth.rom6.config_valid);
    c54x_port_write(c, 0x04u, 3u);
    CHECK(c->timed_output.deadline_rtc_mono == 1236u);
    timed_output_test_clock(c, 1237u);
    /* Count 3 lasts until cycle 1248. Repeating the reference during
     * the equality tick delivers immediately, just like a P04 write. */
    c54x_port_write(c, 0x31u, 0x0400u);
    c54x_port_write(c, 0x32u, 0x8001u);
    CHECK(c->sem.synth.rom6.config_valid && !c->timed_output.pending);
    CHECK(dsp54_bridge_requests_ack(c, 0x1000u) == 0x1000u);
    c54x_port_write(c, 0x0Cu, 0x30u);
    timed_output_test_clock(c, 1248u);
    c54x_port_write(c, 0x31u, 0x1C00u);
    CHECK(c->sem.synth.rom6.config_valid && !c->timed_output.pending);
    c54x_port_write(c, 0x32u, 0x609Du);
    CHECK(c->timed_output.pending && c->timed_output.deadline_rtc_mono == 1332u);
    timed_output_test_clock(c, 1331u);
    c54x_port_write(c, 0x31u, 0x0800u);
    CHECK(!c->sem.synth.rom6.pll_valid);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    timed_output_test_clock(c, 1332u);
    c54x_port_write(c, 0x31u, 0x0800u);
    CHECK(!c->timed_output.pending && rf->handset.synth_arfcn == 1u);
    c54x_port_write(c, 0x0Cu, 0x20u);
    CHECK(rf->handset.synth_arfcn == 613u);
    c54x_port_write(c, 0x30u, 0x0100u);
    c54x_port_write(c, 0x32u, 0x4400u);
    CHECK(!c->timed_output.pending && rf->handset.synth_arfcn == 613u);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
cleanup:
    if (saved) {
        setenv("DSP54_COSIM", saved, 1);
        free(saved);
    } else {
        unsetenv("DSP54_COSIM");
    }
}

int dsp54_bridge_rom6_output_contract_tests(void)
{
    test_rom6_unresolved_p27_is_terminal();
    test_rom6_timed_output_bridge_contracts();
    test_summa_retained_compare();
    return failures;
}
