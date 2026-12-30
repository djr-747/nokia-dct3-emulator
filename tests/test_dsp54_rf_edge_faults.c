/* P04 RF-edge fault fixtures: diagnostics, termination and mutation order. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <ctype.h>
#include <unistd.h>
#include <sys/wait.h>

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "hw/cobba/cobba.h"
#include "models/model.h"
#include "dct3_dsp54.h"
#include "dsp/c54x/dsp54_rf_monitor_bridge.h"
#include "dsp/c54x/dsp54_rf_monitor_binding.h"
#include "dsp54_bridge_internal.h"
#include "dsp/c54x/dsp54_rf_edge_contract.h"
#include "dsp/c54x/dsp54_bridge_tick.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "dsp/host/dsp54_port_trace.h"
#include "dsp54_bridge_test_common.h"

extern const ModelProfile model_5110;
extern const ModelProfile model_3310;
extern void mad2_dsp_c54x_test_unknown_profile_halt(int return_instead_of_exit,
                                                     int reset_fired);

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

typedef struct {
    uint16_t port3, port4, p0e_top;
    uint16_t p0f;
    uint32_t rf_block_generation;
    uint64_t slottimer_deadline, slottimer_fires;
    uint64_t p0f_generation, rf_block_next;
    unsigned fifo_count;
} P04FaultSnapshot;

static P04FaultSnapshot p04_fault_snapshot(Dsp54BridgeCtx *c)
{
    CobbaRfOwner owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    P04FaultSnapshot snapshot = {
        c->port3_latch,
        c->port4_latch,
        c->rf_frame_counter.counter.top,
        c->rf_frame_counter.compare,
        c->rf_block_generation,
        c->rf_frame_counter.fine_deadline,
        c->rf_frame_counter.fine_matches,
        c->sem.ctsi_port0f_generation,
        c->rf_block_next,
        cobba_rf_fifo_count(&owner),
    };
    return snapshot;
}

static void check_p04_fault_snapshot(const P04FaultSnapshot *before,
                                     const P04FaultSnapshot *after)
{
    CHECK(before->port3 == after->port3);
    CHECK(before->port4 == after->port4);
    CHECK(before->p0e_top == after->p0e_top);
    CHECK(before->p0f == after->p0f);
    CHECK(before->slottimer_deadline == after->slottimer_deadline);
    CHECK(before->slottimer_fires == after->slottimer_fires);
    CHECK(before->p0f_generation == after->p0f_generation);
    CHECK(before->rf_block_next == after->rf_block_next);
    CHECK(before->rf_block_generation == after->rf_block_generation);
    CHECK(before->fifo_count == after->fifo_count);
}

static FILE *p04_fault_log_begin(int *saved_stderr)
{
    FILE *log = dsp54_test_tmpfile("p04-fault");
    if (!log) {
        CHECK(0 && "tmpfile for P04 fault diagnostic");
        return NULL;
    }
    fflush(stderr);
    *saved_stderr = dup(STDERR_FILENO);
    if (*saved_stderr < 0 || dup2(fileno(log), STDERR_FILENO) < 0) {
        CHECK(0 && "redirect P04 fault diagnostic");
        if (*saved_stderr >= 0)
            close(*saved_stderr);
        fclose(log);
        return NULL;
    }
    return log;
}

static char *p04_fault_log_end(FILE *log, int saved_stderr)
{
    char *text;
    size_t length;
    if (saved_stderr >= 0) {
        fflush(stderr);
        (void)dup2(saved_stderr, STDERR_FILENO);
        close(saved_stderr);
    }
    if (!log)
        return NULL;
    rewind(log);
    text = calloc(8192u, 1u);
    if (text) {
        length = fread(text, 1u, 8191u, log);
        text[length] = '\0';
    }
    fclose(log);
    return text;
}

static void check_p04_fault_log(const char *log, const DspRadioPort *radio,
                                const char *status, Dsp54RfProtocol protocol,
                                uint16_t old_value, uint16_t new_value,
                                const char *trigger,
                                int core_ready)
{
    char needle[320];
    const char *pc;
    uint16_t projected_pc;
    Dsp54RfEdgePcStatus pc_status;
    unsigned i;
    CHECK(log != NULL);
    if (!log)
        return;
    snprintf(needle, sizeof needle,
             "RF-EDGE-POLICY-HALT status=%s "
             "model_name=unavailable "
             "projected_image=%u/synth:%u/topology:%u image_error=%u "
             "protocol=%u port=P04 old=%04x new=%04x "
             "dsp_pc=",
             status,
             radio ? (unsigned)radio->dsp_image_id : 0u,
             radio ? (unsigned)radio->rf_synth_model : 0u,
             radio ? (unsigned)radio->rf_topology : 0u,
             radio ? (unsigned)radio->dsp_image_error : 0u,
             (unsigned)protocol, old_value, new_value);
    CHECK(strstr(log, needle) != NULL);
    pc = strstr(log, "dsp_pc=");
    pc_status = dsp54_rf_edge_private_pc_status(core_ready, &projected_pc);
    CHECK(pc != NULL);
    if (pc) {
        pc += strlen("dsp_pc=");
        if (pc_status == DSP54_RF_EDGE_PC_PRIVATE_DISABLED) {
            CHECK(strncmp(pc,
                          "unavailable(private-observation-disabled)",
                          strlen("unavailable(private-observation-disabled)")) == 0);
        } else if (pc_status == DSP54_RF_EDGE_PC_CORE_UNAVAILABLE) {
            CHECK(strncmp(pc, "unavailable(core-not-initialized)",
                          strlen("unavailable(core-not-initialized)")) == 0);
        } else {
            for (i = 0u; i < 4u; ++i)
                CHECK(isxdigit((unsigned char)pc[i]));
            CHECK(pc[4] == ' ');
        }
    }
    CHECK(strstr(log, "host=270544960") != NULL);
    snprintf(needle, sizeof needle,
             "UNKNOWN-PROFILE-HALT trigger=%s written=%04x host=",
             trigger, new_value);
    CHECK(strstr(log, needle) != NULL);
}

static void run_p04_fault_case(Dsp54BridgeCtx *c,
                               Dsp54RfProtocol protocol, uint16_t old_value,
                               int tick_entry, uint16_t new_value,
                               const char *status,
                               const char *trigger)
{
    int saved_stderr = -1;
    FILE *log;
    char *text;
    P04FaultSnapshot before, after;
    CobbaRfState *rf = bridge_test_radio(c);
    DspRadioPort radio;
    unsigned char *handset_before = malloc(sizeof rf->handset);

    c->tick_svc.radio.dsp_image_protocol = (uint8_t)protocol;
    radio = c->tick_svc.radio;
    c->port4_latch = old_value;
    c->sem.host_cycle = 270544960u;
    before = p04_fault_snapshot(c);
    CHECK(handset_before != NULL);
    if (handset_before)
        memcpy(handset_before, &rf->handset, sizeof rf->handset);
    log = p04_fault_log_begin(&saved_stderr);
    mad2_dsp_c54x_test_unknown_profile_halt(1, 1);
    if (tick_entry)
        c54x_tick(c, &c->tick_svc);
    else
        c54x_port_write(c, 0x04u, new_value);
    text = p04_fault_log_end(log, saved_stderr);
    mad2_dsp_c54x_test_unknown_profile_halt(0, 1);
    after = p04_fault_snapshot(c);

    check_p04_fault_snapshot(&before, &after);
    if (handset_before) {
        CHECK(memcmp(handset_before, &rf->handset, sizeof rf->handset) == 0);
        free(handset_before);
    }
    check_p04_fault_log(text, &radio, status, protocol, old_value, new_value,
                        trigger, c->dsp != NULL);
    free(text);
}

static void run_unknown_p04_observation_case(Dsp54BridgeCtx *c,
                                            Dsp54RfProtocol protocol,
                                            uint16_t old_value,
                                            uint16_t new_value)
{
    int saved_stderr = -1;
    FILE *log;
    char *text;
    c->tick_svc.radio.dsp_image_protocol = (uint8_t)protocol;
    c->port4_latch = old_value;
    c->sem.host_cycle = 270544960u;
    mad2_dsp_c54x_test_unknown_profile_halt(1, 1);
    log = p04_fault_log_begin(&saved_stderr);
    c54x_port_write(c, 0x04u, new_value);
    text = p04_fault_log_end(log, saved_stderr);
    mad2_dsp_c54x_test_unknown_profile_halt(0, 1);

    CHECK(c->port4_latch == new_value);
    CHECK(text != NULL);
    if (text) {
        const char *row = strstr(text,
            "RF-EDGE-UNKNOWN-OBSERVED status=unknown");
        const char *ordinal = row ? strstr(row, "ordinal=") : NULL;
        CHECK(row != NULL);
        if (row) {
            char expected[128];
            snprintf(expected, sizeof expected,
                     "protocol=%u port=P04 old=%04x new=%04x ordinal=",
                     (unsigned)protocol, old_value, new_value);
            CHECK(strstr(text, expected) != NULL);
        }
        CHECK(ordinal != NULL && ordinal[8] >= '1' && ordinal[8] <= '9');
        CHECK(strstr(text, "RF-EDGE-POLICY-HALT") == NULL);
        CHECK(strstr(text, "UNKNOWN-PROFILE-HALT") == NULL);
        free(text);
    }
}

/* PORTW reads its operand from the word immediately after the
 * instruction. The callback must report the issuing PC, not the operand. */
static void emit_port_write(Dsp54 *adapter, uint16_t port, uint16_t value)
{
    const uint16_t operand = DSP_FIXTURE_PC + 3;
    const uint8_t code[] = {
        0x75, 0xf8, operand >> 8, (uint8_t)operand,
        port >> 8, (uint8_t)port, value >> 8, (uint8_t)value,
    };
    dsp54_fixture_program(adapter, code, sizeof code);
    /* The ROM6 adapter adds one posted write clock to the three-word
     * PORTW. The callback runs at issue and retirement follows at four. */
    CHECK(dsp54_step_cycles(adapter, 3) == 0);
    CHECK(dsp54_step_cycles(adapter, 1) == 1);
}

/* Monitor tokens must preserve both the read selection and exact PORTW PC.
 * Use real core instructions so this exercises the actual installed hooks. */
static void test_monitor_port_selection(Dsp54 *core, Dsp54BridgeCtx *c,
                                        CobbaRfState *rf)
{
    const uint8_t read_p0f[] = {0x74, 0x08, 0x00, 0x0f}; /* PORTR P0F, @8 */
    Dsp54RfMonitorBinding binding = {0};
    CobbaRfSampleObserverContext observer = {.rf = rf};
    for (unsigned i = 0; i < 2; ++i) {
        if (!i) {
            CHECK(dsp54_rf_monitor_attach(c, core, rf, &binding, &observer, NULL));
            CHECK(dsp54_port_opaque(core) == &binding);
        } else {
            dsp54_rf_monitor_detach(&binding);
            CHECK(dsp54_port_opaque(core) == c);
        }
        int saved = -1;
        FILE *log = p04_fault_log_begin(&saved);
        const unsigned before = g_hot_env.port_trace.remaining;
        dsp54_fixture_program(core, read_p0f, sizeof read_p0f);
        for (unsigned n = 0; n < 8 && !dsp54_step_cycles(core, 1); ++n) {}
        emit_port_write(core, 0x0fu, 0x0ed8u);
        char *report = p04_fault_log_end(log, saved);
        CHECK(report != NULL);
        CHECK(g_hot_env.port_trace.remaining + 2u == before);
        if (report) {
            CHECK(strstr(report, "PORTLEDGER dir=R pa=0f") != NULL);
            CHECK(strstr(report, "PORTLEDGER dir=W pa=0f val=0ed8") != NULL);
            CHECK(strstr(report, "pc=0e00 pc_source=portw") != NULL);
            free(report);
        }
    }
}

/* Runs inside the isolated child before installing the exact-PC profile. */
static void test_port_ledger_filter(void)
{
    Dsp54PortTrace trace;
    const char *bad[] = {"", "1", "2,1", "0,15x", "0,18446744073709551616"};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        CHECK(setenv("DSP54_PORTLEDGER_HOST", bad[i], 1) == 0);
        dsp54_port_trace_configure(&trace);
        CHECK(trace.remaining == 0u);
    }
    CHECK(setenv("DSP54_PORTLEDGER_HOST", "20,25", 1) == 0);
    CHECK(unsetenv("DSP54_PORTLEDGER_PORTS") == 0);
    dsp54_port_trace_configure(&trace);
    CHECK(!dsp54_port_ledger_accept(&trace, 19, 3));
    CHECK(!dsp54_port_ledger_accept(&trace, 26, 3));
    CHECK(!dsp54_port_ledger_accept(&trace, 24, 0x27));
    CHECK(trace.remaining == 65536u);
    CHECK(dsp54_port_ledger_accept(&trace, 20, 3));
    CHECK(dsp54_port_ledger_accept(&trace, 25, 0x0f));
    CHECK(trace.remaining == 65534u);

    CHECK(setenv("DSP54_PORTLEDGER_PORTS", "27,ff", 1) == 0);
    dsp54_port_trace_configure(&trace);
    CHECK(unsetenv("DSP54_PORTLEDGER_PORTS") == 0);
    trace.remaining = 2;
    CHECK(!dsp54_port_ledger_accept(&trace, 21, 3));
    CHECK(!dsp54_port_ledger_accept(&trace, 21, 0x127));
    CHECK(dsp54_port_ledger_accept(&trace, 22, 0xff));
    CHECK(dsp54_port_ledger_accept(&trace, 22, 0x27));
    CHECK(!dsp54_port_ledger_accept(&trace, 22, 0x27));
}

static void run_p04_exact_pc_case(int private_obs_enabled)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    Dsp54 *adapter = NULL;
    CobbaRfState *rf;
    CobbaRfOwner owner;
    Dsp54RfEdgePcStatus pc_status;
    P04FaultSnapshot before, after;
    int saved_stderr = -1;
    FILE *log;
    char *text;
    char *p0f_text;
    uint16_t projected_pc = 0xFFFFu;
    unsigned char *handset_before;

    if (private_obs_enabled)
        setenv("DSP54_PRIVATE_OBS", "1", 1);
    else
        unsetenv("DSP54_PRIVATE_OBS");
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_NODROM", "1", 1);
    test_port_ledger_filter();
    setenv("DSP54_PORTLEDGER_HOST", "0,999999999999", 1);
    setenv("DSP54_PORTLEDGER_PORTS", "0f", 1);
    setenv("DSP54_PORTLEDGER_PC", "1", 1);
    setenv("DSP54_A5_P0F_CONTRACT", "1", 1);

    pc_status = dsp54_rf_edge_private_pc_status(0, &projected_pc);
    CHECK(pc_status == (private_obs_enabled
        ? DSP54_RF_EDGE_PC_CORE_UNAVAILABLE
        : DSP54_RF_EDGE_PC_PRIVATE_DISABLED));
    CHECK(projected_pc == 0u);

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    c->cosim_active = 1;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM3;
    c->port4_latch = 0x0834u;
    c->sem.host_cycle = 270544960u;
    rf = bridge_test_radio(c);
    CHECK(rf != NULL);
    if (rf) {
        owner = cobba_rf_owner_from_state(rf);
        cobba_rf_clock_scan_block(&owner, 1u, 32u);
        CHECK(cobba_rf_fifo_count(&owner) > 0u);
    }
    handset_before = rf ? malloc(sizeof rf->handset) : NULL;
    CHECK(rf == NULL || handset_before != NULL);
    if (rf && handset_before)
        memcpy(handset_before, &rf->handset, sizeof rf->handset);
    before = p04_fault_snapshot(c);
    dsp54_bridge_activate_ctx(c);

    adapter = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
    CHECK(adapter != NULL);
    if (adapter) {
        dsp54_bridge_connect_ports(adapter, c, c);
    }
    log = p04_fault_log_begin(&saved_stderr);
    mad2_dsp_c54x_test_unknown_profile_halt(1, 1);
    dsp54_rf_edge_fault_test_termination(1, 1);
    if (adapter)
        emit_port_write(adapter, 0x04u, 0x0032u);
    text = p04_fault_log_end(log, saved_stderr);

    CHECK(text != NULL);
    if (text) {
        CHECK(strstr(text, "RF-EDGE-POLICY-HALT status=unsupported") != NULL);
        CHECK(strstr(text, "port=P04 old=0834 new=0032") != NULL);
        CHECK(strstr(text, "dsp_pc=0e00") != NULL);
        CHECK(strstr(text, "UNKNOWN-PROFILE-HALT "
                           "trigger=rf-edge-p04-0032-unsupported ") != NULL);
        free(text);
    }
    after = p04_fault_snapshot(c);
    check_p04_fault_snapshot(&before, &after);
    if (rf && handset_before) {
        CHECK(memcmp(handset_before, &rf->handset, sizeof rf->handset) == 0);
        free(handset_before);
    }
    mad2_dsp_c54x_test_unknown_profile_halt(0, 1);
    dsp54_rf_edge_fault_test_termination(0, 1);

    /* The HPI bus is already bound at machine creation. A rejected
     * P04 must leave the startup ledger untouched for the first P0F. */
    CHECK(g_hot_env.init && g_hot_env.port_trace.include_pc);
    CHECK(g_hot_env.port_trace.remaining == 65536u);
    log = p04_fault_log_begin(&saved_stderr);
    if (adapter)
        emit_port_write(adapter, 0x0Fu, 0x0ED8u);
    if (adapter)
        c54x_port_write(c, 0x0Fu, 0x0ED8u);
    p0f_text = p04_fault_log_end(log, saved_stderr);
    CHECK(g_hot_env.port_trace.remaining == 65534u);
    CHECK(p0f_text != NULL);
    if (p0f_text) {
        const char *first_row = strstr(p0f_text,
            "PORTLEDGER dir=W pa=0f val=0ed8");
        const char *first_end = first_row ? strchr(first_row, '\n') : NULL;
        const char *exact_pc = first_row
            ? strstr(first_row, "pc=0e00 pc_source=portw") : NULL;
        const char *legacy_pc = private_obs_enabled
            ? "pc=unavailable(core-not-initialized) pc_source=private"
            : "pc=unavailable(private-observation-disabled) pc_source=private";

        CHECK(first_row != NULL);
        CHECK(first_end != NULL && exact_pc != NULL && exact_pc < first_end);
        CHECK(strstr(p0f_text, legacy_pc) != NULL);
        /* The fixture has a writer PC but no attached bridge core. */
        CHECK(strstr(p0f_text, "pc=0e00 pc_source=portw sp=unavailable") != NULL);
        CHECK(strstr(p0f_text,
                     "\"writer_pc_available\":true,\"writer_pc\":\"0x0e00\"") != NULL);
        CHECK(strstr(p0f_text,
                     "\"writer_pc_available\":false,\"writer_pc\":\"unavailable\"") != NULL);
        free(p0f_text);
    }
    if (adapter && rf)
        test_monitor_port_selection(adapter, c, rf);
    if (adapter)
        dsp54_destroy(adapter);
    dsp54_bridge_activate_ctx(NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_p04_exact_pc_private_obs_matrix(void)
{
    int private_obs_enabled;
    const char *old_portledger_pc = getenv("DSP54_PORTLEDGER_PC");
    int had_portledger_pc = old_portledger_pc != NULL;
    char *saved_portledger_pc = NULL;

    if (had_portledger_pc) {
        size_t saved_len = strlen(old_portledger_pc) + 1u;
        saved_portledger_pc = malloc(saved_len);
        CHECK(saved_portledger_pc != NULL);
        if (!saved_portledger_pc)
            return;
        memcpy(saved_portledger_pc, old_portledger_pc, saved_len);
    }

    /* The focused entry is invoked before the main bridge suite initializes
     * the diagnostic policy. Forking here gives each setting a fresh policy
     * cache while exercising the same PORTW adapter and RF-edge path. Set the
     * cached port-PC observer knob before forking so both children inherit it,
     * then restore the caller's environment for later bridge tests. */
    CHECK(setenv("DSP54_PORTLEDGER_PC", "1", 1) == 0);
    for (private_obs_enabled = 0; private_obs_enabled <= 1;
         ++private_obs_enabled) {
        pid_t child = fork();
        int child_status = 0;

        CHECK(child >= 0);
        if (child < 0)
            continue;
        if (child == 0) {
            failures = 0;
            run_p04_exact_pc_case(private_obs_enabled);
            _exit(failures == 0 ? 0 : 1);
        }
        if (waitpid(child, &child_status, 0) != child) {
            CHECK(0 && "wait for exact-PC provenance child");
            continue;
        }
        CHECK(WIFEXITED(child_status));
        if (WIFEXITED(child_status))
            CHECK(WEXITSTATUS(child_status) == 0);
    }
    if (had_portledger_pc)
        CHECK(setenv("DSP54_PORTLEDGER_PC", saved_portledger_pc, 1) == 0);
    else
        CHECK(unsetenv("DSP54_PORTLEDGER_PC") == 0);
    free(saved_portledger_pc);
}

/* ROM4 can reprogram the fine comparator and replace the capture
 * image while the receiver remains closed. Only the second and third
 * P29 writes of an acquisition require an open gate. */
static void test_closed_acquisition_setup(void)
{
    Dct3Machine mach;
    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    dsp54_bridge_activate_ctx(c);
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c->port3_latch = 0x0104u;
    c->rx.epoch = FCCH_EPOCH_READY;
    c->rx.origin_qs = 50000u;
    c->sem.host_cycle = 660000u;
    c->frame_tick_next = 720000u;
    c54x_port_write(c, 0x04u, 0x0299u);
    c54x_port_write(c, 0x29u, 0x032au);
    CHECK(c->rx.capture_step == 1u && c->rx.acquisition_step == 1u);
    c54x_port_write(c, 0x0fu, 0x09c4u);
    CHECK(ctsi_rx_profile_known());
    CHECK(!ctsi_rx_immediate_block_profile_active());
    CHECK(!ctsi_rx_short_block_profile_active());

    /* A repeated P04 consumes the old capture setup only. */
    c54x_port_write(c, 0x04u, 0x0299u);
    CHECK(c->rx.capture_step == 0u && c->rx.acquisition_step == 1u);
    c54x_port_write(c, 0x0fu, 0x3a98u);
    CHECK(ctsi_rx_profile_known());
    CHECK(!ctsi_rx_immediate_block_profile_active());
    CHECK(!c->sem.rxstream_on && !c->rf_block_next);
    CHECK(c->frame_tick_next == 720000u);

    c->rx.acquisition_step = 2u;
    CHECK(!ctsi_rx_profile_known());
    c->rx.acquisition_step = 1u;
    c->rx.capture_step = 2u;
    CHECK(!ctsi_rx_profile_known());
    c->rx.capture_step = 0u;
    c->rx.capture_selected = 1u;
    CHECK(!ctsi_rx_profile_known());
    c->rx.capture_selected = 0u;
    c->rx.compare_selected = 1u;
    CHECK(!ctsi_rx_profile_known());
    c->rx.compare_selected = 0u;
    c->rf_block_next = 670000u;
    CHECK(!ctsi_rx_profile_known());
    c->rf_block_next = 0u;
    c->sem.rxstream_on = 1u;
    CHECK(!ctsi_rx_profile_known());
    c->sem.rxstream_on = 0u;
    c->port4_latch = 0x0834u;
    CHECK(!ctsi_rx_profile_known());
    c->port4_latch = 0x0299u;
    c->rx.epoch = FCCH_EPOCH_IDLE;
    CHECK(!ctsi_rx_profile_known());
    c->rx.epoch = FCCH_EPOCH_READY;
    c->rx.origin_qs = 0u;
    CHECK(!ctsi_rx_profile_known());
    c->rx.origin_qs = 50000u;
    c->frame_tick_next = c->sem.host_cycle;
    CHECK(!ctsi_rx_profile_known());
    c->frame_tick_next = 720000u;
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    CHECK(!ctsi_rx_profile_known());
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    CHECK(ctsi_rx_profile_known());
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(ctsi_rx_immediate_block_profile_active());
    dsp54_bridge_activate_ctx(NULL);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void test_p04_outcome_matrix(void)
{
    static const uint16_t rom4_observed[] = {
        0x0000u, 0x0032u, 0x0299u, 0x03E8u,
        0x0834u, 0x0884u, 0x08D4u, 0x0924u, 0x0974u, 0x3A98u,
    };
    static const uint16_t rom6_observed[] = {
        0x0000u, 0x0032u, 0x00EBu, 0x00EEu, 0x012Cu, 0x0174u, 0x017Cu,
        0x0180u, 0x0252u, 0x03E8u, 0x10FEu, 0x1288u, 0x12B0u,
        0x3A98u,
    };
    size_t i;

    for (i = 0u; i < sizeof rom4_observed / sizeof rom4_observed[0]; ++i)
        CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4,
                                   rom4_observed[i]) ==
              (rom4_observed[i] == 0x0032u
               ? DSP54_RF_P04_HANDLED
               : DSP54_RF_P04_MODELED_PASS_THROUGH));
    for (i = 0u; i < sizeof rom6_observed / sizeof rom6_observed[0]; ++i)
        CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6,
                                   rom6_observed[i]) ==
              (rom6_observed[i] == 0x0032u
               ? DSP54_RF_P04_HANDLED
               : DSP54_RF_P04_MODELED_PASS_THROUGH));

    /* The ROM6 words 10FE/0180 are observed inputs only; no per-word
     * meaning is guessed at this boundary. */
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x10FEu) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x0180u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x0252u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x00EBu) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x00EEu) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x0252u) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x00EEu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x00EBu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM3, 0x0252u) ==
          DSP54_RF_P04_UNSUPPORTED);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM3, 0x00EEu) ==
          DSP54_RF_P04_UNSUPPORTED);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM3, 0x00EBu) ==
          DSP54_RF_P04_UNSUPPORTED);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x0252u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x3A98u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x03E8u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x00EEu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x00EBu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x08D4u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x08D4u) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x0924u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x0924u) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x0974u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x0974u) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM4, 0x00ACu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM6, 0x00ACu) ==
          DSP54_RF_P04_UNKNOWN);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM3, 0x0032u) ==
          DSP54_RF_P04_UNSUPPORTED);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_ROM5, 0x0000u) ==
          DSP54_RF_P04_MODELED_PASS_THROUGH);
    CHECK(dsp54_rf_p04_outcome(DSP54_RF_PROTOCOL_UNKNOWN, 0x0000u) ==
          DSP54_RF_P04_UNKNOWN);

    /* P04 classification reports only the exact observed outcome and whether
     * strict preflight applies. Timing is owned by the selected bridge. */
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM4, 0x0032u)
              .tick_preflight == 1u);
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM6, 0x0032u)
              .tick_preflight == 1u);
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM6, 0x0252u)
              .tick_preflight == 0u);
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM3, 0x0032u)
              .tick_preflight == 1u);
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM5, 0x0032u)
              .tick_preflight == 1u);
    CHECK(dsp54_rf_p04_result(DSP54_RF_PROTOCOL_UNKNOWN, 0x0032u)
              .tick_preflight == 1u);

    {
        Dsp54RfP04Result rom4_plussa = dsp54_rf_p04_result_for_topology(
            DSP54_RF_PROTOCOL_ROM4, 0x0299u,
            model_5110.rf_topology);
        Dsp54RfP04Result rom4_hagar = dsp54_rf_p04_result_for_topology(
            DSP54_RF_PROTOCOL_ROM4, 0x0299u, model_3310.rf_topology);
        Dsp54RfP04Result rom4_unknown_topology =
            dsp54_rf_p04_result_for_topology(
                DSP54_RF_PROTOCOL_ROM4, 0x0299u,
                DSP54_RF_TOPOLOGY_UNKNOWN);
        Dsp54RfP04Result rom4_setup =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM4, 0x0299u);
        Dsp54RfP04Result rom4_handled =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM4, 0x0032u);
        Dsp54RfP04Result rom4_legacy =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM4, 0x0834u);
        Dsp54RfP04Result rom3_ordinary =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM3, 0x0032u);
        Dsp54RfP04Result rom5_ordinary =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM5, 0x0032u);
        Dsp54RfP04Result unknown_ordinary =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_UNKNOWN, 0x0032u);
        Dsp54RfP04Result rom6_ordinary =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM6, 0x0032u);
        Dsp54RfP04Result rom6_unknown =
            dsp54_rf_p04_result(DSP54_RF_PROTOCOL_ROM6, 0x0299u);

        CHECK(model_5110.rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU);
        CHECK(model_3310.rf_topology == DSP54_RF_TOPOLOGY_HAGAR);
        CHECK(dsp54_rf_rach_tx_origin(DSP54_RF_PROTOCOL_ROM6, 1,
            DSP54_RF_TOPOLOGY_SUMMA_CRFU3, 10, 12).report_edge == DSP54_RF_RACH_REPORT_AIR_EDGE);
        CHECK(dsp54_rf_rach_tx_origin(DSP54_RF_PROTOCOL_ROM5, 1,
            DSP54_RF_TOPOLOGY_SUMMA_CRFU3, 10, 12).kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED);
        CHECK(dsp54_rf_rach_tx_origin(DSP54_RF_PROTOCOL_ROM4, 1,
            DSP54_RF_TOPOLOGY_SUMMA_CRFU3, 10, 12).kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED);
        CHECK(rom4_plussa.capture_geometry.ordinary_lead_qs == 8u);
        CHECK(rom4_plussa.capture_geometry.assigned_lead_qs == 8u);
        CHECK(rom4_plussa.capture_geometry.start_alignment_qs == 0u);
        CHECK(rom4_hagar.capture_geometry.ordinary_lead_qs == 64u);
        CHECK(rom4_hagar.capture_geometry.assigned_lead_qs == 64u);
        CHECK(rom4_hagar.capture_geometry.start_alignment_qs == 2u);
        CHECK(rom4_unknown_topology.capture_geometry.ordinary_lead_qs == 64u);
        CHECK(rom4_setup.capture_geometry.ordinary_lead_qs == 64u);
        CHECK(rom4_setup.capture_geometry.assigned_lead_qs == 64u);
        CHECK(rom4_setup.capture_geometry.start_alignment_qs == 2u);
        CHECK(rom4_handled.capture_geometry.ordinary_lead_qs == 64u);
        CHECK(rom4_handled.capture_geometry.assigned_lead_qs == 64u);
        CHECK(rom4_handled.capture_geometry.start_alignment_qs == 2u);
        CHECK(rom4_legacy.capture_geometry.ordinary_lead_qs == 64u);
        CHECK(rom4_legacy.capture_geometry.assigned_lead_qs == 64u);
        CHECK(rom4_legacy.capture_geometry.start_alignment_qs == 2u);
        CHECK(rom3_ordinary.capture_geometry.ordinary_lead_qs == 0u);
        CHECK(rom3_ordinary.capture_geometry.assigned_lead_qs == 0u);
        CHECK(rom3_ordinary.capture_geometry.start_alignment_qs == 0u);
        CHECK(rom5_ordinary.capture_geometry.ordinary_lead_qs == 0u);
        CHECK(rom5_ordinary.capture_geometry.assigned_lead_qs == 0u);
        CHECK(rom5_ordinary.capture_geometry.start_alignment_qs == 0u);
        CHECK(unknown_ordinary.capture_geometry.ordinary_lead_qs == 0u);
        CHECK(unknown_ordinary.capture_geometry.assigned_lead_qs == 0u);
        CHECK(unknown_ordinary.capture_geometry.start_alignment_qs == 0u);
        CHECK(rom6_ordinary.capture_geometry.ordinary_lead_qs == 0u);
        CHECK(rom6_ordinary.capture_geometry.assigned_lead_qs == 0u);
        CHECK(rom6_ordinary.capture_geometry.start_alignment_qs == 0u);
        CHECK(rom6_unknown.capture_geometry.ordinary_lead_qs == 0u);
        CHECK(rom6_unknown.capture_geometry.assigned_lead_qs == 0u);
        CHECK(rom6_unknown.capture_geometry.start_alignment_qs == 0u);
    }
}

static void test_p04_edge_faults_are_early(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    CobbaRfOwner owner;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    /* This fixture exercises the strict selected-ROM co-sim contract. */
    c->cosim_active = 1;
    c->tick_svc = machine_dsp_tick_services(&mach);
    dsp54_bridge_activate_ctx(c);

    /* Leave real queued samples behind so an accidental FIFO drain/flush is
     * visible in the state comparison for both the write and restored-tick
     * fault paths. */
    owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    cobba_rf_clock_scan_block(&owner, 1u, 32u);
    CHECK(cobba_rf_fifo_count(&owner) > 0u);

    c->port3_latch = 0x0121u;
    c->rf_frame_counter.fine_deadline = 0x12345678u;
    c->rf_frame_counter.counter.top = 5000u;
    c->rf_frame_counter.fine_matches = 19u;
    c->sem.ctsi_port0f_generation = 23u;
    c->rf_frame_counter.compare = 0x0ED8u;
    c->rf_block_next = 0x23456789u;
    c->rf_block_generation = 29u;

    run_p04_fault_case(c, DSP54_RF_PROTOCOL_ROM3, 0x0834u, 0, 0x0032u,
                       "unsupported", "rf-edge-p04-0032-unsupported");
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_UNKNOWN,
                                     0x0834u, 0x0032u);
    run_p04_fault_case(c, DSP54_RF_PROTOCOL_ROM3, 0x0032u, 1, 0x0032u,
                       "unsupported", "rf-edge-p04-0032-tick");
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_UNKNOWN,
                                     0x0032u, 0x0032u);

    /* Unknown classifications remain observational for every protocol. */
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_ROM4,
                                     0x0834u, 0x00ACu);
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_ROM6,
                                     0x0180u, 0x00ACu);
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_UNKNOWN,
                                     0x0834u, 0x00ACu);
    run_p04_fault_case(c, DSP54_RF_PROTOCOL_ROM3, 0x0834u, 0, 0x012Cu,
                       "unsupported", "rf-edge-p04-unsupported");
    run_unknown_p04_observation_case(c, DSP54_RF_PROTOCOL_ROM5,
                                     0x0032u, 0x00ACu);

    /* HLE/pass-through mode leaves an unknown P04 word to the real port
     * dispatcher, whose modeled latch is the observable contract here. */
    c->cosim_active = 0;
    c->port4_latch = 0x0032u;
    c54x_port_write(c, 0x04u, 0x00ACu);
    CHECK(c->port4_latch == 0x00ACu);

    dsp54_bridge_activate_ctx(NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_p04_fault_host_port(void)
{
    static const struct {
        Dsp54RfEdgePcStatus status;
        uint16_t pc;
        const char *expected;
    } pc_cases[] = {
        { DSP54_RF_EDGE_PC_PRIVATE_DISABLED, 0xBEEFu,
          "unavailable(private-observation-disabled)" },
        { DSP54_RF_EDGE_PC_CORE_UNAVAILABLE, 0xBEEFu,
          "unavailable(core-not-initialized)" },
        { DSP54_RF_EDGE_PC_AVAILABLE, 0x0000u, "0000" },
        { DSP54_RF_EDGE_PC_AVAILABLE, 0xBEEFu, "beef" },
    };
    unsigned i;
    pid_t child;
    int child_status = 0;

    dsp54_rf_edge_fault_test_termination(1, 1);
    for (i = 0u; i < sizeof pc_cases / sizeof pc_cases[0]; ++i) {
        Dsp54RfEdgeTraceEvent event = {
            .kind = DSP54_RF_EDGE_FAULT_UNKNOWN,
            .pc_status = pc_cases[i].status,
            .context_available = 0u,
            .image_id = 6u, .synth_model = 3u, .rf_topology = 2u,
            .image_error = 1u, .protocol = 0u,
            .port = 0x04u, .old_value = 0x0834u, .new_value = 0x0032u,
            .dsp_pc = pc_cases[i].pc,
            .host_cycle = 270544960u, .mono_cycle = 270544961u,
            .dsp_steps = 270544962u,
        };
        Dsp54RfEdgeTraceEvent before = event;
        int saved_stderr = -1;
        FILE *log = p04_fault_log_begin(&saved_stderr);
        char *text;
        char expected_pc[96];
        dsp54_rf_edge_fault_emit(&event);
        text = p04_fault_log_end(log, saved_stderr);
        CHECK(memcmp(&before, &event, sizeof event) == 0);
        CHECK(dsp54_rf_edge_fault_test_termination_count() == 0u);
        CHECK(text != NULL);
        if (text) {
            CHECK(strstr(text, "RF-EDGE-POLICY-POSTMORTEM unavailable") != NULL);
            CHECK(strstr(text, "projected_image=6/synth:3/topology:2") != NULL);
            CHECK(strstr(text, "port=P04 old=0834 new=0032") != NULL);
            CHECK(strstr(text, "host=270544960 rtc=270544961 dsp=270544962") != NULL);
            snprintf(expected_pc, sizeof expected_pc, "dsp_pc=%s host=",
                     pc_cases[i].expected);
            CHECK(strstr(text, expected_pc) != NULL);
            if (pc_cases[i].status != DSP54_RF_EDGE_PC_AVAILABLE)
                CHECK(strstr(text, "dsp_pc=beef") == NULL);
        }
        free(text);
    }
    /* Formatting never chooses termination.  The application fault port
     * returns only under its dedicated test hook and exits with fault status
     * in a child when that hook is disabled. */
    dsp54_rf_edge_fault_terminate();
    CHECK(dsp54_rf_edge_fault_test_termination_count() == 1u);
    dsp54_rf_edge_fault_test_termination(0, 1);
    child = fork();
    CHECK(child >= 0);
    if (child == 0) {
        dsp54_rf_edge_fault_terminate();
        _exit(99);
    }
    if (child > 0) {
        CHECK(waitpid(child, &child_status, 0) == child);
        CHECK(WIFEXITED(child_status));
        CHECK(WEXITSTATUS(child_status) == 1);
    }
}

static void test_rach_tx_origin_contract(void)
{
    const uint64_t frame_boundary =
        (((UINT64_C(1) << 32) / UINT64_C(5000)) + UINT64_C(1)) *
        UINT64_C(5000);
    const uint64_t request_cycle = frame_boundary - UINT64_C(1);
    const uint64_t release_cycle = frame_boundary + UINT64_C(123);
    Dsp54RfRachTxOrigin origin;
    static const Dsp54RfProtocol unsupported_plussa[] = {
        DSP54_RF_PROTOCOL_ROM3,
        DSP54_RF_PROTOCOL_ROM5,
        DSP54_RF_PROTOCOL_UNKNOWN,
    };
    unsigned i;

    CHECK(release_cycle > request_cycle);
    CHECK(request_cycle > UINT32_MAX);

    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM4, 1, DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_REQUEST_EDGE);
    CHECK(origin.air_start_cycle == release_cycle);

    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM6, 1, DSP54_RF_TOPOLOGY_HAGAR,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_AIR_EDGE);
    CHECK(origin.air_start_cycle == release_cycle);

    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM5, 1, DSP54_RF_TOPOLOGY_HAGAR,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_AIR_EDGE);
    CHECK(origin.air_start_cycle == release_cycle);

    /* Zero is a valid release timestamp, not an unset sentinel. */
    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM4, 1, DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
        0u, 0u);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_REQUEST_EDGE);
    CHECK(origin.air_start_cycle == 0u);
    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM6, 1, DSP54_RF_TOPOLOGY_HAGAR, 0u, 0u);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_AIR_EDGE);
    CHECK(origin.air_start_cycle == 0u);

    for (i = 0u; i < sizeof unsupported_plussa / sizeof unsupported_plussa[0]; ++i) {
        origin = dsp54_rf_rach_tx_origin(
            unsupported_plussa[i], 1, DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
            request_cycle, release_cycle);
        CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED);
        CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_UNMODELED);
        CHECK(origin.air_start_cycle == 0u);
    }
    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM4, 0, DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_UNMODELED);
    CHECK(origin.air_start_cycle == 0u);
    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM4, 1, DSP54_RF_TOPOLOGY_UNKNOWN,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_REQUEST_EDGE);
    CHECK(origin.air_start_cycle == release_cycle);

    origin = dsp54_rf_rach_tx_origin(
        DSP54_RF_PROTOCOL_ROM6, 1, DSP54_RF_TOPOLOGY_UNKNOWN,
        request_cycle, release_cycle);
    CHECK(origin.kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED);
    CHECK(origin.report_edge == DSP54_RF_RACH_REPORT_UNMODELED);
    CHECK(origin.air_start_cycle == 0u);
}

int dsp54_rf_edge_faults_test(void)
{
    failures = 0;
    if (getenv("DSP54_P04_EDGE_TEST"))
        test_p04_exact_pc_private_obs_matrix();
    test_closed_acquisition_setup();
    test_p04_outcome_matrix();
    test_p04_fault_host_port();
    test_p04_edge_faults_are_early();
    test_rach_tx_origin_contract();
    return failures;
}
