/* Focused bridge-contract characterization tests (dsp54 refactor Unit 1).
 *
 * Pins the CURRENT dispatch/lifecycle contracts of the DspOps backend seam
 * before the bridge is refactored onto an owned context:
 *
 *   - backend precedence: dsp_override > model->dsp > none
 *     (mad2.h mad2_active_dsp; mad2_bus.c read/write dispatch)
 *   - read fall-through: a DspOps read returning 0 lets the normal path run
 *   - handled-read short-circuit returns the ops value
 *   - runtime scheduler trio contract: sync_cycle always; advance_to only
 *     when next_wake <= rtc_mono or next_wake absent; tick always
 *     (machine/scheduler.c DSP pump block)
 *
 */
#include "dsp54_bridge_test_common.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_coded_xcch_tx.h"
#include "harness/dsp_image_request.h"
#include "gsm/radio/radio_contract.h"
#include "gsm/radio/radio_acquisition.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_rf_phase_contract.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "dsp54_rf_signal_join_bridge.h"
#include "gsm/radio/radio_owner.h"
#include "machine/dsp_domain.h"

extern Dsp54RfProducerResult dsp54_bridge_pa09_probe_service(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle,
    struct CobbaRfOwner *owner);

extern int dsp54_bridge_rom6_output_contract_tests(void);
extern int dsp54_ring_snapshot_contract_test(int replacement);
extern int dsp54_bridge_rom6_request_contract_tests(void);
extern int dsp54_bridge_synth_p0f_contract_tests(void);
extern int dsp54_bridge_descriptor_oracle_contract_tests(void);
extern int dsp54_bridge_descriptor_oracle_child_dispatch(int argc,
                                                         char **argv);
extern void ctsi_rx_block_async_service(Dsp54MachineStamp now,
                                        struct CobbaRfState *rf);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
extern int dsp54_bridge_test_pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure);
#endif
extern void dsp54_bridge_test_rf_fifo_counter_fault(unsigned counter);
#if defined(DSP54_TEST_HOOKS)
extern void dsp54_bridge_pa09_test_load_sch_window(const int16_t *window,
                                                    unsigned count);
extern void dsp54_bridge_pa09_test_clear_sch_window(void);
extern void dsp54_bridge_test_pa09_defer_trace(
    const Dsp54Pa09CompareState *state);
extern void dsp54_bridge_test_pa09_origin_latch_trace(
    const Dsp54RfProducerRequest *request, const Dsp54BridgeCtx *bridge,
    const Dsp54Pa09AcquisitionBlock *block,
    Dsp54Pa09AcquisitionBlockResult result,
    uint8_t acquisition_invalid_before,
    uint8_t acquisition_pending_before,
    uint8_t acquisition_valid_before,
    uint8_t phase_capture_pending,
    uint64_t bts_clock_qs, uint64_t bts_phase_qs, uint64_t bts_emit_qs,
    uint64_t source_window_qs, uint64_t source_current_qs,
    int source_window_valid);
extern void dsp54_rf_signal_join_fcch_phase_trace_test_reset(void);
#endif


static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

#include "test_dsp54_codec_audio.h"

static void run_fresh_contract_child(const char *mode)
{
    int status = 0; pid_t pid = fork(); CHECK(pid >= 0);
    if (pid == 0) {
        if (!strcmp(mode, "--pa09-natural-phase-child")) {
            char *const child_argv[] = {
                "dct3_test_dsp54_bridge_contracts", (char *)mode, NULL
            };
            char *const child_env[] = { NULL };
            execve("/proc/self/exe", child_argv, child_env);
            _exit(127);
        }
        execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
              mode, (char *)NULL); _exit(127);
    }
    if (pid > 0) { CHECK(waitpid(pid, &status, 0) == pid); CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS); }
}

static Dsp54ImageResolveError init_with_env(Dct3Machine *machine,
                                             const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_init_with_image_request(machine, profile, &request);
}
#define machine_init(machine, profile) init_with_env(machine, profile)

/* DARAMREADTRACE's edge seam is intentionally exercised directly here: the
 * native bridge test already links the real C54x wrapper, while a blank core
 * keeps this check deterministic and independent of firmware/RF progress.
 * Output/cap assertions are made by the focused test invocation's stderr
 * contract (the callback itself remains read-only). */
static void test_daramreadtrace_edge_contract(void)
{
    Dsp54 *dsp = dsp54_create(NULL, 0u);
    CHECK(dsp != NULL);
    if (!dsp)
        return;
    dsp54_set_pc(dsp, 0x1234u);
    dsp54_diag_daramreadtrace_edge(dsp, C54X_EDGE_SPACE_DATA,
                                   C54X_EDGE_ACCESS_READ, 0x0100u, 0xCAFEu);
    dsp54_diag_daramreadtrace_edge(dsp, C54X_EDGE_SPACE_DATA,
                                   C54X_EDGE_ACCESS_READ, 0x0100u, 0xCAFEu);
    dsp54_diag_daramreadtrace_edge(dsp, C54X_EDGE_SPACE_DATA,
                                   C54X_EDGE_ACCESS_READ, 0x0100u, 0xCAFEu);
    dsp54_diag_daramreadtrace_edge(dsp, C54X_EDGE_SPACE_DATA,
                                   C54X_EDGE_ACCESS_WRITE, 0x0100u, 0xCAFEu);
    dsp54_diag_daramreadtrace_edge(dsp, C54X_EDGE_SPACE_PROG,
                                   C54X_EDGE_ACCESS_READ, 0x0100u, 0xCAFEu);
    dsp54_destroy(dsp);
}

static void test_daramtrace_multi_range_contract(void)
{
    const char *names[] = {
        "DSP54_DARAMTRACE", "DSP54_DARAMTRACE_RANGES",
        "DSP54_DARAMTRACE_RAW", "DSP54_DARAMTRACE_MAX"
    };
    char *saved[sizeof names / sizeof names[0]] = {0};
    Dsp54DaramTraceRange ranges[DSP54_DARAMTRACE_MAX_RANGES] = {0};
    Dsp54 *dsp;

    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        const char *value = getenv(names[i]);
        if (value)
            saved[i] = strdup(value);
        unsetenv(names[i]);
    }
    setenv("DSP54_DARAMTRACE_RANGES", "0x0080-0x00cd,0x0518-0x0519", 1);
    setenv("DSP54_DARAMTRACE_RAW", "1", 1);
    setenv("DSP54_DARAMTRACE_MAX", "2", 1);
    dsp54_diag_daramtrace_test_reset();
    CHECK(dsp54_diag_daramtrace_range_count(ranges,
                                             DSP54_DARAMTRACE_MAX_RANGES) == 2u);
    CHECK(ranges[0].lo == 0x0080u && ranges[0].hi == 0x00cdu);
    CHECK(ranges[1].lo == 0x0518u && ranges[1].hi == 0x0519u);
    dsp = dsp54_create(NULL, 0u);
    CHECK(dsp != NULL);
    if (dsp) {
        dsp54_set_pc(dsp, 0x4bb7u);
        dsp54_diag_daramtrace_write(dsp, 0x0080u, 0x0000u, 0x0001u);
        dsp54_diag_daramtrace_write(dsp, 0x0518u, 0x0000u, 0x0002u);
        dsp54_diag_daramtrace_write(dsp, 0x0100u, 0x0000u, 0x0003u);
        dsp54_diag_daramtrace_write(dsp, 0x00cdu, 0x0000u, 0x0004u);
        CHECK(dsp54_diag_daramtrace_emitted() == 2u);
        CHECK(dsp54_diag_daramtrace_saturated());
        dsp54_destroy(dsp);
    }
    setenv("DSP54_DARAMTRACE", "0x1234,0x1235", 1);
    unsetenv("DSP54_DARAMTRACE_RANGES");
    dsp54_diag_daramtrace_test_reset();
    memset(ranges, 0, sizeof ranges);
    CHECK(dsp54_diag_daramtrace_range_count(ranges,
                                             DSP54_DARAMTRACE_MAX_RANGES) == 1u);
    CHECK(ranges[0].lo == 0x1234u && ranges[0].hi == 0x1235u);
    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        unsetenv(names[i]);
        if (saved[i]) {
            setenv(names[i], saved[i], 1);
            free(saved[i]);
        }
    }
    dsp54_diag_daramtrace_test_reset();
}

static void test_2627_found_observer_contract(void)
{
    for (int admitted = 0; admitted <= 1; ++admitted) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--2627-child", admitted ? "1" : "0", (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}

static int found2627_child(int admitted)
{
    Dsp54 *dsp;
    setenv("DSP54_2627TRACE", "1", 1);
    setenv("DSP54_DARAMTRACE", "0x2627", 1);
    if (admitted) {
        setenv("DSP54_2627TRACE_MAX", "1", 1);
        setenv("DSP54_PRIVATE_OBS", "1", 1);
        setenv("DSP54_HOST_OBS", "1", 1);
    } else {
        unsetenv("DSP54_PRIVATE_OBS");
    }
    dsp54_diag_2627_trace_test_reset();
    dsp54_diag_daramtrace_test_reset();
    dsp = dsp54_create(NULL, 0u);
    if (!dsp)
        return EXIT_FAILURE;
    if (admitted) {
        dsp54_set_pc(dsp, 0x220bu);
        dsp54_diag_daramtrace_write(dsp, 0x2627u, 0x0000u, 0x0080u);
        dsp54_diag_daramtrace_write(dsp, 0x2627u, 0x0000u, 0x0080u);
    } else {
        dsp54_diag_daramtrace_write(dsp, 0x2627u, 0x0000u, 0x0080u);
    }
    dsp54_destroy(dsp);
    return admitted
        ? (dsp54_diag_2627_trace_count() == 1u &&
           dsp54_diag_2627_trace_saturated() ? EXIT_SUCCESS : EXIT_FAILURE)
        : (dsp54_diag_2627_trace_count() == 0u ? EXIT_SUCCESS : EXIT_FAILURE);
}

static void test_rf_alignment_trace_gate(void)
{
    for (int admitted = 0; admitted <= 1; ++admitted) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--rf-alignment-child", admitted ? "1" : "0",
                  (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}

static int rf_alignment_child(int admitted)
{
    struct CobbaRfContractState before = { 0 };
    struct CobbaRfContractState after = { 0 };
    setenv("DSP54_CTSI_ALIGNTRACE", "1", 1);
    if (!admitted) {
        unsetenv("DSP54_PRIVATE_OBS");
        dsp54_diag_rf_alignment_trace_test_reset();
        return dsp54_diag_rf_alignment_trace_enabled() ? EXIT_FAILURE :
               EXIT_SUCCESS;
    }
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_CTSI_ALIGNTRACE_MAX", "1", 1);
    dsp54_diag_rf_alignment_trace_test_reset();
    if (!dsp54_diag_rf_alignment_trace_enabled())
        return EXIT_FAILURE;
    dsp54_diag_rf_alignment_trace_emit(
        "test", 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u,
        &before, &after);
    if (dsp54_diag_rf_alignment_trace_count() != 1u ||
        !dsp54_diag_rf_alignment_trace_saturated())
        return EXIT_FAILURE;
    dsp54_diag_rf_alignment_trace_emit(
        "overflow", 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
        &before, &after);
    return dsp54_diag_rf_alignment_trace_count() == 1u ? EXIT_SUCCESS :
           EXIT_FAILURE;
}

static void test_host_step_gate_contract(void)
{
    const char *names[] = {
        "DSP54_DARAMTRACE_AFTER", "DSP54_DARAMTRACE_UNTIL",
        "DSP54_P27SOURCE_AFTER", "DSP54_P27SOURCE_UNTIL"
    };
    char *saved[sizeof names / sizeof names[0]] = {0};

    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        const char *value = getenv(names[i]);
        if (value)
            saved[i] = strdup(value);
        unsetenv(names[i]);
    }
    dsp54_diag_host_step_gates_test_reset();
    CHECK(dsp54_diag_daramtrace_host_admit(0u));
    CHECK(dsp54_diag_p27source_host_admit(UINT64_MAX));

    setenv("DSP54_DARAMTRACE_AFTER", "100", 1);
    setenv("DSP54_DARAMTRACE_UNTIL", "200", 1);
    dsp54_diag_host_step_gates_test_reset();
    CHECK(!dsp54_diag_daramtrace_host_admit(99u));
    CHECK(dsp54_diag_daramtrace_host_admit(100u));
    CHECK(dsp54_diag_daramtrace_host_admit(200u));
    CHECK(!dsp54_diag_daramtrace_host_admit(201u));

    setenv("DSP54_P27SOURCE_AFTER", "malformed", 1);
    unsetenv("DSP54_P27SOURCE_UNTIL");
    dsp54_diag_host_step_gates_test_reset();
    CHECK(!dsp54_diag_p27source_host_admit(0u));
    unsetenv("DSP54_P27SOURCE_AFTER");
    setenv("DSP54_P27SOURCE_AFTER", "200", 1);
    setenv("DSP54_P27SOURCE_UNTIL", "100", 1);
    dsp54_diag_host_step_gates_test_reset();
    CHECK(!dsp54_diag_p27source_host_admit(150u));

    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        if (saved[i]) {
            setenv(names[i], saved[i], 1);
            free(saved[i]);
        } else {
            unsetenv(names[i]);
        }
    }
    dsp54_diag_host_step_gates_test_reset();
}

/* PCM contract probe. The authoritative codec-frame seam may deliver
 * repeated held-DXR values (flat waveform portions are real samples), while
 * PA20/PA21 I/O-port writes are control/flush traffic and must not reach the
 * host sink. */
unsigned pcm_contract_samples;
int16_t pcm_contract_last;
unsigned pcm_contract_rf_samples;
unsigned pcm_contract_rf_nonzero;

void pcm_contract_sink(struct Mad2 *m, int ch, int16_t sample)
{
    (void)m;
    if (ch == 1) {
        pcm_contract_samples++;
        pcm_contract_last = sample;
    } else if (ch == 2) {
        pcm_contract_rf_samples++;
        if (sample)
            pcm_contract_rf_nonzero++;
    }
}

/* ---- recording DspOps ------------------------------------------------ */
/* DspOps callbacks carry no user pointer; tests route through one static
 * "current" recorder that each test installs before exercising dispatch. */

typedef struct {
    int      read_calls, write_calls, tick_calls;
    int      sync_calls, advance_calls, wake_calls;
    int      read_handled;     /* ->read return value */
    uint32_t read_out;         /* value stored to *out when handled */
    int      write_result;     /* ->write return value */
    int      have_wake;        /* supply next_wake? */
    uint64_t wake_at;          /* fixed deadline returned by next_wake */
} Rec;

static Rec* g_rec;

static int rec_read(void* ctx, const DspHostServices* svc, uint32_t addr,
                    int size, uint32_t ram_value, uint32_t* out)
{
    (void)ctx; (void)svc; (void)addr; (void)size; (void)ram_value;
    g_rec->read_calls++;
    if (g_rec->read_handled) {
        *out = g_rec->read_out;
        return 1;
    }
    return 0;
}

static int rec_write(void* ctx, const DspHostServices* svc, uint32_t addr,
                     int size, uint32_t value)
{
    (void)ctx; (void)svc; (void)addr; (void)size; (void)value;
    g_rec->write_calls++;
    return g_rec->write_result;
}

static void rec_tick(void* ctx, const DspHostServices* svc)
{
    (void)ctx; (void)svc;
    g_rec->tick_calls++;
}

static void rec_sync(void* ctx, const DspHostServices* svc, uint64_t cycles)
{
    (void)ctx; (void)svc; (void)cycles;
    g_rec->sync_calls++;
}

static uint64_t rec_wake(void* ctx, const DspHostServices* svc)
{
    (void)ctx; (void)svc;
    g_rec->wake_calls++;
    return g_rec->have_wake ? g_rec->wake_at : UINT64_MAX;
}

static void rec_advance(void* ctx, const DspHostServices* svc, uint64_t cycles)
{
    (void)ctx; (void)svc; (void)cycles;
    g_rec->advance_calls++;
}

// Designated initializers (10C-3): positional init broke when the parallel
// _host hooks were added; names keep this robust against slot additions.
static const DspOps rec_ops = {
    .name = "rec", .read = rec_read, .write = rec_write, .tick = rec_tick,
    .sync_cycle = rec_sync, .next_wake = rec_wake, .advance_to = rec_advance,
    .hle_tone = 0
};

/* Same recorder without next_wake: exercises the "scheduler absent -> the
 * bridge must call advance_to unconditionally when supplied" branch. */
static const DspOps rec_ops_nowake = {
    .name = "rec-nw", .read = rec_read, .write = rec_write, .tick = rec_tick,
    .sync_cycle = rec_sync, .next_wake = 0, .advance_to = rec_advance,
    .hle_tone = 0
};

/* ---- precedence ------------------------------------------------------ */

static void test_dspops_precedence(void)
{
    ModelProfile pa, pb;
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    const DspOps opsA = { "A", 0, 0, 0, 0, 0, 0, 0 };
    const DspOps opsB = { "B", 0, 0, 0, 0, 0, 0, 0 };

    memset(&pa, 0, sizeof pa); memset(&pb, 0, sizeof pb);

    /* override wins over the model default */
    pa.dsp = &opsA;
    m->model = &pa;
    m->dsp_override = &opsB;
    CHECK(mad2_active_dsp(m) == &opsB);

    /* without override the model default applies */
    m->dsp_override = 0;
    CHECK(mad2_active_dsp(m) == &opsA);

    /* neither -> none */
    pa.dsp = 0;
    CHECK(mad2_active_dsp(m) == 0);

    /* pb unused beyond proving distinct addresses above */
    (void)pb;
}

/* ---- read/write dispatch --------------------------------------------- */

static void test_dispatch_read_paths(void)
{
    Dct3Machine mach;
    Mad2 *m = NULL;
    Rec rec;
    uint32_t v;

    memset(&rec, 0, sizeof rec);
    machine_init(&mach, &model_5110); m = &mach.mad2;
    /* install the recorder regardless of environment-driven selection */
    m->dsp_override = &rec_ops;
    mach.dsp_selected = &rec_ops;   // bus dispatch reads the machine selection (10A-6)
    g_rec = &rec;

    /* handled read short-circuits with the ops value.  Pick a non-flash,
     * non-MMIO address so only the DspOps hook can answer it. */
    rec.read_handled = 1;
    rec.read_out = 0xC0DE0001u;
    v = mad2_read(&mach, 0x100000u, 0x00310000u, 2, 0xAAAAAAAAu);
    CHECK(rec.read_calls == 1);
    CHECK(v == 0xC0DE0001u);

    /* fall-through read reaches the normal path: ram_value is preserved for
     * RAM-backed addresses outside every decode window. */
    rec.read_calls = 0;
    rec.read_handled = 0;
    v = mad2_read(&mach, 0x100000u, 0x00310000u, 2, 0x12345678u);
    CHECK(rec.read_calls == 1);           /* hook consulted exactly once */
    CHECK(v == 0x12345678u);              /* normal path kept ram_value */
    g_rec = 0;
}

static void test_dispatch_write_order(void)
{
    Dct3Machine mach;
    Mad2 *m = NULL;
    Rec rec;

    memset(&rec, 0, sizeof rec);
    machine_init(&mach, &model_5110); m = &mach.mad2;
    m->dsp_override = &rec_ops;
    mach.dsp_selected = &rec_ops;   // bus dispatch reads the machine selection (10A-6)
    g_rec = &rec;

    /* write hook consulted exactly once per write, handled or not */
    rec.write_result = 1;
    mad2_write(&mach, 0x100000u, 0x00310000u, 2, 0xBEEF);
    CHECK(rec.write_calls == 1);
    rec.write_result = 0;
    mad2_write(&mach, 0x100000u, 0x00310000u, 2, 0xBEEF);
    CHECK(rec.write_calls == 2);
    g_rec = 0;
}

/* ---- scheduler trio --------------------------------------------------- */

static void test_scheduler_trio_contract(void)
{
    Dct3Machine mach;
    Mad2 *m = NULL;
    Rec rec;

    memset(&rec, 0, sizeof rec);
    machine_init(&mach, &model_5110); m = &mach.mad2;
    m->dsp_override = &rec_ops;
    g_rec = &rec;

    /* give the core a RAM backing so trace polling stays in-bounds */
    m->mem = calloc(0x100000u, 1);
    m->mem_mask = 0xFFFFFu;
    CHECK(m->mem != 0);

    /* deadline in the future: sync + wake consult + tick, NO advance_to */
    rec.have_wake = 1;
    rec.wake_at = m->rtc_mono + 1000000u;
    mad2_timers_tick(m, mad2_active_dsp(m), 12000u);
    CHECK(rec.sync_calls == 1);
    CHECK(rec.wake_calls == 1);
    CHECK(rec.advance_calls == 0);
    CHECK(rec.tick_calls == 1);

    /* deadline reached: advance_to fires once, before tick */
    rec.sync_calls = rec.wake_calls = rec.advance_calls = rec.tick_calls = 0;
    rec.wake_at = m->rtc_mono;
    mad2_timers_tick(m, mad2_active_dsp(m), 12000u);
    CHECK(rec.sync_calls == 1);
    CHECK(rec.wake_calls == 1);
    CHECK(rec.advance_calls == 1);
    CHECK(rec.tick_calls == 1);

    /* absent next_wake: advance_to runs unconditionally when supplied */
    m->dsp_override = &rec_ops_nowake;
    rec.sync_calls = rec.wake_calls = rec.advance_calls = rec.tick_calls = 0;
    mad2_timers_tick(m, mad2_active_dsp(m), 12000u);
    CHECK(rec.wake_calls == 0);
    CHECK(rec.advance_calls == 1);
    CHECK(rec.tick_calls == 1);

    free(m->mem);
    m->mem = 0;
    g_rec = 0;
}

/* ---- owned-backend lifecycle (Unit 3) --------------------------------- */

static void test_backend_lifecycle_reinit(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx* first;
    Dsp54BridgeCtx* second;

    /* The 5110 profile binds the c54x backend; DSP54_COSIM presence keeps
     * mad2_init's engine selection from swapping in ROM-4. */
    setenv("DSP54_COSIM", "1", 1);

    machine_init(&mach, &model_5110); m = &mach.mad2;
    /* init memset the instance; the backend resolves via model->dsp */
    CHECK(mad2_active_dsp(m) == &mad2_dsp_c54x);
    CHECK(m->dsp_backend != 0);
    first = (Dsp54BridgeCtx*)m->dsp_backend;
    CHECK(first->owner == m);            /* ownership bound to THIS instance */
    CHECK(first->state == 0);             /* "untried", matching old g_state */
    CHECK(first->dsp == 0);               /* core handle created lazily later */

    /* knob caches start UNPARSED (-1): a 0 would read as an explicit value
     * and silently disable lazy env resolution (caught by the canonical
     * gate as a blank 5110cosim boot during Unit 6). */
    CHECK(first->cmdlevel_knob == -1);
    CHECK(first->hpivec == -1);
    /* TX lanes are the explicit unresolved-visibility exception. Production
     * P39 must retain its address-level block-epoch callback. */
    CHECK(first->p39.block_commit_cb == cobba_p39_block_commit);
    CHECK(first->sem.reserved_rf_prov_mode2_armed == 0);

    /* destroy clears the ownership root and frees the context */
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    CHECK(m->dsp_backend == 0);

    /* reinitialisation yields a fresh, correctly-bound context */
    machine_init(&mach, &model_5110); m = &mach.mad2;
    CHECK(m->dsp_backend != 0);
    second = (Dsp54BridgeCtx*)m->dsp_backend;
    CHECK(second->owner == m);
    CHECK(second->state == 0);
    CHECK(second->dsp == 0);

    /* reset re-arms lifecycle state without disturbing ownership */
    second->state = 1;
    second->sem.reserved_rf_prov_mode2_armed = 1;
    machine_dsp_backend_reset(&mach, mad2_active_dsp(m));
    CHECK(second->state == 0);
    CHECK(second->sem.reserved_rf_prov_mode2_armed == 0);
    CHECK(second->p39.block_commit_cb == cobba_p39_block_commit);
    CHECK(m->dsp_backend == second);

    /* double-destroy is safe */
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    CHECK(m->dsp_backend == 0);
}

/* ---- MDI keep-alive chain: ring-aware self-test reply + not-full gate --
 * Regression (3310 3-leg, post-TCH-assignment): the MDIRCV queue sits
 * skewed (head=0x84, tail=0x80, zero content) and two gates combined to
 * starve task-4 until the 0xE4 watchdog staged SWDSP reason 0x68:
 * (1) the self-test responder demanded the queue sit EXACTLY at base
 * (head==tail==0x80), so a {0x70,0x0D} arriving at an empty-but-advanced
 * ring never got its {74,0x0D} reply -> selftest_replied stuck 0 ->
 * keep-alive protocol_ready stuck 0; (2) the keep-alive demanded an empty
 * ring, so even armed it could never heal a skewed ring. Fixed: the
 * responder fires on empty-anywhere (SIML parity) and the keep-alive
 * deposits whenever the ring is not full. Scenario A pins the arming rule
 * (silence before the handshake); B runs the whole chain in one tick.
 */
#include "dsp/host/dsp_driver.h"
extern void dsp_mailbox_tick(Mad2 *m, DspDriverState *drv);

static void test_keepalive_skewed_ring_deposits(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    DspDriverState drv;
    uint8_t *mem;
    const uint32_t Q = 0x10100u, HP = 0x101CAu, TP = 0x101C8u;

    /* hermetic cadence: no A/B replay, no skips */

    memset(&mach, 0, sizeof mach);
    memset(&drv, 0, sizeof drv);
    mem = calloc(0x20000u, 1u);
    CHECK(mem != NULL);
    if (!mem)
        return;
    m->mem = mem;
    m->mem_mask = 0x1FFFFu;
    m->fw.mdircv_q = Q;
    m->fw.mdircv_head = HP;
    m->fw.mdircv_tail = TP;
    m->rtc_mono = 100000000ull;
    m->dsp_selftest_off = 0;
    /* A: arming — skewed ring, DSP live, but the self-test handshake never
     * completed (no st_req, selftest_replied==0). The keep-alive must stay
     * silent: no spontaneous chatter before the DSP-observed protocol
     * transition. */
    mem[HP] = 0x00; mem[HP + 1] = 0x84;   /* head advanced, zero content */
    mem[TP] = 0x00; mem[TP + 1] = 0x80;   /* tail parked at base: skewed */
    drv.running = 1;
    drv.selftest_replied = 0;
    drv.st_req = 0;
    drv.hb_next_cyc = 0;
    dsp_mailbox_tick(m, &drv);
    CHECK(mem[TP] == 0x00 && mem[TP + 1] == 0x80);
    CHECK(drv.hb_pulses == 0);

    /* B: the {0x70,0x0D} request lands while the queue is empty-but-advanced
     * (0x84/0x84, post-consumption park — the 3310 shape). One tick must run
     * the whole chain: self-test reply deposited at the 0x84 window
     * (ring-aware, not base-pinned) AND the keep-alive chatter word behind it
     * (not-full gate over the now non-empty ring), FIQ0 raised. */
    mem[HP] = 0x00; mem[HP + 1] = 0x84;
    mem[TP] = 0x00; mem[TP + 1] = 0x84;   /* empty, advanced */
    m->fiq_pending = 0;
    drv.st_req = 1;                        /* MDISND {0x70,0x0D} observed */
    drv.selftest_replied = 0;
    drv.hb_pulses = 0;
    drv.hb_next_cyc = 0;
    dsp_mailbox_tick(m, &drv);
    CHECK(drv.selftest_replied == 1);
    CHECK(drv.st_req == 0);
    CHECK(mem[Q + 8] == 0x02 && mem[Q + 9] == 0x74 &&
              mem[Q + 10] == 0x0D && mem[Q + 11] == 0x00);
    CHECK(mem[TP] == 0x00 && mem[TP + 1] == 0x87);
    CHECK(mem[Q + 12] == 0x03);
    CHECK(drv.hb_pulses == 1);
    CHECK((m->fiq_pending & 0x01u) != 0);
    free(mem);
}

/* ---- HPI window mapping (Unit 5, slice 1) ----------------------------- */

static void test_hpi_mapping(void)
{
    ModelProfile prof;
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    const ModelProfile *save;

    /* window boundaries */
    CHECK(dsp54_hpi_in_window(DSP54_HPI_LO));
    CHECK(dsp54_hpi_in_window(DSP54_HPI_HI));
    CHECK(!dsp54_hpi_in_window(DSP54_HPI_LO - 1u));
    CHECK(!dsp54_hpi_in_window(DSP54_HPI_HI + 1u));

    /* word index: consecutive 16-bit MCU addresses -> consecutive words */
    CHECK(dsp54_hpi_word_index(DSP54_HPI_LO) == 0);
    CHECK(dsp54_hpi_word_index(DSP54_HPI_LO + 2u) == 1);
    CHECK(dsp54_hpi_shared_dsp_addr(0x0800u));
    CHECK(dsp54_hpi_shared_dsp_addr(0x0fffu));
    CHECK(!dsp54_hpi_shared_dsp_addr(0x07ffu));
    CHECK(!dsp54_hpi_shared_dsp_addr(0x1000u));
    CHECK(!dsp54_hpi_shared_dsp_addr(0x1838u));
    CHECK(!dsp54_hpi_shared_dsp_addr(0x195eu));
    CHECK(!dsp54_hpi_shared_dsp_addr(0x0284u));

    /* alias normalisation: no alias base = identity */
    memset(&prof, 0, sizeof prof);
    m->model = &prof;
    save = m->model;
    CHECK(dsp54_hpi_norm(m, DSP54_HPI_LO) == DSP54_HPI_LO);

    /* 3210-style bulk-upload alias: MCU 0x11000..0x11FFF folds onto HPI */
    prof.dsp_hpi_alias_base = 0x00110000u;
    CHECK(dsp54_hpi_norm(m, 0x00110000u) == DSP54_HPI_LO);
    CHECK(dsp54_hpi_norm(m, 0x00110FFEu) == DSP54_HPI_LO + 0xFFEu);
    /* inside the alias window only; canonical window passes through */
    CHECK(dsp54_hpi_norm(m, 0x0011000u) == 0x0011000u);
    CHECK(dsp54_hpi_norm(m, 0x00120000u) == 0x00120000u);
    (void)save;
}

/* ---- Physical DSPIF doorbell gating (Unit 5 slice 3) ----------------- */

static void test_hpi_upload_and_doorbell_gating(void)
{
    Dsp54BridgeCtx c;
    /* doorbell gating safety: with no core bound the handler must not crash
     * and must not count an edge unless bit2 is strobed while un-gated. */
    memset(&c, 0, sizeof c);
    c.state = 1;
    c.cosim_active = 1;
    c.dsp = 0;

    dsp54_hpi_dspif_doorbell(&c, 0x00030000u, 2, 0x0004u, 25, 0);
    CHECK(c.dspint_edges == 0);            /* held DSP ignores the strobe */

    dsp54_hpi_dspif_doorbell(&c, 0x00030000u, 2, 0x0000u, 25, 1);
    CHECK(c.dspint_edges == 0);            /* no bit2 -> no doorbell */

    dsp54_hpi_dspif_doorbell(&c, 0x00030000u, 1, 0x04u, 25, 1);
    CHECK(c.dspint_edges == 0);            /* byte write of 0x04 at LO = high lane */

    dsp54_hpi_dspif_doorbell(&c, 0x00030001u, 1, 0x04u, 25, 1);
    CHECK(c.dspint_edges == 1);            /* low-lane byte strobe pulses once */

    /* non-control addresses are ignored entirely */
    dsp54_hpi_dspif_doorbell(&c, 0x00030002u, 2, 0x0004u, 25, 1);
    CHECK(c.dspint_edges == 1);
}

/* ---- CTSI GSM-cursor roll contract (Unit 7 slice 3) ------------------- */

static void test_ctsi_frame_roll_strict(void)
{
    const uint64_t P = 60000u;             /* one GSM frame at scale 12 */

    /* future deadline: untouched (no early pull-in) */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(1000u, 0u, P) == 1000u);
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(5000u, 4999u, P) == 5000u);

    /* exactly on the edge: strictly AFTER now -> next period */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(60000u, 60000u, P) == 120000u);

    /* just past: one period forward from the prior deadline */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(60000u, 60001u, P) == 120000u);

    /* far overdue: lands in the future, aligned to the old grid
     * (deadline + k*period, smallest k with result > now) */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(0u, 5u * P, P) == 6u * P);
    /* A masked cold CTSI counter remains on its reset-epoch grid; opening
     * the interrupt gate later must not create a host-now phase. */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(0u, 84395u, P) == 120000u);
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(123456u, 1000000u, P) ==
          123456u + ((1000000u - 123456u) / P + 1u) * P);

    /* zero period: identity (disarmed compare stays disarmed) */
    CHECK(mad2_dsp_c54x_test_frame_roll_strict(7777u, 999999u, 0u) == 7777u);

    /* saturation boundary: a k*period step that would pass ULLONG_MAX
     * saturates to UINT64_MAX ("no representable future edge") instead of
     * wrapping into the past. */
    {
        const uint64_t MAX = 0xFFFFFFFFFFFFFFFFu;
        uint64_t deadline = MAX - 3u * P + 5u;   /* room for 2 more steps */
        uint64_t now      = deadline + 2u * P;   /* needs k=3 -> overflows */
        CHECK(mad2_dsp_c54x_test_frame_roll_strict(deadline, now, P) == MAX);
        /* one step inside the boundary still lands on the grid */
        now = deadline + 1u * P;                 /* k=2 fits */
        CHECK(mad2_dsp_c54x_test_frame_roll_strict(deadline, now, P) ==
              deadline + 2u * P);
    }
}

static void test_rf_block_deadline_scheduler(void)
{
    Dsp54BridgeCtx bridge = { 0 };
    Dsp54RfBlockAdvance advance;

    bridge.slottimer_scale = 12;
    dsp54_bridge_rf_block_deadline_set(&bridge, 1000u);
    CHECK(bridge.rf_block_next == 1000u);

    CHECK(!dsp54_bridge_rf_block_deadline_advance_due(
        &bridge, 999u, DSP54_RF_BLOCK_SERVICE_TICK, &advance));
    CHECK(bridge.rf_block_next == 1000u);

    CHECK(dsp54_bridge_rf_block_deadline_advance_due(
        &bridge, 1000u + 3u * 384u + 7u, DSP54_RF_BLOCK_SERVICE_TICK,
        &advance));
    CHECK(advance.before.active_deadline == 1000u);
    CHECK(advance.reason == DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE);
    CHECK(advance.deadline == 1000u);
    CHECK(advance.events == 4u);
    CHECK(advance.elapsed_qs == 128u);
    CHECK(bridge.rf_block_next == 1000u + 4u * 384u);

    /* The async consumer uses the same owner operation and fallback scale,
     * while retaining its distinct trace reason. */
    bridge.slottimer_scale = 0;
    dsp54_bridge_rf_block_deadline_set(&bridge, 200u);
    CHECK(dsp54_bridge_rf_block_deadline_advance_due(
        &bridge, 200u + 2u * 384u, DSP54_RF_BLOCK_SERVICE_ASYNC,
        &advance));
    CHECK(advance.before.active_deadline == 200u);
    CHECK(advance.reason == DSP54_RF_SCHEDULE_REASON_ASYNC_CATCHUP);
    CHECK(advance.events == 3u);
    CHECK(advance.elapsed_qs == 96u);
    CHECK(bridge.rf_block_next == 200u + 3u * 384u);
}

static void test_ctsi_frame_clock_domain_change(void)
{
    const uint64_t scale = 12u;

    /* P0E long-period rewrites update reload without restarting the active
     * count, including the observed 5000 <-> 1351-qs scan sequence. */
    CHECK(!ctsi_frame_clock_domain_changed(5000u * scale,
                                           1351u * scale, scale));
    CHECK(!ctsi_frame_clock_domain_changed(1351u * scale,
                                           5000u * scale, scale));
    CHECK(!ctsi_frame_clock_domain_changed(1351u * scale,
                                           1351u * scale, scale));

    /* P03/P04 selection can cross to or from the distinct COBBA 32-qs
     * producer. Separate-clock candidates use this classification; the
     * faithful shared counter still preserves its active terminal. */
    CHECK(ctsi_frame_clock_domain_changed(1351u * scale,
                                          32u * scale, scale));
    CHECK(ctsi_frame_clock_domain_changed(32u * scale,
                                          1351u * scale, scale));

    /* MT-P1/MT-SMS vs 3210 dual (settled 2026-10-08, supersedes F1): the
     * long-frame INT0 compare ticks for L1 timekeeping with RX closed --
     * the fw scheduler is calibrated on it (a 702-long rx=0 run from boot;
     * suppressing all RX-closed longs drifts RX phase 656 qs by 60M steps
     * and the fw misses call/cipher SDCCH blocks: 6x SABM retry, no LAPDm).
     * The 3210 wedge is the same tick re-entering the tone-armed audio FIR
     * (vec16 0x3204 + vec20 0x3416 share the 33B4 engine; SPC0 RRST=1 while
     * a McBSP0 codec transfer is in flight). The delivery rule is therefore
     * McBSP-gated, not RX-gated: P03 gates the FIFO/short edge; longs tick
     * unless the audio serial owns the FIR (ctsi_frame_serial_hold).
     * 32-qs RX stays P03-gated. */
    CHECK(!ctsi_frame_terminal_deliverable(0u, 1, scale));
    CHECK(!ctsi_frame_terminal_deliverable(scale, 1, 0u));
    CHECK(!ctsi_frame_terminal_deliverable(32u * scale, 0, scale));
    CHECK(ctsi_frame_terminal_deliverable(32u * scale, 1, scale));
    CHECK(ctsi_frame_terminal_deliverable(1351u * scale, 0, scale));
    CHECK(ctsi_frame_terminal_deliverable(5000u * scale, 0, scale));
    CHECK(ctsi_frame_terminal_deliverable(1351u * scale, 1, scale));

    /* Serial hold: only a long terminal with RX closed AND a McBSP0 codec
     * transfer in flight (SPC0 RRST) is withheld. Short terminals never
     * hold here (P03-gated above); RX-open never holds; idle serial never
     * holds. Zero period/scale fail closed (no terminal exists). */
    CHECK(!ctsi_frame_serial_hold(0u, 0, scale, 1));
    CHECK(!ctsi_frame_serial_hold(scale, 0, 0u, 1));
    CHECK(!ctsi_frame_serial_hold(32u * scale, 0, scale, 1));
    CHECK(!ctsi_frame_serial_hold(1351u * scale, 1, scale, 1));
    CHECK(!ctsi_frame_serial_hold(1351u * scale, 0, scale, 0));
    CHECK(ctsi_frame_serial_hold(1351u * scale, 0, scale, 1));
    CHECK(ctsi_frame_serial_hold(5000u * scale, 0, scale, 1));

    CHECK(ctsi_rx_frame_hold_begin(0x0834u, 0x01F4u, 1));
    CHECK(!ctsi_rx_frame_hold_begin(0x0834u, 0x01F4u, 0));
    CHECK(!ctsi_rx_frame_hold_begin(0x0834u, 0x3A98u, 1));
    CHECK(!ctsi_rx_frame_hold_begin(0x0032u, 0x01F4u, 1));
}

static void test_ctsi_install_boundary_transaction(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx c;

    m->rtc_mono = 100000u;
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.period = 5000u;
    c.counter.count = 3832u;
    c.counter.tick_cycle = 99996u;
    c.counter.generation = 9u;

    /* The only admitting transaction is a frame-anchored P0E=249E write
     * while the external P04 latch is zero and P10 was sampled in that same
     * bus tick.  The later P0F=0ED8 consumes the one-shot exactly once, then
     * the exact next normal P0E=1387 commits the captured bank immediately. */
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0EF8u, 40u) == 1);
    CHECK(c.ctsi_install_boundary.pending == 1u);
    CHECK(c.ctsi_install_boundary.period_qs == 5000u);
    CHECK(c.ctsi_install_boundary.arm_count == 3832u);
    CHECK(c.ctsi_install_boundary.arm_tick_cycle == 99996u);
    CHECK(c.ctsi_install_boundary.arm_counter_generation == 9u);
    CHECK(c.ctsi_install_boundary.sampled_p10 == 0x0EF8u);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 3832u);
    CHECK(c.ctsi_p0f_phasebank.tick_cycle == 99996u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x1072u, 41u, 1200u) == 1200u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x01F4u, 41u, 1200u) == 1200u);
    CHECK(c.ctsi_install_boundary.pending == 1u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 40u, 1200u) == 1200u);
    CHECK(c.ctsi_install_boundary.pending == 1u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 41u, 1200u) == 6200u);
    CHECK(c.ctsi_install_boundary.pending == 2u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 42u, 1200u) == 1200u);
    CHECK(c.ctsi_install_boundary.pending == 2u);
    c.counter.period = 9375u;
    c.counter.shadow_valid = 1;
    c.counter.shadow_period = 5000u;
    c.counter.shadow_edges = 2u;
    /* Commit well after the arm: restore the captured serving phase and
     * advance it on the 12-qs grid, wrapping the 5000-qs terminal. */
    m->rtc_mono = 160205u; /* arm tick 99996 + 5017*12 + 5 */
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x1387u, 1, 0u, 0x0EF8u, 42u) == 2);
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(c.counter.count == 3849u);
    CHECK(c.counter.tick_cycle == 160200u);
    CHECK(c.counter.period == 5000u);
    CHECK(c.counter.shadow_valid == 0);
    CHECK(c.counter.shadow_period == 0u);
    CHECK(c.counter.shadow_edges == 0u);
    CHECK(dsp54_ctsi_p0f_phasebank_value(&c, dsp54_machine_stamp(m)) == 3849u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 43u, 1200u) == 1200u);

    /* Once installed, the 5000-qs bank remains a distinct hardware owner.
     * A later return may therefore reuse it while a finite serving P04 image
     * is visible.  Capture the retained phase, not the transient visible
     * P10 counter, and prove that the full arm/consume/commit lifecycle can
     * repeat without reseeding the bank. */
    c.counter.count = 1111u;
    c.counter.tick_cycle = 160200u;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0834u, 0x0457u, 50u) == 1);
    CHECK(c.ctsi_install_boundary.pending == 1u);
    CHECK(c.ctsi_install_boundary.arm_count == 3849u);
    CHECK(c.ctsi_install_boundary.arm_tick_cycle == 160200u);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 3849u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 51u, 1200u) == 6200u);
    c.counter.count = 8800u;
    c.counter.period = 9375u;
    c.counter.shadow_valid = 1;
    c.counter.shadow_period = 5000u;
    c.counter.shadow_edges = 2u;
    m->rtc_mono = 220205u; /* exactly one retained 5000-qs frame later */
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x1387u, 1, 0x0834u, 0x0457u, 52u) == 2);
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(c.counter.count == 3849u);
    CHECK(c.counter.tick_cycle == 220200u);
    CHECK(c.counter.period == 5000u);
    CHECK(!c.counter.shadow_valid);
    CHECK(dsp54_ctsi_p0f_phasebank_value(&c, dsp54_machine_stamp(m)) == 3849u);

    /* A later P0E starts another externally visible counter epoch.  It must
     * retire an unconsumed one-shot rather than letting it reach an unrelated
     * 0ED8 compare. */
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0EF8u, 50u) == 1);
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x1072u, 1, 0u, 0x0EF8u, 50u));
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 51u, 1200u) == 1200u);

    /* A 1387 arriving before the first later 0ED8 is also unrelated: it
     * retires the arm, and must not perform an immediate commit. */
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0EF8u, 60u) == 1);
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x1387u, 1, 0u, 0x0EF8u, 60u));
    CHECK(c.ctsi_install_boundary.pending == 0u);

    /* With no retained bank, the exact serving-profile pair establishes the
     * initial 5000-qs bank but does not displace a P0F compare.  The ordinary
     * P0E programmer will fold the same live count to 3809 atomically. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.period = 5000u;
    c.counter.count = 3814u;
    c.counter.tick_cycle = m->rtc_mono;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0834u, 0x0EF8u, 40u) == 3);
    CHECK(c.ctsi_install_boundary.pending == 3u);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    c.counter.count = 8809u;
    c.counter.period = 9375u;
    c.counter.tick_cycle = m->rtc_mono;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x1387u, 0, 0x0834u, 0x0F51u, 41u) == 3);
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 3809u);
    CHECK(c.ctsi_p0f_phasebank.tick_cycle == m->rtc_mono);

    /* The finite serving profile remains part of both writes.  A changed P04
     * retires the bootstrap instead of installing a bank from an unrelated
     * 1387 write. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.period = 5000u;
    c.counter.count = 3814u;
    c.counter.tick_cycle = m->rtc_mono;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0834u, 0x0EF8u, 40u) == 3);
    c.counter.period = 9375u;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x1387u, 0, 0x0833u, 0x0F51u, 41u));
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(!c.ctsi_p0f_phasebank.valid);

    /* Each external discriminator is required; none of these may create a
     * correction or bootstrap transaction. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.period = 5000u;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0834u, 0x0EF8u, 40u));
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0833u, 0x0EF8u, 40u));
    c.ctsi_p0f_phasebank.valid = 0;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_OFF;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x249Eu, 0, 0u, 0x0EF8u, 40u));
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x1387u, 1, 0u, 0x0EF8u, 40u));
    c.counter.period = 9375u;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0EF8u, 40u));
    c.counter.period = 5000u;
    c.counter.valid = 0;
    CHECK(!dsp54_ctsi_install_boundary_p0e(
                &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0EF8u, 40u));
    CHECK(c.ctsi_install_boundary.pending == 0u);
}

static void test_p0f_first_dedicated_transient(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dsp54BridgeCtx c = { 0 };
    Dsp54MachineStamp now = { .mono_cycles = 1200u };

    g_hot_env.ctsi_counter_block = 1;
    c.counter.valid = 1;
    c.counter.period = 5000u;
    c.counter.count = 4990u;
    c.counter.tick_cycle = 1080u;
    c.slottimer_scale = 12;
    c.ctsi_port0f_phasebank_selected = DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;

    CHECK(dsp54_ctsi_install_boundary_p0e(&c, now, 0x15f8u,
              0, 0u, 0u, 1u) == 0);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(dsp54_ctsi_install_boundary_p0e(&c, now, 0x15f8u,
              1, 0u, 0u, 1u) == 0);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 0u);
    CHECK(c.ctsi_p0f_phasebank.tick_cycle == now.mono_cycles);

    dsp54_ctsi_counter_program_p0e(&c, now, 0x15f8u, 1);
    CHECK(c.counter.period == 5625u);
    now.mono_cycles += 5000u * 12u;
    CHECK(dsp54_ctsi_p0f_phasebank_value(&c, now) == 0u);
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));

    /* An acquired frame at phase 77 plus the programmed 625-QS extension
     * sets the compare origin at 702, separate from the visible counter. */
    c.ctsi_p0f_phasebank.valid = 0;
    c.counter.period = 5000u;
    c.tx_frame_epoch_valid = 1;
    c.tx_frame_epoch_phase_qs = 77u;
    CHECK(dsp54_ctsi_install_boundary_p0e(&c, now, 0x15f8u,
              1, 0u, 0u, 2u) == 0);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 4398u);
    CHECK(c.ctsi_p0f_phasebank.tick_cycle == now.mono_cycles);
    CHECK(c.counter.count == 0u && c.counter.period == 5000u);
    g_hot_env = saved_env;
}

/* No-P04 retained-bank owner-transfer contract.  Exercise it through the
 * same install-boundary seam as the firmware path so retained and visible
 * state can be compared byte-for-byte at the handoff. */
static void test_p0f_zero_transfer(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx c;

    m->rtc_mono = 1000u;

    /* The validated default transfers ownership while preserving the
     * retained phase as the install arm source. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.count = 1874u;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 1000u;
    c.counter.generation = 11u;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 3839u;
    c.ctsi_p0f_phasebank.tick_cycle = 1000u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0742u, 7u) == 1);
    CHECK(c.ctsi_install_boundary.arm_count == 3839u);
    CHECK(c.ctsi_install_boundary.arm_tick_cycle == 1000u);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);

    /* Enabled no-P04 install transfers only compare ownership and normalizes
     * the selector.  The retained phase/tick and every visible counter field
     * remain unchanged. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.frame_anchored = 1;
    c.counter.count = 1874u;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 1000u;
    c.counter.generation = 11u;
    c.counter.shadow_valid = 1;
    c.counter.shadow_period = 9375u;
    c.counter.shadow_edges = 2u;
    c.counter.log_n = 3u;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 3839u;
    c.ctsi_p0f_phasebank.tick_cycle = 1000u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0u, 0x0742u, 7u) == 1);
    CHECK(c.ctsi_install_boundary.arm_count == 3839u);
    CHECK(c.ctsi_install_boundary.arm_tick_cycle == 1000u);
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 3839u);
    CHECK(c.ctsi_p0f_phasebank.tick_cycle == 1000u);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(c.counter.valid == 1 && c.counter.frame_anchored == 1 &&
          c.counter.count == 1874u && c.counter.period == 5000u &&
          c.counter.tick_cycle == 1000u && c.counter.generation == 11u &&
          c.counter.shadow_valid == 1 && c.counter.shadow_period == 9375u &&
          c.counter.shadow_edges == 2u && c.counter.log_n == 3u);

    /* Complete the new transaction, then deliver the prior traffic bank's
     * late serving-return tuple.  PRE_TRAFFIC ownership makes that stale edge
     * generation-ineligible, so it cannot invalidate the fresh bank. */
    CHECK(dsp54_ctsi_install_boundary_adjust_p0f(
              &c, dsp54_machine_stamp(m), 0x0ED8u, 8u, 1200u) == 6200u);
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x1387u, 1, 0u, 0x0742u, 9u) == 2);
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 1u;
    CHECK(!dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u));
    CHECK(c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);

    /* A later genuine traffic close transfers ownership to the observed
     * state; its exact serving-return edge then retires the retained bank. */
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 1u;
    CHECK(dsp54_ctsi_p0f_traffic_mark(
              &c, 0x0055u, 0x0054u, 0x0299u) == 1);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED);
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 1);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);

    /* P04=0834 remains on the retained-bank arm path; the unconditional
     * transfer is intentionally limited to the no-P04 install gate. */
    memset(&c, 0, sizeof c);
    c.counter.valid = 1;
    c.counter.count = 1874u;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 1000u;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 3839u;
    c.ctsi_p0f_phasebank.tick_cycle = 1000u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    CHECK(dsp54_ctsi_install_boundary_p0e(
              &c, dsp54_machine_stamp(m), 0x249Eu, 1, 0x0834u, 0x0742u, 7u) == 1);
    CHECK(c.ctsi_install_boundary.arm_count == 3839u);
    CHECK(c.ctsi_install_boundary.arm_tick_cycle == 1000u);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 3839u);

    g_hot_env = saved_env;
}

/* ---- DSP tick ratio accumulator (Unit 8 slice 1) ---------------------- */

/* Independent uint64_t reference for the public test seam.  Unsigned
 * arithmetic intentionally wraps modulo 2^64, matching the production
 * accumulator's historical contract before the fixed-ratio fast path. */
static int ratio_budget_reference(uint64_t elapsed, uint64_t num,
                                  uint64_t den, uint64_t *remainder)
{
    uint64_t scaled = elapsed * num + *remainder;
    uint64_t budget = scaled / den;
    *remainder = scaled % den;
    return budget > 100000u ? 100000 : (int)budget;
}

static void test_tick_ratio_budget(void)
{
    uint64_t rem = 0;

    /* canonical 7/2 ratio: whole frames first */
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(2u, 7, 2, &rem) == 7 && rem == 0);

    /* sub-instruction remainder carries into the next call:
     * 1 host cycle -> floor(7/2)=3, rem 1; next single cycle ->
     * (7+1)/2 = 4, rem 0.  Two cycles total: 3+4 = 7 = 2*7/2. */
    rem = 0;
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(1u, 7, 2, &rem) == 3 && rem == 1);
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(1u, 7, 2, &rem) == 4 && rem == 0);

    /* zero elapsed: a lone remainder bit is below one instruction --
     * budget 0, remainder preserved for the next call */
    rem = 1;
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(0u, 7, 2, &rem) == 0 && rem == 1);
    rem = 0;
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(0u, 7, 2, &rem) == 0 && rem == 0);

    /* saturation: a huge stall cannot exceed the slice cap */
    mad2_dsp_c54x_test_tick_ratio_budget(0xFFFFFFFFFFFFFF00ull, 7, 2, &rem);
    CHECK(mad2_dsp_c54x_test_tick_ratio_budget(0xFFFFFFFFFFFFFF00ull, 7, 2,
                                               &rem) == 100000);

    /* Exhaust the low range for both legal remainder states.  This catches
     * carries across the odd/even boundary and proves the shift/add path is
     * byte-for-byte equivalent to the reference, not merely long-run close. */
    {
        uint64_t elapsed;
        for (elapsed = 0; elapsed < 8192u; ++elapsed) {
            uint64_t expected_rem;
            int expected, actual;

            expected_rem = elapsed & 1u;
            expected = ratio_budget_reference(elapsed, 7u, 2u,
                                              &expected_rem);
            rem = elapsed & 1u;
            actual = mad2_dsp_c54x_test_tick_ratio_budget(elapsed, 7u, 2u,
                                                          &rem);
            CHECK(actual == expected && rem == expected_rem);

            expected_rem = (elapsed + 1u) & 1u;
            expected = ratio_budget_reference(elapsed, 7u, 2u,
                                              &expected_rem);
            rem = (elapsed + 1u) & 1u;
            actual = mad2_dsp_c54x_test_tick_ratio_budget(elapsed, 7u, 2u,
                                                          &rem);
            CHECK(actual == expected && rem == expected_rem);
        }
    }

    /* Probe cap transitions and multiplication-wrap edges. */
    {
        static const uint64_t values[] = {
            0u, 1u, 2u, 3u, 28571u, 28572u, 28573u,
            100000u, 0x100000000ull, 0x7FFFFFFFFFFFFFFFull,
            0x8000000000000000ull, 0xFFFFFFFFFFFFFF00ull,
            0xFFFFFFFFFFFFFFFEull, 0xFFFFFFFFFFFFFFFFull
        };
        size_t i;
        for (i = 0; i < sizeof values / sizeof values[0]; ++i) {
            uint64_t expected_rem, actual_rem;
            int expected, actual;

            expected_rem = 0u;
            expected = ratio_budget_reference(values[i], 7u, 2u,
                                              &expected_rem);
            actual_rem = 0u;
            actual = mad2_dsp_c54x_test_tick_ratio_budget(values[i], 7u, 2u,
                                                          &actual_rem);
            CHECK(actual == expected && actual_rem == expected_rem);

            /* Denominator-one is an optimized arbitrary-numerator fallback;
             * even a stale incoming remainder must be discarded exactly as
             * the reference modulo-1 operation does. */
            expected_rem = 37u;
            expected = ratio_budget_reference(values[i], 13u, 1u,
                                              &expected_rem);
            actual_rem = 37u;
            actual = mad2_dsp_c54x_test_tick_ratio_budget(values[i], 13u, 1u,
                                                          &actual_rem);
            CHECK(actual == expected && actual_rem == expected_rem);
        }
    }

    /* Non-canonical ratios continue through the original divide/modulo path;
     * exercise equivalent and unrelated pairs over a carried sequence. */
    {
        static const uint64_t num[] = { 14u, 35u, 3u, 17u };
        static const uint64_t den[] = { 4u, 10u, 5u, 9u };
        static const uint64_t elapsed[] = { 0u, 1u, 2u, 7u, 101u,
            1000000u, 0xFFFFFFFFFFFFFF00ull };
        size_t r, i;
        for (r = 0; r < sizeof num / sizeof num[0]; ++r) {
            uint64_t expected_rem = 0u;
            uint64_t actual_rem = 0u;
            for (i = 0; i < sizeof elapsed / sizeof elapsed[0]; ++i) {
                int expected = ratio_budget_reference(elapsed[i], num[r],
                                                       den[r], &expected_rem);
                int actual = mad2_dsp_c54x_test_tick_ratio_budget(
                    elapsed[i], num[r], den[r], &actual_rem);
                CHECK(actual == expected && actual_rem == expected_rem);
            }
        }
    }
}

/* ---- COBBA free-running re-arm grid ------------------------------------ */

static void test_cobba_arm_next(void)
{
    const uint64_t P = 1625u;   /* 8 kHz codec at 13 MHz host */

    /* Arming catches the next rtc=0-anchored grid edge, never enable+period:
     * enabling the receiver cannot rephase the external free-running clock. */
    CHECK(mad2_dsp_c54x_test_cobba_arm_next(1000u, P) == 1625u);
    CHECK(mad2_dsp_c54x_test_cobba_arm_next(1625u, P) == 3250u);
    CHECK(mad2_dsp_c54x_test_cobba_arm_next(1626u, P) == 3250u);
    CHECK(mad2_dsp_c54x_test_cobba_arm_next(0u, P) == 1625u);

    /* Grid alignment + strictly-after + within one period, over samples. */
    {
        static const uint64_t NOWS[] = { 1u, 1624u, 1625u, 5000u, 12345678u,
                                         28044395u, 100000000u };
        unsigned i;
        for (i = 0; i < sizeof NOWS / sizeof NOWS[0]; i++) {
            uint64_t edge = mad2_dsp_c54x_test_cobba_arm_next(NOWS[i], P);
            CHECK(edge % P == 0u);
            CHECK(edge > NOWS[i]);
            CHECK(edge - NOWS[i] <= P);
        }
    }
}

/* ---- CMDLEVEL request/cause coherence ------------------------------- */

static void test_cmdlevel_request_word(void)
{
    /* FAITHFUL per-post EVENT latch: the request word IS the raw port1 cell —
     * bit1 is NEVER derived from (tail!=head) state. Ring occupancy is
     * irrelevant to what the INT2 comparator and PORTR 1 see; the latch is set
     * per post-event and cleared only by the DSP's port-1 W1C ack. */
    CHECK(dsp54_cmdlevel_request_word(0x900Fu, 0x33u, 0x33u) == 0x900Fu);
    CHECK(dsp54_cmdlevel_request_word(0x900Du, 0x33u, 0x33u) == 0x900Du);
    CHECK(dsp54_cmdlevel_request_word(0x8000u, 0x50u, 0x42u) == 0x8000u);
    CHECK(dsp54_cmdlevel_request_word(0x8002u, 0x33u, 0x33u) == 0x8002u);
    CHECK(dsp54_cmdlevel_request_word(0x001Cu, 0x07u, 0x06u) == 0x001Cu);
    CHECK(dsp54_cmdlevel_request_word(0x001Eu, 0x07u, 0x06u) == 0x001Eu);
}

/* ROM4's legacy notification policy: a published tail advance sets bit1;
 * only PA1 W1C acknowledges it. PA2 masking, ring occupancy and HPINT do
 * not clear or reconstruct that event. The physical request latch is
 * independent of the shared API payload; tail-derived notification remains
 * an explicitly unfaithful compatibility mechanism. Runs in a fresh child. */
static void test_dsp54_event_latch(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    unsigned long long edges;
    uint16_t p1;

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;

    /* Release the DSP through the real 0x20002 edge: the latch only arms on a
     * running DSP, as in production. Loader1 is absent in this fixture (no MCU
     * ROM upload), so the standard WARNING prints; the release itself is what
     * matters here. */
    mad2_write(&mach, 0u, 0x00020002u, 2, 0x0001u);

    /* Known quiescent state: latch down, ring empty, fully masked (level 0).
     * The first eval adopts the tail cursor; it must NOT set the latch. */
    dsp54_hpi_write(c->dsp, c->sem.port1_addr, 0x8000u);
    dsp54_hpi_write(c->dsp, 0x000100A4u, 0x0010u);   /* tail */
    dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0010u);   /* head: ring empty */
    c54x_port_write(c, 0x02u, 0xFFFFu);
    edges = c->cmdlevel_edges;
    cmdlevel_eval(1000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) == 0u);
    CHECK(c->cmdlevel_edges == edges);

    /* T1 set-on-post: unmask bit1, then one post — the tail commit write plus
     * the synchronous eval, the two effects of the production HPI hook — sets
     * the latch and edges INT2 exactly once. */
    c54x_port_write(c, 0x02u, 0xFFFDu);  /* bit1 unmasked */
    cmdlevel_eval(2000u);                                 /* still level 0 */
    CHECK(c->cmdlevel_edges == edges);
    dsp54_mcu_hpi_write(0x000100A4u, 0x0014u);            /* POST A (commit) */
    cmdlevel_eval(3000u);                                 /* hook's sync eval */
    p1 = c54x_port_read(c, 0x01u);
    CHECK((p1 & 0x0002u) != 0u);
    CHECK(c->cmdlevel_edges == edges + 1u);
    edges++;

    /* Repeated evaluation and draining to empty cannot erase the event. */
    cmdlevel_eval(4000u);
    cmdlevel_eval(5000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0014u);   /* drain consumes A */
    cmdlevel_eval(6000u);
    p1 = c54x_port_read(c, 0x01u);
    CHECK((p1 & 0x0002u) != 0u);                     /* STILL set: sticky */
    CHECK(dsp54_cmdlevel_request_word(p1, 0x0014u, 0x0014u) == p1);

    /* T3 W1C-clear-only: port-2 writes never EOI the latch — neither the ISR
     * exit pulse ... */
    c54x_port_write(c, 0x02u, 0xFFFFu);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    /* ... nor even a targeted single-bit accept. */
    c54x_port_write(c, 0x02u, 0x0002u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    /* Unrelated port-1 writers carry no bit1, so they cannot clear it ... */
    c54x_port_write(c, 0x01u, 0x001Cu);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    c54x_port_write(c, 0x01u, 0x0200u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    /* ... only the disarm port(1)=2 W1C-clears it, and nothing else. */
    c54x_port_write(c, 0x01u, 0x0002u);
    p1 = c54x_port_read(c, 0x01u);
    CHECK(p1 == 0u);

    /* Posts coalesce while masked; acknowledge/reopen rearms the next post. */
    c54x_port_write(c, 0x02u, 0x0000u);          /* reopen: nothing masked */
    dsp54_mcu_hpi_write(0x000100A4u, 0x0018u);  /* POST B */
    cmdlevel_eval(7000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    CHECK(c->cmdlevel_edges == edges + 1u);
    edges++;
    c54x_port_write(c, 0x02u, 0x0002u);          /* ISR 0x3621 masks bit1 */
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    c54x_port_write(c, 0x02u, 0xFFFFu);          /* ISR exit pulse ... */
    c54x_port_write(c, 0x02u, 0x0002u);          /* ... + restore */
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    dsp54_mcu_hpi_write(0x000100A4u, 0x001Cu);  /* POST C, mid-drain */
    cmdlevel_eval(8000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    CHECK(c->cmdlevel_edges == edges);           /* coalesced: no edge */
    dsp54_hpi_write(c->dsp, 0x000100A6u, 0x001Cu);   /* drain consumes B+C */
    cmdlevel_eval(9000u);
    c54x_port_write(c, 0x01u, 0x0002u);               /* drain-end W1C */
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) == 0u);
    c54x_port_write(c, 0x02u, 0x0000u);               /* reopen */
    CHECK(c->cmdlevel_edges == edges);                /* nothing pending */
    dsp54_mcu_hpi_write(0x000100A4u, 0x0020u);  /* POST D, after EOI */
    cmdlevel_eval(10000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    CHECK(c->cmdlevel_edges == edges + 1u);           /* RE-FIRE */
    edges++;

    /* W1C while nonempty stays acknowledged until a new post. */
    dsp54_mcu_hpi_write(0x000100A4u, 0x0024u);  /* POST E, ring non-empty */
    cmdlevel_eval(11000u);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) != 0u);
    c54x_port_write(c, 0x01u, 0x0002u);         /* W1C with head!=tail */
    p1 = c54x_port_read(c, 0x01u);
    CHECK((p1 & 0x0002u) == 0u);
    cmdlevel_eval(12000u);                       /* tick-sample eval */
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) == 0u);
    CHECK(dsp54_cmdlevel_request_word(p1, 0x0024u, 0x001Cu) == p1);
    CHECK(c->cmdlevel_edges == edges);           /* no edge from state */

    /* HPINT/vec25 (the API-box doorbell) does NOT set the ring latch: it
     * delivers vec25 and leaves port1-bit1 down. */
    dsp54_hpi_dspif_doorbell(c, 0x00030000u, 2, 0x0004u, 25, 1);
    CHECK((c54x_port_read(c, 0x01u) & 0x0002u) == 0u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_port1_timer_latch_survives_mcu_write(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;

    /* A timer request is peripheral state, not a bit in the volume word. */
    CHECK(!dsp54_bridge_requests_selected(c)); /* ROM4 keeps its own policy. */
    CHECK(dsp54_bridge_request_ports_independent(c));
    Dsp54MachineStamp now = {0};
    dsp54_bridge_requests_assert(c, now, 0x0008u);
    dsp54_hpi_write(c->dsp, c->sem.port1_addr, 0x6008u);
    mad2_write(&mach, 0u, c->sem.port1_addr, 2, 0x9623u);
    CHECK(dsp54_hpi_read(c->dsp, c->sem.port1_addr) == 0x9623u);
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);
    c54x_port_write(c, 0x01u, 0x001Cu);
    CHECK(c54x_port_read(c, 0x01u) == 0u);
    CHECK(dsp54_hpi_read(c->dsp, c->sem.port1_addr) == 0x9623u);
    mad2_write(&mach, 0u, c->sem.port2_addr, 2, 0x5678u);
    c54x_port_write(c, 0x02u, 0xFFFFu);
    CHECK(dsp54_hpi_read(c->dsp, c->sem.port2_addr) == 0x5678u);
    /* Every volume code survives the ISR's accept and W1C paths. The old
     * alias changed these register-9 commands into register-8 commands. */
    c->dsp_run = 1; /* Unit fixture: admit CMDLEVEL sampling without stepping. */
    unsigned long long edges = c->cmdlevel_edges;
    for (unsigned code = 0; code < 16u; ++code) {
        uint16_t word = (uint16_t)(0x9620u | code);
        c54x_port_write(c, 0x02u, 0u);
        mad2_write(&mach, 0u, c->sem.port1_addr, 2, word);
        c54x_port_write(c, 0x02u, 0xFFFFu);
        c54x_port_write(c, 0x01u, 0x17FFu);
        CHECK(dsp54_hpi_read(c->dsp, c->sem.port1_addr) == word);
        CHECK(c54x_port_read(c, 0x01u) == 0u);
        CHECK(c->cmdlevel_edges == edges); /* Payload cannot assert INT2. */
    }
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

}

/* APICMD mailbox clear-sync (clr58-hunt pin): the ROM HPINT-ISR clear
 * (`st #0,*(0x0870)` @0x379E, a DSP data_write into the shared HPI cell)
 * MUST be MCU-visible at [0x100E0] — the FW APICMD gate polls it for "DSP
 * consumed". Single api_ram store, no latch/bank/shadow in between. Uses
 * the true MCU bus path (mad2_write/mad2_read) and the true DSP core store
 * path (dsp54_test_data_store -> data_write). Two rounds rule out
 * one-shot/counter artifacts of the "Nth clear lost" class. */
static void test_apicmd_mailbox_clear_sync(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    char *old_cosim = getenv("DSP54_COSIM") ? strdup(getenv("DSP54_COSIM")) : NULL;
    int round;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;

    for (round = 0; round < 2; round++) {
        /* FW post: [0x100E0]=1 @0x272042, then the DSP sees it. */
        mad2_write(&mach, 0u, 0x000100E0u, 2, 1u);
        CHECK(mad2_read(&mach, 0u, 0x000100E0u, 2, 0u) == 1u);
        CHECK(dsp54_data_peek(c->dsp, 0x0870u) == 1u);
        /* ROM ISR clear: DSP store 0, then the FW gate must read 0. */
        dsp54_test_data_store(c->dsp, 0x0870u, 0u);
        CHECK(mad2_read(&mach, 0u, 0x000100E0u, 2, 0u) == 0u);
        CHECK(dsp54_data_peek(c->dsp, 0x0870u) == 0u);
    }
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    if (old_cosim) { setenv("DSP54_COSIM", old_cosim, 1); free(old_cosim); }
    else unsetenv("DSP54_COSIM");
}

/* GSMBRIDGE used to post a synthetic type-0x33 record from the C54x
 * pass-through after the HLE self-test latch became true.  Keep a valid,
 * empty MDIRCV ring ready so that regression would be observable, then run
 * the native C54x tick entry with zero elapsed host cycles. */
static void test_c54x_gsmbridge_does_not_synthesize_mdircv(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    DspTickServices svc;
    uint8_t *test_mem = NULL;
    char *old_cosim = getenv("DSP54_COSIM") ? strdup(getenv("DSP54_COSIM")) : NULL;
    char *old_gsm = getenv("GSMBRIDGE") ? strdup(getenv("GSMBRIDGE")) : NULL;
    char *old_dsp_radio = getenv("GSMBRIDGE_DSPRADIO") ? strdup(getenv("GSMBRIDGE_DSPRADIO")) : NULL;
    char *old_t51 = getenv("GSMBRIDGE_T51") ? strdup(getenv("GSMBRIDGE_T51")) : NULL;
    uint32_t hp, tp, q;
    uint8_t q0, q1;

    setenv("DSP54_COSIM", "1", 1);
    setenv("GSMBRIDGE", "1", 1);
    unsetenv("GSMBRIDGE_DSPRADIO");
    unsetenv("GSMBRIDGE_T51");
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    /* machine_init intentionally leaves MCU RAM to the harness.  A small
     * backing store is enough for the real 3310 MDIRCV ring locations. */
    test_mem = calloc(0x20000u, 1u);
    CHECK(test_mem != NULL);
    if (!test_mem)
        goto destroy;
    m->mem = test_mem;
    m->mem_mask = 0x1FFFFu;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        goto destroy;

    /* The model-only 5110 fixture has no loaded MCU ROM to supply FwAddrs;
     * use the documented 3310 ring locations for this isolated tick probe. */
    m->fw.mdircv_head = 0x101CAu;
    m->fw.mdircv_tail = 0x101C8u;
    m->fw.mdircv_q = 0x10100u;
    hp = m->fw.mdircv_head & m->mem_mask;
    tp = m->fw.mdircv_tail & m->mem_mask;
    q = m->fw.mdircv_q & m->mem_mask;
    CHECK(m->mem != NULL && hp != 0u && tp != 0u && q != 0u);
    if (!m->mem || hp == 0u || tp == 0u || q == 0u)
        goto destroy;

    /* A legal empty ring plus a recognizable first word makes the old
     * responder's queue write and tail advance independently observable. */
    m->mem[hp] = 0u; m->mem[hp + 1u] = 0x80u;
    m->mem[tp] = 0u; m->mem[tp + 1u] = 0x80u;
    m->mem[q] = 0xA5u; m->mem[q + 1u] = 0x5Au;
    q0 = m->mem[q]; q1 = m->mem[q + 1u];
    c->drv.selftest_replied = 1u;
    svc = machine_dsp_tick_services(&mach);
    svc.clock.rtc_mono = 0u;
    svc.clock.dsp_steps = 0u;
    c54x_native_tick_fast(c, &svc);

    CHECK(m->mem[tp] == 0u && m->mem[tp + 1u] == 0x80u);
    CHECK(m->mem[q] == q0 && m->mem[q + 1u] == q1);
    CHECK(mach.mdi_gsm.dsp_radio_t51_done == 0u);

destroy:
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    free(test_mem);
    mach.mad2.mem = NULL;
    mach.mad2.mem_mask = 0u;
    if (old_cosim) { setenv("DSP54_COSIM", old_cosim, 1); free(old_cosim); }
    else unsetenv("DSP54_COSIM");
    if (old_gsm) { setenv("GSMBRIDGE", old_gsm, 1); free(old_gsm); }
    else unsetenv("GSMBRIDGE");
    if (old_dsp_radio) { setenv("GSMBRIDGE_DSPRADIO", old_dsp_radio, 1); free(old_dsp_radio); }
    else unsetenv("GSMBRIDGE_DSPRADIO");
    if (old_t51) { setenv("GSMBRIDGE_T51", old_t51, 1); free(old_t51); }
    else unsetenv("GSMBRIDGE_T51");
}

/* ---- two-Mad2 isolation (Unit 9) -------------------------------------- */

static void test_two_mad2_isolation(void)
{
    setenv("DSP54_COSIM", "1", 1);
    Dct3Machine mach_a, mach_b;
    Mad2 *a = NULL, *b = NULL;
    machine_init(&mach_a, &model_5110); a = &mach_a.mad2;
    Dsp54BridgeCtx* ca = (Dsp54BridgeCtx*)a->dsp_backend;
    CHECK(ca && ca->owner == a);

    /* distinctive state through A's context */
    ca->sem.host_cycle = 123456789u;
    ca->dspint_edges = 7;
    ca->sem.ratio_num = 9;

    machine_init(&mach_b, &model_5110); b = &mach_b.mad2;
    Dsp54BridgeCtx* cb = (Dsp54BridgeCtx*)b->dsp_backend;
    CHECK(cb && cb->owner == b && cb != ca);

    /* B starts fresh: nothing leaked from A */
    CHECK(cb->sem.host_cycle == 0);
    CHECK(cb->dspint_edges == 0);
    CHECK(cb->sem.ratio_num == 7);      /* seeded default, not A's value */

    /* A's storage is untouched by B's init */
    CHECK(ca->sem.host_cycle == 123456789u);
    CHECK(ca->dspint_edges == 7);

    /* destroying A leaves B's ownership intact */
    mad2_dsp_backend_destroy(a, mad2_active_dsp(a));
    CHECK(a->dsp_backend == 0);
    CHECK(b->dsp_backend == cb);
    mad2_dsp_backend_destroy(b, mad2_active_dsp(b));
    CHECK(b->dsp_backend == 0);
}

/* ---- snapshot envelope schema (Unit 10 slice 1) ----------------------- */

static void test_snapshot_schema_and_observer_contracts(void)
{
    dsp54_test_use_local_snapshot_stage();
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

    /* Historical envelope versions fail closed even with well-formed
     * framing (snapshot backward compatibility unsupported). */
    {
        uint32_t hist;
        uint32_t cb = (uint32_t)sizeof(Dsp54BridgeCtx);
        memcpy(bad, "D54SNAP\0", 8);
        hist = 29;
        memcpy(bad + 8, &hist, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
        hist = 30;
        memcpy(bad + 8, &hist, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
        hist = 31;
        memcpy(bad + 8, &hist, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
        hist = 28;
        memcpy(bad + 8, &hist, 4);
        memcpy(bad + 12, &cb, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
        hist = 27;
        memcpy(bad + 8, &hist, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
        hist = 4;
        memcpy(bad + 8, &hist, 4);
        CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
    }

    ver = 32;                                  /* prior bridge schema: rejected */
    memcpy(bad + 8, &ver, 4);
    {
        uint32_t cb = (uint32_t)sizeof(Dsp54BridgeCtx);
        memcpy(bad + 12, &cb, 4);
    }
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
    ver = 33;                                  /* previous schema: rejected */
    memcpy(bad + 8, &ver, 4);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
    ver = 34;                                  /* older schema, rejected */
    memcpy(bad + 8, &ver, 4);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
    ver = 35;                                  /* previous schema, short body */
    memcpy(bad + 8, &ver, 4);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);
    ver = 36;                                  /* current schema, short body */
    memcpy(bad + 8, &ver, 4);
    CHECK(mad2_dsp_c54x.snapshot_load(c, bad, sizeof bad, &svc) != 0);

    /* The appended ROM6 counter registers and selected-image binding travel
     * in the raw D54SNAP context with the existing per-machine timer state. */
    c->dsp = dsp54_create(NULL, 0);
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
        c->slottimer_deadline = expected_deadline;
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
        CHECK(dsp54_bridge_requests_state_sample_line(
                  &c->requests, 0x000Au, &request_edge) ==
              DSP54_BRIDGE_REQUESTS_OK);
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
        c->pa09_compare.acquisition_window_count = 992u;
        c->pa09_compare.acquisition_replay_active = 1u;
        c->pa09_compare.acquisition_replay_offset = 960u;
        snap_len = mad2_dsp_c54x.snapshot_size(c);
        snap = snap_len ? (uint8_t *)malloc(snap_len) : NULL;
        CHECK(snap != NULL);
        if (snap) {
            CHECK(mad2_dsp_c54x.snapshot_save(c, snap, snap_len) == 0);
            CHECK(dsp54_snapshot_bindings_contract_test(c, snap, snap_len, &svc) == 0);

            CHECK(dsp54_rf_synth_rom6_deliver(&c->sem.synth.rom6,
                      0x004Cu, 0x4680u, &gain_result) == 1);
            CHECK(c->sem.synth.rom6.gain_index == 2u);
            CHECK(c->sem.synth.rom6.gain_q15 == 8192u);

            /* Reach UNKNOWN through the production sampler: with no PA2
             * write, asserted source 8 has a possible rising edge. */
            CHECK(dsp54_bridge_requests_state_assert(
                      &c->requests, 0x0008u, &previous_request) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            CHECK(dsp54_bridge_requests_state_sample_line(
                      &c->requests, 0x000Au, &request_edge) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            CHECK(request_edge == DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_host_interrupt_evidence(c->dsp, 18,
                                          C54X_IRQ_EDGE_POSSIBLE);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);

            /* Restore the earlier real known-low bridge/core/context image. */
            CHECK(mad2_dsp_c54x.snapshot_load(
                      c, snap, snap_len, &svc) == 0);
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
            CHECK(c->pa09_compare.acquisition_words == 5u * 32u);
            CHECK(c->pa09_compare.acquisition_last_block_generation == 5u);
            CHECK(c->pa09_compare.acquisition_replay_active == 1u);
            CHECK(c->pa09_compare.acquisition_replay_offset == 960u);

            /* Reach and save the unknown-mask state through the same APIs. */
            CHECK(dsp54_bridge_requests_state_assert(
                      &c->requests, 0x0008u, &previous_request) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            CHECK(dsp54_bridge_requests_state_sample_line(
                      &c->requests, 0x000Au, &request_edge) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            CHECK(request_edge == DSP54_REQUEST_EDGE_POSSIBLE);
            dsp54_host_interrupt_evidence(c->dsp, 18,
                                          C54X_IRQ_EDGE_POSSIBLE);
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
                CHECK(current_schema > 0u && current_schema < 1024u);
                for (uint32_t prior = 0u;
                     prior < current_schema && prior < 1024u; ++prior) {
                    memcpy(snap + 8, &prior, sizeof prior);
                    CHECK(mad2_dsp_c54x.snapshot_load(
                              c, snap, snap_len, &svc) != 0);
                }
                future_schema = current_schema + 1u;
                memcpy(snap + 8, &future_schema, sizeof future_schema);
                CHECK(mad2_dsp_c54x.snapshot_load(
                          c, snap, snap_len, &svc) != 0);
                memcpy(snap + 8, &current_schema, sizeof current_schema);
                CHECK(c->requests.pending == 0x0008u);
                CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
                dsp54_status(c->dsp, &irq_status);
                CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            }
            c->selected_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_UNKNOWN;
            c->selected_image_protocol_valid = 0u;
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            dsp54_bridge_timed_output_init(&c->timed_output);
            c->slottimer_deadline = 0u;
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
            CHECK(c->slottimer_deadline == 0u);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.mask == 0u);
            CHECK(c->requests.mask_valid == 0u);
            CHECK(c->requests.line_sample_valid == 1u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0008u);
            CHECK(c->requests.sampled_mask == 0u);
            CHECK(c->requests.sampled_dispatch == 0x000Au);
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
            CHECK(c->slottimer_deadline == expected_deadline);
            CHECK(c->timed_output.pending != 0u);
            CHECK(c->timed_output.target == 3800u);
            CHECK(c->timed_output.pending_valid_mask ==
                  DSP54_TIMED_OUTPUT_TUPLE_VALID);
            CHECK(c->timed_output.pending_p30 == 0x0100u);
            CHECK(c->timed_output.pending_p31 == 0x47BEu);
            CHECK(c->timed_output.pending_p32 == 0x4400u);
            CHECK(c->timed_output.deadline_rtc_mono == expected_deadline);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.mask == 0u);
            CHECK(c->requests.mask_valid == 0u);
            CHECK(c->requests.line_sample_valid == 1u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0008u);
            CHECK(c->requests.sampled_mask == 0u);
            CHECK(c->requests.sampled_dispatch == 0x000Au);
            CHECK(c->requests.sampled_mask_valid == 0u);
            dsp54_status(c->dsp, &irq_status);
            CHECK((irq_status.ifr_known & (1u << 2)) == 0u);
            CHECK(dsp54_bridge_requests_state_sample_line(
                      &c->requests, 0x000Au, &request_edge) ==
                  DSP54_BRIDGE_REQUESTS_OK);
            CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
            CHECK(c->requests.sampled_pending == 0x0008u);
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
                              &c->requests, 0x0008u) == 0x0008u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFFu);
                    CHECK(dsp54_bridge_requests_state_sample_line(
                              &c->requests, 0x000Au, &request_edge) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x1111u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFDu);
                    CHECK(dsp54_bridge_requests_state_assert(
                              &c->requests, 0x0002u, &previous_request) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(dsp54_bridge_requests_state_sample_line(
                              &c->requests, 0x000Au, &request_edge) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(request_edge == DSP54_REQUEST_EDGE_DEFINITE);
                    dsp54_host_interrupt_evidence(c->dsp, 18,
                                                  C54X_IRQ_EDGE_DEFINITE);
                    CHECK(mad2_dsp_c54x.snapshot_save(
                              c, snap, snap_len) == 0);

                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x2222u);
                    CHECK(dsp54_bridge_requests_state_ack(
                              &c->requests, 0x0002u) == 0x0002u);
                    dsp54_bridge_requests_state_write_pa2(&c->requests,
                                                          0xFFFFu);
                    CHECK(dsp54_bridge_requests_state_sample_line(
                              &c->requests, 0x000Au, &request_edge) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    CHECK(dsp54_bridge_requests_state_assert(
                              &c->requests, 0x0008u, &previous_request) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(dsp54_bridge_requests_state_sample_line(
                              &c->requests, 0x000Au, &request_edge) ==
                          DSP54_BRIDGE_REQUESTS_OK);
                    CHECK(request_edge == DSP54_REQUEST_EDGE_NONE);
                    CHECK(mad2_dsp_c54x.snapshot_save(
                              c, snap2, snap2_len) == 0);

                    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x3333u);
                    dsp54_bridge_requests_init(&c->requests);
                    CHECK(mad2_dsp_c54x.snapshot_load(
                              c, snap2, snap2_len, &svc) == 0);
                    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x2222u);
                    CHECK(c->requests.pending == 0x0008u);
                    CHECK(c->requests.mask == 0xFFFFu);
                    CHECK(c->requests.mask_valid == 1u);
                    CHECK(c->requests.line_sample_valid == 1u);
                    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
                    CHECK(c->requests.sampled_pending == 0x0008u);
                    CHECK(c->requests.sampled_mask == 0xFFFFu);
                    CHECK(c->requests.sampled_dispatch == 0x000Au);
                    CHECK(c->requests.sampled_mask_valid == 1u);
                    /* The post-write MCU FIQ acknowledgement is routed to the
                     * restored context, not stale pre-load request state. */
                    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0002u);
                    CHECK(c->requests.pending == 0x000Au);
                    CHECK(c->requests.mask == 0xFFFFu);
                    CHECK(c->requests.mask_valid == 1u);
                    free(snap2);
                }
            }
            free(snap);
        }
    }

    CHECK(m->dsp_backend == c && dsp54_snapshot_observer_contract_test() == 0);
    CHECK(dsp54_core_tmp_path_contract_test() == 0);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_ctsi_counter_sync_selection(void)
{
    static const unsigned selected_in[3] = {
        DSP54_CTSI_P0F_SELECTED_OFF,
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC,
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED,
    };
    static const unsigned selected_out[3] = {
        DSP54_CTSI_P0F_SELECTED_OFF,
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC,
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC,
    };
    Dsp54HotEnv saved_env;
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;

    /* counter_sync is normally enabled by the process environment.  Make
     * this contract independent of the test runner's environment, then
     * restore the immutable hot configuration before returning. */
    saved_env = g_hot_env;
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.ctsi_counter_block = 1;

    m->rtc_mono = 12345u;

    for (unsigned i = 0; i < 3u; ++i) {
        Dsp54BridgeCtx c;
        uint32_t expected_count;
        uint64_t expected_tick;

        memset(&c, 0, sizeof c);
        c.slottimer_scale = 12;
        c.slottimer_framelen = 4999u;
        c.epoch.phase_bias_qs = -3;
        c.counter.valid = 1;
        c.counter.generation = 41u;
        c.counter.frame_anchored = 1;
        c.counter.shadow_valid = 1;
        c.counter.shadow_period = 9375u;
        c.counter.shadow_edges = 2u;
        c.ctsi_port0f_phasebank_selected = selected_in[i];
        c.ctsi_p0f_phasebank.valid = 1;
        c.ctsi_p0f_phasebank.phase_qs = 4321u;
        c.ctsi_p0f_phasebank.tick_cycle = 12000u;
        c.ctsi_install_boundary.pending = i + 1u;
        c.ctsi_install_boundary.arm_count = 4321u;
        c.ctsi_install_boundary.arm_tick_cycle = 12000u;

        dsp54_ctsi_counter_sync(&c, dsp54_machine_stamp(m));

        expected_count = (uint32_t)((m->rtc_mono / 12u - 3u) % 5000u);
        expected_tick = m->rtc_mono - (m->rtc_mono % 12u);
        CHECK(c.ctsi_port0f_phasebank_selected == selected_out[i]);
        CHECK(!c.ctsi_p0f_phasebank.valid);
        CHECK(c.ctsi_install_boundary.pending == 0u);
        CHECK(c.ctsi_install_boundary.arm_count == 0u);
        CHECK(c.ctsi_install_boundary.arm_tick_cycle == 0u);
        /* The selection-only fix must not alter the visible counter epoch. */
        CHECK(c.counter.valid == 1);
        CHECK(c.counter.count == expected_count);
        CHECK(c.counter.period == 5000u);
        CHECK(c.counter.tick_cycle == expected_tick);
        CHECK(c.counter.generation == 42u);
        CHECK(c.counter.frame_anchored == 1);
        CHECK(c.counter.shadow_valid == 1);
        CHECK(c.counter.shadow_period == 9375u);
        CHECK(c.counter.shadow_edges == 2u);
    }

    /* A backwards or wrapped host timestamp is not elapsed time.  Both the
     * visible counter and a retained restore must leave their phase alone. */
    {
        Dsp54BridgeCtx c;
        memset(&c, 0, sizeof c);
        c.counter.valid = 1;
        c.counter.period = 5000u;
        c.counter.count = 1234u;
        c.counter.tick_cycle = UINT64_MAX - 5u;
        c.slottimer_scale = 12;
        m->rtc_mono = 5u;
        dsp54_ctsi_counter_advance(&c, dsp54_machine_stamp(m));
        CHECK(c.counter.count == 1234u);
        CHECK(c.counter.tick_cycle == UINT64_MAX - 5u);
        c.ctsi_install_boundary.pending = 2u;
        c.ctsi_install_boundary.period_qs = 5000u;
        c.ctsi_install_boundary.arm_count = 2345u;
        c.ctsi_install_boundary.arm_tick_cycle = UINT64_MAX - 5u;
        CHECK(dsp54_ctsi_install_boundary_p0e(
                  &c, dsp54_machine_stamp(m), 0x1387u, 0, 0u, 0u, 0u) == 2);
        CHECK(c.counter.count == 2345u);
        CHECK(c.counter.tick_cycle == UINT64_MAX - 5u);
    }

    g_hot_env = saved_env;
}

static void test_p21_p27_tx_transaction(void)
{
    static const uint16_t words[15] = {
        0x5cff, 0xfd25, 0x99fe, 0x0559, 0x003c,
        0x0000, 0xf6ae, 0x007f, 0xffff, 0x0fff,
        0xffff, 0x0fff, 0xffff, 0xffff, 0xffff,
    };
    Dsp54BridgeCtx ctx;
    uint64_t request_cycle = 0u;

    memset(&ctx, 0, sizeof ctx);
    ctx.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    ctx.selected_image_protocol_valid = 1u;
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a55u) == 0);
    for (unsigned i = 0; i < 14u; ++i)
        CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, words[i]) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0655u) == -1);
    CHECK(!ctx.p27_tx.active && ctx.p27_tx.count == 0u);

    dsp54_rach_tx_p0f_observe(&ctx, 0x01f4u, 12000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x03e8u, 13000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x0612u, 14000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x09c4u, 15000u);
    CHECK(ctx.rach_tx_script_stage == 4u);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a00u) == 0);
    CHECK(ctx.p27_tx_request_valid &&
          ctx.p27_tx_request_cycle == 12000u);
    CHECK(!ctx.rach_tx_script_start_cycle &&
          !ctx.rach_tx_script_stage);
    for (unsigned i = 0; i < 15u; ++i)
        CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, words[i]) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == 1);
    CHECK(!memcmp(ctx.p27_tx.words, words, sizeof words));
    CHECK(ctx.p27_tx.active == 2u && ctx.p27_tx.count == 0u);
    CHECK(dsp54_p27_tx_release(&ctx, 0x0612u, &request_cycle) == 0);
    CHECK(ctx.p27_tx.active == 2u);
    CHECK(dsp54_p27_tx_release(&ctx, 0x09C4u, &request_cycle) == 1);
    CHECK(!ctx.p27_tx.active && request_cycle == 12000u &&
          !ctx.p27_tx_request_valid && !ctx.p27_tx_request_cycle);

    memset(&ctx, 0, sizeof ctx);
    ctx.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    ctx.selected_image_protocol_valid = 1u;
    dsp54_rach_tx_p0f_observe(&ctx, 0x01f4u, 0u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x03e8u, 1000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x0612u, 2000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x09c4u, 3000u);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a00u) == 0);
    for (unsigned i = 0; i < 15u; ++i)
        CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, words[i]) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == 1);
    request_cycle = UINT64_MAX;
    CHECK(dsp54_p27_tx_release(&ctx, 0x09c4u, &request_cycle) == 1);
    CHECK(request_cycle == 0u);

    memset(&ctx, 0, sizeof ctx);
    ctx.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    ctx.selected_image_protocol_valid = 1u;
    dsp54_rach_tx_p0f_observe(&ctx, 0x01f4u, 22000u);
    dsp54_rach_tx_p0f_observe(&ctx, 0x0612u, 23000u);
    CHECK(!ctx.rach_tx_script_stage &&
          !ctx.rach_tx_script_start_cycle);

    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a00u) == 0);
    for (unsigned i = 0; i < 15u; ++i)
        CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, words[i]) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == 1);
    request_cycle = UINT64_MAX;
    CHECK(dsp54_p27_tx_release(&ctx, 0x09c4u, &request_cycle) == -1);
    CHECK(request_cycle == 0u);

    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a00u) == 0);
    for (unsigned i = 0; i < 16u; ++i)
        CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, i) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == -1);

    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0a00u) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, words[0]) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0000u) == 0);
    CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == -1);

    /* The finite payload is opaque; only the selected image's external
     * arm sequence may supply its request timestamp. These are the actual
     * first observed ROM6 15 port words, not private producer RAM. */
    {
        static const uint16_t rom6_words[15] = {
            0xB9FFu, 0xFA4Bu, 0x33FDu, 0x0AB3u, 0x7078u,
            0x1E27u, 0x4DE3u, 0x03C4u, 0xFFFEu, 0x1FFFu,
            0xFFFFu, 0x1FFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu,
        };
        static const struct {
            uint8_t protocol, valid;
            uint16_t arm;
            int accepted;
        } cases[] = {
            {DSP54_RF_PROTOCOL_ROM4, 1u, 0x0612u, 1},
            {DSP54_RF_PROTOCOL_ROM6, 1u, 0x0604u, 1},
            {DSP54_RF_PROTOCOL_ROM4, 1u, 0x0604u, 0},
            {DSP54_RF_PROTOCOL_ROM6, 1u, 0x0612u, 0},
            {DSP54_RF_PROTOCOL_ROM3, 1u, 0x0612u, 0},
            {DSP54_RF_PROTOCOL_ROM3, 1u, 0x0604u, 0},
            {DSP54_RF_PROTOCOL_ROM5, 1u, 0x0612u, 0},
            {DSP54_RF_PROTOCOL_ROM5, 1u, 0x0604u, 0},
            {DSP54_RF_PROTOCOL_UNKNOWN, 1u, 0x0612u, 0},
            {DSP54_RF_PROTOCOL_ROM4, 0u, 0x0612u, 0},
            {DSP54_RF_PROTOCOL_ROM6, 0u, 0x0604u, 0},
        };
        for (unsigned i = 0u; i < sizeof cases / sizeof cases[0]; ++i) {
            memset(&ctx, 0, sizeof ctx);
            ctx.selected_image_protocol = cases[i].protocol;
            ctx.selected_image_protocol_valid = cases[i].valid;
            ctx.rach_tx_script_stage = 2u;
            ctx.rach_tx_script_start_cycle = 999u;
            dsp54_rach_tx_p0f_observe(&ctx, 0x01F4u, 12000u);
            dsp54_rach_tx_p0f_observe(&ctx, 0x03E8u, 13000u);
            dsp54_rach_tx_p0f_observe(&ctx, cases[i].arm, 14000u);
            dsp54_rach_tx_p0f_observe(&ctx, 0x09C4u, 15000u);
            CHECK(ctx.rach_tx_script_stage == (cases[i].accepted ? 4u : 0u));
            CHECK(ctx.rach_tx_script_start_cycle ==
                  (cases[i].accepted ? 12000u : 0u));
            CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0A00u) == 0);
            CHECK(ctx.p27_tx_request_valid == cases[i].accepted);
            for (unsigned word = 0u; word < 15u; ++word)
                CHECK(dsp54_p27_tx_observe(&ctx, 0x27u, rom6_words[word]) == 0);
            CHECK(dsp54_p27_tx_observe(&ctx, 0x21u, 0x0600u) == 1);
            CHECK(!memcmp(ctx.p27_tx.words, rom6_words, sizeof rom6_words));
            request_cycle = UINT64_MAX;
            CHECK(dsp54_p27_tx_release(&ctx, 0x09C4u, &request_cycle) ==
                  (cases[i].accepted ? 1 : -1));
            CHECK(request_cycle == (cases[i].accepted ? 12000u : 0u));
            CHECK(ctx.p27_tx.active == 0u && !ctx.p27_tx_request_valid);
        }
    }
}

/* A P04/P0F programming that matches no known RX producer must be visible
 * to the unknown-profile halt instead of silently served live air. The halt
 * itself is knob-gated (never fires here); this pins the coverage boundary:
 * every settled latch is known, while a p29-pending window outside the scan
 * selection is not. */
static void test_rx_unknown_profile_coverage(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110); m = &mach.mad2;
    Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    c->tick_svc = machine_dsp_tick_services(&mach);

    c54x_port_write(c, 0x04u, 0x0032u);
    CHECK(ctsi_rx_profile_known());
    c54x_port_write(c, 0x04u, 0x0000u);
    CHECK(ctsi_rx_profile_known());
    c54x_port_write(c, 0x04u, 0x0834u);
    CHECK(ctsi_rx_profile_known());
    c54x_port_write(c, 0x04u, 0x3A98u);
    CHECK(ctsi_rx_profile_known());
    /* p29-pending outside the scan selection matches no producer. */
    c->fcch_epoch_p29_stage = 1u;
    CHECK(!ctsi_rx_profile_known());
    c->fcch_epoch_p29_stage = 0u;
    CHECK(ctsi_rx_profile_known());
    /* SCH-capture terminal: 0834 plus a phase-bank compare (here the observed
     * 03e8) while the P29 transaction is in flight. Same live service as the
     * immediate profile; P0F=01F4 stays reserved for the settled
     * serving-measurement terminal. */
    c54x_port_write(c, 0x04u, 0x0834u);
    c->fcch_epoch_p29_stage = 1u;
    c->ctsi_port0f_active_value = 0x03e8u;
    c->ctsi_port0f_active_phasebank = 1u;
    CHECK(ctsi_rx_sch_terminal_profile_active());
    CHECK(ctsi_rx_profile_known());
    c->ctsi_port0f_active_value = 0x01F4u;
    CHECK(!ctsi_rx_sch_terminal_profile_active());
    CHECK(!ctsi_rx_profile_known());
    c->fcch_epoch_p29_stage = 0u;
    c->ctsi_port0f_active_value = 0u;
    c->ctsi_port0f_active_phasebank = 0u;
    CHECK(ctsi_rx_profile_known());
}

/* Bench scalar probes prove P0C writable readback mask 0x003C (singles
 * 0x04/0x08/0x10/0x20 stick, held over 8192+65536 NOPs), while bits
 * 0x01/0x40/0x0200 read back 0. Only that mask is modeled. */
static void test_port0c_mask003c_latch(void)
{
    Dct3Machine mach;
    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    c->tick_svc = machine_dsp_tick_services(&mach);

    CHECK(c54x_port_read(c, 0x0Cu) == 0u);
    c54x_port_write(c, 0x0Cu, 0x0020u);
    CHECK(c54x_port_read(c, 0x0Cu) == 0x0020u);
    c54x_port_write(c, 0x0Cu, 0xFFFFu);
    CHECK(c54x_port_read(c, 0x0Cu) == 0x003Cu);
    c54x_port_write(c, 0x0Cu, 0x0001u);
    CHECK(c54x_port_read(c, 0x0Cu) == 0u);
    c54x_port_write(c, 0x0Cu, 0x0200u);
    CHECK(c54x_port_read(c, 0x0Cu) == 0u);
    c54x_port_write(c, 0x0Cu, 0x0040u);
    CHECK(c54x_port_read(c, 0x0Cu) == 0u);

    /* Bench-proven P13 writable readback mask 0x000F, held on hardware. */
    CHECK(c54x_port_read(c, 0x13u) == 0u);
    c54x_port_write(c, 0x13u, 0xFFFFu);
    CHECK(c54x_port_read(c, 0x13u) == 0x000Fu);
    c54x_port_write(c, 0x13u, 0x0000u);
    CHECK(c54x_port_read(c, 0x13u) == 0u);
    c54x_port_write(c, 0x0Cu, 0x0000u);
    CHECK(c54x_port_read(c, 0x0Cu) == 0u);
}

/* Ledger Updates 8-9 depend on the "3C"/"0D" knob names enabling just that
 * op; a bare numeric nonzero enables all ops. "0", empty and unset disable.
 * (The atoi-only enable silently dropped the named selections.) */
static void test_pay5110_knob_selection(void)
{
    int en = -1, op = -1;
    dsp54_pay5110_resolve("3C", &en, &op);
    CHECK(en == 1); CHECK(op == 0x3C);
    dsp54_pay5110_resolve("0D", &en, &op);
    CHECK(en == 1); CHECK(op == 0x0D);
    dsp54_pay5110_resolve("1", &en, &op);
    CHECK(en == 1); CHECK(op == 0);
    dsp54_pay5110_resolve("0", &en, &op);
    CHECK(en == 0);
    dsp54_pay5110_resolve("", &en, &op);
    CHECK(en == 0);
    dsp54_pay5110_resolve(NULL, &en, &op);
    CHECK(en == 0);
}

/* MDISND replay seam (DSP54_MDISND_INJECT): the captured 5110 op=02 must
 * parse byte-exact, pack big-endian into ring words, and advance the tail
 * exactly as the observed commit did (old=63 len=20 -> new=74). */
extern int mad2_dsp_c54x_test_mdisnd_inject_parse(const char *spec,
                                                 unsigned long long *step,
                                                 unsigned *op, unsigned *len,
                                                 unsigned char *pay);
extern unsigned mad2_dsp_c54x_test_mdisnd_inject_pack(const unsigned char *pay,
                                                     unsigned len,
                                                     uint16_t *words);
extern uint16_t mad2_dsp_c54x_test_mdisnd_inject_new_tail(uint16_t old_tail,
                                                         unsigned len,
                                                         unsigned ring_words);
extern unsigned mad2_dsp_c54x_test_mdisnd_inject_parse_multi(const char *spec,
                                                     unsigned long long *steps,
                                                     unsigned *ops,
                                                     unsigned *lens,
                                                     unsigned char *pays,
                                                     unsigned nmax);

static void test_mdisnd_inject_replay_seam(void)
{
    /* Captured 5110 MDISND-PC #23: op=02 len=20 old=63 new=74. */
    static const char spec[] =
        "63090001:02:20:"
        "04050500000000505000000100000000000003E7";
    unsigned long long step = 0;
    unsigned op = 0, len = 0, i;
    unsigned char pay[160];
    uint16_t words[80];
    unsigned nw;
    memset(pay, 0, sizeof pay);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse(spec, &step, &op, &len,
                                                pay) == 0);
    CHECK(step == 63090001ull);
    CHECK(op == 0x02u);
    CHECK(len == 20u);
    CHECK(pay[0] == 0x04u); CHECK(pay[1] == 0x05u); CHECK(pay[2] == 0x05u);
    CHECK(pay[18] == 0x03u); CHECK(pay[19] == 0xE7u);
    nw = mad2_dsp_c54x_test_mdisnd_inject_pack(pay, len, words);
    CHECK(nw == 10u);
    CHECK(words[0] == 0x0405u);
    CHECK(words[9] == 0x03E7u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(63u, 20u, 82u) == 74u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(74u, 8u, 82u) == 79u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(79u, 20u, 82u) == 8u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(8u, 64u, 82u) == 41u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(81u, 66u, 82u) == 33u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_new_tail(51u, 154u, 82u) == 47u);
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse("1:AF:2:1234", &step,
                                                &op, &len, pay) == 0);
    CHECK(op == 0xAFu);
    /* Odd length zero-pads the final half-word. */
    pay[0] = 0xABu; pay[1] = 0xCDu; pay[2] = 0xEFu;
    nw = mad2_dsp_c54x_test_mdisnd_inject_pack(pay, 3u, words);
    CHECK(nw == 2u);
    CHECK(words[0] == 0xABCDu);
    CHECK(words[1] == 0xEF00u);
    /* Malformed specs stay disarmed. */
    for (i = 0; i < 7u; i++) {
        static const char *bad[] = {
            "", "1:2:3", "1:2:3:4:5", "x:02:20:00", "1:1FF:02:0000",
            "1:02:65:00", "1:02:02:0G00",
        };
        step = 7; op = 7; len = 7;
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse(bad[i], &step, &op,
                                                    &len, pay) != 0);
    }
    CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse(NULL, &step, &op, &len,
                                                pay) != 0);
    /* Keep a spare cursor slot; 154-byte calibration fits, 162 does not. */
    {
        char big[600];
        memset(big, '0', sizeof big);
        memcpy(big, "1:02:162:", 9);
        big[9 + 324] = '\0';
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse(big, &step, &op, &len,
                                                    pay) != 0);
        big[9 + 308] = '\0';
        memcpy(big, "1:3C:154:", 9);
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse(big, &step, &op, &len,
                                                    pay) == 0);
        CHECK(len == 154u);
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_pack(pay, len, words) == 77u);
    }
    /* Multi-record chain: two 5110 task-enables stay ordered and byte-exact. */
    {
        static const char chain[] =
            "43500000:02:20:"
            "04050500000000505000000100000000000003E7;"
            "60000000:46:08:0000000000010000";
        unsigned long long steps[8];
        unsigned ops[8], lens[8], n;
        unsigned char pays[8 * 160];
        memset(pays, 0, sizeof pays);
        n = mad2_dsp_c54x_test_mdisnd_inject_parse_multi(chain, steps, ops,
                                                        lens, pays, 8u);
        CHECK(n == 2u);
        CHECK(steps[0] == 43500000ull);
        CHECK(steps[1] == 60000000ull);
        CHECK(ops[0] == 0x02u); CHECK(lens[0] == 20u);
        CHECK(ops[1] == 0x46u); CHECK(lens[1] == 8u);
        CHECK(pays[19] == 0xE7u);
        CHECK(pays[160 + 5] == 0x01u);
        CHECK(pays[160 + 7] == 0x00u);
        /* Any malformed record disarms the whole chain. */
        n = mad2_dsp_c54x_test_mdisnd_inject_parse_multi(
            "1:02:02:0000;bogus", steps, ops, lens, pays, 8u);
        CHECK(n == 0u);
        n = mad2_dsp_c54x_test_mdisnd_inject_parse_multi(NULL, steps, ops,
                                                        lens, pays, 8u);
        CHECK(n == 0u);
    }
    {
        char chain[512];
        unsigned long long steps[10];
        unsigned ops[10], lens[10], used = 0;
        unsigned char pays[10 * 160];
        for (unsigned j = 0; j < 10u; ++j)
            used += (unsigned)snprintf(chain + used, sizeof chain - used,
                "%s%u:02:2:%04X", j ? ";" : "", j + 1u, j);
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse_multi(
            chain, steps, ops, lens, pays, 10u) == 10u);
        CHECK(steps[9] == 10u && pays[9u * 160u + 1u] == 9u);
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse_multi(
            chain, steps, ops, lens, pays, 8u) == 0u);
        CHECK(mad2_dsp_c54x_test_mdisnd_inject_parse_multi(
            "2:02:2:0000;1:02:2:0000", steps, ops, lens, pays, 10u) == 0u);
    }
}

/* Serving-carrier measurement slot (NSK/NSB camp persistence): the ROM
 * 0x36DA walker advances through an all-zero 0x1F31 chain on these builds
 * and the uploaded handler zeroes the 0x216D/0x21B6 buffers every round,
 * so without bridge programming no strobe ever carries serving and op8B
 * record0 never nominates it.  Driven entirely through production edges
 * (real P31/P32 tunes, real pa49/50/4 strobe ports, the engine drain):
 * the camp tune programs both 0x21B6-family slots with the camp pair
 * (NSK 600 = 0x3417/0x0030) beside the measured level; a handler-wipe
 * (zeroed slots) is re-asserted by the next strobe; a genuine retune
 * clears; dead air and legacy models never program.  Pre-fix code
 * programs nothing (this test fails on the slot CHECKs); post-fix it
 * passes. */
/* 5130-family (NSK/NSB) search-scan dwell: the MCU search tunes each ARFCN
 * with a direct pa31/32 walk + FIFO reads and never completes the
 * pa31->32->04 triplet, so the P04 timing latch stays consumed (0) after
 * the first P03 close. The dwell must still serve the cell-table carrier
 * tone through the scan-block producer: an unlocked dwell on ch600
 * (-60 dBm) yields 'P' words with live carrier energy. Pre-fix it takes
 * the timed path with scheduled-burst provenance (never 'P'): a fresh
 * cursor sits on the FCCH frame so the timed words carry full-energy
 * F-tone here, while live the free-running cursor lands off-burst and
 * the same path serves exact zeros (live 5130 trace: eleven 0x0000
 * PORTR 0x27 reads on the ch600 dwell). Either way the dwell reads the
 * wrong producer. */
static CobbaRfState searchdwell_rf;

static void searchdwell_attach_rf(Dsp54BridgeCtx *c, uint16_t arfcn)
{
    CobbaRfBtsConfig inst;

    setenv("DSP54_RF_CELLS", "600:-60,650:-70", 1);
    cobba_rf_state_init(&searchdwell_rf);
    memset(&inst, 0, sizeof inst);
    inst.lac = 1; inst.cid = 1; inst.arfcn = arfcn; inst.bsic = 5;
    /* Plain BCCH BTS with no dedicated assignment: the timed path falls
     * through to the unlocked zero-baseline else-branch, exactly the
     * production search-dwell condition. */
    inst.agch_assignment_valid = 0;
    inst.agch_tn = 1; inst.agch_subslot = 0; inst.agch_tsc = 5;
    inst.agch_arfcn = arfcn;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(searchdwell_rf));
    cobba_rf_install_bts_config(&cobba_owner, &inst);
    searchdwell_rf.bts_on = 1;
    c->tick_svc.radio.rf = &searchdwell_rf;
}

static void searchdwell_clock_peak(Dsp54BridgeCtx *c, uint16_t arfcn,
                                   char *tag_out, int *peak_out)
{
    CobbaRfState *rf = c->tick_svc.radio.rf;
    char tag = '-';
    int peak = 0;
    unsigned guard = 0u;
    dsp54_bridge_rf_produce_window(
        rf, arfcn, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    CHECK(cobba_rf_fifo_count(&cobba_owner) == 32u);
    while (cobba_rf_fifo_count(&cobba_owner) > 0u && guard++ < 128u) {
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
        int16_t w = (int16_t)cobba_rf_sample(&cobba_owner2, arfcn);
        int a = w < 0 ? -w : w;
        if (a > peak)
            peak = a;
        tag = rf->handset.last_sample_src_burst;
    }
    *tag_out = tag;
    *peak_out = peak;
}

/* Live projection probes: production projects these predicates from the
 * owning tick-services radio port, so the contract checks project from the
 * attached live rf the same way (a detached NULL port keeps reading
 * false), rather than reaching the shared static directly. */
static int searchdwell_profile_live(Dsp54BridgeCtx *c)
{
    const CobbaRfState *rf = (c != NULL) ? c->tick_svc.radio.rf : NULL;
    return rf != NULL &&
        ctsi_rx_search_dwell_profile_active(rf->bts_locked,
                                            rf->handset.synth_arfcn);
}

static int searchdwell_audible_live(Dsp54BridgeCtx *c, uint16_t channel)
{
    const CobbaRfState *rf = (c != NULL) ? c->tick_svc.radio.rf : NULL;
    return rf != NULL &&
        ctsi_rx_search_audible_dwell_active(channel, rf->bts.cfg.arfcn,
                                            &rf->radio,
                                            rf->observer.noise_dbm);
}

static int searchdwell_verify_live(Dsp54BridgeCtx *c)
{
    const CobbaRfState *rf = (c != NULL) ? c->tick_svc.radio.rf : NULL;
    return rf != NULL &&
        ctsi_rx_search_verify_dwell_active(rf->handset.synth_arfcn);
}

static void test_search_dwell_serves_cell_tone(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;
    char *saved_cosim = NULL, *saved_cobba = NULL, *saved_cells = NULL;
    const char *v;

    v = getenv("DSP54_COSIM"); if (v) saved_cosim = strdup(v);
    v = getenv("DSP54_COBBA"); if (v) saved_cobba = strdup(v);
    v = getenv("DSP54_RF_CELLS"); if (v) saved_cells = strdup(v);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);

    /* Reproduce the production search choreography on NSK (5130): one
     * P04=0032 publication, then per-channel pa31/32 tunes + P03
     * open/FIFO-read/close with no per-dwell P04 rewrite. The close
     * consumes the timing latch, exactly as on hardware. */
    machine_init(&mach, &model_5130);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    /* BTS camps on 1 while the search scans 600: the production
     * off-channel condition, where the timed path serves exact zeros. */
    searchdwell_attach_rf(c, 1u);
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
    searchdwell_clock_peak(c, 600u, &tag, &peak);
    CHECK(tag == 'P');
    CHECK(peak > 1000);
    CHECK(searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);

    /* Locked receivers keep the timed path even with a consumed latch. */
    searchdwell_rf.bts_locked = 1;
    c54x_port_write(c, 0x03u, 0x0105u);
    searchdwell_clock_peak(c, 600u, &tag, &peak);
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    searchdwell_rf.bts_locked = 0;
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Legacy models keep the timed path under the same latch state. */
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 1u);
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(c->port4_latch == 0u);
    c54x_port_write(c, 0x31u, 0x2727u);
    c54x_port_write(c, 0x32u, 0x0030u);
    c54x_port_write(c, 0x03u, 0x0105u);
    searchdwell_clock_peak(c, 1u, &tag, &peak);
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Unprogrammed synthesizer: pre-tune blocks keep the timed path. */
    machine_init(&mach, &model_5130);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 1u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 0xFFFFu);
    c54x_port_write(c, 0x04u, 0x0032u);
    c54x_port_write(c, 0x03u, 0x0105u);
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x03u, 0x0105u);
    searchdwell_clock_peak(c, 600u, &tag, &peak);
    CHECK(tag != 'P');
    CHECK(!searchdwell_profile_live(c));
    c54x_port_write(c, 0x03u, 0x0104u);
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    if (saved_cosim) { setenv("DSP54_COSIM", saved_cosim, 1); free(saved_cosim); }
    else unsetenv("DSP54_COSIM");
    if (saved_cobba) { setenv("DSP54_COBBA", saved_cobba, 1); free(saved_cobba); }
    else unsetenv("DSP54_COBBA");
    if (saved_cells) { setenv("DSP54_RF_CELLS", saved_cells, 1); free(saved_cells); }
    else unsetenv("DSP54_RF_CELLS");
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
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;
    uint64_t emit0;
    uint32_t fn0;
    char *saved_cosim = NULL, *saved_cobba = NULL, *saved_cells = NULL;
    const char *v;

    v = getenv("DSP54_COSIM"); if (v) saved_cosim = strdup(v);
    v = getenv("DSP54_COBBA"); if (v) saved_cobba = strdup(v);
    v = getenv("DSP54_RF_CELLS"); if (v) saved_cells = strdup(v);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);

    machine_init(&mach, &model_5130);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 1u);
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
        searchdwell_clock_peak(c, 600u, &tag, &peak);
        CHECK(tag == 'P');
        CHECK(peak > 1000);
    }
    CHECK(searchdwell_rf.bts_emit_qs == emit0 + 200u * 32u);
    CHECK(searchdwell_rf.radio.fn > fn0);
    c54x_port_write(c, 0x03u, 0x0104u);
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Controls: models outside the NSK/NSB gate never enter the dwell arm
     * under the same latch choreography, so their timed path is untouched. */
    {
        static const ModelProfile *const control_models[] = {
            &model_3210, &model_5110, &model_6150, &model_7110,
        };
        for (unsigned mi = 0; mi < 4u; mi++) {
            machine_init(&mach, control_models[mi]);
            m = &mach.mad2;
            c = (Dsp54BridgeCtx *)m->dsp_backend;
            dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
            mad2_dsp_c54x_ensure_init(m);
            CHECK(c != NULL && c->dsp != NULL);
            if (!c || !c->dsp)
                return;
            c->tick_svc = machine_dsp_tick_services(&mach);
            searchdwell_attach_rf(c, 1u);
            c54x_port_write(c, 0x04u, 0x0032u);
            c54x_port_write(c, 0x03u, 0x0105u);
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            searchdwell_clock_peak(c, 1u, &tag, &peak);
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            c->tick_svc.radio.rf = NULL;
            mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
        }
    }

    if (saved_cosim) { setenv("DSP54_COSIM", saved_cosim, 1); free(saved_cosim); }
    else unsetenv("DSP54_COSIM");
    if (saved_cobba) { setenv("DSP54_COBBA", saved_cobba, 1); free(saved_cobba); }
    else unsetenv("DSP54_COBBA");
    if (saved_cells) { setenv("DSP54_RF_CELLS", saved_cells, 1); free(saved_cells); }
    else unsetenv("DSP54_RF_CELLS");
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
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;
    char *saved_cosim = NULL, *saved_cobba = NULL, *saved_cells = NULL;
    const char *v;

    v = getenv("DSP54_COSIM"); if (v) saved_cosim = strdup(v);
    v = getenv("DSP54_COBBA"); if (v) saved_cobba = strdup(v);
    v = getenv("DSP54_RF_CELLS"); if (v) saved_cells = strdup(v);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);

    /* NSK (5130) verify choreography, production-shaped: the BTS camps on
     * the nominated 600 while the search power-sweeps it (tone), walks on
     * to 512 (tone), then jumps back out of sequence to 600 (the observed
     * ...885,600,512... revisit). The revisit must serve timed live-air
     * burst context; first-visit power dwells keep the tone. */
    machine_init(&mach, &model_5130);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 600u);
    /* The shared attach's install is rejected by normalize (valid bit
     * clear with nonzero AGCH fields), leaving bts.cfg at 0; the
     * serving-cell tests camp the fixture BTS on 600 explicitly. */
    searchdwell_rf.bts.cfg.arfcn = 600u;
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
    searchdwell_clock_peak(c, 600u, &tag, &peak);
    CHECK(tag == 'P');
    CHECK(peak > 1000);
    c54x_port_write(c, 0x03u, 0x0104u);
    /* Walk on to 512: still a first visit, still tone. */
    c54x_port_write(c, 0x31u, 0x333Fu);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(searchdwell_rf.handset.synth_arfcn == 512u);
    c54x_port_write(c, 0x03u, 0x0105u);
    searchdwell_clock_peak(c, 512u, &tag, &peak);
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
        CobbaRfState *rf = c->tick_svc.radio.rf;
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
        for (unsigned k = 0u; k < 200u; k++) {
            unsigned guard = 0u;
            dsp54_bridge_rf_produce_window(
                rf, 600u, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
            CHECK(cobba_rf_fifo_count(&cobba_owner) == 32u);
            while (cobba_rf_fifo_count(&cobba_owner) > 0u && guard++ < 128u) {
                CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
                int16_t w = (int16_t)cobba_rf_sample(&cobba_owner2, 600u);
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
    searchdwell_clock_peak(c, 512u, &tag, &peak);
    CHECK(tag != 'P');
    c54x_port_write(c, 0x03u, 0x0104u);
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Controls: models outside the NSK/NSB gate never enter the dwell arm,
     * even across repeated dwells, so their timed path is untouched. */
    {
        static const ModelProfile *const control_models[] = {
            &model_3210, &model_5110, &model_6150, &model_7110,
        };
        for (unsigned mi = 0; mi < 4u; mi++) {
            machine_init(&mach, control_models[mi]);
            m = &mach.mad2;
            c = (Dsp54BridgeCtx *)m->dsp_backend;
            dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
            mad2_dsp_c54x_ensure_init(m);
            CHECK(c != NULL && c->dsp != NULL);
            if (!c || !c->dsp)
                return;
            c->tick_svc = machine_dsp_tick_services(&mach);
            searchdwell_attach_rf(c, 1u);
            c54x_port_write(c, 0x04u, 0x0032u);
            c54x_port_write(c, 0x03u, 0x0105u);
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_verify_live(c));
            searchdwell_clock_peak(c, 1u, &tag, &peak);
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_verify_live(c));
            searchdwell_clock_peak(c, 1u, &tag, &peak);
            CHECK(tag != 'P');
            c54x_port_write(c, 0x03u, 0x0104u);
            c->tick_svc.radio.rf = NULL;
            mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
        }
    }

    if (saved_cosim) { setenv("DSP54_COSIM", saved_cosim, 1); free(saved_cosim); }
    else unsetenv("DSP54_COSIM");
    if (saved_cobba) { setenv("DSP54_COBBA", saved_cobba, 1); free(saved_cobba); }
    else unsetenv("DSP54_COBBA");
    if (saved_cells) { setenv("DSP54_RF_CELLS", saved_cells, 1); free(saved_cells); }
    else unsetenv("DSP54_RF_CELLS");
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
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    char tag = '-';
    int peak = 0;
    char *saved_cosim = NULL, *saved_cobba = NULL, *saved_cells = NULL;
    const char *v;

    v = getenv("DSP54_COSIM"); if (v) saved_cosim = strdup(v);
    v = getenv("DSP54_COBBA"); if (v) saved_cobba = strdup(v);
    v = getenv("DSP54_RF_CELLS"); if (v) saved_cells = strdup(v);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);

    /* BTS camps on the nominated 600 (production post-nomination shape). */
    machine_init(&mach, &model_5130);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 600u);
    /* Same rejected-install fixture as above: camp the BTS on 600. */
    searchdwell_rf.bts.cfg.arfcn = 600u;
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
    CHECK(c->tick_svc.radio.rf->handset.synth_arfcn == 885u);
    CHECK(c->search_dwell_hist_n == 374u);
    /* Hunt: retune the nominated cell, P03 open, P04 never published. */
    {
        unsigned nn = 6079u + 600u;
        uint16_t lo = (uint16_t)(((nn >> 6) << 7) | (nn & 63u));
        c54x_port_write(c, 0x31u, lo);
        c54x_port_write(c, 0x32u, 0x0030u);
    }
    CHECK(c->tick_svc.radio.rf->handset.synth_arfcn == 600u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(searchdwell_profile_live(c));
    CHECK(!searchdwell_verify_live(c));
    CHECK(searchdwell_audible_live(c, 600u));
    CHECK(!searchdwell_audible_live(c, 512u));
    /* Impersistent head: the first blocks still serve tone. */
    searchdwell_clock_peak(c, 600u, &tag, &peak);
    CHECK(tag == 'P');
    {
        CobbaRfState *rf = c->tick_svc.radio.rf;
        unsigned n = 0u;
        int saw_p = 0;
        uint32_t fn_lo = 0xFFFFFFFFu, fn_hi = 0u;
        /* Drain past the persistence bound; the census below must cross
         * a frame boundary (200 blocks = 6400 qs > one 5000-qs frame),
         * proving live air rather than frozen tone. */
        for (unsigned k = 0u; k < 80u; k++) {
            unsigned guard = 0u;
            dsp54_bridge_rf_produce_window(
                rf, 600u, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
            CHECK(cobba_rf_fifo_count(&cobba_owner) == 32u);
            while (cobba_rf_fifo_count(&cobba_owner) > 0u && guard++ < 128u)
                (void)cobba_rf_sample(&cobba_owner, 600u);
        }
        peak = 0;
        for (unsigned k = 0u; k < 200u; k++) {
            unsigned guard = 0u;
            dsp54_bridge_rf_produce_window(
                rf, 600u, 0u, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE);
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
            CHECK(cobba_rf_fifo_count(&cobba_owner2) == 32u);
            while (cobba_rf_fifo_count(&cobba_owner2) > 0u && guard++ < 128u) {
                CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(rf);
                int16_t w = (int16_t)cobba_rf_sample(&cobba_owner3, 600u);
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
    c->tick_svc.radio.rf = NULL;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Controls: models outside the NSK/NSB gate never enter the serving
     * arm under identical gates. */
    {
        static const ModelProfile *const control_models[] = {
            &model_3210, &model_5110, &model_6150, &model_7110,
        };
        for (unsigned mi = 0; mi < 4u; mi++) {
            machine_init(&mach, control_models[mi]);
            m = &mach.mad2;
            c = (Dsp54BridgeCtx *)m->dsp_backend;
            dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
            mad2_dsp_c54x_ensure_init(m);
            CHECK(c != NULL && c->dsp != NULL);
            if (!c || !c->dsp)
                return;
            c->tick_svc = machine_dsp_tick_services(&mach);
            searchdwell_attach_rf(c, 600u);
            c54x_port_write(c, 0x03u, 0x0105u);
            CHECK(!searchdwell_profile_live(c));
            CHECK(!searchdwell_audible_live(c, 600u));
            c54x_port_write(c, 0x03u, 0x0104u);
            c->tick_svc.radio.rf = NULL;
            mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
        }
    }

    if (saved_cosim) { setenv("DSP54_COSIM", saved_cosim, 1); free(saved_cosim); }
    else unsetenv("DSP54_COSIM");
    if (saved_cobba) { setenv("DSP54_COBBA", saved_cobba, 1); free(saved_cobba); }
    else unsetenv("DSP54_COBBA");
    if (saved_cells) { setenv("DSP54_RF_CELLS", saved_cells, 1); free(saved_cells); }
    else unsetenv("DSP54_RF_CELLS");
}

/* Audible lab-cell default follows the installed BTS carrier. The machine
 * install moves the cell AND the assignment to the profile carrier (600 on
 * the NSK/NSB single-band labs), but the level table kept the legacy
 * {1:-60} default: tune-600 sat at the noise floor, the scan peaked
 * elsewhere, no SCH commit followed the verify, op83 stayed 0000-prefixed
 * and no RACH ever emitted. Pre-fix this fails on the 5130 carrier CHECK;
 * post-fix the four single-band labs hear their own carrier while every
 * legacy-carrier control stays exactly {1:-60} and an explicit
 * DSP54_RF_CELLS list still wins outright. */
static void test_lab_carrier_audible_cells_default(void)
{
    Dct3Machine mach;
    char *saved_cells = NULL;
    const char *v;
    static const ModelProfile *const camp_models[] = {
        &model_5130, &model_6130, &model_5190, &model_6190,
    };
    static const ModelProfile *const control_models[] = {
        &model_3210, &model_5110, &model_6150, &model_7110,
    };
    unsigned i;

    v = getenv("DSP54_RF_CELLS"); if (v) saved_cells = strdup(v);
    unsetenv("DSP54_RF_CELLS");
    for (i = 0u; i < 4u; i++) {
        machine_init(&mach, camp_models[i]);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&mach.cobba_rf);
        CHECK(cobba_rf_enabled(&cobba_owner));
        CHECK(mach.cobba_rf.radio.ncells == 1);
        CHECK(mach.cobba_rf.radio.cell_arfcn[0] == 600u);
        CHECK(mach.cobba_rf.radio.cell_dbm[0] == -60);
    }
    for (i = 0u; i < 4u; i++) {
        machine_init(&mach, control_models[i]);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&mach.cobba_rf);
        CHECK(cobba_rf_enabled(&cobba_owner2));
        CHECK(mach.cobba_rf.radio.ncells == 1);
        CHECK(mach.cobba_rf.radio.cell_arfcn[0] == 1u);
        CHECK(mach.cobba_rf.radio.cell_dbm[0] == -60);
    }
    /* Explicit list wins: the carrier default must not shadow it. */
    setenv("DSP54_RF_CELLS", "42:-65", 1);
    machine_init(&mach, &model_5130);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&mach.cobba_rf);
    CHECK(cobba_rf_enabled(&cobba_owner3));
    CHECK(mach.cobba_rf.radio.ncells == 1);
    CHECK(mach.cobba_rf.radio.cell_arfcn[0] == 42u);
    CHECK(mach.cobba_rf.radio.cell_dbm[0] == -65);

    if (saved_cells) { setenv("DSP54_RF_CELLS", saved_cells, 1); free(saved_cells); }
    else unsetenv("DSP54_RF_CELLS");
}

/* Explicitly admitted diagnostic samples use the real P27 port dispatcher
 * while the radio and RX stream remain off.  This is a diagnostic queue
 * contract only: no DSP-private RAM value selects or supplies the words. */
static void test_diagnostic_p27_window_radio_off(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c = NULL;
    CobbaRfOwner owner;
    CobbaRfDiagnosticWindow window;
    int16_t words[32];
    char *old_rfmodel = getenv("DSP54_RFMODEL")
        ? strdup(getenv("DSP54_RFMODEL")) : NULL;
    unsigned i;
    unsigned fifo_head_before_reset;
    uint32_t fifo_generation_before_reset;
    uint16_t offpath_before, offpath_after;
    int radio_on_before, rx_enabled_before;
    uint16_t p03_before;

    setenv("DSP54_RFMODEL", "0", 1);
    machine_init(&mach, &model_3310);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto cleanup;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        goto cleanup;
    c->tick_svc = machine_dsp_tick_services(&mach);
    owner = cobba_rf_owner_from_state(&mach.cobba_rf);

    /* Establish the ordinary radio-off/stream-closed state through the
     * external port, then preserve that exact state around diagnostic reads. */
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(!mach.cobba_rf.radio.on);
    CHECK(!mach.cobba_rf.handset.rx_enabled);
    CHECK((c->port3_latch & 1u) == 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    offpath_before = c54x_port_read(c, 0x27u);
    radio_on_before = mach.cobba_rf.radio.on;
    rx_enabled_before = mach.cobba_rf.handset.rx_enabled;
    p03_before = c->port3_latch;

    for (i = 0u; i < 32u; ++i)
        words[i] = (int16_t)(0x3100u + i * 17u);
    memset(&window, 0, sizeof window);
    window.words = words;
    window.count = 32u;
    window.provider_id = 0xD1u;
    window.window_id = 0xA7u;
    window.first_word = 0x40u;
    window.source_arfcn = 586u;
    window.burst = 'D';
    CHECK(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
          COBBA_RF_WINDOW_OK);
    CHECK(cobba_rf_diagnostic_window_pending(&owner));
    CHECK(mach.cobba_rf.radio.on == radio_on_before);
    CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    CHECK(c->port3_latch == p03_before);

    /* Consume a prefix, use the DSP-only warm-reset API, then prove the
     * peripheral-owned diagnostic FIFO survives the core reset and remains
     * readable through P27. */
    for (i = 0u; i < 5u; ++i) {
        CHECK(c54x_port_read(c, 0x27u) == (uint16_t)words[i]);
        CHECK(mach.cobba_rf.radio.on == radio_on_before);
        CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
        CHECK(c->port3_latch == p03_before);
    }
    CHECK(cobba_rf_fifo_count(&owner) == 27u);
    fifo_head_before_reset = mach.cobba_rf.handset.fifo_head;
    fifo_generation_before_reset =
        mach.cobba_rf.handset.fifo_block_generation;
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
              fifo_head_before_reset] == window.provider_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_window[
              fifo_head_before_reset] == window.window_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_offset[
              fifo_head_before_reset] == window.first_word + 5u);
    CHECK(mach.cobba_rf.handset.fifo_src_arfcn[
              fifo_head_before_reset] == window.source_arfcn);
    CHECK(mach.cobba_rf.handset.fifo_src_lane[
              fifo_head_before_reset] == 'Q');
    Dsp54 *const core_before_reset = c->dsp;
    dsp54_warm_reset(core_before_reset, 0xFF80u);
    CHECK(c->dsp == core_before_reset);
    CHECK(cobba_rf_fifo_count(&owner) == 27u);
    CHECK(mach.cobba_rf.handset.fifo_head == fifo_head_before_reset);
    CHECK(mach.cobba_rf.handset.fifo_block_generation ==
          fifo_generation_before_reset);
    CHECK(cobba_rf_diagnostic_window_pending(&owner));
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
              fifo_head_before_reset] == window.provider_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_window[
              fifo_head_before_reset] == window.window_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_offset[
              fifo_head_before_reset] == window.first_word + 5u);
    CHECK(mach.cobba_rf.handset.fifo_src_arfcn[
              fifo_head_before_reset] == window.source_arfcn);
    CHECK(mach.cobba_rf.handset.fifo_src_lane[
              fifo_head_before_reset] == 'Q');
    CHECK(!mach.cobba_rf.radio.on);
    CHECK(!mach.cobba_rf.handset.rx_enabled);
    CHECK(c->port3_latch == p03_before);

    for (i = 5u; i < 32u; ++i) {
        CHECK(c54x_port_read(c, 0x27u) == (uint16_t)words[i]);
        CHECK(mach.cobba_rf.radio.on == radio_on_before);
        CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    }
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(!cobba_rf_diagnostic_window_pending(&owner));
    offpath_after = c54x_port_read(c, 0x27u);
    CHECK(offpath_after == offpath_before);
    CHECK(mach.cobba_rf.radio.on == radio_on_before);
    CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    CHECK(c->port3_latch == p03_before);

cleanup:
    if (c)
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    if (old_rfmodel) {
        setenv("DSP54_RFMODEL", old_rfmodel, 1);
        free(old_rfmodel);
    } else {
        unsetenv("DSP54_RFMODEL");
    }
}

#include "test_dsp54_bridge_contracts_pa09_physical.h"
#include "test_dsp54_bridge_contracts_pa09_cadence.h"
#include "test_dsp54_bridge_contracts_pa09_contracts.h"
static void test_native_tx_timing_clock_providers(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dsp54BridgeCtx c;
    CobbaRfTxTiming timing;
    const uint64_t now = 359200000u;

    memset(&c, 0, sizeof c);
    dsp54_bridge_activate_ctx(&c);
    c.slottimer_scale = 12;
    c.counter.valid = 1;
    c.counter.frame_anchored = 1;
    c.counter.period = 5000u;
    c.counter.count = 3809u;
    c.counter.tick_cycle = now - 24000u - ((now - 24000u) % 12u);

    memset(&timing, 0, sizeof timing);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(&c, now, 0u, &timing) == 1);
    CHECK(timing.unified_valid && timing.phase_valid);
    CHECK(timing.frame_period_cycles == 60000u);
    CHECK(timing.now_cycle == now);

    /* A valid RF P0E/P0D/P0F transaction exposes both physical edges.  This
     * pins the audited counter state: current=4292 at now=117180337,
     * wrap=117188832 and compare=117187500. */
    {
        const uint64_t rf_now = 117180337u;
        const uint64_t rf_anchor = 117128832u;
        uint32_t rf_epoch;
        uint64_t stable_anchor;
        uint64_t rf_timing_generation;
        c.counter.valid = 0u;
        c.counter.frame_anchored = 0;
        dsp54_bridge_rf_counter_init(&c.rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(&c.rf_frame_counter, 4999u,
                                                 rf_anchor) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(&c.rf_frame_counter, 0u,
                                                  rf_anchor) ==
              DSP54_RF_COUNTER_OK);
        dsp54_bridge_rf_counter_write_compare(&c.rf_frame_counter, 4889u);
        c.rf_frame_counter.compare_armed = 1u;
        memset(&timing, 0, sizeof timing);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(
                  &c, rf_now, 0u, &timing) == 1);
        CHECK(timing.frame_wrap_cycle == 117188832u);
        CHECK(timing.compare_edge_cycle == 117187500u);
        CHECK(timing.frame_next == timing.compare_edge_cycle);
        CHECK(timing.compare_value == 4889u && timing.compare_valid &&
              timing.compare_armed);
        CHECK(timing.frame_period_cycles == 60000u);
        /* ATD1: next-due bound is the earlier TX edge, lowered by a
         * pending PA09 compare. */
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117187500u);
        c.pa09_compare.pending = 1u;
        c.pa09_compare.deadline_rtc_mono = 117185000u;
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117185000u);
        c.pa09_compare.pending = 0u;
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117187500u);
        /* ATD3g: an armed slottimer deadline and a pending timed-output
         * deadline each lower the published bound; clearing them
         * restores the TX bound. */
        c.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
        c.selected_image_protocol_valid = 1u;
        c.slottimer_deadline = 117186000u;
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117186000u);
        c.timed_output.pending = 1u;
        c.timed_output.deadline_valid = 1u;
        c.timed_output.deadline_rtc_mono = 117184000u;
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117184000u);
        c.timed_output.pending = 0u;
        c.timed_output.deadline_valid = 0u;
        c.slottimer_deadline = 0u;
        CHECK(mad2_dsp_c54x_test_next_due_mono(&c, rf_now, 0u) ==
              117187500u);
        rf_epoch = c.rf_frame_counter.counter.epoch_generation;
        stable_anchor = timing.anchor_generation;
        rf_timing_generation = timing.timing_generation;
        CHECK(rf_epoch != 0u && stable_anchor != 0u &&
              rf_timing_generation != 0u);

        /* A P0D rewrite sampled at the current RF phase retains the epoch,
         * so queued coded work remains valid across routine re-arming. */
        CHECK(dsp54_bridge_rf_counter_write_load(&c.rf_frame_counter, 4292u,
                                                 rf_now) ==
              DSP54_RF_COUNTER_OK);
        CHECK(c.rf_frame_counter.counter.epoch_generation == rf_epoch);
        memset(&timing, 0, sizeof timing);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(
                  &c, rf_now, 0u, &timing) == 1);
        CHECK(timing.anchor_generation == stable_anchor &&
              timing.timing_generation != rf_timing_generation &&
              timing.compare_edge_cycle == 117187500u);

        /* A discontinuous P0D rephase retires the shared anchor while a
         * routine same-phase reload above only advanced timing generation. */
        CHECK(dsp54_bridge_rf_counter_write_load(&c.rf_frame_counter, 100u,
                                                 rf_now) ==
              DSP54_RF_COUNTER_OK);
        memset(&timing, 0, sizeof timing);
        CHECK(mad2_dsp_c54x_test_native_tx_timing(
                  &c, rf_now, 0u, &timing) == 1);
        CHECK(timing.anchor_generation != stable_anchor);
    }

    /* A programmed RF counter with an invalid/unarmed P0F compare cannot
     * fall back to CTSI or any reference clock. */
    c.rf_frame_counter.compare_valid = 0u;
    memset(&timing, 0, sizeof timing);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(&c, 117180337u, 0u,
                                              &timing) == 0);
    c.rf_frame_counter.compare_valid = 1u;
    c.rf_frame_counter.compare_armed = 1u;

    /* A valid RF P0E/P0D transaction takes precedence when it is newer. */
    c.counter.valid = 1u;
    c.counter.frame_anchored = 1;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 117100000u;
    c.counter.count = 100u;
    memset(&timing, 0, sizeof timing);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(&c, 117180337u, 0u,
                                              &timing) == 1);
    CHECK(timing.frame_period_cycles == 60000u);

    /* Equal provider anchors are ambiguous and fail closed. */
    c.counter.tick_cycle = c.rf_frame_counter.counter.anchor_tick * 12u;
    memset(&timing, 0, sizeof timing);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(&c, now, 0u, &timing) == 0);

    /* Reset retires the CTSI provider; no environment bit can resurrect it. */
    c.rf_frame_counter.counter.valid = 0u;
    c.counter.valid = 1;
    c.counter.frame_anchored = 1;
    ctsi_epoch_reset();
    memset(&timing, 0, sizeof timing);
    CHECK(mad2_dsp_c54x_test_native_tx_timing(&c, now, 0u, &timing) == 0);

    dsp54_bridge_activate_ctx(NULL);
    g_hot_env = saved_env;
}

static void test_coded_xcch_two_phase(void)
{
    Dsp54CodedXcchTxState producer = {0};
    const Dsp54CodedXcchTxStamp stamp = {
        117180337u, 9765028u, 1953u, 60u, 32u, 1u, 1u
    };
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS];
    uint32_t generation = 0u;
    dsp54_coded_xcch_tx_enable(&producer);
    for (unsigned i = 0u; i < DSP54_CODED_XCCH_TX_WORDS; ++i)
        CHECK(dsp54_coded_xcch_tx_data_write_stamped(
                  &producer, (uint16_t)(0x0456u - i), 0u, &stamp) ==
              (i == 0u ? DSP54_CODED_XCCH_TX_STARTED :
               i + 1u == DSP54_CODED_XCCH_TX_WORDS
                   ? DSP54_CODED_XCCH_TX_READY
                   : DSP54_CODED_XCCH_TX_WORD));
    CHECK(dsp54_coded_xcch_tx_peek_lanes(
              &producer, lanes, &generation) ==
          DSP54_CODED_XCCH_TX_CONSUMED);
    CHECK(generation == producer.generation && producer.ready);
    CHECK(producer.stamp.valid && producer.stamp.local_qs == stamp.local_qs &&
          producer.stamp.air_origin_qs == stamp.air_origin_qs);
    CHECK(dsp54_coded_xcch_tx_peek_lanes(
              &producer, lanes, &generation) ==
          DSP54_CODED_XCCH_TX_CONSUMED);
    CHECK(dsp54_coded_xcch_tx_commit_lanes(&producer) ==
          DSP54_CODED_XCCH_TX_CONSUMED);
    CHECK(dsp54_coded_xcch_tx_peek_lanes(
              &producer, lanes, &generation) ==
          DSP54_CODED_XCCH_TX_WAITING);

    /* The compatibility write wrapper carries no provenance and must remain
     * fail-closed for a later normal publication. */
    for (unsigned i = 0u; i < DSP54_CODED_XCCH_TX_WORDS; ++i)
        CHECK(dsp54_coded_xcch_tx_data_write(
                  &producer, (uint16_t)(0x0456u - i), 0u) ==
              (i == 0u ? DSP54_CODED_XCCH_TX_STARTED :
               i + 1u == DSP54_CODED_XCCH_TX_WORDS
                   ? DSP54_CODED_XCCH_TX_READY
                   : DSP54_CODED_XCCH_TX_WORD));
    CHECK(!producer.stamp.valid);
    CHECK(dsp54_coded_xcch_tx_commit_lanes(&producer) ==
          DSP54_CODED_XCCH_TX_CONSUMED);
}


#if C54X_DIAGNOSTIC_BUILD
static void diag_tx_ram_oracle_count_target_store(void *opaque, uint16_t address,
                                                  uint16_t old_value,
                                                  uint16_t new_value)
{
    unsigned *count = (unsigned *)opaque;
    (void)old_value;
    (void)new_value;
    if (address >= DSP54_CODED_XCCH_TX_LAST_ADDR &&
        address <= DSP54_CODED_XCCH_TX_FIRST_ADDR)
        ++*count;
}

/* The diagnostic sidecar is an owned allocation, not snapshot state. Exercise
 * the actual image bind and backend lifecycle in fork-isolated host policy. */
static void diag_tx_ram_oracle_guest_store_pair(
    Dsp54BridgeCtx *c, int enabled, unsigned *target_callback_count)
{
    *target_callback_count = 0u;
    /* Seed AR3 with a genuine guest STM, then execute the canonical
     * ROM6 7FF0/7FF1 STH/STL pair. Both stores cross the installed core
     * interest bitmap and production callback; no helper bypass. */
    static const uint8_t ar3_store[] = { 0x77u, 0x13u, 0x04u, 0x56u };
    Dsp54Status store_status;
    if (!enabled) {
        /* Replacing only the callback leaves the lifecycle-installed
         * admission bitmap intact, so exclusion is observable. */
        dsp54_set_data_write_cb(c->dsp,
            diag_tx_ram_oracle_count_target_store, target_callback_count);
    }
    dsp54_load_block(c->dsp, 0x3000u, ar3_store, sizeof ar3_store);
    dsp54_set_pc(c->dsp, 0x3000u);
    CHECK(dsp54_step(c->dsp, 1) == 1);
    dsp54_set_pc(c->dsp, 0x7FF0u);
    CHECK(dsp54_step(c->dsp, 1) == 1);
    if (enabled && c->sem.rf_runtime) {
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.collecting);
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.word_count == 1u);
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.next_address ==
              DSP54_CODED_XCCH_TX_FIRST_ADDR - 1u);
    }
    CHECK(dsp54_step(c->dsp, 1) == 1);
    dsp54_status(c->dsp, &store_status);
    CHECK(store_status.pc == 0x7FF2u);
    if (enabled && c->sem.rf_runtime) {
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.word_count == 2u);
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.next_address ==
              DSP54_CODED_XCCH_TX_FIRST_ADDR - 2u);
    } else {
        CHECK(*target_callback_count == 0u);
        CHECK(c->sem.rf_runtime == NULL);
    }
}

static int diag_tx_ram_oracle_options_case(int case_id)
{
    Dsp54TxRamOracleOptions options;

    setenv("DSP54_PRIVATE_MUTATION", "1", 1);
    setenv("DSP54_ROM6_TX_RAM_ORACLE", "1", 1);
    unsetenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK");
    if (case_id == 1)
        setenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK", "0", 1);
    else if (case_id == 2)
        setenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK", "1", 1);
    else if (case_id == 3)
        setenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK", "01", 1);
    else if (case_id == 4) {
        unsetenv("DSP54_ROM6_TX_RAM_ORACLE");
        unsetenv("DSP54_PRIVATE_MUTATION");
        setenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK", "1", 1);
    }

    options = dsp54_tx_ram_oracle_options();
    switch (case_id) {
    case 0:
    case 1:
        return options.enabled == 1 &&
               options.clock_source == DSP54_TX_RAM_ORACLE_CLOCK_LOCAL;
    case 2:
        return options.enabled == 1 &&
               options.clock_source ==
                   DSP54_TX_RAM_ORACLE_CLOCK_BTS_REFERENCE;
    case 3:
        return options.enabled == 0;
    case 4:
        return options.enabled == 0 &&
               options.clock_source ==
                   DSP54_TX_RAM_ORACLE_CLOCK_BTS_REFERENCE;
    }
    return 0;
}

static void diag_tx_ram_oracle_options_child(int case_id)
{
    _exit(diag_tx_ram_oracle_options_case(case_id)
              ? EXIT_SUCCESS : EXIT_FAILURE);
}

static void test_diag_tx_ram_oracle_clock_options(void)
{
    for (int case_id = 0; case_id <= 4; ++case_id) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            char case_arg[16];
            snprintf(case_arg, sizeof case_arg, "%d", case_id);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--tx-oracle-options-child", case_arg, (char *)NULL);
            _exit(127);
        }
        if (pid > 0)
            CHECK(waitpid(pid, &status, 0) == pid && WIFEXITED(status) &&
                  WEXITSTATUS(status) == EXIT_SUCCESS);
    }
}

static void diag_tx_ram_oracle_lifecycle_child(int mode)
{
    Dct3Machine mach;
    Dct3Machine *other = NULL;
    Dsp54BridgeCtx *other_ctx = NULL;
    Dsp54BridgeCtx *c;
    DspHostServices services;
    uint8_t *snapshot = NULL;
    size_t size;
    void *saved_pointer = NULL;
    unsigned target_callback_count = 0u;
    int tx_enabled = mode == 1;
    int rx_enabled = mode == 2;
    int rx_refused = mode == 3;

    dsp54_test_use_local_snapshot_stage();
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_IMAGE", "firmware/dsp/rom6/program.be16", 1);
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    unsetenv("DSP54_ROM6_RX_CONJUGATE_AFTER");
    unsetenv("DSP54_ROM6_RX_CONJUGATE_UNTIL");
    if (tx_enabled) {
        setenv("DSP54_PRIVATE_MUTATION", "1", 1);
        setenv("DSP54_ROM6_TX_RAM_ORACLE", "1", 1);
    } else if (rx_enabled) {
        setenv("DSP54_PRIVATE_MUTATION", "1", 1);
        unsetenv("DSP54_ROM6_TX_RAM_ORACLE");
    } else {
        unsetenv("DSP54_PRIVATE_MUTATION");
        unsetenv("DSP54_ROM6_TX_RAM_ORACLE");
    }
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto done;
    CHECK(c->sem.rf_runtime == NULL);
    CHECK(offsetof(Dsp54Sem, rf_runtime) ==
          offsetof(Dsp54Sem, reserved_rach_dsp));
    CHECK(sizeof c->sem.rf_runtime ==
          sizeof c->sem.reserved_rach_dsp);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        goto done;
    /* The coded-xCCH producer is part of the normal C54x contract; its
     * transient runtime is present independently of diagnostic env flags. */
    CHECK(c->sem.rf_runtime != NULL);
    CHECK(c->sem.rf_runtime->tx_lane_base == 0x2A84u);
    if (rx_enabled || rx_refused) {
        uint64_t now = c->tick_svc.clock.rtc_mono;
        if (rx_refused) {
            CHECK(dsp54_diag_rx_conjugation_request(
                      &mach.mad2, now, now, 0u) ==
                  DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY);
            CHECK(c->sem.rf_runtime != NULL);
            goto done;
        }
        CHECK(dsp54_diag_rx_conjugation_request(
                  &mach.mad2, now + 1u, now, 0u) ==
              DSP54_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH);
        CHECK(dsp54_diag_rx_conjugation_request(
                  &mach.mad2, now, now + 1u, 0u) ==
              DSP54_RX_CONJUGATION_REQUEST_BEFORE_TARGET);
        CHECK(c->sem.rf_runtime != NULL);
        CHECK(dsp54_diag_rx_conjugation_request(
                  &mach.mad2, now, now, now + 100u) ==
              DSP54_RX_CONJUGATION_REQUEST_ENABLED);
        CHECK(dsp54_diag_rx_conjugation_request(
                  &mach.mad2, now, now, now + 100u) ==
              DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED);
    }
    if (rx_enabled && c->sem.rf_runtime) {
        CHECK(c->sem.rf_runtime->rx_conjugation.enabled != 0u);
        CHECK(c->sem.rf_runtime->rx_conjugation.after_master_cycle ==
              c->tick_svc.clock.rtc_mono);
        CHECK(c->sem.rf_runtime->rx_conjugation.until_master_cycle ==
              c->tick_svc.clock.rtc_mono + 100u);
        CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.enabled != 0u);
    }
    if (rx_enabled) {
        services = machine_dsp_services(&mach);
        size = mad2_dsp_c54x.snapshot_size(c);
        CHECK(size > 0u);
        snapshot = size ? (uint8_t *)malloc(size) : NULL;
        CHECK(snapshot != NULL);
        if (!snapshot)
            goto done;
        CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, size) == 0);
        CHECK(size >= 16u + sizeof *c);
        if (size >= 16u + sizeof *c) {
            memcpy(&saved_pointer,
                   snapshot + 16u + offsetof(Dsp54BridgeCtx, sem) +
                       offsetof(Dsp54Sem, rf_runtime),
                   sizeof saved_pointer);
            CHECK(saved_pointer == NULL);
        }
        CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
        CHECK(c->sem.rf_runtime == NULL);
        goto done;
    }
    /* A second default-off bind must not rewrite storage borrowed by the
     * first core. Exercise both stores while both instances are alive. */
    if (tx_enabled) {
        other = (Dct3Machine *)malloc(sizeof *other);
        CHECK(other != NULL);
        if (!other)
            goto done;
        unsetenv("DSP54_ROM6_TX_RAM_ORACLE");
        machine_init(other, &model_3310);
        other_ctx = (Dsp54BridgeCtx *)other->mad2.dsp_backend;
        CHECK(other_ctx != NULL);
        if (!other_ctx)
            goto done;
        mad2_dsp_c54x_ensure_init(&other->mad2);
        CHECK(other_ctx->dsp != NULL);
        CHECK(other_ctx->sem.rf_runtime != NULL);
        if (!other_ctx->dsp)
            goto done;
        diag_tx_ram_oracle_guest_store_pair(other_ctx, 1,
                                           &target_callback_count);
        setenv("DSP54_ROM6_TX_RAM_ORACLE", "1", 1);
        dsp54_bridge_activate_ctx(c);
    }
    if (!rx_enabled)
        diag_tx_ram_oracle_guest_store_pair(c, 1,
                                           &target_callback_count);
    if (other) {
        mad2_dsp_backend_destroy(&other->mad2, mad2_active_dsp(&other->mad2));
        free(other);
        other = NULL;
        other_ctx = NULL;
        dsp54_bridge_activate_ctx(c);
    }
    if (!c->sem.rf_runtime)
        goto done;

    CHECK(dsp54_coded_xcch_tx_data_write(
              &c->sem.rf_runtime->coded_xcch_tx.collector,
              0x0456u, 0u) == DSP54_CODED_XCCH_TX_STARTED);
    CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.collecting != 0u);
    /* Exercise the real host HOLD/release path, not backend-reset alone.
     * HOLD must retire staged words without disabling the configured probe. */
    mad2_write(&mach, 0u, 0x00020002u, 2, 0u);
    CHECK(c->sem.rf_runtime != NULL);
    if (!c->sem.rf_runtime)
        goto done;
    CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.enabled != 0u);
    CHECK(c->sem.rf_runtime->coded_xcch_tx.collector.word_count == 0u);
    CHECK(!c->sem.rf_runtime->coded_xcch_tx.collector.collecting);
    CHECK(!c->sem.rf_runtime->coded_xcch_tx.collector.ready);
    CHECK(!c->sem.rf_runtime->coded_xcch_tx.lanes_ready);
    mad2_write(&mach, 0u, 0x00020002u, 2, 1u);
    {
        uint8_t lanes[4][114];
        CHECK(dsp54_coded_xcch_tx_take_lanes(
                  &c->sem.rf_runtime->coded_xcch_tx.collector,
                  lanes, NULL) == DSP54_CODED_XCCH_TX_WAITING);
        CHECK(!c->sem.rf_runtime->coded_xcch_tx.lanes_ready);
    }
    /* Only fresh writes can begin the subsequent snapshot candidate. */
    CHECK(dsp54_coded_xcch_tx_data_write(
              &c->sem.rf_runtime->coded_xcch_tx.collector,
              0x0456u, 0u) == DSP54_CODED_XCCH_TX_STARTED);
    services = machine_dsp_services(&mach);
    size = mad2_dsp_c54x.snapshot_size(c);
    CHECK(size > 0u);
    snapshot = size ? (uint8_t *)malloc(size) : NULL;
    CHECK(snapshot != NULL);
    if (!snapshot)
        goto done;
    CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, size) == 0);
    CHECK(c->sem.rf_runtime != NULL);
    /* Existing D54SNAP envelope is magic8/version4/ctx_bytes4. Read only
     * the corresponding pointer slot of its copied context. */
    CHECK(size >= 16u + sizeof *c);
    if (size >= 16u + sizeof *c) {
        memcpy(&saved_pointer,
               snapshot + 16u + offsetof(Dsp54BridgeCtx, sem) +
                   offsetof(Dsp54Sem, rf_runtime),
               sizeof saved_pointer);
        CHECK(saved_pointer == NULL);
    }
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
    CHECK(c->sem.rf_runtime == NULL);
    /* The live sidecar must be freed before load; a second load must not
     * replay/free the old address or resurrect its diagnostic transaction. */
    CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
    CHECK(c->sem.rf_runtime == NULL);
    /* The restored core must borrow baseline storage, not the freed sidecar
     * bitmap. Its actual stores must therefore no longer reach this range. */
    diag_tx_ram_oracle_guest_store_pair(c, 0, &target_callback_count);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(&mach.mad2));
    CHECK(c->sem.rf_runtime == NULL);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->sem.rf_runtime != NULL);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(&mach.mad2));
    CHECK(c->sem.rf_runtime == NULL);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->sem.rf_runtime != NULL);
    /* Destroy now retires a newly allocated live sidecar, not only NULL. */
done:
    if (other) {
        if (other->mad2.dsp_backend)
            mad2_dsp_backend_destroy(&other->mad2,
                                      mad2_active_dsp(&other->mad2));
        free(other);
        dsp54_bridge_activate_ctx(c);
    }
    free(snapshot);
    if (mach.mad2.dsp_backend)
        mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    CHECK(mach.mad2.dsp_backend == NULL);
    _exit(failures ? EXIT_FAILURE : EXIT_SUCCESS);
}

static void test_diag_tx_ram_oracle_lifecycle(void)
{
    for (int mode = 0; mode <= 3; ++mode) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            char mode_arg[16];
            snprintf(mode_arg, sizeof mode_arg, "%d", mode);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--tx-oracle-lifecycle-child", mode_arg, (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}
#endif

typedef struct {
    uint64_t cycles[4];
    uint32_t rates[4];
    int16_t samples[4];
    unsigned n;
} CodecPcmRec;

typedef struct {
    uint32_t addrs[4];
    uint32_t values[4];
    unsigned n;
} InputReplayRec;

typedef struct {
    unsigned count;
    uint64_t last_rtc;
    uint64_t last_steps;
    int bad;
} ServiceRec;

/* F4b: the domain service must run exactly once per tick at the
 * admission point, in step order, in inline and threaded modes. */
static void test_domain_service(void *opaque, Dct3Machine *mach,
                                uint64_t rtc, uint64_t steps)
{
    ServiceRec *rec = opaque;
    (void)mach;
    if (rec->count && steps != rec->last_steps + 1u) rec->bad = 1;
    rec->last_rtc = rtc;
    rec->last_steps = steps;
    ++rec->count;
}

static void test_input_replay(void *opaque, uint32_t addr, int size,
                              uint32_t value)
{
    InputReplayRec *rec = opaque;
    (void)size;
    if (rec->n < 4u) {
        rec->addrs[rec->n] = addr;
        rec->values[rec->n] = value;
    }
    ++rec->n;
}

static void test_codec_pcm_consume(void *opaque, Dct3Machine *mach,
                                   uint64_t sample_cycle,
                                   uint32_t sample_rate_hz,
                                   int16_t sample)
{
    CodecPcmRec *rec = opaque;
    (void)mach;
    if (rec->n < 4u) {
        rec->cycles[rec->n] = sample_cycle;
        rec->rates[rec->n] = sample_rate_hz;
        rec->samples[rec->n] = sample;
    }
    ++rec->n;
}

/* T7a: repeated live ownership transfer. The request must not move
 * execution by itself; the next scheduler domain tick applies it at a
 * common boundary. Every scheduler call still advances dsp_steps once,
 * and the threaded frontier catches up exactly while threaded. */
static void test_domain_live_switch(void)
{
    Dct3Machine mach;
    Mad2 *m = NULL;
    uint32_t cycles = 0;
    ServiceRec *svcrec = NULL;
    int cycle;

    setenv("DSP54_COSIM", "1", 1);
    unsetenv("DSP54_EXEC");
    /* F2: deliberately delay the worker's first ticks (host time).
     * Guest-time admission below is judged on captured grant stamps,
     * so the delay must not change any outcome. */
    setenv("DSP54_THREAD_DELAY_US", "1500", 1);
    setenv("DSP54_THREAD_DELAY_TICKS", "6", 1);
    machine_init(&mach, &model_3310);
    m = &mach.mad2;
    m->mem = calloc(0x100000u, 1);
    m->mem_mask = 0xFFFFFu;
    CHECK(m->mem != NULL);
    CHECK(mach.dsp_composition == DSP_COMPOSITION_C54X);
    CHECK(!dsp_domain_threaded(&mach));
    CHECK(!dsp_domain_request_pending(&mach));
    CHECK(dsp_domain_frontier(&mach) == 0);
    {
        static ServiceRec svcrec_storage;
        svcrec = &svcrec_storage;
        memset(svcrec, 0, sizeof *svcrec);
        dsp_domain_set_service(&mach, test_domain_service, svcrec);
    }

    for (cycle = 0; cycle < 3; ++cycle) {
        int round;
        uint64_t before;

        for (round = 0; round < 2; ++round) {
            before = m->dsp_steps;
            cycles += 12000u;
            mad2_timers_tick(m, mad2_active_dsp(m), cycles);
            CHECK(m->dsp_steps == before + 1u);
            CHECK(!dsp_domain_threaded(&mach));
            CHECK(dsp_domain_frontier(&mach) == 0);
        }

        CHECK(dsp_domain_request_threaded(&mach, 1));
        CHECK(dsp_domain_request_pending(&mach));
        CHECK(!dsp_domain_threaded(&mach));
        before = m->dsp_steps;
        cycles += 12000u;
        mad2_timers_tick(m, mad2_active_dsp(m), cycles);
        CHECK(m->dsp_steps == before + 1u);
        CHECK(!dsp_domain_request_pending(&mach));
        CHECK(dsp_domain_threaded(&mach));
        CHECK(dsp_domain_frontier(&mach) == m->dsp_steps);
        /* Causal horizon covers the just-completed tick's stamp:
         * every event at or before it is queued and visible. */
        CHECK(dsp_domain_causal_horizon(&mach) == m->rtc_mono);

        if (cycle == 0) {
            /* T6: worker-side codec PCM stays queued until the main
             * thread drains it after a grant; delivery is ordered and
             * carries the emulated timestamp/rate. */
            CodecPcmRec rec;
            memset(&rec, 0, sizeof rec);
            dsp_domain_set_codec_pcm_consumer(&mach,
                                              test_codec_pcm_consume,
                                              &rec);
            CHECK(dsp_domain_publish_codec_pcm(&mach, 1001u, 8000u,
                                               111) == 1);
            CHECK(dsp_domain_publish_codec_pcm(&mach, 1002u, 8000u,
                                               -222) == 1);
            CHECK(dsp_domain_publish_codec_pcm(&mach, 1003u, 8000u,
                                               333) == 1);
            CHECK(rec.n == 0u);
            before = m->dsp_steps;
            cycles += 12000u;
            mad2_timers_tick(m, mad2_active_dsp(m), cycles);
            CHECK(m->dsp_steps == before + 1u);
            CHECK(rec.n == 3u);
            CHECK(rec.cycles[0] == 1001u && rec.rates[0] == 8000u &&
                  rec.samples[0] == 111);
            CHECK(rec.cycles[1] == 1002u && rec.rates[1] == 8000u &&
                  rec.samples[1] == -222);
            CHECK(rec.cycles[2] == 1003u && rec.rates[2] == 8000u &&
                  rec.samples[2] == 333);

            /* T5d-1: deferred doorbell inputs stay queued until the
             * worker applies them at the next tick start, in order. */
            {
                InputReplayRec inrec;
                memset(&inrec, 0, sizeof inrec);
                dsp_domain_set_input_replay(&mach, test_input_replay,
                                            &inrec);
                CHECK(dsp_domain_defer_input(&mach, 0x00030000u, 2,
                                             0x04u) == 1);
                CHECK(dsp_domain_defer_input(&mach, 0x00030001u, 1,
                                             0x02u) == 1);
                CHECK(inrec.n == 0u);
                before = m->dsp_steps;
                cycles += 12000u;
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(inrec.n == 2u);
                CHECK(inrec.addrs[0] == 0x00030000u &&
                      inrec.values[0] == 0x04u);
                CHECK(inrec.addrs[1] == 0x00030001u &&
                      inrec.values[1] == 0x02u);
            }

            /* F2: guest-time admission. Deposit two inputs stamped
             * 50k/60k ahead by briefly advancing the owner clock, then
             * rewind it — in parallel mode this is exactly the state
             * when main has run ahead of a lagging (here also
             * host-delayed) worker. Irregular MCU cycle increments
             * must not apply either input before a tick whose captured
             * grant time reaches its stamp; order is preserved. */
            {
                static const uint32_t early[] = {7000u, 12345u, 999u,
                                                 20000u};
                InputReplayRec f2rec;
                uint64_t base;
                unsigned i;
                memset(&f2rec, 0, sizeof f2rec);
                dsp_domain_set_input_replay(&mach, test_input_replay,
                                            &f2rec);
                base = m->rtc_mono;
                m->rtc_mono = base + 50000u;
                CHECK(dsp_domain_defer_input(&mach, 0x00030010u, 2,
                                             0xAAu) == 1);
                m->rtc_mono = base + 60000u;
                CHECK(dsp_domain_defer_input(&mach, 0x00030011u, 2,
                                             0xBBu) == 1);
                m->rtc_mono = base;
                for (i = 0; i < sizeof early / sizeof early[0]; ++i) {
                    before = m->dsp_steps;
                    cycles += early[i];
                    mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                    CHECK(m->dsp_steps == before + 1u);
                    CHECK(f2rec.n == 0u);   /* 40344 < 50000: not due */
                }
                before = m->dsp_steps;
                cycles += 10000u;           /* guest time 50344: first due */
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(f2rec.n == 1u);
                CHECK(f2rec.addrs[0] == 0x00030010u &&
                      f2rec.values[0] == 0xAAu);
                before = m->dsp_steps;
                cycles += 5000u;            /* 55344 < 60000: second held */
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(f2rec.n == 1u);
                before = m->dsp_steps;
                cycles += 5000u;            /* 60344: second due, in order */
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(f2rec.n == 2u);
                CHECK(f2rec.addrs[1] == 0x00030011u &&
                      f2rec.values[1] == 0xBBu);

                /* F2 epoch: an input deposited under this worker
                 * generation must be rejected after the generation
                 * ends, even once guest time passes its stamp; a fresh
                 * deposit in the new generation still applies. */
                base = m->rtc_mono;
                m->rtc_mono = base + 50000u;
                CHECK(dsp_domain_defer_input(&mach, 0x00030012u, 2,
                                             0xCCu) == 1);
                m->rtc_mono = base;
                CHECK(dsp_domain_request_threaded(&mach, 0));
                before = m->dsp_steps;
                cycles += 12000u;
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(!dsp_domain_threaded(&mach));
                CHECK(dsp_domain_request_threaded(&mach, 1));
                before = m->dsp_steps;
                cycles += 12000u;
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(dsp_domain_threaded(&mach));
                before = m->dsp_steps;
                cycles += 60000u;   /* past the stale input's stamp */
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(f2rec.n == 2u);       /* stale deposit rejected */
                CHECK(dsp_domain_defer_input(&mach, 0x00030013u, 2,
                                             0xDDu) == 1);
                before = m->dsp_steps;
                cycles += 12000u;
                mad2_timers_tick(m, mad2_active_dsp(m), cycles);
                CHECK(m->dsp_steps == before + 1u);
                CHECK(f2rec.n == 3u);
                CHECK(f2rec.addrs[2] == 0x00030013u &&
                      f2rec.values[2] == 0xDDu);
            }
        }

        for (round = 0; round < 2; ++round) {
            before = m->dsp_steps;
            cycles += 12000u;
            mad2_timers_tick(m, mad2_active_dsp(m), cycles);
            CHECK(m->dsp_steps == before + 1u);
            CHECK(dsp_domain_threaded(&mach));
            CHECK(dsp_domain_frontier(&mach) == m->dsp_steps);
            CHECK(dsp_domain_causal_horizon(&mach) == m->rtc_mono);
        }

        CHECK(dsp_domain_request_threaded(&mach, 0));
        CHECK(dsp_domain_request_pending(&mach));
        CHECK(dsp_domain_threaded(&mach));
        before = m->dsp_steps;
        cycles += 12000u;
        mad2_timers_tick(m, mad2_active_dsp(m), cycles);
        CHECK(m->dsp_steps == before + 1u);
        CHECK(!dsp_domain_request_pending(&mach));
        CHECK(!dsp_domain_threaded(&mach));
        if (cycle == 0) {
            CHECK(dsp_domain_publish_codec_pcm(&mach, 2001u, 8000u,
                                               444) == 0);
            CHECK(dsp_domain_defer_input(&mach, 0x00030000u, 2,
                                         0x04u) == 0);
        }
    }

    /* F4b: the service ran exactly once per tick across inline,
     * threaded, delayed-worker, F2-manipulated and generation-switch
     * ticks, always with the pre-increment step count in order. */
    CHECK(svcrec != NULL);
    CHECK(!svcrec->bad);
    CHECK(svcrec->count == (unsigned)m->dsp_steps);
    CHECK(svcrec->last_steps == m->dsp_steps - 1u);
    CHECK(svcrec->last_rtc == m->rtc_mono);

    dsp_domain_detach(&mach);
    CHECK(!dsp_domain_threaded(&mach));
    CHECK(dsp_domain_frontier(&mach) == 0);
    free(m->mem);
    m->mem = NULL;
}

#include "test_dsp54_bridge_contracts_fcch_trace.h"
#include "test_dsp54_bridge_threaded_sync.h"
#include "test_dsp54_bridge_memory_effects.h"
#include "test_dsp54_bridge_tick_services.h"

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--tick-services-child")) {
        test_worker_tick_services();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 3 && !strcmp(argv[1], "--raw-memory-child")) {
        test_raw_memory_window((unsigned)atoi(argv[2]));
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && (!strcmp(argv[1], "--ring-snapshot-child") ||
                     !strcmp(argv[1], "--ring-snapshot-replace-child")))
        return dsp54_ring_snapshot_contract_test(
            !strcmp(argv[1], "--ring-snapshot-replace-child")) ? 1 : 0;
    if (argc == 2 && !strcmp(argv[1], "--publication-generation-child")) {
        test_publication_generation();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 3 && !strcmp(argv[1], "--publication-child")) {
        test_publication_window((unsigned)atoi(argv[2]));
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 3 && !strcmp(argv[1], "--local-sync-child")) {
        test_parallel_local_window(atoi(argv[2]));
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && (!strcmp(argv[1], "--initlog-domain-child") ||
                      !strcmp(argv[1], "--window-probe-domain-child"))) {
        setenv("DSP54_THREAD_SCHED", "parallel", 1);
        setenv(!strcmp(argv[1], "--initlog-domain-child") ?
               "DSP54_INITLOG" : "DSP54_WINDOW_PROBE", "1", 1);
        test_domain_live_switch();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--heartbeat-service-child")) {
        test_heartbeat_interrupt_service();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--rom6-output-contracts")) {
        int result = dsp54_bridge_rom6_output_contract_tests();
        if (!result)
            printf("ROM6 output contracts: PASS\n");
        return result ? 1 : 0;
    }
    if (argc == 2 && !strcmp(argv[1], "--port1-timer-child")) {
        setenv("DSP54_COSIM", "1", 1); setenv("DSP54_SLOTTIMER", "1", 1);
        test_port1_timer_latch_survives_mcu_write(); return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--rom6-request-child")) {
        setenv("DSP54_COSIM", "1", 1); setenv("DSP54_CMDLEVEL", "1", 1);
        return dsp54_bridge_rom6_request_contract_tests() ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--domain-switch-child")) {
        test_domain_live_switch();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--pa09-join-child")) {
        pa09_probe_cadence_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--pa09-live-phase-child")) {
        pa09_phase_capture_live_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--p03-live-edge-scheduled-child")) {
        p03_live_edge_scheduled_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--p03-sch-window-child")) {
        p03_sch_window_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--p03-sch-window-close-child")) {
        p03_sch_window_close_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--p03-sch-window-reject-child")) {
        p03_sch_window_reject_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--pa09-sch-window-child")) {
        pa09_sch_window_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--pa09-natural-phase-child")) {
        pa09_phase_capture_legacy_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (argc == 2 && !strcmp(argv[1], "--pa09-origin-lifecycle-child")) {
        pa09_origin_lifecycle_child();
        return failures ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    int child_status = dsp54_bridge_descriptor_oracle_child_dispatch(argc,
                                                                      argv);
    if (child_status >= 0)
        return child_status;
    if (argc == 3 && !strcmp(argv[1], "--2627-child"))
        return found2627_child(atoi(argv[2]) != 0);
    if (argc == 3 && !strcmp(argv[1], "--rf-alignment-child"))
        return rf_alignment_child(atoi(argv[2]) != 0);
#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD
    if (argc == 3 && !strcmp(argv[1], "--tx-oracle-options-child"))
        diag_tx_ram_oracle_options_child(atoi(argv[2]));
    if (argc == 3 && !strcmp(argv[1], "--tx-oracle-lifecycle-child"))
        diag_tx_ram_oracle_lifecycle_child(atoi(argv[2]));
#endif
    if (getenv("DSP54_RF_BLOCK_DEADLINE_TEST")) {
        test_rf_block_deadline_scheduler();
        if (failures) {
            fprintf(stderr, "RF block deadline scheduler: %d check(s) FAILED\n",
                    failures);
            return 1;
        }
        printf("RF block deadline scheduler: PASS\n");
        return 0;
    }
    if (getenv("DSP54_P04_EDGE_TEST")) {
        failures += dsp54_rf_edge_faults_test();
        if (failures) {
            fprintf(stderr, "P04 edge fault context: %d check(s) FAILED\n",
                    failures);
            return 1;
        }
        printf("P04 edge fault context: PASS\n");
        return 0;
    }
    /* Faithful EVENT-latch cell: needs DSP54_COSIM=1 (run-mode CMDLEVEL), so it
     * runs as its own process (Makefile `test` recipe exports it there). */
    if (getenv("DSP54_DRAIN_CLEAR_TEST")) {
        test_dsp54_event_latch();
        if (failures) {
            fprintf(stderr, "dsp54 event-latch: %d check(s) FAILED\n", failures);
            return 1;
        }
        printf("dsp54 event-latch: PASS\n");
        return 0;
    }
    if (getenv("DSP54_2627_TEST")) {
        test_2627_found_observer_contract();
        if (failures) {
            fprintf(stderr, "FOUND2627 observer: %d check(s) FAILED\n",
                    failures);
            return 1;
        }
        printf("FOUND2627 observer: PASS\n");
        return 0;
    }
    /* Isolate the explicitly enabled host fixture before any ordinary bridge
     * test can initialize the process-cached diagnostic loader. */
#if C54X_DIAGNOSTIC_BUILD
    test_diag_tx_ram_oracle_clock_options();
    test_diag_tx_ram_oracle_lifecycle();
#endif
    test_rf_alignment_trace_gate();
    test_cobba_producer_trace_is_passive();
    test_daramtrace_multi_range_contract();
    test_2627_found_observer_contract();
    test_host_step_gate_contract();
    test_pa09_phase_defer_fixture();
    test_pa09_phase_defer_closed_holdover_fixture();
    test_pa09_live_edge_target_fixture();
    test_pa09_phase_lift_contract();
    test_pa09_acquisition_origin_contract();
    test_pa09_queued_trace_without_origin();
    test_pa09_compare_probe();
    failures += dsp54_bridge_descriptor_oracle_contract_tests();
    test_dspops_precedence();
    test_dispatch_read_paths();
    test_dispatch_write_order();
    test_scheduler_trio_contract();
    test_backend_lifecycle_reinit();
    test_keepalive_skewed_ring_deposits();
    failures += cobba_serial_contract_test();
    failures += cobba_meas_join_contract_test();
    failures += cobba_meas_engine_contract_test();
    test_search_dwell_serves_cell_tone();
    test_search_dwell_keeps_bts_air();
    test_search_dwell_verify_serves_burst_context();
    test_search_hunt_serves_live_air();
    test_lab_carrier_audible_cells_default();
    test_hpi_mapping();
    test_hpi_upload_and_doorbell_gating();
    test_rf_block_deadline_scheduler();
    test_ctsi_frame_roll_strict();
    test_ctsi_frame_clock_domain_change();
    test_ctsi_install_boundary_transaction();
    test_p0f_first_dedicated_transient();
    test_p0f_zero_transfer();
    test_tick_ratio_budget();
    test_codec_adc_word();
    test_codec_frame_rx_word_sourceless();
    test_cobba_arm_next();
    test_cmdlevel_request_word();
    run_fresh_contract_child("--port1-timer-child");
    test_apicmd_mailbox_clear_sync();
    test_c54x_gsmbridge_does_not_synthesize_mdircv();
    test_two_mad2_isolation();
    test_snapshot_schema_and_observer_contracts();
    failures += dsp54_bridge_rom6_output_contract_tests();
    run_fresh_contract_child("--rom6-request-child");
    run_fresh_contract_child("--domain-switch-child");
    run_fresh_contract_child("--heartbeat-service-child");
    run_fresh_contract_child("--initlog-domain-child");
    run_fresh_contract_child("--window-probe-domain-child");
    test_parallel_local_windows();
    test_publication_windows();
    test_raw_memory_windows();
    run_fresh_contract_child("--tick-services-child");
    run_fresh_contract_child("--publication-generation-child");
    run_fresh_contract_child("--ring-snapshot-child");
    run_fresh_contract_child("--ring-snapshot-replace-child");
    failures += dsp54_bridge_synth_p0f_contract_tests();
    failures += dsp54_rf_edge_faults_test();
    failures += dsp54_bridge_typed_fixture_test();
    test_ctsi_counter_sync_selection();
    test_p21_p27_tx_transaction();
    test_pay5110_knob_selection();
    test_rx_unknown_profile_coverage();
    test_port0c_mask003c_latch();
    test_hub_pcm_presentation_polarity();
    test_mdisnd_inject_replay_seam();
    test_native_tx_timing_clock_providers();
    test_coded_xcch_two_phase();
    test_diagnostic_p27_window_radio_off();
    test_daramreadtrace_edge_contract();

    if (failures) {
        fprintf(stderr, "bridge contracts: %d check(s) FAILED\n", failures);
        return 1;
    }
    printf("dsp54 bridge contracts: PASS\n");
    return 0;
}
