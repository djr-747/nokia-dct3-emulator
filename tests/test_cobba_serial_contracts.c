/* Focused COBBA serial contract extracted from the bridge contract suite. */
#include "dsp54_bridge_test_common.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "harness/dsp_image_request.h"
#include "models/model.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_hpi.h"
#include "dct3_dsp54.h"
#include "services/cobba_serial.h"
#include "mad2/cobba.h"
#include "test_cobba_serial_contracts.h"
extern const ModelProfile model_5110;
extern const ModelProfile model_3210;
extern const DspOps mad2_dsp_c54x;
static int cobba_failures;
/* This combined test executable does not link the frontend adapter.  Its
 * fixtures use only catalog-pinned paths, so construct that typed request
 * directly; byte hashing and env parsing are covered by the identity tests. */
void dsp54_image_request_from_env(const ModelProfile *profile,
                                  Dsp54ImageRequest *request)
{
    const char *path = getenv("DSP54_IMAGE");
    const Dsp54ImageSpec *spec = path && *path
        ? dsp54_image_spec_for_path(path)
        : dsp54_image_spec(profile ? profile->dsp_image_default
                                   : DSP54_IMAGE_UNKNOWN);
    memset(request, 0, sizeof *request);
    request->has_program_override = (uint8_t)(path && *path);
    request->disable_drom = (uint8_t)(getenv("DSP54_NODROM") != NULL);
    if (!spec || !spec->program_path || !spec->sha1_hex)
        return;
    snprintf(request->program_path, sizeof request->program_path, "%s",
             path && *path ? path : spec->program_path);
    snprintf(request->program_sha1, sizeof request->program_sha1, "%s",
             spec->sha1_hex);
    request->program_available = request->has_program_identity = 1u;
    if (spec->drom_path && spec->drom_sha1_hex) {
        snprintf(request->drom_path, sizeof request->drom_path, "%s",
                 spec->drom_path);
        snprintf(request->drom_sha1, sizeof request->drom_sha1, "%s",
                 spec->drom_sha1_hex);
        request->drom_available = request->has_drom_identity = 1u;
    }
}

static Dsp54ImageResolveError init_with_env(Dct3Machine *machine,
                                             const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_init_with_image_request(machine, profile, &request);
}
#define machine_init(machine, profile) init_with_env(machine, profile)
#define CHECK_LOCAL(x) do { if (!(x)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); cobba_failures++; } } while (0)
#define CHECK CHECK_LOCAL
/* The serial COBBA status register is software-clearable, but a read of an
 * ordinary register is the transaction boundary that publishes completion.
 * Keep this on the owned backend context so the port callbacks never retain a
 * pointer to a stack-local bridge after the test tears down. */
/* A warm reboot creates a fresh bridge context and C54x core.  Startup knobs
 * must therefore be cached per context, not behind one process-lifetime
 * parsed bit: otherwise the second context silently falls back to pass-
 * through (and its MCU HPI upload never reaches the new DSP core). */
static void test_backend_lazy_config_reinit(void)
{
    static const char *const env_names[] = {
        "DSP54_COSIM", "DSP54_RATIO", "DSP54_RATIO_NUM", "DSP54_RATIO_DEN",
        "DSP54_IMAGE", "DSP54_NODROM", "DSP54_FCCH_EPOCH_TRACE",
        "DSP54_P03_COMPLETION_TRACE", "DSP54_CTSI_P29_SWEEP_TRACE",
        "DSP54_RX_ADMISSION_TRACE_AFTER", "DSP54_RX_ADMISSION_TRACE",
        "DSP54_RACH_TX_TIMING_TRACE"
    };
    Dct3Machine mach;
    Mad2 *m = NULL;
    Dsp54BridgeCtx *first, *second;
    Dsp54HotEnv saved_hot_env = g_hot_env;
    char *saved_env[sizeof env_names / sizeof env_names[0]] = {0};
    const size_t state_size = dsp54_device_state_size();
    const uint32_t loader1_mcu = DSP_HPI_HOST_BASE + (0x0F00u - DSP_HPI_DATA_BASE) * 2u;

    for (size_t i = 0; i < sizeof env_names / sizeof env_names[0]; ++i) {
        const char *value = getenv(env_names[i]);
        if (value)
            saved_env[i] = strdup(value);
    }

    setenv("DSP54_COSIM", "1", 1);
    unsetenv("DSP54_RATIO");
    setenv("DSP54_RATIO_NUM", "11", 1);
    setenv("DSP54_RATIO_DEN", "3", 1);
    setenv("DSP54_IMAGE", "firmware/dsp/rom4/program.be16", 1);
    setenv("DSP54_NODROM", "1", 1);
    setenv("DSP54_FCCH_EPOCH_TRACE", "1", 1);
    setenv("DSP54_P03_COMPLETION_TRACE", "1", 1);
    setenv("DSP54_CTSI_P29_SWEEP_TRACE", "1", 1);
    setenv("DSP54_RX_ADMISSION_TRACE_AFTER", "0x64", 1);
    setenv("DSP54_RX_ADMISSION_TRACE", "1", 1);
    setenv("DSP54_RACH_TX_TIMING_TRACE", "1", 1);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    hot_env_lazy();

    machine_init(&mach, &model_5110); m = &mach.mad2;
    CHECK(mad2_active_dsp(m) == &mad2_dsp_c54x);
    mad2_dsp_c54x_ensure_init(m);
    first = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(first && first->state == 1 && first->dsp != 0);
    CHECK(first->cosim_active == 1);
    CHECK(first->sem.ratio_num == 11 && first->sem.ratio_den == 3);
    CHECK(first->dsp && !dsp54_clock_state(first->dsp).enabled);
    CHECK(g_hot_env.ctsi_fcch_epoch_trace == 1);
    CHECK(g_hot_env.ctsi_p03_completion_trace == 1);
    CHECK(g_hot_env.ctsi_p29_sweep_trace == 1);
    CHECK(g_hot_env.rx_admission_trace_after == 100u);
    CHECK(g_hot_env.rx_admission_trace == 1);
    CHECK(g_hot_env.rach_tx_timing_trace == 1);

    /* The ordinary MCU HPI bus transfers both words of a big-endian load or store. */
    {
        DspHostServices svc = machine_dsp_services(&mach);
        uint32_t value = 0;
        CHECK(mad2_dsp_c54x.write(first, &svc, loader1_mcu, 4, 0xF7BB1357u) == 1);
        CHECK(mad2_dsp_c54x.read(first, &svc, loader1_mcu, 4, 0, &value) == 1);
        CHECK(value == 0xF7BB1357u);
        CHECK(mad2_dsp_c54x.read(first, &svc, loader1_mcu + 2u, 4, 0, &value) == 1);
        CHECK(value == 0x1357F7BBu);
        CHECK(mad2_dsp_c54x.read(first, &svc, loader1_mcu, 2, 0, &value) == 1);
        CHECK(value == 0xF7BBu);
    }
    CHECK(dsp54_hpi_read(first->dsp, loader1_mcu) == 0xF7BBu);
    CHECK(dsp54_hpi_read(first->dsp, loader1_mcu + 2u) == 0x1357u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    CHECK(m->dsp_backend == 0);

    machine_init(&mach, &model_5110); m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    second = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(second && second->state == 1 && second->dsp != 0);
    /* The allocator may reuse the address, so these checks specifically prove
     * that lifecycle invalidation—not pointer identity—drives re-parsing. */
    CHECK(second->cosim_active == 1);
    CHECK(second->sem.ratio_num == 11 && second->sem.ratio_den == 3);
    CHECK(second->dsp && !dsp54_clock_state(second->dsp).enabled);
    CHECK(g_hot_env.ctsi_fcch_epoch_trace == 1);
    CHECK(g_hot_env.ctsi_p03_completion_trace == 1);
    CHECK(g_hot_env.ctsi_p29_sweep_trace == 1);
    CHECK(g_hot_env.rx_admission_trace_after == 100u);
    CHECK(g_hot_env.rx_admission_trace == 1);
    CHECK(g_hot_env.rach_tx_timing_trace == 1);
    { DspHostServices svc = machine_dsp_services(&mach);
      CHECK(mad2_dsp_c54x.write(second, &svc, loader1_mcu, 2, 0xF7BBu) == 1); }
    CHECK(dsp54_hpi_read(second->dsp, loader1_mcu) == 0xF7BBu);
    CHECK(mad2_dsp_c54x.snapshot_size(second) > 0u);
    void *before_reset = malloc(state_size);
    CHECK(before_reset && dsp54_device_save(second->dsp, before_reset, state_size) == 0);

    /* Seed representative asynchronous producer/transaction state so reset
     * must retire it rather than allowing a pre-lazy tick to leak old output. */
    second->rf_block_next = 1234u;
    second->rf_block_generation = 7u;
    second->sch_frame_origin = 1234u;
    second->rx_frame_next = 5678u;
    second->rx.capture_selected = 1;
    second->rx.compare_selected = 1;
    second->cobba_par.iq = 0x1234u;
    second->p39.phase = 2u;
    second->p27_tx.active = 2u;

    unsetenv("DSP54_RATIO_NUM");
    unsetenv("DSP54_RATIO_DEN");
    /* Reset keeps the bridge context (and its startup cache) but gives the
     * next lazy edge a clean C54x core, including an empty upload window.
     * A later save must encode only the newly initialized core. */
    machine_dsp_backend_reset(&mach, mad2_active_dsp(m));
    CHECK(second->state == 0 && second->dsp == 0);
    CHECK(mad2_dsp_c54x.snapshot_size(second) == 0u);
    CHECK(second->rf_block_next == 0u &&
          second->rf_block_generation == 0u);
    CHECK(!second->sch_frame_origin && !second->rx_frame_next);
    CHECK(!second->rx.capture_selected && !second->rx.compare_selected);
    CHECK(second->cobba_par.iq == 0u && second->p39.phase == 0u);
    CHECK(second->p27_tx.active == 0u && second->p27_tx.count == 0u);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(second->state == 1 && second->cosim_active == 1);
    CHECK(second->sem.ratio_num == 11 && second->sem.ratio_den == 3);
    CHECK(second->dsp && !dsp54_clock_state(second->dsp).enabled);
    CHECK(g_hot_env.ctsi_fcch_epoch_trace == 1);
    CHECK(g_hot_env.ctsi_p03_completion_trace == 1);
    CHECK(g_hot_env.ctsi_p29_sweep_trace == 1);
    CHECK(g_hot_env.rx_admission_trace_after == 100u);
    CHECK(g_hot_env.rx_admission_trace == 1);
    CHECK(g_hot_env.rach_tx_timing_trace == 1);
    /* Reset/release may expose the valid bootstrap F273 at 0xF00; only the
     * uploaded loader signature F7BB must be absent before the MCU write. */
    CHECK(dsp54_hpi_read(second->dsp, loader1_mcu) != 0xF7BBu);
    CHECK(mad2_dsp_c54x.snapshot_size(second) > 0u);
    void *after_reset = malloc(state_size);
    CHECK(after_reset && dsp54_device_save(second->dsp, after_reset, state_size) == 0);
    if (before_reset && after_reset)
        CHECK(memcmp(before_reset, after_reset, state_size) != 0);
    free(before_reset);
    free(after_reset);
    { DspHostServices svc = machine_dsp_services(&mach);
      CHECK(mad2_dsp_c54x.write(second, &svc, loader1_mcu, 2, 0xF7BBu) == 1); }
    CHECK(dsp54_hpi_read(second->dsp, loader1_mcu) == 0xF7BBu);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    CHECK(m->dsp_backend == 0);
    /* The explicit 7/2 diagnostic and the default clock have the same
     * stored ratio. Only the latter tracks the PLL programmed by the DSP.
     * Start a second machine before resetting either one. */
    Dct3Machine other;
    machine_init(&mach, &model_5110);
    mad2_dsp_c54x_ensure_init(m);
    first = m->dsp_backend;
    CHECK(first->sem.ratio_num == 7 && first->sem.ratio_den == 2);
    CHECK(first->dsp && dsp54_clock_state(first->dsp).enabled);
    setenv("DSP54_RATIO_NUM", "7", 1);
    setenv("DSP54_RATIO_DEN", "2", 1);
    machine_init(&other, &model_5110);
    mad2_dsp_c54x_ensure_init(&other.mad2);
    second = other.mad2.dsp_backend;
    CHECK(second->sem.ratio_num == 7 && second->sem.ratio_den == 2);
    CHECK(second->dsp && !dsp54_clock_state(second->dsp).enabled);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(m));
    mad2_dsp_c54x_ensure_init(m);
    CHECK(first->dsp && dsp54_clock_state(first->dsp).enabled);
    unsetenv("DSP54_RATIO_NUM");
    unsetenv("DSP54_RATIO_DEN");
    machine_dsp_backend_reset(&other, mad2_active_dsp(&other.mad2));
    mad2_dsp_c54x_ensure_init(&other.mad2);
    CHECK(second->dsp && !dsp54_clock_state(second->dsp).enabled);
    /* Interleave HPI accesses through the real dispatch. Reject a different
     * clock source and tampered grant before touching the destination. */
    if (first->dsp && second->dsp) {
        DspHostServices a = machine_dsp_services(&mach);
        DspHostServices b = machine_dsp_services(&other);
        uint32_t word = 0;
        CHECK(mad2_dsp_c54x.write(first, &a, loader1_mcu, 2, 0x317Au) == 1);
        CHECK(mad2_dsp_c54x.write(second, &b, loader1_mcu, 2, 0x4FA2u) == 1);
        CHECK(mad2_dsp_c54x.read(first, &a, loader1_mcu, 2, 0, &word) == 1);
        CHECK(word == 0x317Au);
        CHECK(mad2_dsp_c54x.read(second, &b, loader1_mcu, 2, 0, &word) == 1);
        CHECK(word == 0x4FA2u);
        size_t length = mad2_dsp_c54x.snapshot_size(second);
        uint8_t *snap = length ? malloc(length) : NULL;
        CHECK(snap != NULL);
        if (snap) {
            CHECK(mad2_dsp_c54x.snapshot_save(second, snap, length) == 0);
            CHECK(mad2_dsp_c54x.snapshot_load(first, snap, length, &a) != 0);
            CHECK(dsp54_hpi_read(first->dsp, loader1_mcu) == 0x317Au);
            CHECK(mad2_dsp_c54x.write(second, &b, loader1_mcu, 2, 0x063Cu) == 1);
            const size_t fields[] = {
                offsetof(Dsp54BridgeCtx, sem.ratio_num),
                offsetof(Dsp54BridgeCtx, sem.ratio_den),
                offsetof(Dsp54BridgeCtx, sem.clock_source)
            };
            for (size_t i = 0; i < sizeof fields / sizeof fields[0]; i++) {
                snap[16 + fields[i]] ^= 1;
                CHECK(mad2_dsp_c54x.snapshot_load(second, snap, length, &b) != 0);
                CHECK(dsp54_hpi_read(second->dsp, loader1_mcu) == 0x063Cu);
                snap[16 + fields[i]] ^= 1;
            }
            CHECK(mad2_dsp_c54x.snapshot_load(second, snap, length, &b) == 0);
            CHECK(dsp54_hpi_read(second->dsp, loader1_mcu) == 0x4FA2u);
            free(snap);
        }
    }
    mad2_dsp_backend_destroy(&other.mad2, mad2_active_dsp(&other.mad2));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Hot-path knobs are intentionally run-stable. */
    g_hot_env = saved_hot_env;
    for (size_t i = 0; i < sizeof env_names / sizeof env_names[0]; ++i) {
        if (saved_env[i]) {
            setenv(env_names[i], saved_env[i], 1);
            free(saved_env[i]);
        } else {
            unsetenv(env_names[i]);
        }
    }
}


static uint16_t join_serial_reg(Dsp54BridgeCtx *c, unsigned reg)
{
    c54x_port_write(c, 0x2C, (uint16_t)(0x10u | (reg & 0x0Fu)));
    return c54x_port_read(c, 0x2D);
}

/* Each new backend samples the override and its pin together. An empty
 * variable uses the normal measurement path, while "0" pins a real zero. */
static void test_cobba_register_pins(Dct3Machine *mach)
{
    static const struct {
        const char *reg5, *reg6;
        uint16_t word5, word6;
        uint8_t pin5, pin6;
    } cases[] = {
        { "0", "", 0, COBBA_REG6_DEFAULT, 1, 0 },
        { "", "0x042", COBBA_REG5_DEFAULT, 0x042, 0, 1 },
        { "0x521", "66", 0x521, 0x042, 1, 1 },
        { "", "", COBBA_REG5_DEFAULT, COBBA_REG6_DEFAULT, 0, 0 },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        setenv("DSP54_COBBA_REG5", cases[i].reg5, 1);
        setenv("DSP54_COBBA_REG6", cases[i].reg6, 1);
        machine_init(mach, &model_5110);
        Mad2 *m = &mach->mad2;
        Dsp54BridgeCtx *attached = m->dsp_backend;
        CHECK(attached && attached->cobba_regs.init && attached->cobba_par.init);
        if (cases[i].pin5 || cases[i].pin6) {
            /* A supplied pin wins even if the board also provides a pair. */
            const uint8_t selected[4] = { 0, 3, 2, 1 };
            machine_set_runtime_identity(mach, NULL, 0, selected, 1);
        }
        /* The current handset has already sampled these inputs. */
        setenv("DSP54_COBBA_REG5", "0x0f3", 1);
        setenv("DSP54_COBBA_REG6", "0x012", 1);
        mad2_dsp_c54x_ensure_init(m);
        Dsp54BridgeCtx *c = m->dsp_backend;
        CHECK(c != NULL);
        if (!c)
            return;
        CHECK(join_serial_reg(c, 5) == cases[i].word5);
        CHECK(join_serial_reg(c, 6) == cases[i].word6);
        CHECK(c->cobba_regs.pin_reg5 == cases[i].pin5);
        CHECK(c->cobba_regs.pin_reg6 == cases[i].pin6);
        c54x_port_write(c, 0x2D, 4);
        c54x_port_write(c, 0x2C, 0);
        CHECK(join_serial_reg(c, 5) == cases[i].word5);
        CHECK(join_serial_reg(c, 6) == cases[i].word6);
        c54x_reset_ctx(c, NULL);
        CHECK(c->cobba_regs.init && c->cobba_par.init);
        CHECK(c->cobba_regs.reg[5] == 0x0f3u && c->cobba_regs.reg[6] == 0x012u);
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    }
}

int cobba_serial_contract_test(void)
{
    test_backend_lazy_config_reinit();
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    char *saved_cosim = NULL;
    char *saved_cobba = NULL;
    char *saved_reg5 = NULL;
    char *saved_reg6 = NULL;

    {
        const char *v = getenv("DSP54_COSIM");
        if (v) saved_cosim = strdup(v);
        v = getenv("DSP54_COBBA");
        if (v) saved_cobba = strdup(v);
        v = getenv("DSP54_COBBA_REG5");
        if (v) saved_reg5 = strdup(v);
        v = getenv("DSP54_COBBA_REG6");
        if (v) saved_reg6 = strdup(v);
    }
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");

    machine_init(&mach, &model_5110);
    {
        static const uint8_t resolved_msid[13] =
            { 0x83, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 0 };
        static const uint8_t resolved_cobba[4] = { 0x12, 0x34, 0x56, 0x78 };
        DspHostServices svc;
        machine_set_runtime_identity(&mach, resolved_msid, 1,
                                     resolved_cobba, 1);
        /* The browser installs the final board after loading saved flash.
         * Exercise the same order before the first DSP access. */
        c = mach.mad2.dsp_backend;
        CHECK(c && c->cobba_regs.init);
        if (c) {
            uint16_t word5, word6;
            cobba_serial_regs(resolved_cobba, &word5, &word6);
            const Dsp54CobbaPar parallel = c->cobba_par;
            c->cobba_regs.reg[8] = 0x123u;
            machine_set_runtime_identity(&mach, NULL, 0, NULL, 0);
            CHECK(!c->cobba_regs.pin_reg5 && !c->cobba_regs.pin_reg6);
            CHECK(c->cobba_regs.reg[5] == COBBA_REG5_DEFAULT);
            CHECK(c->cobba_regs.reg[6] == COBBA_REG6_DEFAULT);
            machine_set_runtime_identity(&mach, resolved_msid, 1, resolved_cobba, 1);
            CHECK(c->cobba_regs.reg[8] == 0x123u);
            CHECK(!memcmp(&c->cobba_par, &parallel, sizeof parallel));
            for (unsigned boot = 0; boot < 2; ++boot) {
                if (boot)
                    machine_dsp_backend_reset(&mach, machine_active_dsp(&mach));
                mad2_dsp_c54x_ensure_init(&mach.mad2);
                CHECK(join_serial_reg(c, 5) == word5);
                CHECK(join_serial_reg(c, 6) == word6);
                /* Normal writes must leave the board bank alone. */
                c54x_port_write(c, 0x2D, 2);
                c54x_port_write(c, 0x2C, 6);
                CHECK(join_serial_reg(c, 6) == 2);
                c54x_port_write(c, 0x2D, 4);
                c54x_port_write(c, 0x2C, 0);
                CHECK(join_serial_reg(c, 5) == word5);
                CHECK(join_serial_reg(c, 6) == word6);
            }
        }
        svc = machine_dsp_services(&mach);
        CHECK(svc.sim.has_msid_override == 1);
        CHECK(svc.sim.msid_runtime_identity == 1);
        CHECK(memcmp(svc.sim.msid_override, resolved_msid, 13) == 0);
        CHECK(memcmp(svc.sim.cobba_serial, resolved_cobba, 4) == 0);
    }
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    /* The following COBBA register fixture tests modeled defaults; rebuild
     * the machine so the runtime identity above cannot leak into it. */
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    CHECK(dsp54_bridge_active_ctx() == c);

    /* Firmware clears status 0x0D before beginning the multi-register read. */
    c54x_port_write(c, 0x2D, 0x0000);
    c54x_port_write(c, 0x2C, 0x000D);       /* write register 0x0D */
    c54x_port_write(c, 0x2C, 0x001D);       /* select register 0x0D for read */
    CHECK(c54x_port_read(c, 0x2D) == 0x0000);

    /* Polling status is not itself a new transaction and must stay clear. */
    c54x_port_write(c, 0x2C, 0x001D);
    CHECK(c54x_port_read(c, 0x2D) == 0x0000);

    /* Selecting ordinary register 5 completes the synchronous transfer. */
    c54x_port_write(c, 0x2C, 0x0015);
    c54x_port_write(c, 0x2C, 0x001D);
    CHECK((c54x_port_read(c, 0x2D) & 0x000F) == 0x000C);

    /* The completion transition must preserve the requested register value. */
    c54x_port_write(c, 0x2C, 0x0015);
    CHECK(c54x_port_read(c, 0x2D) == COBBA_REG5_DEFAULT);

    /* Normal writes remain mutable outside the firmware-selected identity
     * window.  Setting reg0 bit 2 exposes the init-latched identity words. */
    c54x_port_write(c, 0x2D, 0x0002);
    c54x_port_write(c, 0x2C, 0x0006);
    c54x_port_write(c, 0x2C, 0x0016);
    CHECK(c54x_port_read(c, 0x2D) == 0x0002);
    c54x_port_write(c, 0x2D, 0x0004);
    c54x_port_write(c, 0x2C, 0x0000);
    c54x_port_write(c, 0x2C, 0x0015);
    CHECK(c54x_port_read(c, 0x2D) == COBBA_REG5_DEFAULT);
    c54x_port_write(c, 0x2C, 0x0016);
    CHECK(c54x_port_read(c, 0x2D) == COBBA_REG6_DEFAULT);
    c54x_port_write(c, 0x2D, 0x0000);
    c54x_port_write(c, 0x2C, 0x0000);
    c54x_port_write(c, 0x2C, 0x0016);
    CHECK(c54x_port_read(c, 0x2D) == 0x0002);

    /* P38 always exposes the path selector. Disabling transfers suppresses
     * data reads and further latch writes without erasing the status. */
    c->cobba_par.status = 0x0040u;
    c->cobba_par.on = 1;
    c->cobba_par.iq = 0x0123u;
    c54x_port_write(c, 0x38u, 0x10u);
    CHECK(c54x_port_read(c, 0x38u) == 0x0050u);
    CHECK(c54x_port_read(c, 0x39u) == 0x0123u);
    c->cobba_par.on = 0;
    c54x_port_write(c, 0x38u, 0u);
    CHECK(c54x_port_read(c, 0x38u) == 0x0050u);
    CHECK(c54x_port_read(c, 0x39u) == 0u);
    CHECK(c54x_port_read(c, 0x3au) == 0u);
    CHECK(c54x_port_read(c, 0x3bu) == 0u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    CHECK(dsp54_bridge_active_ctx() != c);
    test_cobba_register_pins(&mach);

    if (saved_cosim) { setenv("DSP54_COSIM", saved_cosim, 1); free(saved_cosim); }
    else unsetenv("DSP54_COSIM");
    if (saved_cobba) { setenv("DSP54_COBBA", saved_cobba, 1); free(saved_cobba); }
    else unsetenv("DSP54_COBBA");
    if (saved_reg5) { setenv("DSP54_COBBA_REG5", saved_reg5, 1); free(saved_reg5); }
    else unsetenv("DSP54_COBBA_REG5");
    if (saved_reg6) { setenv("DSP54_COBBA_REG6", saved_reg6, 1); free(saved_reg6); }
    else unsetenv("DSP54_COBBA_REG6");
    return cobba_failures;
}

/* Tuned-power carrier→measurement join (v2 + register hold): a tune
 * surfaces the TUNED carrier's power at the DSP-visible measurement cells
 * (PAR 0x3A/0x3B, status-done bit, serial reg5/6) whether or not sync lock
 * holds; a dead-air tune (tuned carrier unknown or below floor) presents
 * floor/unknown instead of a stale-strong hold, so a neighbor-excursion
 * scan reads the dead carrier as dead; off-tune probes HOLD the last
 * valid conversion (real COBBA result registers never self-clear on
 * retune) and stay at the static defaults only when no valid conversion
 * has ever latched. Driven entirely through production edges: real
 * P31/P32 synth programming, the genuine SCH-handoff lock API, and real
 * port reads. ARFCN 1 at -60 dBm over a -110 dBm floor gives delta=50 dB
 * → meas 0x160+400=0x02F0, reg6 0x010+3=0x0013; ARFCN 2 at -80 dBm gives
 * delta=30 dB → meas 0x160+240=0x0250, reg6 0x010+1=0x0011; dead air
 * presents meas 0x0000 with reg5/6 at their defaults. The ROM4 P0D frame
 * phase is programmed independently below; it must not be replaced by the
 * COBBA's separate AGC state (whose default remains 0x0160). */
static void join_tune(Dsp54BridgeCtx *c, uint16_t lo)
{
    c54x_port_write(c, 0x31, lo);
    c54x_port_write(c, 0x32, 0x0030);
}

static CobbaRfState join_rf;

static void join_attach_serving_rf(Dsp54BridgeCtx *c, const char *cells)
{
    setenv("DSP54_RF_CELLS", cells, 1);
    cobba_rf_state_init(&join_rf);
    {
        CobbaRfBtsConfig inst;
        memset(&inst, 0, sizeof inst);
        inst.lac = 1; inst.cid = 1; inst.arfcn = 1; inst.bsic = 5;
        inst.agch_assignment_valid = 1;
        inst.agch_tn = 1; inst.agch_subslot = 0; inst.agch_tsc = 5;
        inst.agch_arfcn = 1;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(join_rf));
        cobba_rf_install_bts_config(&cobba_owner, &inst);
    }
    CHECK(join_rf.bts.cfg.arfcn == 1);
    CHECK(join_rf.radio.on != 0);
    CHECK(join_rf.radio.ncells == 2 && join_rf.radio.cell_arfcn[0] == 1 &&
          join_rf.radio.cell_dbm[0] == -60 &&
          join_rf.radio.cell_arfcn[1] == 2 &&
          join_rf.radio.cell_dbm[1] == -80);
    join_rf.bts_on = 1;
    cobba_rf_bind_radio(&c->tick_svc.radio, &join_rf);
}

static void join_lock(CobbaRfState *rf)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_align_sch(&cobba_owner);
}

static void join_program_p0d_phase(Dsp54BridgeCtx *c)
{
    c54x_port_write(c, 0x0Eu, 4999u);
    c54x_port_write(c, 0x0Du, 1234u);
    CHECK(c54x_port_read(c, 0x0Du) == 1234u);
}

static void join_check_next_p0d_phase(Dsp54BridgeCtx *c, uint16_t expected)
{
    /* The local phase advances once per twelve MCU clock counts. */
    c->tick_svc.clock.rtc_mono += 12u;
    CHECK(c54x_port_read(c, 0x0Du) == expected);
}

int cobba_meas_join_contract_test(void)
{
    static const char *const knob_names[] = {
        "DSP54_COSIM", "DSP54_COBBA", "DSP54_RF_CELLS",
        "DSP54_COBBA_AGC", "DSP54_COBBA_STATUS", "DSP54_COBBA_MEASA",
        "DSP54_COBBA_MEASB", "DSP54_COBBA_IQ", "DSP54_COBBA_REG5",
        "DSP54_COBBA_REG6",
    };
    char *saved[sizeof knob_names / sizeof knob_names[0]] = {0};
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;

    for (size_t i = 0; i < sizeof knob_names / sizeof knob_names[0]; ++i) {
        const char *v = getenv(knob_names[i]);
        if (v) saved[i] = strdup(v);
    }
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);
    unsetenv("DSP54_COBBA_AGC");
    unsetenv("DSP54_COBBA_STATUS");
    unsetenv("DSP54_COBBA_MEASA");
    unsetenv("DSP54_COBBA_MEASB");
    unsetenv("DSP54_COBBA_IQ");
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");

    /* Program the independent ROM4 frame phase before exercising the RF
     * measurement path. P0D is no longer the COBBA AGC value. */
    join_program_p0d_phase(c);

    /* Unlocked tune of the serving carrier (v2: no lock needed): the
     * tuned carrier's power latches; AGC stays at the 0x160 nominal. */
    join_tune(c, 0x2727u); /* LEGACY N = 5030 + 1 */
    CHECK(join_rf.handset.synth_arfcn == 1);
    CHECK(join_rf.bts_locked == 0);
    CHECK(c54x_port_read(c, 0x3A) == 0x02F0);
    CHECK(c54x_port_read(c, 0x3B) == 0x02F0);
    join_check_next_p0d_phase(c, 1235u);
    CHECK(c->cobba_par.agc == 0x0160u);
    CHECK(c->cobba_par.pin_agc == 0u);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    CHECK(join_serial_reg(c, 5) == 0x02F0);
    CHECK(join_serial_reg(c, 6) == 0x0013);

    /* Genuine SCH-handoff lock, then a replay of the completed PLL pair
     * with the lock held (scan-table replay: no acquisition reset):
     * the locked join latches the same codes. */
    join_lock(&join_rf);
    CHECK(join_rf.bts_locked == 1);
    join_tune(c, 0x2727u);
    CHECK(join_rf.bts_locked == 1);
    CHECK(c54x_port_read(c, 0x3A) == 0x02F0);
    CHECK(c54x_port_read(c, 0x3B) == 0x02F0);
    join_check_next_p0d_phase(c, 1236u);
    CHECK(c->cobba_par.agc == 0x0160u);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    CHECK(join_serial_reg(c, 5) == 0x02F0);
    CHECK(join_serial_reg(c, 6) == 0x0013);

    /* Tune to the other known carrier: the unassigned departure suspends
     * instead of resetting (measurement excursion), so the lock is
     * retained while the tune still latches THAT carrier's own power
     * (delta=30 dB → 0x0250/0x0011). */
    join_tune(c, 0x2728u); /* LEGACY N = 5030 + 2 */
    CHECK(join_rf.handset.synth_arfcn == 2);
    CHECK(join_rf.bts_locked == 1);
    CHECK(c54x_port_read(c, 0x3A) == 0x0250);
    CHECK(c54x_port_read(c, 0x3B) == 0x0250);
    join_check_next_p0d_phase(c, 1237u);
    CHECK(c->cobba_par.agc == 0x0160u);
    CHECK(join_serial_reg(c, 5) == 0x0250);
    CHECK(join_serial_reg(c, 6) == 0x0011);

    /* Tune to an unknown channel after valid latches (dead-air tune):
     * no table entry, so floor/unknown is presented instead of the
     * stale-strong hold — the excursion target reads as dead air. */
    join_tune(c, 0x2729u); /* LEGACY N = 5030 + 3 */
    CHECK(join_rf.handset.synth_arfcn == 3);
    CHECK(c54x_port_read(c, 0x3A) == 0x0000);
    CHECK(c54x_port_read(c, 0x3B) == 0x0000);
    join_check_next_p0d_phase(c, 1238u);
    CHECK(c->cobba_par.agc == 0x0160u);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    CHECK(join_serial_reg(c, 5) == COBBA_REG5_DEFAULT);
    CHECK(join_serial_reg(c, 6) == COBBA_REG6_DEFAULT);

    /* Untuned-channel probe while tuned to serving: the same join the
     * SCH edges call must hold the serving latch without disturbing
     * the lock, and re-latching the tuned channel is idempotent. */
    join_tune(c, 0x2727u);
    join_lock(&join_rf);
    CHECK(join_rf.bts_locked == 1);
    cobba_meas_join_update(c, 2u);
    CHECK(join_rf.bts_locked == 1);
    CHECK(c54x_port_read(c, 0x3A) == 0x02F0);
    CHECK(c54x_port_read(c, 0x3B) == 0x02F0);
    join_check_next_p0d_phase(c, 1239u);
    CHECK(c->cobba_par.agc == 0x0160u);
    CHECK(join_serial_reg(c, 5) == 0x02F0);
    CHECK(join_serial_reg(c, 6) == 0x0013);
    cobba_meas_join_update(c, 1u);
    CHECK(c54x_port_read(c, 0x3A) == 0x02F0);
    CHECK(join_serial_reg(c, 5) == 0x02F0);

    /* Hold contract, done-bit authority: the join/hold path never owns
     * DSP 0x195D — a fresh clear stays clear across latch and hold
     * transitions (only the pa4 engine drain publishes done bits), while
     * the result-available status holds at 0x40. A newer valid tune
     * overwrites the hold with its own conversion. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195Du, 0x0000u));
    join_tune(c, 0x2728u); /* ARFCN 2 overwrites the hold with 0x0250 */
    CHECK(c54x_port_read(c, 0x3A) == 0x0250);
    CHECK(join_serial_reg(c, 5) == 0x0250);
    CHECK(join_serial_reg(c, 6) == 0x0011);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    join_check_next_p0d_phase(c, 1240u);
    CHECK((dsp54_data_peek(c->dsp, 0x195Du) & 0x0300u) == 0x0000u);
    join_tune(c, 0x2729u); /* unknown: floor, still no done bits */
    CHECK(c54x_port_read(c, 0x3A) == 0x0000);
    CHECK(c54x_port_read(c, 0x3B) == 0x0000);
    CHECK(join_serial_reg(c, 5) == COBBA_REG5_DEFAULT);
    CHECK(join_serial_reg(c, 6) == COBBA_REG6_DEFAULT);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    join_check_next_p0d_phase(c, 1241u);
    CHECK((dsp54_data_peek(c->dsp, 0x195Du) & 0x0300u) == 0x0000u);

    /* Extreme configured levels must saturate both 12-bit conversions
     * before narrowing. An unbound port cannot replace the result. */
    join_rf.radio.cell_arfcn[0] = 3;
    join_rf.radio.cell_dbm[0] = INT_MAX;
    join_rf.observer.noise_dbm = INT_MIN;
    cobba_meas_join_update(c, 3);
    CHECK(c54x_port_read(c, 0x3A) == 0x0FFF);
    CHECK(join_serial_reg(c, 5) == 0x0FFF);
    CHECK(join_serial_reg(c, 6) == 0x0FFF);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    cobba_meas_join_update(c, 3);
    CHECK(c54x_port_read(c, 0x3A) == 0x0FFF);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Never-valid COBBA conversion: the independent programmed phase still
     * advances, and a pinned AGC value stays separate from P0D. */
    setenv("DSP54_COBBA_AGC", "0x02AA", 1);
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    join_program_p0d_phase(c);
    join_tune(c, 0x2729u); /* LEGACY N = 5030 + 3: unknown channel */
    CHECK(join_rf.handset.synth_arfcn == 3);
    CHECK(c54x_port_read(c, 0x3A) == 0x0000);
    CHECK(c54x_port_read(c, 0x3B) == 0x0000);
    join_check_next_p0d_phase(c, 1235u);
    CHECK(c->cobba_par.agc == 0x02AAu);
    CHECK(c->cobba_par.pin_agc == 1u);
    CHECK(c54x_port_read(c, 0x38) == 0x0040);
    CHECK(join_serial_reg(c, 5) == COBBA_REG5_DEFAULT);
    CHECK(join_serial_reg(c, 6) == COBBA_REG6_DEFAULT);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Explicit overrides pin their field: an unlocked serving tune joins
     * around the pinned MEASA value instead of overwriting it. */
    unsetenv("DSP54_COBBA_AGC");
    setenv("DSP54_COBBA_MEASA", "0x123", 1);
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    join_tune(c, 0x2727u);
    CHECK(join_rf.bts_locked == 0);
    CHECK(c54x_port_read(c, 0x3A) == 0x0123);
    CHECK(c54x_port_read(c, 0x3B) == 0x02F0);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    for (size_t i = 0; i < sizeof knob_names / sizeof knob_names[0]; ++i) {
        if (saved[i]) { setenv(knob_names[i], saved[i], 1); free(saved[i]); }
        else unsetenv(knob_names[i]);
    }
    return cobba_failures;
}

/* pa4-strobed measurement-engine completion: the pa49/50-setup + pa4
 * strobe plus the ROM's own dwell (repeat #4 = 5 DSP insns) completes a
 * measurement by setting the 0x195D done bits the AR3 result-buffer
 * commit gate requires — for a valid tuned carrier and for dead air
 * alike (dead air completes with DONE plus floor/unknown codes, so a
 * neighbor excursion is serviced and tunes back instead of hanging a
 * frozen gate). *(0x13) is the live AR3 register, advanced by the ROM's
 * own *AR3+ execution — the bridge never writes it (live AR3 is identical
 * before/after completion below). Without a strobe the cells stay
 * frozen; a tune alone never sets them (that would be a RAM-verdict
 * join, forbidden). Driven through production port-write edges with a
 * synthetic instruction clock (the unit core never runs); the drain call
 * is the same one the port read/write paths invoke. */
static uint16_t engine_195d(Dsp54BridgeCtx *c)
{
    return (uint16_t)(dsp54_data_peek(c->dsp, 0x195Du) & 0x0300u);
}

static void measurement_clock_test(void)
{
    Dsp54MeasEngine eng = {0};
    /* Both gaps can reach the inclusive limit. The dwell wraps to 0. */
    cobba_meas_engine_on_write(&eng, 0x31, UINT32_MAX - 36u);
    cobba_meas_engine_on_write(&eng, 0x32, UINT32_MAX - 20u);
    cobba_meas_engine_on_write(&eng, 0x04, UINT32_MAX - 4u);
    CHECK(eng.armed && eng.deadline_clock == 0);
    CHECK(!cobba_meas_take_completion(&eng, UINT32_MAX));
    CHECK(cobba_meas_take_completion(&eng, 0));
    CHECK(!cobba_meas_take_completion(&eng, 1));

    /* A fresh complete prefix supersedes a pending conversion. */
    for (unsigned t = 10; t <= 13; t += 3) {
        cobba_meas_engine_on_write(&eng, 0x31, t);
        cobba_meas_engine_on_write(&eng, 0x32, t + 1);
        cobba_meas_engine_on_write(&eng, 0x04, t + 2);
    }
    CHECK(!cobba_meas_take_completion(&eng, 17));
    CHECK(cobba_meas_take_completion(&eng, 20));
    CHECK(!cobba_meas_take_completion(&eng, 20));

    /* Reject stale prefixes on either link, including across wrap. */
    for (unsigned gap = 0; gap < 2; ++gap) {
        cobba_meas_engine_on_write(&eng, 0x31, UINT32_MAX - 7u);
        cobba_meas_engine_on_write(&eng, 0x32, gap ? 8u : 9u);
        cobba_meas_engine_on_write(&eng, 0x04, 25u);
        CHECK(!eng.armed && !eng.stage);
    }
    Dsp54CobbaPar par = {0};
    Dsp54CobbaRegs regs = {0};
    dsp54_cobba_measure(&par, &regs, true, UINT32_MAX);
    CHECK(par.meas_a == 0xfff && par.meas_b == 0xfff);
    CHECK(regs.reg[5] == 0xfff && regs.reg[6] == 0xfff);
}

int cobba_meas_engine_contract_test(void)
{
    measurement_clock_test();
    static const char *const knob_names[] = {
        "DSP54_COSIM", "DSP54_COBBA", "DSP54_RF_CELLS",
        "DSP54_COBBA_AGC", "DSP54_COBBA_STATUS", "DSP54_COBBA_MEASA",
        "DSP54_COBBA_MEASB", "DSP54_COBBA_IQ", "DSP54_COBBA_REG5",
        "DSP54_COBBA_REG6",
    };
    char *saved[sizeof knob_names / sizeof knob_names[0]] = {0};
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    Dsp54Status ar_before, ar_after;
    uint32_t t;

    for (size_t i = 0; i < sizeof knob_names / sizeof knob_names[0]; ++i) {
        const char *v = getenv(knob_names[i]);
        if (v) saved[i] = strdup(v);
    }
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_COBBA", "1", 1);
    unsetenv("DSP54_COBBA_AGC");
    unsetenv("DSP54_COBBA_STATUS");
    unsetenv("DSP54_COBBA_MEASA");
    unsetenv("DSP54_COBBA_MEASB");
    unsetenv("DSP54_COBBA_IQ");
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    join_tune(c, 0x2727u); /* ARFCN 1 at -60 dBm, unlocked */
    CHECK(join_rf.handset.synth_arfcn == 1);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195Du, 0x0000u));
    CHECK(engine_195d(c) == 0x0000u);
    dsp54_status(c->dsp, &ar_before);

    /* Production strobe: pa49, pa50, pa4 as consecutive port writes. */
    t = (uint32_t)dsp54_elapsed_cycles(c->dsp);
    c54x_port_write(c, 0x31, 0x2727);
    c54x_port_write(c, 0x32, 0x0030);
    /* The serial engine keys the PA31 -> PA32 -> PA04 sequence; PA04's
     * value is ignored. Use the observed neutral P04 word under strict ROM4
     * preflight. */
    c54x_port_write(c, 0x04, 0x0000);
    /* Dwell not elapsed: a drain at strobe time changes nothing. */
    cobba_meas_engine_drain(c, t);
    CHECK(engine_195d(c) == 0x0000u);
    cobba_meas_engine_drain(c, t + COBBA_MEAS_ENGINE_DWELL_CLOCKS - 1u);
    CHECK(engine_195d(c) == 0x0000u);
    /* Five clocks elapsed with an unchanged retirement count. */
    cobba_meas_engine_drain(c, t + COBBA_MEAS_ENGINE_DWELL_CLOCKS);
    CHECK(engine_195d(c) == COBBA_MEAS_ENGINE_DONE_BITS);
    /* The bridge never advances the result pointer: live AR3 untouched. */
    dsp54_status(c->dsp, &ar_after);
    CHECK(ar_after.ar[3] == ar_before.ar[3]);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* No-strobe frozen: tune only, then drain far in the future. */
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    join_tune(c, 0x2727u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195Du, 0x0000u));
    t = (uint32_t)dsp54_elapsed_cycles(c->dsp);
    cobba_meas_engine_drain(c, t + 1000000u);
    CHECK(engine_195d(c) == 0x0000u);
    /* A pa4 long after any pa49/50 prefix is recurrent churn, not a
     * strobe: still frozen after the dwell. Direct unit call: the
     * production tune above leaves a live prefix at this test's frozen
     * core clock, so a production pa4 write here would genuinely complete
     * the strobe signature — the stale gap is the point under test. */
    cobba_meas_engine_on_write(&c->meas_engine, 0x04, t + 1000000u);
    cobba_meas_engine_drain(c,
                            t + 1000000u + COBBA_MEAS_ENGINE_DWELL_CLOCKS);
    CHECK(engine_195d(c) == 0x0000u);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Dead-air strobe: tuned channel unknown (below floor) completes the
     * dwell with DONE plus floor/unknown codes — no stale-strong hold —
     * and live AR3 is still untouched. */
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    join_tune(c, 0x2727u); /* latch serving codes first: the hold must not survive */
    CHECK(c54x_port_read(c, 0x3A) == 0x02F0);
    join_tune(c, 0x2729u); /* LEGACY N = 5030 + 3: unknown channel */
    CHECK(join_rf.handset.synth_arfcn == 3);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195Du, 0x0000u));
    dsp54_status(c->dsp, &ar_before);
    t = (uint32_t)dsp54_elapsed_cycles(c->dsp);
    c54x_port_write(c, 0x31, 0x2729);
    c54x_port_write(c, 0x32, 0x0030);
    c54x_port_write(c, 0x04, 0x0000);
    cobba_meas_engine_drain(c, t + COBBA_MEAS_ENGINE_DWELL_CLOCKS);
    CHECK(engine_195d(c) == COBBA_MEAS_ENGINE_DONE_BITS);
    CHECK(c54x_port_read(c, 0x3A) == 0x0000);
    CHECK(c54x_port_read(c, 0x3B) == 0x0000);
    CHECK(join_serial_reg(c, 5) == COBBA_REG5_DEFAULT);
    CHECK(join_serial_reg(c, 6) == COBBA_REG6_DEFAULT);
    dsp54_status(c->dsp, &ar_after);
    CHECK(ar_after.ar[3] == ar_before.ar[3]);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* 3210 camped-neighbor-excursion shape on the bridge side: camped on
     * GSM ch1, DCS neighbor excursion to ch731 (P31=4F84/P32=0030 under
     * P0C=0x0000 — the NSE-8 band byte selects the DCS leg), then the
     * split-handler strobe (PORTW 0x31/0x32/0x04 — the "pa49/50" in older
     * notes is the disassembler's decimal print of these same hex ports;
     * see the NSE-8 op02-handler block in re/dsp/block01.asm around
     * 0x16f0): the dwell must complete with DONE plus floor codes so the
     * ROM can tune back instead of waiting on a frozen gate forever
     * (3210 serving 80->02 loss shape). Live AR3 still untouched. */
    machine_init(&mach, &model_3210);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    join_attach_serving_rf(c, "1:-60,2:-80");
    c54x_port_write(c, 0x0C, 0x0000u); /* DCS leg for the excursion */
    c54x_port_write(c, 0x31, 0x4F84u);
    c54x_port_write(c, 0x32, 0x0030u);
    CHECK(join_rf.handset.synth_arfcn == 731);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195Du, 0x0000u));
    dsp54_status(c->dsp, &ar_before);
    t = (uint32_t)dsp54_elapsed_cycles(c->dsp);
    c54x_port_write(c, 0x31, 0x0000u);
    c54x_port_write(c, 0x32, 0x0000u);
    c54x_port_write(c, 0x04, 0x0000u);
    cobba_meas_engine_drain(c, t + COBBA_MEAS_ENGINE_DWELL_CLOCKS);
    CHECK(engine_195d(c) == COBBA_MEAS_ENGINE_DONE_BITS);
    CHECK(c54x_port_read(c, 0x3A) == 0x0000);
    CHECK(c54x_port_read(c, 0x3B) == 0x0000);
    dsp54_status(c->dsp, &ar_after);
    CHECK(ar_after.ar[3] == ar_before.ar[3]);
    cobba_rf_bind_radio(&c->tick_svc.radio, NULL);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    for (size_t i = 0; i < sizeof knob_names / sizeof knob_names[0]; ++i) {
        if (saved[i]) { setenv(knob_names[i], saved[i], 1); free(saved[i]); }
        else unsetenv(knob_names[i]);
    }
    return cobba_failures;
}
