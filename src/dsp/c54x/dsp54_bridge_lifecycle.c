/* C54x backend lifetime, active handset and startup configuration. */
#include "dsp54_descriptor_oracle.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_tick.h"
#include "dsp54_bridge_stores.h"
#include "dsp54_bridge_ports_internal.h"
#include "mu4/board.h"
#include "mad2_dsp_c54x.h"
#include "dsp54_bridge_rf_edge.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "dsp54_bridge_image.h"
#include "dsp/host/dsp54_lifecycle_trace.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_coded_xcch_tx.h"
#include "dsp54_rf_monitor_binding.h"
#include "dsp54_rf_monitor_bridge.h"
#include <stddef.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>


static Dsp54BridgeCtx  g_bc_default;      /* inert zeros: state=0 ("untried"), dsp=0 */
static Dsp54BridgeCtx* g_bc_live = &g_bc_default;
Dsp54BridgeCtx *const *const dsp54_bridge_binding = &g_bc_live;
/* The program image is a lifecycle-owned static buffer in bridge_image.c.
 * Keep its exact oracle identity independently of the resettable context so
 * a DSP-only reset can retire/rebind the host oracle without reloading memory. */
static Dsp54BridgeCtx *g_oracle_bridge;
static const void *g_oracle_program;
static size_t g_oracle_program_bytes;
static int g_oracle_selected_rom6;
Dsp54BridgeCtx *dsp54_bridge_active_ctx(void) { return g_bc_live; }

void c54x_backend_bind_descriptor_oracle(Dsp54BridgeCtx *bridge, Dsp54 *dsp,
    const void *program, size_t program_bytes, int selected_rom6)
{
    g_oracle_bridge = bridge;
    g_oracle_program = program;
    g_oracle_program_bytes = program_bytes;
    g_oracle_selected_rom6 = selected_rom6;
    dsp54_descriptor_oracle_bind(bridge, dsp, program, program_bytes,
                                 selected_rom6);
}

static void rf_runtime_bind(Dsp54BridgeCtx *ctx,
                            const Dsp54BridgeImageLoadResult *loaded)
{
    Dsp54RfRuntime *runtime;
    if (!ctx)
        return;
    /* Detach any prior borrowed sidecar bitmap before rebinding this owner. */
    if (ctx->dsp)
        mad2_dsp_data_write_observers_init(ctx->dsp, NULL);
    free(ctx->sem.rf_runtime);
    ctx->sem.rf_runtime = NULL;
    if (ctx == &g_bc_default || !ctx->owner)
        return;
    runtime = (Dsp54RfRuntime *)calloc(1u, sizeof *runtime);
    if (!runtime)
        return;
    runtime->tx_lane_base = dsp54_bridge_tx_lane_base(
        loaded && loaded->image ? loaded->image->protocol
                                : DSP54_RF_PROTOCOL_UNKNOWN);
    dsp54_coded_xcch_tx_enable(&runtime->coded_xcch_tx);
    ctx->sem.rf_runtime = runtime;
}

Dsp54DiagRxConjugationRequestStatus
dsp54_diag_rx_conjugation_request_backend(
    void *backend_ctx, const void *owner_cookie,
    uint64_t current_master_cycle,
    uint64_t after_master_cycle, uint64_t until_master_cycle)
{
    Dsp54TxRamOracleOptions options;
    Dsp54DiagRxConjugationPolicy policy;
    Dsp54DiagRxConjugationState configured;
    Dsp54DiagRxConjugationStatus status;
    Dsp54RfRuntime *runtime;
    Dsp54BridgeCtx *ctx;
    int diagnostic_build = 0;

    if (!backend_ctx || !owner_cookie)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_NOT_BOUND;
    ctx = (Dsp54BridgeCtx *)backend_ctx;
    if ((const void *)ctx->owner != owner_cookie || !ctx->dsp ||
        !ctx->selected_image_protocol_valid)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_NOT_BOUND;
    if (current_master_cycle != ctx->tick_svc.clock.rtc_mono)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH;
    if (current_master_cycle < after_master_cycle)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_BEFORE_TARGET;
    runtime = ctx->sem.rf_runtime;
    if (runtime && runtime->rx_conjugation.enabled)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_ALREADY_ENABLED;

#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD
    diagnostic_build = 1;
#endif
    options = dsp54_tx_ram_oracle_options();
    memset(&policy, 0, sizeof policy);
    policy.diagnostic_build = diagnostic_build;
    policy.private_mutation_enabled = options.private_mutation_enabled;
    policy.requested = 1;
    policy.after_master_cycle = after_master_cycle;
    policy.until_master_cycle = until_master_cycle;
    policy.image_id = (Dsp54ImageId)ctx->tick_svc.radio.dsp_image_id;
    policy.protocol = (Dsp54RfProtocol)ctx->selected_image_protocol;
    status = dsp54_diag_rx_conjugation_configure(&configured, &policy);
    if (status != DSP54_DIAG_RX_CONJUGATION_ENABLED)
        return DSP54_DIAG_RX_CONJUGATION_REQUEST_REFUSED_POLICY;

    if (!runtime) {
        runtime = (Dsp54RfRuntime *)calloc(1u, sizeof *runtime);
        if (!runtime)
            return DSP54_DIAG_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED;
        ctx->sem.rf_runtime = runtime;
        mad2_dsp_data_write_observers_init(ctx->dsp, runtime);
    }
    runtime->rx_conjugation = configured;
    return DSP54_DIAG_RX_CONJUGATION_REQUEST_READY;
}

int dsp54_faithful(const char *name)
{
    const char *value = getenv(name);
    return value && *value ? atoi(value) : getenv("DSP54_COSIM") != NULL;
}

// Ownerless-alloc attach (10C flip, F-B3): the composition edge activates the
// freshly allocated context as the single live bridge. Destroy deactivates
// (see c54x_backend_destroy above).
void dsp54_bridge_activate_ctx(Dsp54BridgeCtx *c) {
    g_bc_live = c ? c : &g_bc_default;
}

/* Snapshot restore already validated a live bridge context and must restore
 * the active pointer without resetting unrelated process-local diagnostics. */
void dsp54_bridge_snapshot_set_active_ctx(Dsp54BridgeCtx *ctx)
{
    g_bc_live = ctx;
}

/* The native host samples settings once at startup. */
Dsp54HotEnv g_hot_env;

/* The observer binding is deliberately outside Dsp54BridgeCtx snapshots, so
 * a core reset/destroy must retire the caller-owned token before its bridge
 * address becomes stale. Reattach after reset; this also resets a monitor's
 * callback context and prevents a later detach from restoring over a new
 * binding installed on a recreated core. */
void dsp54_rf_monitor_invalidate_core_binding(Dsp54BridgeCtx *c)
{
    Dsp54RfMonitorBinding *binding;

    if (!c || !c->dsp)
        return;
    binding = dsp54_rf_monitor_binding_from_opaque(
        dsp54_port_opaque(c->dsp));
    if (!binding || binding->bridge != c)
        return;
    dsp54_rf_monitor_detach(binding);
}

void hot_env_lazy(void)
{
    if (g_hot_env.init)
        return;
    g_hot_env = dsp54_bridge_inputs();
    g_hot_env.cobba = dsp54_faithful("DSP54_COBBA");
    g_hot_env.rf_capture_setup32 = dsp54_faithful("DSP54_RF_CAPTURE_SETUP32");
    g_hot_env.rf_capture_p03_pipeline =
        dsp54_cosim_subknob_enabled("DSP54_RF_CAPTURE_P03_PIPELINE");
    g_hot_env.init = 1;
}

int dsp54_fcch_inject_due(const Dsp54HotEnv *env, uint64_t dsp_steps)
{
    return env->fcch_inject_at && env->fcch_inject_next &&
        dsp_steps >= env->fcch_inject_next;
}

void dsp54_fcch_inject_fired(Dsp54HotEnv *env, uint64_t dsp_steps)
{
    env->fcch_inject_next = env->fcch_inject_every ?
        dsp_steps + env->fcch_inject_every : 0u;
}

/* Monitor attach and detach preserve the original port subscriptions. */
void dsp54_bridge_connect_ports(Dsp54 *core, const Dsp54BridgeCtx *bridge, void *token)
{
    const Dsp54PortTrace *trace = &g_hot_env.port_trace;
    const Dsp54PortLog log = bridge->trace.policy.ports;
    const bool common = log.log || log.cobbalog ||
        dsp54_diag_commlog_level() || trace->remaining;
    const bool reads = common || (trace->p29 && !trace->writes_only) ||
        g_hot_env.ctsi_port10_trace || g_hot_env.ctsi_port0e_trace ||
        g_hot_env.ctsi_p03_completion_trace || g_hot_env.ctsi_port1315_trace;
    const bool writes = common || g_hot_env.p39trace_on ||
        trace->p29 || trace->p27_write || trace->setup ||
        g_hot_env.ctsi_port0e_trace || g_hot_env.ctsi_port0f_trace ||
        g_hot_env.ctsi_port12_trace || g_hot_env.ctsi_port1315_trace;
    dsp54_set_port_io_with_pc(core, reads ? dsp54_observed_port_read : c54x_port_read,
                              writes ? dsp54_observed_port_write : c54x_port_write_with_pc,
                              token);
}

void c54x_lazy_init(Mad2 *m) {
    const Dsp54ImageSpec *image = NULL;
    Dsp54Sem *sem = &g_bc->sem;

    /* The board retains startup policy when a reset replaces its DSP. */
    if (g_state) return;
    dsp54_diag_private_observation_audit_init();
    if (sem->clock_source == DSP54_CLOCK_UNCONFIGURED) {
        sem->clock_source = DSP54_CLOCK_FIRMWARE;
        g_cosim = getenv("DSP54_COSIM") ? 1 : 0;
        /* DSP54_REALUP knob REMOVED: reset-gating is unconditional (the DSP only
         * steps under cosim, held until the firmware's 0x20002 release edge). */
        const char *r = getenv("DSP54_RATIO");
        if (r && *r) {
            int v = atoi(r);
            if (v > 0) {
                g_ratio_num = v;
                g_ratio_den = 1;
                sem->clock_source = DSP54_CLOCK_FIXED;
            }
        }
        /* Keep the physical DSP/ARM ratio independent from the accumulator's
         * remainder pattern.  A pair such as 7/2 versus 14/4 has the same
         * long-run clock rate but different per-host-tick DSP quanta; it is a
         * bounded scheduler A/B, not a clock-rate experiment.  Resolve both
         * values once here so the hot tick never walks the environment. */
        const char *rn = getenv("DSP54_RATIO_NUM");
        const char *rd = getenv("DSP54_RATIO_DEN");
        if (rn && *rn && rd && *rd) {
            long n = strtol(rn, NULL, 0);
            long d = strtol(rd, NULL, 0);
            if (n > 0 && d > 0 && n <= 1000000L && d <= 1000000L) {
                g_ratio_num = (int)n;
                g_ratio_den = (int)d;
                sem->clock_source = DSP54_CLOCK_FIXED;
            }
        }
    }
    /* Consume the value selected by machine_init().  The image helper keeps
     * catalog/DROM I/O together and returns only immutable identity plus the
     * loaded byte count; lifecycle state remains owned by this function. */
    {
        Dsp54ImageSelection selection = { 0 };
        Dsp54BridgeImageLoadResult loaded;

        /* The full immutable load plan is machine-owned. Do not reconstruct
         * image identity or paths from environment after composition. */
        if (m)
            selection = machine_dsp_image_selection(m);
        if (g_bc && g_bc != &g_bc_default) {
            /* Never carry a previously installed family's timer binding
             * across a failed/retried image-install transaction. */
            g_bc->selected_image_protocol =
                (uint8_t)DSP54_RF_PROTOCOL_UNKNOWN;
            g_bc->selected_image_protocol_valid = 0u;
            g_bc->cmdlevel_sample_current = 0;
            dsp54_bridge_rf_counter_init(&g_bc->rf_frame_counter);
            dsp54_bridge_timed_output_init(&g_bc->timed_output);
        }
        if (dsp54_bridge_load_selected_image(&selection, g_log,
                                             &g_dsp, &loaded) != 0) {
            g_state = -1;
            return;
        }
        c54x_backend_bind_descriptor_oracle(g_bc, g_dsp, loaded.program_data,
            loaded.program_bytes, loaded.image &&
            loaded.image->protocol == DSP54_RF_PROTOCOL_ROM6);
        rf_runtime_bind(g_bc, &loaded);
        image = loaded.image;
        if (image && (image->protocol == DSP54_RF_PROTOCOL_ROM4 ||
                      image->protocol == DSP54_RF_PROTOCOL_ROM5 ||
                      image->protocol == DSP54_RF_PROTOCOL_ROM6)) {
            if (sem->clock_source == DSP54_CLOCK_FIRMWARE)
                dsp54_enable_mad2_clock(g_dsp);
            else if (g_cosim) {
                const Dsp54LifecycleTraceEvent event = {
                    .kind = DSP54_LIFECYCLE_TRACE_FIXED_CLOCK,
                    .ratio = g_ratio_num, .ratio_den = g_ratio_den,
                };
                dsp54_lifecycle_trace_emit(&event);
            }
        }
        if (g_bc && g_bc != &g_bc_default && loaded.image) {
            /* Capture the validated catalog binding before the first DSP
             * port callback. The dispatch tick projection may still be
             * stale during startup firmware register programming. */
            g_bc->selected_image_protocol = (uint8_t)loaded.image->protocol;
            g_bc->selected_image_protocol_valid = 1u;
            dsp54_bridge_counter_power_on(g_bc, 0u);
            dsp54_bridge_accif_start(g_bc);
        }
    }
    /* Bind the selected RF endpoints before any DSP execution. */
    {
        Dsp54BridgeCtx *write_ctx = (Dsp54BridgeCtx *)m->dsp_backend;
        Dsp54RfRuntime *rf_runtime = write_ctx
            ? write_ctx->sem.rf_runtime : NULL;
        mad2_dsp_data_write_observers_init(g_dsp, rf_runtime);
    }
    dsp54_bridge_bind_writer(g_dsp, m->dsp_backend);
    /* 9A-11: port callbacks take the bridge ctx as opaque (9A-10 data_write
     * precedent); host state resolves via the dispatch-fresh tick view. */
    dsp54_bridge_connect_ports(g_dsp, g_bc, m->dsp_backend);
    g_state = 1;
}

bool c54x_core_bound(const void *ctx)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return bridge && bridge->dsp;
}

int c54x_backend_can_warm_reset(const Dsp54BridgeCtx *c)
{
    return c && c->state == 1 && c->dsp != NULL;
}

void c54x_backend_bind_p39(Dsp54BridgeCtx *c)
{
    c->p39.block_commit_cb = cobba_p39_block_commit;
    c->p39.block_commit_opaque = &c->tick_svc.radio;
}

void c54x_backend_warm_reset_rebind_oracle(Dsp54BridgeCtx *c, Dsp54 *dsp)
{
    if (g_oracle_bridge == c && g_oracle_program &&
        g_oracle_program_bytes && g_oracle_selected_rom6)
        dsp54_descriptor_oracle_bind(c, dsp, g_oracle_program,
            g_oracle_program_bytes, g_oracle_selected_rom6);
}

void c54x_backend_destroy(void *ctx)
{
    Dsp54BridgeCtx *c = ctx;
    if (!c)
        return;
    if (g_oracle_bridge == c) {
        g_oracle_bridge = NULL;
        g_oracle_program = NULL;
        g_oracle_program_bytes = 0u;
        g_oracle_selected_rom6 = 0;
    }
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono, c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_DESTROY);
    if (g_bc_live == c)
        g_bc_live = &g_bc_default;
    if (c->dsp) {
        dsp54_descriptor_oracle_retire(c);
        dsp54_rf_monitor_invalidate_core_binding(c);
        dsp54_destroy(c->dsp);
        c->dsp = NULL;
    }
    free(c->sem.rf_runtime);
    c->sem.rf_runtime = NULL;
    free(c);
}

bool dsp54_bridge_mu4_key(void *ctx, const DspHostServices *svc, uint8_t raw, bool down)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !dsp54_bridge_requests_selected(bridge))
        return false;
    dsp54_mu4_controller_sync(&bridge->accessory.controller);
    if (mu4_board_has_u301(bridge->accessory.controller.board))
        return mu4_board_key(bridge->accessory.controller.board, raw, down);
    return dsp54_mu4_link_queue_key(&bridge->accessory.link, svc->clock.rtc_mono, raw, down);
}

bool dsp54_bridge_mu4_jack(const void *ctx, Mu4Jack jack, bool *inserted)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return bridge && mu4_board_jack(bridge->accessory.controller.board, jack, inserted);
}

bool dsp54_bridge_mu4_set_jack(void *ctx, Mu4Jack jack, bool inserted)
{
    Dsp54BridgeCtx *bridge = ctx;
    return bridge && dsp54_mu4_controller_set_jack(&bridge->accessory.controller, jack, inserted);
}
