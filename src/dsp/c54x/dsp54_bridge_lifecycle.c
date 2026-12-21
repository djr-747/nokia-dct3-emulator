#include "dsp54_descriptor_oracle.h"
/* dsp54_bridge_lifecycle: backend ownership and shared env config (Unit 11
 * final slice). Owns the active-context
 * pointer (dsp54_bridge_active_ctx), Dsp54HotEnv, c54x_lazy_init, the
 * owned-backend init/reset/destroy trio. The versioned D54SNAP envelope is
 * owned by dsp54_bridge_snapshot.c. */
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_ports_internal.h"
#include "mu4/board.h"
#include "mad2_dsp_c54x.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_trace_range.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "dsp54_bridge_image.h"
#include "harness/d2m_observe.h"
#include "dsp/mdi/mdi_trace.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_coded_xcch_tx.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "dsp54_rf_monitor_binding.h"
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
    dsp54_coded_xcch_tx_enable(&runtime->coded_xcch_tx.collector);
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
    dsp54_sync_probe_reset();
    g_bc_live = c ? c : &g_bc_default;
}

/* Snapshot restore already validated a live bridge context and must restore
 * the active pointer without resetting unrelated process-local diagnostics. */
void dsp54_bridge_snapshot_set_active_ctx(Dsp54BridgeCtx *ctx)
{
    g_bc_live = ctx;
}

extern void mad2_dsp_data_write(void *opaque, uint16_t addr,
                                uint16_t old_val, uint16_t new_val);
#include "dsp54_bridge_prelude.h"

/* Knobs consulted from the per-tick host pump or the HPI write path. Resolve
 * them once: getenv() already memoizes the underlying process lookup, but
 * keeping the hot-path decision in integers/pointers avoids even that cache
 * probe on every MCU step. The environment is intentionally run-stable. */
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

/* c54x_lazy_init resolves the bridge's startup knobs once per backend
 * context.  A process-lifetime boolean is incorrect here: a GUI warm reboot
 * destroys one Mad2/backend and creates another, and the new context must
 * receive the same cached startup configuration.  Keep the cache identity
 * explicit and clear it at lifecycle boundaries (init/destroy); reset of an
 * existing context intentionally retains its startup configuration. */
static Dsp54BridgeCtx *g_lazy_init_ctx;

void hot_env_lazy(void)
{
    if (g_hot_env.init)
        return;
    g_hot_env.init = 1;
    g_hot_env.hiwin = getenv("DSP54_HIWIN") ? 1 : 0;
    g_hot_env.xcchcap = getenv("DSP54_XCCHCAP") ? 1 : 0;
    g_hot_env.schtask2 = getenv("DSP54_SCHTASK2") ? 1 : 0;
    g_hot_env.rf_reset_bcchphase = getenv("DSP54_RF_RESET_BCCHPHASE") ? 1 : 0;
    g_hot_env.eqclear1984 = getenv("DSP54_EQCLEAR1984") ? 1 : 0;
    g_hot_env.ctsi_ledger = getenv("DSP54_CTSILEDGER") ? 1 : 0;
    g_hot_env.ctsi_ledger_legacy = getenv("DSP54_CTSILEDGER_LEGACY") ? 1 : 0;
    g_hot_env.ctsi_ledger_eventonly = getenv("DSP54_CTSILEDGER_EVENTONLY") ? 1 : 0;
    g_hot_env.ctsi_int2_window_lo = 0u;
    g_hot_env.ctsi_int2_window_hi = 0u;
    {
        /* Syntax is `lo,hi` (a hyphen is accepted for shell-friendly
         * handoff notes). Resolve the window once at startup. */
        const char *e = getenv("DSP54_CTSI_INT2_WINDOW");
        if (e && *e) {
            char *end;
            unsigned long lo = strtoul(e, &end, 0);
            if (end != e && (*end == ',' || *end == '-')) {
                const char *rest = end + 1;
                unsigned long hi = strtoul(rest, &end, 0);
                if (end != rest && *end == '\0' && lo <= hi) {
                    g_hot_env.ctsi_int2_window_on = 1;
                    g_hot_env.ctsi_int2_window_lo = (uint32_t)lo;
                    g_hot_env.ctsi_int2_window_hi = (uint32_t)hi;
                }
            }
        }
    }
    g_hot_env.ctsi_rearm_writebase =
        getenv("DSP54_CTSI_REARM_WRITEBASE") ? 1 : 0;
    g_hot_env.ctsi_mode4_terminal_anchor =
        getenv("DSP54_CTSI_MODE4_TERMINAL_ANCHOR") ? 1 : 0;
    g_hot_env.ctsi_slottrace_on = 0;
    g_hot_env.ctsi_slottrace_lo = 0u;
    g_hot_env.ctsi_slottrace_hi = 0u;
    {
        const char *st = getenv("DSP54_CTSI_SLOTTRACE");
        if (st && *st) {
            char *end;
            unsigned long lo = strtoul(st, &end, 0);
            if (end != st) {
                g_hot_env.ctsi_slottrace_lo = (uint32_t)lo;
                g_hot_env.ctsi_slottrace_hi = (uint32_t)lo;
                if (*end == ',') {
                    const char *rest = end + 1;
                    unsigned long hi = strtoul(rest, &end, 0);
                    if (end != rest)
                        g_hot_env.ctsi_slottrace_hi = (uint32_t)hi;
                }
                g_hot_env.ctsi_slottrace_on = 1;
            }
        }
    }
    g_hot_env.ctsi_expiry_no_unmask =
        getenv("DSP54_CTSI_EXPIRY_NO_UNMASK") ? 1 : 0;
    {
        const char *e = getenv("DSP54_CTSI_PRE_DSP_EXPIRY");
        g_hot_env.ctsi_pre_dsp_expiry =
            e && strcmp(e, "1") == 0;
    }
    /* Port 0x10 is still an unmodelled CTSI readback.  Keep its observer opt-in
     * and resolve the switch once; never walk the environment from the sample
     * or timer hot paths. */
    g_hot_env.ctsi_port10_trace = getenv("DSP54_CTSI_PORT10TRACE") ? 1 : 0;
    /* Diagnostic hypothesis only: expose the live 16-bit quarter-symbol
     * counter on port 0x10.  It is opt-in so the historical zero return stays
     * the production/default behavior until the ROM compare path validates
     * this interpretation. */
    g_hot_env.ctsi_port10_model = getenv("DSP54_CTSI_PORT10MODEL") ? 1 : 0;
    {
        const char *e = getenv("DSP54_CTSI_PORT0EMODEL");
        if (e && !strcmp(e, "latch"))
            g_hot_env.ctsi_port0e_model = 1;
        else if (e && !strcmp(e, "countdown"))
            g_hot_env.ctsi_port0e_model = 2;
    }
    g_hot_env.ctsi_port1315_trace =
        getenv("DSP54_CTSI_PORT1315TRACE") ? 1 : 0;
    /* Read-only port-0x0D/0x9934 observer.  This is the AGC/measurement
     * input used to choose the initial 4210-versus-500 port-0x0F arm.  Keep
     * it opt-in and capped so it cannot enter the RF/sample hot path. */
    g_hot_env.ctsi_port0d_trace =
        getenv("DSP54_CTSI_PORT0DTRACE") ? 1 : 0;
    /* Read-only port-0x0E observer.  The op=02 install caller uses this
     * surface under INTM, so record its value and prior bridge state before
     * treating it as a mere frame-length reload. */
    g_hot_env.ctsi_port0e_trace = getenv("DSP54_CTSI_PORT0ETRACE") ? 1 : 0;
    g_hot_env.ctsi_port0e_shadow_reload =
        getenv("DSP54_CTSI_0E_SHADOW_RELOAD") ? 1 : 0;
    g_hot_env.ctsi_counter_log_all =
        getenv("DSP54_CTSI_COUNTERLOG_ALL") ? 1 : 0;
    g_hot_env.ctsi_p03_close_trace =
        getenv("DSP54_P03_CLOSE_TRACE") ? 1 : 0;
    g_hot_env.ctsi_p03_completion_trace =
        getenv("DSP54_P03_COMPLETION_TRACE") ? 1 : 0;
    g_hot_env.ctsi_p29_sweep_trace =
        getenv("DSP54_CTSI_P29_SWEEP_TRACE") ? 1 : 0;
    g_hot_env.ctsi_p03_capture_hold_trace =
        getenv("DSP54_CTSI_P03_CAPTURE_HOLD_TRACE") ? 1 : 0;
    g_hot_env.rx_admission_trace =
        getenv("DSP54_RX_ADMISSION_TRACE") ? 1 : 0;
    g_hot_env.rach_tx_timing_trace =
        getenv("DSP54_RACH_TX_TIMING_TRACE") ? 1 : 0;
    g_hot_env.ctsi_p03_close_trace_max = 512u;
    {
        const char *e = getenv("DSP54_P03_CLOSE_TRACE_AFTER");
        if (e && *e)
            g_hot_env.ctsi_p03_close_trace_after = strtoull(e, NULL, 0);
        e = getenv("DSP54_P03_CLOSE_TRACE_MAX");
        if (e && *e) {
            unsigned long n = strtoul(e, NULL, 0);
            if (n >= 1u && n <= 100000u)
                g_hot_env.ctsi_p03_close_trace_max = (unsigned)n;
        }
    }
    g_hot_env.ctsi_epoch_trace =
        getenv("DSP54_CTSI_EPOCHTRACE") ? 1 : 0;
    g_hot_env.ctsi_fcch_epoch_trace =
        getenv("DSP54_FCCH_EPOCH_TRACE") ? 1 : 0;
    g_hot_env.ctsi_epoch_trace_max = 128u;
    {
        const char *e = getenv("DSP54_CTSI_EPOCHTRACE_MAX");
        if (e && *e) {
            unsigned long n = strtoul(e, 0, 0);
            if (n >= 8u && n <= 100000u)
                g_hot_env.ctsi_epoch_trace_max = (unsigned)n;
        }
    }
    g_hot_env.ctsi_counter_immediate_reload =
        getenv("DSP54_CTSI_COUNTER_IMMEDIATE_RELOAD") ? 1 : 0;
    {
        const char *e = getenv("DSP54_CTSI_249E_SHADOW_EDGES");
        if (e && *e) {
            unsigned long edges = strtoul(e, NULL, 0);
            if (edges >= 1u && edges <= 8u)
                g_hot_env.ctsi_counter_249e_shadow_edges = (unsigned)edges;
        }
    }
    g_hot_env.ctsi_counter_p0f_snapshot =
        getenv("DSP54_CTSI_COUNTER_P0F_SNAPSHOT") ? 1 : 0;
    /* Read-only port-0x0F lifecycle observer.  Keep this separate from the
     * CTSI arm ledger: the latter is acquisition-gated, while this trace is
     * useful for seeing the pre-lock compare that survives into mode 2. */
    g_hot_env.ctsi_port0f_trace = getenv("DSP54_CTSI_PORT0FTRACE") ? 1 : 0;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    g_hot_env.ctsi_58e0_frame_lo = 0u;
    g_hot_env.ctsi_58e0_frame_hi = 0xffffffffu;
    {
        const char *e = getenv("DSP54_CTSI_58E0TRACE");
        g_hot_env.ctsi_58e0_trace = (e && *e) ? 1 : 0;
        if (e && *e && strcmp(e, "1") != 0) {
            char *end;
            unsigned long lo = strtoul(e, &end, 0);
            if (end != e && *end == ',') {
                unsigned long hi = strtoul(end + 1, &end, 0);
                if (*end == '\0') {
                    g_hot_env.ctsi_58e0_frame_lo = (uint32_t)lo;
                    g_hot_env.ctsi_58e0_frame_hi = (uint32_t)hi;
                }
            }
        }
    }
#endif

    g_hot_env.ctsi_port12_trace = getenv("DSP54_CTSI_PORT12TRACE") ? 1 : 0;
    /* Diagnostic hypothesis only: preserve a still-pending CTSI compare epoch
     * when ROM rewrites port 0x0F.  The production/default model remains the
     * historical relative one-shot (deadline = now + N). */
    g_hot_env.ctsi_port0f_phased = getenv("DSP54_CTSI_0F_PHASED") ? 1 : 0;
    /* Narrow discriminator: preserve an already-future compare only after the
     * independent BTS has acquired SCH.  This does not alter FCCH startup,
     * where the global phased experiment was already disproven. */
    g_hot_env.ctsi_port0f_phased_postsch =
        getenv("DSP54_CTSI_0F_PHASED_POSTSCH") ? 1 : 0;
    /* Diagnostic hypothesis only: interpret a port-0x0F write as an absolute
     * compare value in the same modulo-16-bit quarter-symbol counter exposed
     * by port 0x10.  Keep this separate from the phased/reload experiment: it
     * is an A/B discriminator for the custom CTSI peripheral, never the default
     * contract. */
    g_hot_env.ctsi_port0f_absolute = getenv("DSP54_CTSI_0F_ABS") ? 1 : 0;
    g_hot_env.ctsi_port0f_epoch_absolute =
        getenv("DSP54_CTSI_0F_EPOCHABS") ? 1 : 0;
    /* Diagnostic hypothesis only: after serving-channel installation, treat
     * sub-frame port-0x0F values as compare positions in the live port-0x0E
     * frame epoch.  This is deliberately narrower than the rejected global
     * modulo-16-bit absolute candidate and leaves FCCH/SCH acquisition on the
     * historical relative model. */
    g_hot_env.ctsi_port0f_frameabs =
        getenv("DSP54_CTSI_0F_FRAMEABS") ? 1 : 0;
    g_hot_env.ctsi_epoch_compare =
        getenv("DSP54_CTSI_EPOCH_COMPARE") ? 1 : 0;
    g_hot_env.ctsi_port0f_script =
        getenv("DSP54_CTSI_0F_SCRIPT") ? 1 : 0;
    g_hot_env.ctsi_port0f_script_terminal =
        getenv("DSP54_CTSI_0F_SCRIPT_TERMINAL") ? 1 : 0;
    g_hot_env.ctsi_port0f_phasebank_eventonly =
        getenv("DSP54_CTSI_0F_PHASEBANK_EVENTONLY") ? 1 : 0;
    g_hot_env.ctsi_p0f_retained_bank_disable =
        getenv("DSP54_CTSI_RETAINED_BANK_DISABLE") ? 1 : 0;
    g_hot_env.ctsi_port0f_phasebank_full =
        getenv("DSP54_CTSI_0F_PHASEBANK_FULL") ? 1 : 0;
    g_hot_env.ctsi_port0f_persistent =
        getenv("DSP54_CTSI_0F_PERSISTENT") ? 1 : 0;
    g_hot_env.ctsi_shared_phase =
        getenv("DSP54_CTSI_SHARED_PHASE") ? 1 : 0;
    g_hot_env.ctsi_candidate = getenv("DSP54_CTSI_CANDIDATE") ? 1 : 0;
    g_hot_env.ctsi_unified = getenv("DSP54_CTSI_UNIFIED") ? 1 : 0;
    g_hot_env.ctsi_unified_raw_events =
        getenv("DSP54_CTSI_UNIFIED_RAW_EVENTS") ? 1 : 0;
    g_hot_env.ctsi_shadow_commit =
        getenv("DSP54_CTSI_SHADOW_COMMIT") ? 1 : 0;
    g_hot_env.ctsi_rx_block_align32 =
        getenv("DSP54_CTSI_RX_BLOCK_ALIGN32") ? 1 : 0;
    g_hot_env.ctsi_rx_block_counter_align32 =
        getenv("DSP54_CTSI_RX_BLOCK_COUNTER_ALIGN32") ? 1 : 0;
    g_hot_env.ctsi_rx_block_retain_phase =
        getenv("DSP54_CTSI_RX_BLOCK_RETAIN_PHASE") ? 1 : 0;
    g_hot_env.ctsi_rx_block_acq =
        getenv("DSP54_CTSI_RX_BLOCK_ACQ") ? 1 : 0;
    g_hot_env.ctsi_rx_block_async =
        getenv("DSP54_CTSI_RX_BLOCK_ASYNC") ? 1 : 0;
    g_hot_env.ctsi_rx_block_measure =
        getenv("DSP54_CTSI_RX_BLOCK_MEASURE") ? 1 : 0;
    g_hot_env.rf_capture_setup32 = rf_capture_setup32_resolve();
    g_hot_env.rf_capture_setup32_trace = rf_capture_setup32_trace_enabled();
    g_hot_env.rf_capture_setup32_trace_after = 0u;
    g_hot_env.rf_capture_setup32_trace_max = 256u;
    g_hot_env.rf_capture_setup32_trace_n = 0u;
    g_hot_env.rf_capture_p03_assigned_handoff =
        getenv("DSP54_RF_CAPTURE_P03_ASSIGNED_HANDOFF") ? 1 : 0;
    /* Standard co-sim sub-knob: default ON with DSP54_COSIM present, while an
     * explicit non-empty value (=0/=1) wins.  COBBA's capture_pipeline_on uses
     * the same header-local resolver, so the bridge and peripheral cannot
     * silently diverge when one side is initialized first. */
    g_hot_env.rf_capture_p03_pipeline = dsp54_cosim_subknob_enabled(
        "DSP54_RF_CAPTURE_P03_PIPELINE");
    g_hot_env.rf_capture_p03_setup_image =
        getenv("DSP54_RF_CAPTURE_P03_SETUP_IMAGE") ? 1 : 0;
    {
        const char *e = getenv("DSP54_RF_CAPTURE_SETUP32_TRACE_AFTER");
        if (e && *e)
            g_hot_env.rf_capture_setup32_trace_after = strtoull(e, NULL, 0);
        e = getenv("DSP54_RF_CAPTURE_SETUP32_TRACE_MAX");
        if (e && *e) {
            unsigned long n = strtoul(e, NULL, 0);
            if (n)
                g_hot_env.rf_capture_setup32_trace_max =
                    n > 4096u ? 4096u : (unsigned)n;
        }
    }
    g_hot_env.ctsi_int0_source_trace =
        getenv("DSP54_CTSI_INT0_SOURCE_TRACE") ? 1 : 0;
    {
        const char *e = getenv("DSP54_CTSI_INT0_SOURCE_TRACE_AFTER");
        if (e && *e)
            g_hot_env.ctsi_int0_source_trace_after = strtoull(e, NULL, 0);
    }
    g_hot_env.fcch_inject_at = 0u;
    g_hot_env.fcch_inject_qs = 1024u;
    g_hot_env.fcch_inject_every = 0u;
    g_hot_env.fcch_inject_next = 0u;
    g_hot_env.fcch_inject_structured = 0;
    {
        /* One var, at[:qs[:every[:struct_at]]]:
         * DSP54_FCCH_INJECT=44000000:420000:0:20000 starts the structured
         * cycle after 20000 held tone reads (0/absent = pure tone).
         * Single getenv keeps the diagnostic-policy count flat. */
        const char *e = getenv("DSP54_FCCH_INJECT");
        if (e && *e) {
            char *sep;
            g_hot_env.fcch_inject_at = strtoull(e, NULL, 0);
            g_hot_env.fcch_inject_next = g_hot_env.fcch_inject_at;
            sep = strchr(e, ':');
            if (sep && sep[1])
                g_hot_env.fcch_inject_qs =
                    (uint32_t)strtoul(sep + 1, NULL, 0);
            if (sep) {
                sep = strchr(sep + 1, ':');
                if (sep && sep[1])
                    g_hot_env.fcch_inject_every =
                        strtoull(sep + 1, NULL, 0);
                if (sep) {
                    sep = strchr(sep + 1, ':');
                    if (sep && sep[1])
                        g_hot_env.fcch_inject_structured =
                            (uint32_t)strtoul(sep + 1, NULL, 0);
                }
            }
        }
    }
    g_hot_env.ctsi_persist_frame =
        getenv("DSP54_CTSI_PERSIST_FRAME") ? 1 : 0;
    /* Standard co-sim sub-knob: free-frame timing follows the same resolver as
     * the P03 capture pipeline (explicit value wins; COSIM presence is the
     * default).  DSP54_COSIM itself remains presence-based in g_cosim. */
    g_hot_env.ctsi_freeframe = dsp54_cosim_subknob_enabled(
        "DSP54_CTSI_FREEFRAME");
    {
        const char *e = getenv("DSP54_CTSI_EPOCH_POLICY");
        if (e && !strcmp(e, "move"))
            g_hot_env.ctsi_epoch_policy = 1;
        else if (e && !strcmp(e, "cancel"))
            g_hot_env.ctsi_epoch_policy = 2;
        else if (e && !strcmp(e, "separate"))
            g_hot_env.ctsi_epoch_policy = 3;
    }
    g_hot_env.ctsi_align_air_phase =
        getenv("DSP54_CTSI_ALIGN_AIR_PHASE") ? 1 : 0;
    g_hot_env.ctsi_quantize_phase =
        getenv("DSP54_CTSI_QUANTIZE_PHASE") ? 1 : 0;
    g_hot_env.ctsi_fcch_local_map =
        getenv("DSP54_CTSI_FCCH_LOCAL_MAP") ? 1 : 0;
    g_hot_env.ctsi_shared_counter =
        getenv("DSP54_CTSI_SHARED_COUNTER") ? 1 : 0;
    g_hot_env.ctsi_shared_counter_terminal =
        getenv("DSP54_CTSI_SHARED_COUNTER_TERMINAL") ? 1 : 0;
    /* Reuse the existing persistent-frame executor only as an implementation
     * scaffold for this opt-in candidate.  The shared-counter path below
     * supplies the corrected local->air mapping and terminal policy; setting
     * these internal gates does not affect the default/off path. */
    if (g_hot_env.ctsi_shared_counter) {
        g_hot_env.ctsi_unified = 1;
        g_hot_env.ctsi_unified_raw_events = 1;
    }
    /* Diagnostic discriminator only: at the first independent-BTS mode-2
     * boundary, clear a stale ROM event-script cursor if it has already run
     * beyond the seven-entry DROM handler table.  This does not alter the
     * port-0F deadline or the BTS clock; it tests whether channel install
     * commits a fresh CTSI event bank before the inherited compare expires. */
    g_hot_env.ctsi_eventbank_reset =
        getenv("DSP54_CTSI_EVENTBANK_RESET") ? 1 : 0;
    /* Diagnostic discriminator only: clear a stale ROM event-script cursor at
     * the mode-10 -> mode-2 channel-install boundary, before the first
     * inherited CTSI compare can dispatch the next event.  This is separate
     * from CTSI_EVENTBANK_RESET, which intentionally runs at expiry to prove
     * that a late reset is insufficient. */
    g_hot_env.ctsi_eventbank_boundary_reset =
        getenv("DSP54_CTSI_EVENTBANK_BOUNDARY_RESET") ? 1 : 0;
    g_hot_env.ctsi_hold_presch_compare =
        getenv("DSP54_CTSI_HOLD_PRESCH_COMPARE") ? 1 : 0;
    g_hot_env.ctsi_eventbank_terminal_reset =
        getenv("DSP54_CTSI_EVENTBANK_TERMINAL_RESET") ? 1 : 0;
    g_hot_env.ctsi_terminal_defer =
        getenv("DSP54_CTSI_TERMINAL_DEFER") ? 1 : 0;
    g_hot_env.ctsi_hold_serving3800 =
        getenv("DSP54_CTSI_HOLD_SERVING_3800") ? 1 : 0;
    g_hot_env.ctsi_hold_terminal_service =
        getenv("DSP54_CTSI_HOLD_TERMINAL_SERVICE") ? 1 : 0;
    g_hot_env.port_audit_stop_bad_xcch =
        getenv("DSP54_PORTAUDIT_STOP_ON_FIRST_BAD_XCCH") ? 1 : 0;
    {
        const char *e = getenv("DSP54_PORT040BTRACE");
        g_hot_env.port040b_trace = e && *e;
        /* `post0050` is an observation filter, not a scheduling model. It
         * makes the legacy positive-control ledger compact enough to retain
         * the first real BCCH setup without spending its bounded quota during
         * acquisition. */
        g_hot_env.port040b_trace_post0050 =
            e && !strcmp(e, "post0050");
    }
    g_hot_env.p03schedtrace_left = 2048u;
    {
        const char *e = getenv("DSP54_P03SCHEDTRACE");
        if (e && *e) {
            char *end;
            unsigned long lo = strtoul(e, &end, 0);
            if (end != e) {
                g_hot_env.p03schedtrace_lo = (uint32_t)lo;
                g_hot_env.p03schedtrace_hi = (uint32_t)lo;
                if (*end == ',') {
                    const char *rest = end + 1;
                    unsigned long hi = strtoul(rest, &end, 0);
                    if (end != rest)
                        g_hot_env.p03schedtrace_hi = (uint32_t)hi;
                }
                g_hot_env.p03schedtrace_on = 1;
            }
        }
    }
    {
        const char *e = getenv("DSP54_RSSI_SWEEP_TRACE");
        if (e && *e) {
            char *end;
            unsigned long limit = strtoul(e, &end, 0);
            if (end != e && *end == '\0' && limit != 0u)
                g_hot_env.rssi_sweep_trace_limit =
                    limit > 1u ? (unsigned)limit : 256u;
        }
    }
    dsp54_portledger_env_lazy();
    /* Bounded P39/P3C observer. PORTLEDGER is independently bounded by its
     * explicit host-cycle range; this trace instead keys on the DSP's local
     * tuple frame at DARAM[0x0913]. Parsing is process-local and done once
     * here so no getenv/strtoul work reaches the P39 port hot path. */
    g_hot_env.p39trace_left = 1024u;
    {
        const char *e = getenv("DSP54_P39TRACE_FN");
        const char *host = getenv("DSP54_P39TRACE_HOST");
        const char *max = getenv("DSP54_P39TRACE_MAX");
        if (max && *max) {
            unsigned long n = strtoul(max, NULL, 0);
            if (n >= 1u && n <= 100000u)
                g_hot_env.p39trace_left = (unsigned)n;
        }
        if (e && *e) {
            char *end;
            unsigned long lo = strtoul(e, &end, 0);
            if (end != e && (*end == ',' || *end == '-')) {
                const char *rest = end + 1;
                unsigned long hi = strtoul(rest, &end, 0);
                if (end != rest && *end == '\0' && lo <= hi) {
                    g_hot_env.p39trace_on = 1;
                    g_hot_env.p39trace_lo = (uint32_t)lo;
                    g_hot_env.p39trace_hi = (uint32_t)hi;
                }
            } else if (end != e && *end == '\0') {
                g_hot_env.p39trace_on = 1;
                g_hot_env.p39trace_lo = g_hot_env.p39trace_hi = (uint32_t)lo;
            }
        }
        if (host && *host) {
            char *end;
            unsigned long long lo = strtoull(host, &end, 0);
            if (end != host && (*end == ',' || *end == '-')) {
                const char *rest = end + 1;
                unsigned long long hi = strtoull(rest, &end, 0);
                if (end != rest && *end == '\0' && lo <= hi) {
                    g_hot_env.p39trace_host_on = 1;
                    g_hot_env.p39trace_host_lo = (uint64_t)lo;
                    g_hot_env.p39trace_host_hi = (uint64_t)hi;
                }
            } else if (end != host && *end == '\0') {
                g_hot_env.p39trace_host_on = 1;
                g_hot_env.p39trace_host_lo = g_hot_env.p39trace_host_hi =
                    (uint64_t)lo;
            }
        }
    }
    {
        const char *e = getenv("DSP54_195BTRACE");
        if (e && *e) { /* parsed by dsp54_bridge_diag */ }
    }
    {
        const char *e = getenv("DSP54_RF_BTS_XCCH_DELAY_QS");
        g_hot_env.bts_xcch_delay_qs = (e && *e) ? strtoull(e, NULL, 0) : 0u;
    }
    g_hot_env.eqclear_n = getenv("DSP54_EQCLEAR_N");
    g_hot_env.eqset1987 = getenv("DSP54_EQSET1987");

    /* Promoted immutable-BTS handset timing contract.  These fields used to
     * be a collection of independent bring-up switches; together they now
     * describe one CTSI counter/compare block plus a p03-owned COBBA producer.
     * Keep the individual parsers above for non-BTS diagnostic replays, but a
     * normal fixed-BTS run must not require a recipe of environment knobs. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(g_cobba_rf_route);
    if (g_cobba_rf_route && cobba_rf_enabled(&cobba_owner)) {
        g_hot_env.ctsi_port0f_negative_preload = 1;
        g_hot_env.ctsi_counter_block = 1;
        /* P0F is the compare register for the running P10 counter.  The
         * resident event words are target phases inside the active P0E
         * period, not independent elapsed delays. */
        g_hot_env.ctsi_port0f_phasebank = 1;
        g_hot_env.ctsi_counter_shadow_reload = 1;
        g_hot_env.ctsi_counter_shadow_edges = 2u;
        g_hot_env.ctsi_rx_block_clock = 1;
        g_hot_env.ctsi_rx_block_suppress_frame_int0 = 1;
    }
    /* The measurement discriminator is one complete opt-in contract: it
     * enables the existing private p03 producer and its asynchronous service,
     * but never changes the default serving/acquisition predicates. */
    if (g_hot_env.ctsi_rx_block_measure) {
        g_hot_env.ctsi_rx_block_clock = 1;
        g_hot_env.ctsi_rx_block_async = 1;
        g_hot_env.ctsi_rx_block_suppress_frame_int0 = 1;
    }
    /* LB5: cache the epoch-candidate OR; the nine knobs mutate only
     * inside this initializer. */
    g_hot_env.ctsi_epoch_any =
        g_hot_env.ctsi_epoch_policy || g_hot_env.ctsi_epoch_compare ||
        g_hot_env.ctsi_port0f_epoch_absolute ||
        g_hot_env.ctsi_port0f_phasebank ||
        g_hot_env.ctsi_port0f_phasebank_full ||
        g_hot_env.ctsi_port0f_persistent ||
        g_hot_env.ctsi_shared_phase || g_hot_env.ctsi_unified ||
        g_hot_env.ctsi_shared_counter;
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

void c54x_lazy_init(Mad2 *m) {
    const Dsp54ImageSpec *image = NULL;
    bool fixed_clock = false;

    /* F-A: the bridge driver block lives in the per-Mad2 bridge ctx.
     * Stay before the g_state gate: the DSP core is process-global
     * while the ctx is per-Mad2, so a second machine must not inherit
     * the first machine's early return. */
    if (g_state) return;
    dsp54_sync_probe_reset();
    dsp54_diag_private_observation_audit_init();
    if (g_lazy_init_ctx != g_bc) {
        g_lazy_init_ctx = g_bc;
        g_cosim = getenv("DSP54_COSIM") ? 1 : 0;
        g_log   = getenv("DSP54_LOG") ? 1 : 0;
        /* DSP54_REALUP knob REMOVED: reset-gating is unconditional (the DSP only
         * steps under cosim, held until the firmware's 0x20002 release edge). */
        const char *r = getenv("DSP54_RATIO");
        if (r && *r) { int v = atoi(r); if (v > 0) { g_ratio_num = v; g_ratio_den = 1; fixed_clock = true; } }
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
                fixed_clock = true;
            }
        }
        const char *v = getenv("DSP54_INTVEC");
        if (v && *v) g_intvec = (int)strtol(v, 0, 0);
        else g_intvec = 25;  // [0x20008] bit1 -> vec 25 (0x3772: work flag
        // [0x866]|=2 + [0x870] mailbox + HINT ack). Vector-table ground truth (0xFF80
        // dump, 2026-06-10): vec 17/18/24 -> 0x3598 host-cmd ISR (only INT2/vec18
        // unmasked in IMR=0x52FD), vec 25 -> 0x3772. OPEN QUESTION (do not re-land
        // blindly): a "unified doorbell" (0x20008 bit1 -> vec18+vec25) lets ring posts
        // re-arm the dequeue (the disarm 0x3960/0x3969 reopens port2 bit1 for exactly
        // that) BUT the extra vec-25 wake at run-mode entry drives the scheduler's
        // message-copy (0x3EEE) on an EMPTY internal queue -> len 0 -> BRC=(0+1)/2-1
        // underflows to 0xFFFF -> 64K-word rptb smears DARAM 0x1200..0x25xx (speed-
        // invariant, RATIO 2/4/8). Candidate missing piece: the second doorbell ISR
        // 0x38B5 (checks [0x872]+[0x870]) which is NOT in the 0xFF80 vector table.
        const char *ir = getenv("DSP54_INTREPEAT"); if (ir && *ir) { int x = atoi(ir); if (x > 0) g_intrepeat = x; }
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
            g_bc->slottimer_last_match_plus_one = 0u;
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
                      image->protocol == DSP54_RF_PROTOCOL_ROM6) &&
            !fixed_clock)
            dsp54_enable_mad2_clock(g_dsp);
        if (g_bc && g_bc != &g_bc_default && loaded.image) {
            /* Capture the validated catalog binding before the first DSP
             * port callback. The dispatch tick projection may still be
             * stale during startup firmware register programming. */
            g_bc->selected_image_protocol = (uint8_t)loaded.image->protocol;
            g_bc->selected_image_protocol_valid = 1u;
            dsp54_accessory_power_on(&g_bc->accessory, dsp54_bridge_accif_baud(g_bc));
        }
    }
    /* Bind the selected RF endpoints before any DSP execution. */
    {
        Dsp54BridgeCtx *write_ctx = (Dsp54BridgeCtx *)m->dsp_backend;
        Dsp54RfRuntime *rf_runtime = write_ctx
            ? write_ctx->sem.rf_runtime : NULL;
        mad2_dsp_data_write_observers_init(g_dsp, rf_runtime);
    }
    dsp54_set_data_write_cb(g_dsp, mad2_dsp_data_write, m->dsp_backend);
    /* 9A-11: port callbacks take the bridge ctx as opaque (9A-10 data_write
     * precedent); host state resolves via the dispatch-fresh tick view. */
    dsp54_set_port_io_with_pc(g_dsp, c54x_port_read,
                              c54x_port_write_with_pc, m->dsp_backend);
    g_state = 1;
}

// DSP-region READ. In pass-through, delegate entirely to the legacy model. In co-sim, the
// boot/upload handshake is served by the legacy model (so the firmware uploads its blocks);
// only after upload completes — and only with DSP54_LIVE=1 — do HPI reads reflect the live
// C54x data RAM (where the real DSP posts its replies).

void c54x_reset_ctx(void *ctx, const DspHostServices *svc)
{
    Dsp54BridgeCtx *c = ctx;
    const struct Dct3Machine *mach = svc ? svc->observer.mach : NULL;
    Dsp54Sem startup;
    int startup_cosim, startup_cmdlevel, startup_hpivec;
    int startup_commlog;
    int startup_slottimer;
    long startup_slottimer_scale;
    uint32_t startup_rf_epoch;
    struct Mad2* m;
    if (!c)
        return;
    dsp54_sync_probe_reset();
    m = c->owner;
    dsp54_ring_snapshot_invalidate();
    native_d2m_observer_invalidate_snapshot(mach);
    /* Re-arm lifecycle state.  A reset retires the old core immediately so no
     * asynchronous producer can observe its HPI/DARAM or pending callbacks
     * while the owning Mad2 instance is being rebuilt. */
    if (c->dsp)
        mad2_dsp_data_write_observers_init(c->dsp, NULL);
    free(c->sem.rf_runtime);
    c->sem.rf_runtime = NULL;
    startup = c->sem;
    startup_cosim = c->cosim_active;
    startup_cmdlevel = c->cmdlevel_knob;
    startup_hpivec = c->hpivec;
    startup_commlog = c->commlog;
    startup_slottimer = c->slottimer_knob;
    startup_slottimer_scale = c->slottimer_scale;
    startup_rf_epoch = c->rf_frame_counter.counter.epoch_generation;
    if (c->dsp) {
        dsp54_descriptor_oracle_retire(c);
        dsp54_rf_monitor_invalidate_core_binding(c);
        dsp54_destroy(c->dsp);
        c->dsp = NULL;
    }
    /* Clear the whole execution/producer envelope, then restore only startup
     * policy caches.  This prevents a newly reset Mad2 from inheriting RF,
     * CTSI, COBBA, transaction, timer, or HPI state from the prior boot. */
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono, c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_RESET);
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESET, DSP54_RF_SCHEDULE_REASON_RESET);
    struct Mu4Board *music_board = c->accessory.controller.board;
    struct DspFbus *external = c->accessory.external;
    memset(c, 0, sizeof *c);
    mad2_dsp_c54x_bind_mu4(c, music_board);
    c->accessory.external = external;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    if (startup_rf_epoch)
        c->rf_frame_counter.counter.epoch_generation =
            startup_rf_epoch == UINT32_MAX ? 1u : startup_rf_epoch + 1u;
    dsp54_bridge_timed_output_init(&c->timed_output);
    dsp54_bridge_requests_init(&c->requests);
    c->owner = m;
    c->state = 0;
    c->cosim_active = startup_cosim;
    c->cmdlevel_knob = startup_cmdlevel;
    c->hpivec = startup_hpivec;
    c->commlog = startup_commlog;
    c->slottimer_knob = startup_slottimer;
    c->slottimer_scale = startup_slottimer_scale;
    c54x_backend_warm_reset_bind_p39_from_machine(c, mach);
    dsp54_ring_snapshot_invalidate();
    native_d2m_observer_invalidate_snapshot(mach);

    /* Preserve immutable startup policy already resolved for this context.
     * The remaining fields are execution/producer state and intentionally
     * remain zeroed. */
    c->sem.b195trace_on = startup.b195trace_on;
    c->sem.b195trace_lo = startup.b195trace_lo;
    c->sem.b195trace_hi = startup.b195trace_hi;
    c->sem.daramtrace_init = startup.daramtrace_init;
    c->sem.daramtrace_on = startup.daramtrace_on;
    c->sem.daramtrace_lo = startup.daramtrace_lo;
    c->sem.daramtrace_hi = startup.daramtrace_hi;
    c->sem.ratio_num = startup.ratio_num;
    c->sem.ratio_den = startup.ratio_den;
    c->sem.intvec = startup.intvec;
    c->sem.log = startup.log;
    c->sem.intrepeat = startup.intrepeat;
    c->sem.p27_init = startup.p27_init;
    c->sem.p27_on = startup.p27_on;
    c->sem.p27_val = startup.p27_val;
    c->sem.hwtrace = startup.hwtrace;
    c->sem.hwtrace_max = startup.hwtrace_max;
    c->sem.hwtrace_report_max = startup.hwtrace_report_max;
    c->sem.port1_addr = startup.port1_addr;
    c->sem.port1_waddr = startup.port1_waddr;
    c->sem.port2_addr = startup.port2_addr;
    c->sem.port2_waddr = startup.port2_waddr;
    c->sem.port_init = startup.port_init;
    c->sem.rflog = startup.rflog;
    c->sem.rfprodtrace = startup.rfprodtrace;
    c->sem.fcchpairtrace = startup.fcchpairtrace;
    c->sem.rf_nobcchalign = startup.rf_nobcchalign;
    c->sem.cobbalog = startup.cobbalog;
    c->sem.rf_windowtrace = startup.rf_windowtrace;
}

int c54x_backend_can_warm_reset(const Dsp54BridgeCtx *c)
{
    return c && c->state == 1 && c->dsp != NULL;
}

void c54x_backend_warm_reset_bind_p39(Dsp54BridgeCtx *c,
                                      const DspTickServices *tick_services)
{
    if (!c) return;
    c->p39.block_commit_cb = cobba_p39_block_commit;
    c->p39.block_commit_opaque = tick_services
        ? tick_services->radio.rf : NULL;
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
    dsp54_sync_probe_reset();
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono, c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_DESTROY);
    if (g_bc_live == c)
        g_bc_live = &g_bc_default;
    if (g_lazy_init_ctx == c)
        g_lazy_init_ctx = NULL;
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
    return dsp54_mu4_link_queue_key(&bridge->accessory.link, svc->clock.rtc_mono, raw, down);
}

bool dsp54_bridge_mu4_stereo(const void *ctx, bool *inserted)
{
    const Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !bridge->accessory.controller.board)
        return false;
    *inserted = mu4_board_stereo_inserted(bridge->accessory.controller.board);
    return true;
}

bool dsp54_bridge_mu4_set_stereo(void *ctx, bool inserted)
{
    Dsp54BridgeCtx *bridge = ctx;
    return bridge && dsp54_mu4_controller_set_stereo(&bridge->accessory.controller, inserted);
}

void dsp54_bridge_mu4_set_mono(void *ctx, bool inserted)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (bridge)
        dsp54_mu4_controller_set_mono(&bridge->accessory.controller, inserted);
}
