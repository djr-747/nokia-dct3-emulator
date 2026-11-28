#include "dsp54_bridge_diag.h"
#include "dsp54_backend_internal.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_core_pointer_observer.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>
#include <errno.h>
#include "dct3_dsp54.h"
#include "mad2/cobba.h"
#include "hw/mad2/mad2.h"
#include "host/audio.h"
#include "dsp54_bridge_hpi.h"
#include "dsp/host/dsp_comm_trace.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "machine/dsp_domain.h"

static Dsp54PrivateObservationPolicy g_private_obs_policy;
static int g_diag_policy_initialized;
static int g_private_mutation_audit;
static int g_private_mutation_unlocked;
static uint64_t g_private_mutation_count;
static uint64_t g_private_mutation_allowed_count;
static int g_host_obs_audit;
static int g_host_obs_unlocked;
static uint64_t g_host_obs_count;
static uint64_t g_host_obs_allowed_count;
static int g_rf_alignment_trace_initialized;
static int g_rf_alignment_trace_on;
static unsigned g_rf_alignment_trace_max = 256u;
static uint64_t g_rf_alignment_trace_n;
static int g_rf_alignment_trace_after_set;
static int g_rf_alignment_trace_until_set;
static uint64_t g_rf_alignment_trace_after;
static uint64_t g_rf_alignment_trace_until;
static unsigned g_ctsi_log_n;
static unsigned g_ctsi_install_log_n;
static int g_ctsi_free_frame_trace = -1;
static unsigned g_ctsi_free_frame_trace_n;


/* DARAMREADTRACE observes the core's committed DATA-read edge.  Selection and
 * quota policy are supplied by the harness diagnostic edge. */
typedef struct {
    int initialized;
    int active;
    int pc_filter;
    uint32_t lo;
    uint32_t hi;
    uint32_t pc_lo;
    uint32_t pc_hi;
    uint64_t max;
    uint64_t emitted;
} Dsp54DaramReadTrace;

static Dsp54DaramReadTrace g_daramreadtrace;

static void daramreadtrace_init(void)
{
    const Dsp54DiagEdgeConfig *config;

    if (g_daramreadtrace.initialized)
        return;
    g_daramreadtrace.initialized = 1;
    config = dsp54_diag_edge_config();
    /* A live PC is private DSP state.  Refuse the whole observer unless the
     * explicit private-observation authority is present; redacted rows would
     * not satisfy this observer's exact-PC contract. */
    if (!dsp54_diag_private_observation_enabled())
        return;
    g_daramreadtrace.lo = config->daramread_lo;
    g_daramreadtrace.hi = config->daramread_hi;
    g_daramreadtrace.pc_filter = config->daramread_pc_filter;
    g_daramreadtrace.pc_lo = config->daramread_pc_lo;
    g_daramreadtrace.pc_hi = config->daramread_pc_hi;
    g_daramreadtrace.max = config->daramread_max;
    g_daramreadtrace.active = config->daramread_on;
}

static int daramreadtrace_match(uint32_t addr, uint16_t pc)
{
    if (!g_daramreadtrace.active || g_daramreadtrace.emitted >= g_daramreadtrace.max)
        return 0;
    if (addr < g_daramreadtrace.lo || addr > g_daramreadtrace.hi)
        return 0;
    if (g_daramreadtrace.pc_filter &&
        (pc < g_daramreadtrace.pc_lo || pc > g_daramreadtrace.pc_hi))
        return 0;
    return 1;
}

void dsp54_diag_daramreadtrace_edge(void *opaque, int space, int access,
                                    uint32_t addr, uint16_t value)
{
    Dsp54 *dsp = (Dsp54 *)opaque;
    Dsp54Status status;
    Dsp54BridgeCtx *ctx;
    uint64_t host_cycle = 0u;
    uint64_t rtc_mono = 0u;

    /* DARAM is the on-chip data window; MMR and DROM/peripheral reads are not
     * part of this observer even if a caller supplied a broad address range. */
    if (space != C54X_EDGE_SPACE_DATA || access != C54X_EDGE_ACCESS_READ ||
        addr < 0x0080u || addr >= C54X_OVLY_END_DEFAULT || !dsp)
        return;
    daramreadtrace_init();
    if (!g_daramreadtrace.active)
        return;
    dsp54_diag_status(dsp, &status);
    if (!daramreadtrace_match(addr, status.pc) ||
        !dsp54_diag_daramread_insn_admit(dsp54_insn_count(dsp)))
        return;
    ctx = dsp54_bridge_active_ctx();
    if (ctx) {
        host_cycle = ctx->sem.host_cycle;
        rtc_mono = ctx->tick_svc.clock.rtc_mono;
    }
    ++g_daramreadtrace.emitted;
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_DARAMREAD };
    event.data.daramread.insn = dsp54_insn_count(dsp);
    event.data.daramread.host = host_cycle;
    event.data.daramread.rtc = rtc_mono;
    event.data.daramread.pc = status.pc;
    event.data.daramread.addr = (uint16_t)(addr & UINT16_MAX);
    event.data.daramread.value = value;
    dsp54_diag_edge_emit(&event);
}

void dsp54_diag_daramreadtrace_install(struct Dsp54 *dsp)
{
    daramreadtrace_init();
    if (!g_daramreadtrace.active || !dsp || !dsp->s)
        return;
    /* c54x exposes one edge slot.  Preserve a pre-existing tape/edge
     * observer rather than silently replacing it; the read trace remains
     * fail-closed in that composition. */
    if (dsp->s->edge_hook &&
        dsp->s->edge_hook != dsp54_diag_daramreadtrace_edge)
        return;
    c54x_set_edge_hook(dsp->s, dsp54_diag_daramreadtrace_edge, dsp);
}
static int ctsi_free_frame_trace_enabled(void)
{
    if (g_ctsi_free_frame_trace < 0)
        g_ctsi_free_frame_trace =
            getenv("DSP54_CTSI_FREEFRAME_TRACE") ? 1 : 0;
    return g_ctsi_free_frame_trace;
}

int dsp54_diag_ctsi_counter_admit(int enabled)
{
    if (!enabled)
        return 0;
    return g_ctsi_log_n++ < 8192u;
}

int dsp54_diag_ctsi_install_admit(int enabled)
{
    return enabled && g_ctsi_install_log_n++ < 64u;
}



int dsp54_diag_ctsi_freeframe_admit(void)
{
    if (!ctsi_free_frame_trace_enabled())
        return 0;
    return g_ctsi_free_frame_trace_n++ < 64u;
}

void dsp54_diag_ctsi_install_reset(void)
{
    g_ctsi_install_log_n = 0u;
}

static void core_rf_state(C54xHostRfDiagState *out)
{
    CobbaRfContractState rf;

    if (!out)
        return;
    memset(out, 0, sizeof *out);
    dsp54_diag_rf_contract_state(&rf);
    out->sample_seq = rf.sample_seq;
    out->frame = rf.frame;
    out->pos = rf.pos;
    out->fifo_dropped = rf.fifo_dropped;
    out->fifo_underruns = rf.fifo_underruns;
    out->fifo_count = rf.fifo_count;
    out->detector_synced = rf.detector_synced;
    out->master_cycle = rf.master_cycle;
    out->master_qs = rf.master_qs;
    out->emitted_qs = rf.emitted_qs;
    out->bts_phase_qs = rf.bts_phase_qs;
    out->burst = rf.burst;
}

void dsp54_diag_install_core_observers(Dsp54RfProtocol selected_protocol)
{
    C54xHostDiagOps ops = {
        .rf_state = core_rf_state,
        .rf_last_frame = dsp54_diag_rf_last_frame,
        .rf_last_pos = dsp54_diag_rf_last_pos,
        .rf_last_burst = dsp54_diag_rf_last_burst,
        .rf_time = dsp54_diag_rf_time,
        .rf_fifo_count = dsp54_diag_rf_fifo_count,
        .rf_fifo_dropped = dsp54_diag_rf_fifo_dropped,
        .rf_fifo_underruns = dsp54_diag_rf_fifo_underruns,
        .rf_transport_last_seq = dsp54_diag_rf_transport_last_seq,
        .rf_fifo_prov_mode2_enabled = dsp54_diag_rf_fifo_prov_mode2_enabled,
        .rf_last_sample_provenance = dsp54_diag_rf_last_sample_provenance,
        .sch_burst = gsm_sch_burst,
        .core_pointer_clock = dsp54_diag_core_pointer_clock_stamp,
    };

    dsp54_core_pointer_observer_bind(&ops, selected_protocol);
    c54x_set_host_diag_ops(&ops);
    {
        Dsp54BridgeCtx *ctx = dsp54_bridge_active_ctx();
        if (ctx)
            dsp54_diag_daramreadtrace_install(ctx->dsp);
    }
}

static void private_obs_report(void)
{
    if (g_private_obs_policy.audit)
        fprintf(stderr,
                "[dsp54] PRIVATE-OBS-AUDIT count=%llu allowed=%llu\n",
                (unsigned long long)g_private_obs_policy.count,
                (unsigned long long)g_private_obs_policy.allowed_count);
    if (g_private_mutation_audit)
        fprintf(stderr,
                "[dsp54] PRIVATE-MUTATION-AUDIT count=%llu allowed=%llu\n",
                (unsigned long long)g_private_mutation_count,
                (unsigned long long)g_private_mutation_allowed_count);
    if (g_host_obs_audit)
        fprintf(stderr,
                "[dsp54] HOST-OBS-AUDIT count=%llu allowed=%llu\n",
                (unsigned long long)g_host_obs_count,
                (unsigned long long)g_host_obs_allowed_count);
}

void dsp54_diag_private_observation_audit_init(void)
{
    const char *e;

    if (g_diag_policy_initialized)
        return;
    g_diag_policy_initialized = 1;
    e = getenv("DSP54_PRIVATE_OBS_AUDIT");
    g_private_obs_policy.audit = e && *e && strtol(e, NULL, 0) != 0;
    e = getenv("DSP54_PRIVATE_OBS");
    g_private_obs_policy.unlocked = e && *e && strtol(e, NULL, 0) != 0;
    e = getenv("DSP54_PRIVATE_MUTATION_AUDIT");
    g_private_mutation_audit = e && *e && strtol(e, NULL, 0) != 0;
    e = getenv("DSP54_PRIVATE_MUTATION");
    g_private_mutation_unlocked = e && *e && strtol(e, NULL, 0) != 0;
    e = getenv("DSP54_HOST_OBS_AUDIT");
    g_host_obs_audit = e && *e && strtol(e, NULL, 0) != 0;
    e = getenv("DSP54_HOST_OBS");
    g_host_obs_unlocked = e && *e && strtol(e, NULL, 0) != 0;
    if (g_private_obs_policy.audit || g_private_mutation_audit ||
        g_host_obs_audit)
        atexit(private_obs_report);
}

int dsp54_diag_private_observation_enabled(void)
{
    dsp54_diag_private_observation_audit_init();
    return g_private_obs_policy.unlocked;
}

Dsp54PrivateObservationPolicy *dsp54_diag_private_observation_policy(void)
{
    return &g_private_obs_policy;
}

int dsp54_diag_host_observation_enabled(void)
{
    if (!g_diag_policy_initialized)
        dsp54_diag_private_observation_audit_init();
    return g_host_obs_unlocked;
}

Dsp54RfEdgePcStatus dsp54_rf_edge_private_pc_status(int core_ready,
                                                   uint16_t *pc)
{
    Dsp54RfEdgePcStatus status = DSP54_RF_EDGE_PC_PRIVATE_DISABLED;
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.unlocked)
        status = core_ready ? DSP54_RF_EDGE_PC_AVAILABLE
                            : DSP54_RF_EDGE_PC_CORE_UNAVAILABLE;
    if (pc)
        *pc = status == DSP54_RF_EDGE_PC_AVAILABLE ? dsp54_diag_pc() : 0u;
    return status;
}

void dsp54_diag_status(const struct Dsp54 *dsp, struct Dsp54Status *out)
{
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.count;
    if (!g_private_obs_policy.unlocked) {
        if (out)
            memset(out, 0, sizeof *out);
        return;
    }
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.allowed_count;
    dsp54_status(dsp, out);
}

#include "dsp/host/dsp54_descriptor_oracle.h"
#include "dsp54_rom6_request_symbols.h"

int dsp54_diag_rom6_request_observe(const struct Dsp54 *dsp, int image_bound,
                                    Dsp54Rom6RequestRow *row)
{
    if (!row)
        return 0;
    memset(row, 0, sizeof *row);
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.count;
    if (!dsp || !image_bound || !g_private_obs_policy.unlocked)
        return 0;
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.allowed_count;
    /* UNFAITHFULL diagnostic-only input eligibility. All four registered
     * cells have allocated DARAM backing; no redacted zero is admitted. The
     * caller polls between completed core slices, never concurrently. */
    row->raw_fill = dsp54_data_peek(dsp, DSP54_ROM6_RX_INITIAL_RAW_FILL_BLOCK_COUNT);
    row->kind = dsp54_data_peek(dsp, DSP54_ROM6_RX_REQUEST_KIND_FLAGS);
    row->parameter = dsp54_data_peek(dsp, DSP54_ROM6_RX_REQUEST_PARAMETER);
    row->opaque_work = dsp54_data_peek(dsp, DSP54_ROM6_RX_OPAQUE_PROCESSING_WORK);
    row->valid = 1u;
    return 1;
}

uint16_t dsp54_diag_data_peek(const struct Dsp54 *dsp, uint16_t addr)
{
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.count;
    if (!g_private_obs_policy.unlocked)
        return 0u;
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.allowed_count;
    return dsp54_data_peek(dsp, addr);
}

int dsp54_diag_p39_local_observe(const struct Dsp54 *dsp,
                                 uint16_t local[4], uint16_t *pc)
{
    Dsp54Status st;
    if (!dsp || !local)
        return 0;
    /* Deliberately narrow diagnostic authority.  This accessor is called only
     * after DSP54_P39TRACE_FN has enabled the bounded observer; it does not
     * modify the broad DSP54_PRIVATE_OBS gate or expose status/data elsewhere. */
    local[0] = dsp54_data_peek(dsp, 0x0913u);
    local[1] = dsp54_data_peek(dsp, 0x0914u);
    local[2] = dsp54_data_peek(dsp, 0x0915u);
    local[3] = dsp54_data_peek(dsp, 0x0916u);
    if (pc) {
        dsp54_status(dsp, &st);
        *pc = st.pc;
    }
    return 1;
}

uint32_t dsp54_diag_mcu_pc(const struct Mad2 *m)
{
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.count;
    if (!g_private_obs_policy.unlocked || !m)
        return 0u;
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.allowed_count;
    return m->cur_io_pc & 0x00ffffffu;
}

int dsp54_diag_core_event_observe(const struct C54xState *state,
                                  uint16_t ifr_before, uint16_t ifr_after,
                                  Dsp54CoreEventObservation *out)
{
    dsp54_diag_private_observation_audit_init();
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.count;
    if (!g_private_obs_policy.unlocked || !state || !out) {
        if (out)
            memset(out, 0, sizeof *out);
        return 0;
    }
    if (g_private_obs_policy.audit)
        ++g_private_obs_policy.allowed_count;
    out->pc = (uint16_t)state->pc;
    out->st1 = state->st1;
    out->imr = state->imr;
    out->pmst = state->pmst;
    out->ifr_before = ifr_before;
    out->ifr_after = ifr_after;
    out->ifr_known = (uint16_t)~state->ifr_unknown;
    out->idle = (uint8_t)state->idle;
    return 1;
}

static int private_mutation_admit(void)
{
    dsp54_diag_private_observation_audit_init();
    if (g_private_mutation_audit)
        ++g_private_mutation_count;
    if (!g_private_mutation_unlocked)
        return 0;
    if (g_private_mutation_audit)
        ++g_private_mutation_allowed_count;
    return 1;
}

int dsp54_diag_api_poke(struct Dsp54 *dsp, uint16_t word_offset,
                        uint16_t value)
{
    if (!private_mutation_admit())
        return 0;
    dsp54_api_poke(dsp, word_offset, value);
    return 1;
}

int dsp54_diag_data_poke(struct Dsp54 *dsp, uint16_t addr, uint16_t value)
{
    if (!private_mutation_admit())
        return 0;
    dsp54_data_poke(dsp, addr, value);
    return 1;
}

int host_obs_admit(void)
{
    dsp54_diag_private_observation_audit_init();

    if (g_host_obs_audit)
        ++g_host_obs_count;
    if (!g_host_obs_unlocked)
        return 0;
    if (g_host_obs_audit)
        ++g_host_obs_allowed_count;
    return 1;
}

static void rf_alignment_trace_lazy(void)
{
    const Dsp54DiagEdgeConfig *config;

    if (g_rf_alignment_trace_initialized)
        return;
    g_rf_alignment_trace_initialized = 1;
    config = dsp54_diag_edge_config();
    g_rf_alignment_trace_on = config->alignment_on;
    g_rf_alignment_trace_max = config->alignment_max;
    g_rf_alignment_trace_after_set = config->alignment_has_after;
    g_rf_alignment_trace_until_set = config->alignment_has_until;
    g_rf_alignment_trace_after = config->alignment_after;
    g_rf_alignment_trace_until = config->alignment_until;
    if (g_rf_alignment_trace_after_set && g_rf_alignment_trace_until_set &&
        g_rf_alignment_trace_after > g_rf_alignment_trace_until)
        g_rf_alignment_trace_on = 0;
}

int dsp54_diag_rf_alignment_trace_enabled(void)
{
    rf_alignment_trace_lazy();
    return g_rf_alignment_trace_on &&
           dsp54_diag_private_observation_enabled() &&
           g_rf_alignment_trace_n < g_rf_alignment_trace_max;
}

int dsp54_diag_rf_alignment_snapshot(struct CobbaRfContractState *out)
{
    if (!out)
        return 0;
    memset(out, 0, sizeof *out);
    if (!dsp54_diag_rf_alignment_trace_enabled())
        return 0;
    return dsp54_diag_rf_alignment_contract_state(out);
}

static Dsp54DiagEdgeRfState rf_alignment_state(
    const CobbaRfContractState *s)
{
    Dsp54DiagEdgeRfState state = {0};
    if (!s)
        return state;
    state.master_qs = s->master_qs;
    state.emitted_qs = s->emitted_qs;
    state.last_fcch_qs = s->last_fcch_qs;
    state.fcch_reference_qs = s->fcch_reference_qs;
    state.detector_local_qs = s->detector_local_qs;
    state.detector_air_qs = s->detector_air_qs;
    state.frame = s->frame;
    state.pos = s->pos;
    state.bts_phase_qs = s->bts_phase_qs;
    state.detector_synced = s->detector_synced;
    state.last_fcch_valid = s->last_fcch_valid;
    state.fcch_reference_valid = s->fcch_reference_valid;
    state.bts_timeline = s->bts_timeline;
    state.bts_locked = s->bts_locked;
    state.rx_enabled = s->rx_enabled;
    state.sch_capture_armed = s->sch_capture_armed;
    state.burst = s->burst;
    return state;
}

void dsp54_diag_rf_alignment_trace_emit(
    const char *edge, uint64_t host_cycle, uint64_t dsp_steps,
    uint64_t rtc_mono, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04, uint16_t p29, uint64_t local_qs, uint64_t origin_qs,
    uint32_t rx_origin_qs, const struct CobbaRfContractState *before,
    const struct CobbaRfContractState *after)
{
    rf_alignment_trace_lazy();
    if (!g_rf_alignment_trace_on ||
        !dsp54_diag_private_observation_enabled() ||
        (g_rf_alignment_trace_after_set &&
         host_cycle < g_rf_alignment_trace_after) ||
        (g_rf_alignment_trace_until_set &&
         host_cycle > g_rf_alignment_trace_until) ||
        g_rf_alignment_trace_n >= g_rf_alignment_trace_max)
        return;
    ++g_rf_alignment_trace_n;
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_ALIGNMENT };
    event.data.alignment.seq = g_rf_alignment_trace_n;
    event.data.alignment.host = host_cycle;
    event.data.alignment.dsp = dsp_steps;
    event.data.alignment.rtc = rtc_mono;
    event.data.alignment.p03_old = p03_old;
    event.data.alignment.p03_new = p03_new;
    event.data.alignment.p04 = p04;
    event.data.alignment.p29 = p29;
    event.data.alignment.local_qs = local_qs;
    event.data.alignment.origin_qs = origin_qs;
    event.data.alignment.rx_origin_qs = rx_origin_qs;
    event.data.alignment.edge = edge;
    event.data.alignment.before_valid = before != NULL;
    event.data.alignment.after_valid = after != NULL;
    event.data.alignment.before = rf_alignment_state(before);
    event.data.alignment.after = rf_alignment_state(after);
    dsp54_diag_edge_emit(&event);
}

uint64_t dsp54_diag_rf_alignment_trace_count(void)
{
    return g_rf_alignment_trace_n;
}

int dsp54_diag_rf_alignment_trace_saturated(void)
{
    rf_alignment_trace_lazy();
    return g_rf_alignment_trace_n >= g_rf_alignment_trace_max;
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_diag_rf_alignment_trace_test_reset(void)
{
    g_rf_alignment_trace_initialized = 0;
    g_rf_alignment_trace_on = 0;
    g_rf_alignment_trace_max = 256u;
    g_rf_alignment_trace_n = 0u;
    g_rf_alignment_trace_after_set = 0;
    g_rf_alignment_trace_until_set = 0;
    g_rf_alignment_trace_after = 0u;
    g_rf_alignment_trace_until = 0u;
    dsp54_diag_edge_config_reset();
}
#endif

/* Active-machine routing for the diag seams (refactor Phase 6 flip): NULL
 * until mad2_init binds the live machine; every seam below fails closed on
 * NULL exactly like a locked admission gate. */
static CobbaRfState *diag_rf(void) {
    return (host_obs_admit() && g_cobba_rf_route) ? g_cobba_rf_route : 0;
}

void *dsp54_diag_rf_route(void)
{
    return diag_rf();
}

void dsp54_diag_rf_contract_peek(struct CobbaRfOwner *owner,
                                 struct CobbaRfContractState *out)
{
    if (!out)
        return;
    if (!owner) {
        memset(out, 0, sizeof *out);
        return;
    }
    cobba_rf_contract_peek_state(owner, out);
}

/* Instance-routed gated contract peek for bridge behavioral sites (refactor
 * Phase 6 flip). Body lives here (complete Mad2/CobbaRf types); decl in
 * dsp54_bridge_internal.h. */
void bridge_rf_contract_peek(struct CobbaRfState *rf,
                             struct CobbaRfContractState *out) {
    if (!host_obs_admit()) {
        if (out) memset(out, 0, sizeof *out);
        return;
    }
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    dsp54_diag_rf_contract_peek(&owner, out);
}


/* Observation-only mirror populated by the core's own DARAM write callback.
 * The RF window ledger must not peek resident memory to classify a window:
 * mode, descriptor and receive-count transitions are already explicit core
 * write events.  These labels never feed scheduling, FIFO production or RF
 * content. */
static uint16_t g_rf_window_mode_write;
static uint16_t g_rf_window_desc_write;
static uint16_t g_rf_window_count_write;
static uint16_t g_rf_window_b1_write;
static unsigned g_rf_window_mode_seen;
static unsigned g_rf_window_desc_seen;
static unsigned g_rf_window_count_seen;

void dsp54_diag_rf_window_note_core_write(uint16_t addr, uint16_t new_val)
{
    if (addr == 0x00ACu) {
        g_rf_window_mode_write = new_val;
        g_rf_window_mode_seen = 1u;
    } else if (addr == 0x194Cu) {
        g_rf_window_desc_write = new_val;
        g_rf_window_desc_seen = 1u;
    } else if (addr == 0x00AFu) {
        g_rf_window_count_write = new_val;
        g_rf_window_count_seen = 1u;
    } else if (addr == 0x00B1u) {
        g_rf_window_b1_write = new_val;
    }
}

int dsp54_diag_rf_window_mode_desc_state(uint16_t *mode, uint16_t *desc)
{
    if (mode)
        *mode = g_rf_window_mode_write;
    if (desc)
        *desc = g_rf_window_desc_write;
    return g_rf_window_mode_seen && g_rf_window_desc_seen;
}

int rf_window_core_state(uint16_t *mode, uint16_t *desc,
                         uint16_t *count, uint16_t *b1)
{
    if (mode)
        *mode = g_rf_window_mode_write;
    if (desc)
        *desc = g_rf_window_desc_write;
    if (count)
        *count = g_rf_window_count_write;
    if (b1)
        *b1 = g_rf_window_b1_write;
    return g_rf_window_mode_seen && g_rf_window_desc_seen &&
           g_rf_window_count_seen;
}

/* ---- 195BWRITE ---- */
static int g_b195_on;
static uint32_t g_b195_lo, g_b195_hi;

void dsp54_diag_195b_write(struct Dsp54* dsp, uint16_t old_val,
                           uint16_t new_val)
{
    if (!g_b195_on) {
        const char *e = getenv("DSP54_195BTRACE");
        if (e && *e) {
            char *end;
            g_b195_on = 1;
            g_b195_lo = 0;
            g_b195_hi = 0xffffffffu;
            (void)strtoul(e, &end, 0);
            if (end != e && *end == ',') {
                g_b195_lo = (uint32_t)strtoul(e, &end, 0);
                g_b195_hi = (uint32_t)strtoul(end + 1, &end, 0);
            }
        }
    }
    if (!g_b195_on || !dsp)
        return;
    CobbaRfContractState rf;
    Dsp54Status st;
    dsp54_diag_rf_contract_state(&rf);
    if (rf.frame < g_b195_lo || rf.frame > g_b195_hi)
        return;
    dsp54_diag_status(dsp, &st);
    fprintf(stderr,
            "[dsp54] 195BWRITE pc=%04x old=%04x new=%04x mode=%04x desc=%04x "
            "air=%u/%u/%c ifr=%04x imr=%04x st1=%04x st_ifr_known=%04x\n",
            st.pc, old_val, new_val,
            dsp54_diag_data_peek(dsp, 0x00ACu), dsp54_diag_data_peek(dsp, 0x194Cu),
            rf.frame, rf.pos, rf.burst ? rf.burst : '-', st.ifr, st.imr,
            0u, st.ifr_known);
}

/* ---- HWTRACE bounded-trace quotas ---- */
static int g_hw_knob = -1;                 /* -1 unparsed */
static unsigned g_hw_max = 512u;
static unsigned g_hw_report_max = 64u;
static unsigned g_hw_q[DSP54_DIAG_Q_KIND_COUNT];
static unsigned g_hw_report_n;

static void hw_lazy(void)
{
    if (g_hw_knob >= 0) return;
    const char *e = getenv("DSP54_HWTRACE");
    g_hw_knob = (e && *e && strtol(e, NULL, 0) != 0) ? 1 : 0;
    e = getenv("DSP54_HWTRACE_MAX");
    if (e && *e) { long v = strtol(e, NULL, 0); if (v > 0) g_hw_max = (unsigned)v; }
    if (g_hw_knob)
        fprintf(stderr, "[hwtrace] enabled cap=%u\n", g_hw_max);
}

int dsp54_diag_hwtrace_active(void)
{
    hw_lazy();
    return g_hw_knob;
}

unsigned *dsp54_diag_hwtrace_quota(Dsp54DiagQuota q)
{
    return &g_hw_q[q];
}

int dsp54_diag_hwtrace_take(unsigned *count)
{
    hw_lazy();
    if (!g_hw_knob || *count >= g_hw_max)
        return 0;
    ++*count;
    return 1;
}

int dsp54_diag_hwtrace_take_report(void)
{
    hw_lazy();
    unsigned max = g_hw_max < g_hw_report_max ? g_hw_max : g_hw_report_max;
    if (!g_hw_knob || g_hw_report_n >= max)
        return 0;
    ++g_hw_report_n;
    return 1;
}

/* ---- DSPIFAUDIT ---- */
void dsp54_diag_dspif_audit(uint64_t dsp_steps, uint32_t mcu_pc,
                            const char* dir,
                            uint32_t addr, int size, uint32_t value)
{
    static int en = -1; static int n = 0;
    if (en < 0) en = getenv("DSP54_DSPIFAUDIT") ? 1 : 0;
    if (!en || n >= 400) return;
    if (!((addr >= 0x00030000u && addr < 0x00030040u) ||
          (addr >= 0x00040000u && addr < 0x00040040u))) return;
    fprintf(stderr, "[dspif-audit] @%-9llu %s [%05X] %s 0x%04X sz=%d mcu_pc=0x%06X (#%d)\n",
            (unsigned long long)dsp_steps, dir, addr,
            dir[0]=='W' ? "<=" : "->", (uint16_t)value, size,
            mcu_pc & 0xFFFFFFu, n);
    n++;
}

/* ---- COMMLOG: unified MCU<->DSP comms trace (DSP54_COMMLOG) ---- */
static uint16_t g_rd_last[0x100];
static uint8_t  g_rd_seen[0x100];

int dsp54_diag_commlog_level(void)
{
    return dsp54_comm_trace_level();
}

static int cl_is_signal(uint32_t k) {
    // MBOX0/MBOX1 (0x7F/0x80) are the per-block upload ping-pong (~4 writes/block) — level 2 only.
    // 0x54/0x55 = the host-command API channel (request word [0x100A8]=port1-read / accept mask
    // [0x100AA]=port2 — the settled mapping, what CMDLEVEL watches); 0x70 = the [0x870] API
    // mailbox (vec25 doorbell command cell); 0x5D = the [0x85D] audio/tone command.
    return k==0x02 || k==0x03 || k==0x52 || k==0x53 || k==0x54 || k==0x55 || k==0x5D ||
           k==0x70 || k==0x71 || k==0x72 ||
           (k>=0x7B && k<=0x7E) || k==0x81 || k==0xE4 || k==0xE5;
}

void dsp54_diag_commlog_read_cell(struct Dsp54* dsp, uint64_t dsp_steps,
                                  uint32_t mcu_pc,
                                  uint32_t addr)
{
    int lvl = dsp54_diag_commlog_level();
    if (!lvl || !dsp || addr < DSP54_HPI_LO || addr > DSP54_HPI_HI) return;
    uint32_t k = dsp54_hpi_word_index(addr);
    int interesting = (k==0x02||k==0x03||k==0x71||k==0x72||k==0xE4||k==0xE5
                       || (lvl>=2 && (k==0x7F||k==0x80||k==0x81)));
    if (!(interesting && k < 0x100)) return;
    uint16_t cur = dsp54_diag_data_peek(dsp, (uint16_t)(0x800u + k));
    if (!g_rd_seen[k] || g_rd_last[k] != cur) {
        Dsp54CommTraceEvent event = {0};

        g_rd_seen[k] = 1; g_rd_last[k] = cur;
        event.kind = DSP54_COMM_TRACE_READ;
        event.dsp_steps = dsp_steps;
        event.addr = addr;
        event.word_index = k;
        event.value = cur;
        event.mcu_pc = mcu_pc;
        dsp54_comm_trace_emit(&event);
    }
}

void dsp54_diag_commlog_write(uint64_t dsp_steps, uint32_t mcu_pc,
                              uint32_t addr,
                              int size, uint32_t value)
{
    int lvl = dsp54_diag_commlog_level();
    int emit = 0;
    if (!lvl) return;
    uint16_t v16 = (size >= 2) ? (uint16_t)value : (uint16_t)(value & 0xFF);
    Dsp54CommTraceEvent event = {0};

    event.dsp_steps = dsp_steps;
    event.addr = addr;
    event.value = v16;
    event.mcu_pc = mcu_pc;
    if (addr == 0x00020002u) {
        event.kind = DSP54_COMM_TRACE_RESET_CTRL;
        emit = 1;
    } else if (addr == 0x00020003u) {
        event.kind = DSP54_COMM_TRACE_CTSI_WDT;
        emit = 1;
    } else if (addr == 0x00030000u || addr == 0x00030001u) {
        /* DSPIF HPIC access; the separate MCU ARM FIQ block is at 0x20008..0x2000B. */
        event.kind = DSP54_COMM_TRACE_DSPINT;
        emit = 1;
    } else if (addr >= DSP54_HPI_LO && addr <= DSP54_HPI_HI) {
        uint32_t k = (addr - DSP54_HPI_LO) >> 1;
        if (lvl >= 2 || cl_is_signal(k)) {
            event.kind = DSP54_COMM_TRACE_HPI_WRITE;
            event.word_index = k;
            emit = 1;
        } else {
            return;
        }
    }
    if (emit)
        dsp54_comm_trace_emit(&event);
}

void dsp54_diag_commlog_portr(uint64_t dsp_steps, unsigned pa, uint16_t rv)
{
    if (!dsp54_diag_commlog_level()) return;
    static unsigned nrd; if (++nrd <= 256)
    {
        Dsp54CommTraceEvent event = {
            .kind = DSP54_COMM_TRACE_PORTR,
            .dsp_steps = dsp_steps,
            .value = rv,
            .dsp_pc = dsp54_diag_pc(),
            .pa = (uint16_t)pa,
        };
        dsp54_comm_trace_emit(&event);
    }
}

void dsp54_diag_commlog_portw(uint64_t dsp_steps, unsigned pa, uint16_t val)
{
    if (!dsp54_diag_commlog_level()) return;
    Dsp54CommTraceEvent event = {
        .kind = DSP54_COMM_TRACE_PORTW,
        .dsp_steps = dsp_steps,
        .value = val,
        .dsp_pc = dsp54_diag_pc(),
        .pa = (uint16_t)pa,
    };
    dsp54_comm_trace_emit(&event);
}

void dsp54_diag_commlog_hint(uint64_t dsp_steps, int edge, unsigned long long e)
{
    if (!dsp54_diag_commlog_level() || !edge) return;
    Dsp54CommTraceEvent event = {
        .kind = DSP54_COMM_TRACE_HINT,
        .dsp_steps = dsp_steps,
        .edge = e,
        .dsp_pc = dsp54_diag_pc(),
    };
    dsp54_comm_trace_emit(&event);
}

void dsp54_diag_commlog_ringtick(struct Dsp54* dsp, uint64_t dsp_steps)
{
    if (!dsp54_diag_commlog_level() || !dsp) return;
    static const uint16_t W[] = { 0xE4, 0xE5, 0x02, 0x03, 0x71 };
    static uint16_t last[5]; static uint8_t seen[5];
    for (int i = 0; i < 5; i++) {
        uint16_t cur = dsp54_diag_data_peek(dsp, (uint16_t)(0x800u + W[i]));
        if (!seen[i] || last[i] != cur) {
            if (seen[i]) {
                Dsp54CommTraceEvent event = {
                    .kind = DSP54_COMM_TRACE_RINGTICK,
                    .dsp_steps = dsp_steps,
                    .word_index = W[i],
                    .value = cur,
                    .old_value = last[i],
                    .dsp_pc = dsp54_diag_pc(),
                };
                dsp54_comm_trace_emit(&event);
            }
            seen[i] = 1; last[i] = cur;
        }
    }
}

/* ---- write-path observers: INITLOG / HIWIN / WRSCAN ---- */
static void initlog_write(const struct Mad2* m, uint32_t addr, int size,
                          uint32_t value)
{
    static int il = -1;
    if (il < 0) il = getenv("DSP54_INITLOG") ? 1 : 0;
    if (!il) return;
    {
        uint16_t v16 = (size >= 2) ? (uint16_t)value : (uint16_t)(value & 0xFF);
        unsigned long long st = (unsigned long long)m->dsp_steps;
        if (addr == 0x00020002u || addr == 0x00020003u)
            fprintf(stderr, "[init] @%-9llu RESET-CTRL 0x20002 <= 0x%02X (bit0/release=%d)\n", st, v16 & 0xFF, (int)(v16 & 1));
        else if ((addr == 0x00030000u || addr == 0x00030001u) && (v16 & 0x04))
            fprintf(stderr, "[init] @%-9llu DSPINT doorbell (MCU->DSP INT, 0x30000 bit2)\n", st);
        else if (addr >= 0x10000u && addr <= 0x10FFFu) {
            uint32_t k = (addr - 0x10000u) >> 1;
            const char *nm = (k==0x52)?"MDISND_TAIL":(k==0x53)?"MDISND_HEAD":(k==0x71)?"UPLOADREQUEST":
                             (k==0x72)?"UPLOADREPLY":(k>=0x7B&&k<=0x7F)?"UPLOADHEADER":(k==0x80)?"PORT2/mbox":
                             (k==0x81)?"PORT1/cmd":(k==0xE4)?"MDIRCV_TAIL":(k==0xE5)?"MDIRCV_HEAD":0;
            if (nm) fprintf(stderr, "[init] @%-9llu %-13s word 0x%02X (mcu 0x%05X) <= 0x%04X\n", st, nm, k, addr, v16);
        }
    }
}

static unsigned hw_n_total;

static void hiwin_write(const struct Mad2* m, uint32_t addr, uint32_t value)
{
    if (!(addr >= 0x11000u && addr < 0x15000u)) return;
    if (hw_n_total < 16) fprintf(stderr, "[dsp54] HIWIN write mcu=0x%05X (dsp word 0x%04X) = 0x%04X @step %lluk\n",
                           addr, (addr-0x10000u)>>1, (uint16_t)value,
                           (unsigned long long)(m->dsp_steps/1000));
    hw_n_total++;
    if (m->dsp_steps > 6000000u && hw_n_total &&
        (hw_n_total % 100000 == 0 || hw_n_total == 17))
        fprintf(stderr, "[dsp54] HIWIN total writes so far: %u\n", hw_n_total);
}

static int ws_init; static int ws_on; static int ws_dumped;
static uint64_t ws_at = 8000000u;
static uint32_t *ws_a; static uint32_t *ws_c; static int ws_n;

static void wrscan_write(const struct Mad2* m, uint32_t addr, int cosim)
{
    if (!ws_init) { ws_init = 1; const char *p = getenv("DSP54_WRSCAN");
        if (p && *p) { ws_on = 1; long v = strtol(p,0,0);
            if (v>1) ws_at=(uint64_t)v;
            ws_a = calloc(4096,sizeof *ws_a); ws_c = calloc(4096,sizeof *ws_c); } }
    if (!ws_on || !ws_a) return;
    int found = 0;
    for (int i=0;i<ws_n;i++) if (ws_a[i]==addr) { ws_c[i]++; found=1; break; }
    if (!found && ws_n<4096) { ws_a[ws_n]=addr; ws_c[ws_n]=1; ws_n++; }
    if (m->dsp_steps >= ws_at && !ws_dumped) { ws_dumped = 1;
        fprintf(stderr, "[dsp54] WRSCAN top DSP-bound write targets @%lluk (cosim=%d):\n",
                (unsigned long long)(m->dsp_steps/1000), cosim);
        for (int k=0;k<25;k++){ uint32_t best=0,bi=0;
            for(int i=0;i<ws_n;i++) if(ws_c[i]>best){best=ws_c[i];bi=i;}
            if(!best) break;
            fprintf(stderr,"    0x%05X : %u writes\n", ws_a[bi], best); ws_c[bi]=0; }
    }
}

void dsp54_diag_write_observers(struct Mad2* m, uint32_t addr, int size,
                                uint32_t value, int cosim)
{
    initlog_write(m, addr, size, value);
    hiwin_write(m, addr, value);
    wrscan_write(m, addr, cosim);
}

/* ---- tick-side observers ---- */
int dsp54_diag_initlog_enabled(void)
{
    static int il = -1;
    if (il < 0) il = getenv("DSP54_INITLOG") ? 1 : 0;
    return il;
}

void dsp54_diag_initlog_dsp_tick(DspMem mem, uint64_t dsp_steps, unsigned fiq_pending)
{
    if (!dsp54_diag_initlog_enabled() || !mem.base) return;
    {
        static uint32_t last_fiq = 0; static uint16_t last_rcv = 0xFFFF, last_ver = 0xFFFF;
        unsigned long long st = (unsigned long long)dsp_steps;
        if (fiq_pending != last_fiq) {
            if (fiq_pending & ~last_fiq)
                fprintf(stderr, "[init] @%-9llu DSP->MCU FIQ raised (pending=0x%X)\n", st, fiq_pending);
            last_fiq = fiq_pending;
        }
        uint16_t rcv = (uint16_t)((mem.base[0x101C8 & mem.mask] << 8) | mem.base[(0x101C8 & mem.mask) + 1]);
        if (rcv != last_rcv) {
            if (last_rcv != 0xFFFF) fprintf(stderr, "[init] @%-9llu MDIRCV_TAIL [0x101C8] %04X -> %04X (DSP posted ring)\n", st, last_rcv, rcv);
            last_rcv = rcv;
        }
        uint16_t ver = (uint16_t)((mem.base[0x10004 & mem.mask] << 8) | mem.base[(0x10004 & mem.mask) + 1]);
        if (ver != last_ver) {
            if (last_ver != 0xFFFF) fprintf(stderr, "[init] @%-9llu boot_status [0x10004] %04X -> %04X (DSP version/ready reply)\n", st, last_ver, ver);
            last_ver = ver;
        }
    }
}

// === DSP54_PCMCAP — tap the DSP's COBBA codec output (held McBSP DXR word) ================
// The physical audio stream is McBSP0 DXR (MMR/data 0x21), sampled once per
// codec frame by the bridge's fixed-rate vec20 boundary. The C54x I/O-port
// 0x20/0x21 surface is a separate legacy/control path: PA21 carries finite
// COBBA/RF control and flush words (notably 0x0A00/0x0600 around PA27
// transactions), while PA20 is the corresponding input/control surface. A
// port write therefore must never be treated as a PCM sample. The frame tap
// below receives exactly one held DXR word per codec frame, including repeated
// values, so it cannot produce duplicate/irregular samples from instruction
// cadence. The hub converts physical 13-bit words to host signed-16 PCM
// before this tap. DSP54_PCMCAP=<path> appends host-endian int16 frames.
static struct {
    int      init;
    FILE    *f1, *f0;            // 0x21 (primary), 0x20 (channel 0)
    long     n;                  // samples on ch1
    int16_t  prev;               // last ch1 sample (zero-cross detect)
    long     zc;                 // zero crossings since last summary
    long     win;                // summary window (samples)
    int      pk_lo, pk_hi;       // amplitude extremes in window
    double   rate;               // assumed codec sample rate (Hz)
} g_pcm;

int pcm_capture_active(void)
{
    return g_pcm.f1 != 0;
}

void pcm_capture_codec_frame(Mad2 *m, uint16_t pa, uint16_t val,
                             uint64_t cycle, uint32_t sample_rate)
{
    /* Keep the public seam explicit: only the frame clock may call this
     * function. A future caller passing an unrelated port cannot silently
     * reintroduce the old PA20/PA21 control-write artefact. */
    if (!m || pa != 0x21u)
        return;
    if (!g_pcm.init) {
        g_pcm.init = 1;
        const char *p = getenv("DSP54_PCMCAP");
        if (p && *p) {
            g_pcm.f1 = fopen(p, "wb");
            char ch0[512]; snprintf(ch0, sizeof ch0, "%s.ch0", p);
            g_pcm.f0 = fopen(ch0, "wb");
            const char *w = getenv("DSP54_PCMWIN"); g_pcm.win = (w && *w) ? strtol(w, 0, 0) : 800;
            if (g_pcm.win < 1) g_pcm.win = 800;
            const char *r = getenv("DSP54_PCMRATE"); g_pcm.rate = (r && *r) ? strtod(r, 0) : (double)DCT3_CODEC_HZ;
            g_pcm.pk_lo = 32767; g_pcm.pk_hi = -32768;
            fprintf(stderr, "[dsp54] PCMCAP on: ch1(pa0x21)->%s ch0(pa0x20)->%s.ch0  win=%ld rate=%.0fHz\n",
                    p, p, g_pcm.win, g_pcm.rate);
        }
    }
    int16_t s = (int16_t)val;
    // HAL PCM channel (mad2.h pcm_sink): deliver every sample to the host,
    // whether or not the PCMCAP file capture is armed.
    if (m->pcm_sink && (pa == 0x20 || pa == 0x21)) {
        /* T6: in threaded mode, publish the host-format codec sample to the
         * domain-owned worker->main queue instead. The main-thread
         * consumer owns the codec latch, buzzer mix and sink delivery,
         * so the worker never writes the frontend ring or the shared
         * buzzer voice state. The PCMCAP diagnostic keeps its legacy
         * direct path below (explicitly requested, rendezvous-bound). */
        int queued = 0;
        if (pa == 0x21u && !g_pcm.f1) {
            uint32_t rate = (uint32_t)((g_pcm.rate ? g_pcm.rate
                                                   : (double)DCT3_CODEC_HZ) + 0.5);
            queued = dsp_domain_publish_codec_frame(machine_from_mad2(m),
                                                     cycle, sample_rate, rate, s);
        }
        if (queued) {
            /* delivered via the main-thread consumer after the grant */
        } else {
        // First codec sample = the codec TAKES the sink: set the producer rate uncondition-
        // ally (the HLE mixer may have published its own 48 kHz rate up to this point).
        if (!m->pcm_codec_seen) m->pcm_rate = g_pcm.rate ? g_pcm.rate : (double)DCT3_CODEC_HZ;
        // Codec owns ch1 from here on: the HLE tone stands down (the codec plays it),
        // but the buzzer keeps mixing — folded into each ch1 frame at codec cadence
        // (mixer-grid samples would run ~6x slow here). The two mix on real hardware
        // too (ringer + earpiece, keypad beep over call audio).
        m->pcm_codec_seen = 1;
        m->audio_last_codec_cyc = m->rtc_mono;
        if (pa == 0x21) {
            int32_t mixed = (int32_t)s + (int32_t)emu_audio_buzz_codec_step(m);
            if (mixed >  32767) mixed =  32767;
            if (mixed < -32768) mixed = -32768;
            s = (int16_t)mixed;
        }
            emu_audio_pcm_emit(m, pa == 0x21 ? 1 : 0, s, m->rtc_mono,
                               (uint32_t)(m->pcm_rate + 0.5));
        }
    }
    if (!g_pcm.f1) return;
    if (pa == 0x20) { if (g_pcm.f0) fwrite(&s, 2, 1, g_pcm.f0); return; }
    if (pa != 0x21) return;
    fwrite(&s, 2, 1, g_pcm.f1);
    g_pcm.n++;
    if ((g_pcm.prev < 0) != (s < 0)) g_pcm.zc++;   // sign change = zero crossing
    g_pcm.prev = s;
    if (s < g_pcm.pk_lo) g_pcm.pk_lo = s;
    if (s > g_pcm.pk_hi) g_pcm.pk_hi = s;
    if ((g_pcm.n % g_pcm.win) == 0) {
        // freq ≈ (zero_crossings / 2) / (window / rate)
        double hz = (g_pcm.zc / 2.0) * g_pcm.rate / (double)g_pcm.win;
        fprintf(stderr, "[dsp54] PCMCAP @%-7lluk ch1 n=%ld  peak=[%d,%d]  ~%.0f Hz (zc=%ld/%ld)\n",
                (unsigned long long)(m->dsp_steps/1000), g_pcm.n, g_pcm.pk_lo, g_pcm.pk_hi, hz,
                g_pcm.zc, g_pcm.win);
        g_pcm.zc = 0; g_pcm.pk_lo = 32767; g_pcm.pk_hi = -32768;
    }
}

/* ---- RF-window ledger + trace formatters (Unit 11 item 4) ---- */
Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"

int p03schedtrace_pc(uint16_t pc)
{
    return pc == 0x9B62u || pc == 0x9B9Fu || pc == 0x9BB0u ||
           pc == 0xA0FAu || pc == 0x44ADu || pc == 0x44BEu ||
           pc == 0x6968u || pc == 0x6A09u || pc == 0xA180u;
}

void p03schedtrace_emit(uint64_t rtc_mono, uint64_t dsp_steps, uint16_t pc,
                               const char *event, uint16_t p03)
{
    CobbaRfContractState rf;
    if (!g_hot_env.p03schedtrace_on || !g_hot_env.p03schedtrace_left || !g_dsp)
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (rf.frame < g_hot_env.p03schedtrace_lo ||
        rf.frame > g_hot_env.p03schedtrace_hi)
        return;
    --g_hot_env.p03schedtrace_left;
    fprintf(stderr,
            "[dsp54] P03SCHED pc=%04x ev=%s host=%llu dsp=%llu rtc=%llu "
            "air=%u/%u/%c mode=%04x desc=%04x p03=%04x "
            "194A=%04x 194B=%04x 194C=%04x 195B=%04x 1931=%04x "
            "192C=%04x 1836=%04x local=%04x/%04x/%04x/%04x\n",
            pc, event ? event : "pc",
            (unsigned long long)g_host_cycle,
            (unsigned long long)dsp_steps,
            (unsigned long long)rtc_mono,
            rf.frame, rf.pos, rf.burst ? rf.burst : '-',
            dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu), p03,
            dsp54_diag_data_peek(g_dsp, 0x194Au), dsp54_diag_data_peek(g_dsp, 0x194Bu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu), dsp54_diag_data_peek(g_dsp, 0x195Bu),
            dsp54_diag_data_peek(g_dsp, 0x1931u), dsp54_diag_data_peek(g_dsp, 0x192Cu),
            dsp54_diag_data_peek(g_dsp, 0x1836u),
            dsp54_diag_data_peek(g_dsp, 0x0913u),
            dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u),
            dsp54_diag_data_peek(g_dsp, 0x0916u));
}

/* DSP54_HWTRACE: one bounded, read-only ledger for the cross-domain contract.
 * The switch is resolved once per run; event callers below never consult the
 * environment while clocking samples.  The cap is applied independently to
 * timer, RF block, alignment and transport record families in this translation
 * unit, so enabling the trace cannot turn a replay into an I/O-bound run. */

void hwtrace_rf_state(const CobbaRfContractState *rf)
{
    fprintf(stderr,
            "rf=%c seq=%u airfn=%u pos=%u sync=%u interval=%u "
            "fifo=%u drop=%u underrun=%u trseq=%u pending=%u next=%u "
            "det=%u sch=%u bts=%u/%u master=%llu/%llu emit=%llu phase=%u "
            "synth=%04x/%u",
            rf->burst ? rf->burst : '-', rf->sample_seq, rf->frame, rf->pos,
            rf->sync_advance, rf->interval_reads, rf->fifo_count,
            rf->fifo_dropped, rf->fifo_underruns, rf->transport_seq,
            rf->xcch_pending, rf->xcch_next, rf->detector_synced,
            rf->sch_capture_armed, rf->bts_timeline, rf->bts_locked,
            (unsigned long long)rf->master_cycle,
            (unsigned long long)rf->master_qs,
            (unsigned long long)rf->emitted_qs, rf->bts_phase_qs,
            rf->synth_arfcn, rf->synth_programmed);
}

// --- host I/O-port mailbox bridge -------------------------------------------------
// The DSP PROM's host-command ISR (0x35B9) reads/writes PORTR/PORTW ports 1/2/3. In
// co-sim those alias onto the MCU 0x100xx shared RAM; the exact mapping is still being
// pinned, so for now we just observe (DSP54_LOG) and return 0. opaque = Mad2*.
//
// HLE peripheral stubs (the user's "stub gates in DSP ROM so it doesn't wait on
// unmodeled peripherals"): the resident PROM polls the COBBA codec serial port 0x2D
// at boot (0x45F8/0x465E/0x466F) for a bit12 ready/busy handshake. Without a modelled
// codec the DSP spins there. The modeled codec supplies the ready state.
// Host-command mailbox port <-> MCU shared-RAM (0x100xx) alias. The DSP host-cmd ISR
// (0x35B9) computes cmd=(~port2)&port1 and replies via port2 (0x35FF/0x3605).
// GROUNDED 2026-06-10 (CONTACT SERVICE chain): the MCU's generic DSP-API poster
// (0x272042) RMWs the COMMAND WORD at [0x100A8] (= window k=0x54, DSP cell 0x854; e.g.
// 0x8002 @1042k = cmd bit1 -> handler 0x3621 -> [0x866]|=1 = the MDISND dequeue enable),
// then strobes [0x30000] bit2 (INT2). The ACK word is the next cell [0x100AA] (0x855):
// each handler ORs its bit into port2 and the dequeue disarm (0x3963) clears bit1 to
// RE-ARM. So port1(read)<->0x100A8, port2<->0x100AA. With these, h3621/dequeue3860 fire
// for the first time (the old 0x10102/0x10100 guess read back the DSP's own writes).
// pa1 WRITES are a SEPARATE DSP->MCU status latch (0x8DA8 boot-report port1=0x0700,
// 0x362F port1=0x001C, version 0x8EDF port1=0x0200): landing them on 0x100A8 would
// clobber the MCU's command word, so they go to g_port1_waddr if set, else a private
// latch (dropped). Addresses env-overridable for empirical pinning. 0 = return 0.
/* Resolve RF trace/bridge switches once.  port 0x27 is the sample FIFO read
 * and can execute millions of times in a replay; no environment walk belongs
 * on that path.  The cached values are also shared by the lower-frequency
 * stream/timer and MDISND boundary observers. */
/* Port-3 owns the lifetime of one DSP-visible readout transaction.  The first
 * mode-2 FIFO read selects the p04-latched slot capture and advances past the
 * 32-word setup block.  This is COBBA state; it does not inspect a channel
 * descriptor or message payload. */
/* Bounded producer-cadence ledger.  When unset this remains a single cached
 * integer branch on the existing port-0x27 path; no environment lookup or
 * peripheral work is added to normal replays. */
void rf_windowtrace_lazy(void);
/* Optional, bounded transport ledger.  The counters are owned at the bridge
 * boundary where both sides of the contract are visible: port-3 receive
 * enable, port-0x27 reads, and peripheral block production.  It deliberately
 * does not use the aggregate COBBA underrun count as a proxy for a mode-2
 * failure; receiver-disabled reads are accounted separately. */
typedef struct {
    int active;
    int mode2_active;
    unsigned id;
    unsigned blocks, clock_events, words;
    unsigned reads, fifo_reads, empty_enabled, disabled_reads;
    unsigned mode2_blocks, mode2_clock_events, mode2_words;
    unsigned mode2_reads, mode2_fifo_reads, mode2_empty_enabled;
    unsigned mode2_disabled_reads;
    unsigned mode2_valid_blocks, mode2_valid_words;
    unsigned mode2_valid_reads, mode2_valid_fifo_reads;
    unsigned mode2_valid_empty_enabled, mode2_valid_disabled_reads;
    unsigned entry_fifo, mode2_entry_fifo, exit_fifo, mode2_exit_fifo;
    uint32_t entry_under, mode2_entry_under, exit_under, mode2_exit_under;
    uint32_t entry_drop, mode2_entry_drop, exit_drop, mode2_exit_drop;
} RfWindowLedger;
static RfWindowLedger g_rf_window;

void rf_windowtrace_lazy(void)
{
    if (g_rf_windowtrace >= 0)
        return;
    const char *v = getenv("DSP54_RF_WINDOWTRACE");
    g_rf_windowtrace = (v && *v && strtol(v, NULL, 0) != 0) ? 1 : 0;
}

int rf_window_mode2(void)
{
    return g_rf_window_mode_seen && g_rf_window_desc_seen &&
           g_rf_window_mode_write == 2u &&
           g_rf_window_desc_write == 0x0040u;
}

/* The ROM's mode-2 receive counter is the semantic capture window.  Mode 2
 * is entered with 00AF still zero and remains selected briefly after the
 * counter reaches zero; those setup/tail blocks are real FIFO traffic, but
 * are not part of the 23-block command window (23 * 32 = 736 words). */
int rf_window_mode2_valid(void)
{
    if (!g_rf_window.mode2_active || !g_rf_window_count_seen)
        return 0;
    unsigned win = g_rf_window_count_write;
    return win != 0u && win <= 23u;
}

void rf_window_end_mode2(const char *why)
{
    if (!g_rf_window.mode2_active)
        return;
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    g_rf_window.mode2_active = 0;
    g_rf_window.mode2_exit_fifo = rf.fifo_count;
    g_rf_window.mode2_exit_under = rf.fifo_underruns;
    g_rf_window.mode2_exit_drop = rf.fifo_dropped;
    if (g_rf_windowtrace)
        fprintf(stderr,
                "[rf] WINDOW-MODE2 id=%u end=%s blocks=%u events=%u words=%u "
                "reads=%u fifo_reads=%u empty_enabled=%u disabled_reads=%u "
                "valid_blocks=%u valid_words=%u valid_reads=%u "
                "valid_fifo_reads=%u valid_empty_enabled=%u "
                "valid_disabled_reads=%u "
                "fifo=%u->%u under=%u->%u drop=%u->%u expected_words=736\n",
                g_rf_window.id, why ? why : "unknown",
                g_rf_window.mode2_blocks, g_rf_window.mode2_clock_events,
                g_rf_window.mode2_words, g_rf_window.mode2_reads,
                g_rf_window.mode2_fifo_reads, g_rf_window.mode2_empty_enabled,
                g_rf_window.mode2_disabled_reads,
                g_rf_window.mode2_valid_blocks, g_rf_window.mode2_valid_words,
                g_rf_window.mode2_valid_reads,
                g_rf_window.mode2_valid_fifo_reads,
                g_rf_window.mode2_valid_empty_enabled,
                g_rf_window.mode2_valid_disabled_reads,
                g_rf_window.mode2_entry_fifo,
                g_rf_window.mode2_exit_fifo, g_rf_window.mode2_entry_under,
                g_rf_window.mode2_exit_under, g_rf_window.mode2_entry_drop,
                g_rf_window.mode2_exit_drop);
}

void rf_window_observe_mode(void)
{
    if (!g_rf_window.active)
        return;
    int mode2 = rf_window_mode2();
    if (mode2 && !g_rf_window.mode2_active) {
        CobbaRfContractState rf;
        dsp54_diag_rf_contract_state(&rf);
        g_rf_window.mode2_active = 1;
        g_rf_window.mode2_entry_fifo = rf.fifo_count;
        g_rf_window.mode2_entry_under = rf.fifo_underruns;
        g_rf_window.mode2_entry_drop = rf.fifo_dropped;
        if (g_rf_windowtrace)
            fprintf(stderr,
                    "[rf] WINDOW-MODE2-START id=%u fifo=%u under=%u drop=%u\n",
                    g_rf_window.id, rf.fifo_count, rf.fifo_underruns,
                    rf.fifo_dropped);
    } else if (!mode2 && g_rf_window.mode2_active) {
        rf_window_end_mode2("mode-change");
    }
}

void rf_window_begin(void)
{
    dsp54_diag_rssi_sweep_window_begin(); rf_windowtrace_lazy();
    if (!g_rf_windowtrace || g_rf_window.active)
        return;
    CobbaRfContractState rf;
    memset(&g_rf_window, 0, sizeof g_rf_window);
    g_rf_window.active = 1;
    g_rf_window.id = ++g_rf_window_seq;
    dsp54_diag_rf_contract_state(&rf);
    g_rf_window.entry_fifo = rf.fifo_count;
    g_rf_window.entry_under = rf.fifo_underruns;
    g_rf_window.entry_drop = rf.fifo_dropped;
    fprintf(stderr,
            "[rf] WINDOW-START id=%u fifo=%u under=%u drop=%u\n",
            g_rf_window.id, rf.fifo_count, rf.fifo_underruns,
            rf.fifo_dropped);
}

void rf_window_note_read(uint16_t sample)
{
    dsp54_diag_rssi_sweep_note_read(sample); if (!g_rf_window.active)
        return;
    rf_window_observe_mode();
    int disabled = !g_rxstream_on;
    CobbaRfState *st = g_cobba_rf_route;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    int from_fifo = st ? cobba_rf_last_sample_from_fifo(&cobba_owner) : 0;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
    int empty = st ? cobba_rf_last_sample_empty(&cobba_owner2) : 0;
    int valid = rf_window_mode2_valid();
    g_rf_window.reads++;
    if (from_fifo)
        g_rf_window.fifo_reads++;
    if (disabled)
        g_rf_window.disabled_reads++;
    else if (empty)
        g_rf_window.empty_enabled++;
    if (g_rf_window.mode2_active) {
        g_rf_window.mode2_reads++;
        if (from_fifo)
            g_rf_window.mode2_fifo_reads++;
        if (disabled)
            g_rf_window.mode2_disabled_reads++;
        else if (empty)
            g_rf_window.mode2_empty_enabled++;
        if (valid) {
            g_rf_window.mode2_valid_reads++;
            if (from_fifo)
                g_rf_window.mode2_valid_fifo_reads++;
            if (disabled)
                g_rf_window.mode2_valid_disabled_reads++;
            else if (empty)
                g_rf_window.mode2_valid_empty_enabled++;
        }
    }
}

void rf_window_note_block(unsigned events)
{
    dsp54_diag_rssi_sweep_note_block(events); if (!g_rf_window.active)
        return;
    rf_window_observe_mode();
    g_rf_window.blocks++;
    g_rf_window.clock_events += events;
    g_rf_window.words += 32u;
    if (g_rf_window.mode2_active) {
        g_rf_window.mode2_blocks++;
        g_rf_window.mode2_clock_events += events;
        g_rf_window.mode2_words += 32u;
        if (rf_window_mode2_valid()) {
            g_rf_window.mode2_valid_blocks++;
            g_rf_window.mode2_valid_words += 32u;
        }
    }
}

void rf_window_end(void)
{
    if (!g_rf_window.active)
        return;
    rf_window_end_mode2("rx-off");
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    g_rf_window.exit_fifo = rf.fifo_count;
    g_rf_window.exit_under = rf.fifo_underruns;
    g_rf_window.exit_drop = rf.fifo_dropped;
    if (g_rf_windowtrace)
        fprintf(stderr,
                "[rf] WINDOW-END id=%u blocks=%u events=%u words=%u reads=%u "
                "fifo_reads=%u empty_enabled=%u disabled_reads=%u "
                "fifo=%u->%u under=%u->%u drop=%u->%u\n",
                g_rf_window.id, g_rf_window.blocks, g_rf_window.clock_events,
                g_rf_window.words, g_rf_window.reads, g_rf_window.fifo_reads,
                g_rf_window.empty_enabled, g_rf_window.disabled_reads,
                g_rf_window.entry_fifo, g_rf_window.exit_fifo,
                g_rf_window.entry_under, g_rf_window.exit_under,
                g_rf_window.entry_drop, g_rf_window.exit_drop);
    g_rf_window.active = 0;
}

/* Read-only front-end snapshot at an existing HWTRACE boundary.  The serial
 * register file and MFI latches are already the bridge's value-only state; this
 * record makes their current contract visible without inventing a dynamic AGC
 * or retune model.  Lazy initialisation happens only when the bounded trace is
 * enabled and a boundary is actually admitted, never from the RF sample path. */
void hwtrace_cobba_state(void)
{
    unsigned seen = 0;
    cobba_lazy();
    cobba_par_lazy();
    for (unsigned i = 0; i < COBBA_PAR_NCTL; i++)
        if (g_cobba_par.ctrl_seen[i])
            seen |= 1u << i;
    fprintf(stderr,
            "[hwtrace] COBBA serial=%04x/%04x/%04x addr=%x rw=%u "
            "par=%u agc=%04x status=%04x measa=%04x measb=%04x iq=%04x "
            "ctrlseen=%04x ctrl0=%03x ctrl1=%03x "
            "l30=%04x txclo=%04x txchi=%04x l34=%04x l38=%04x l3c=%04x "
            "rx=%u writes=%u/%u\n",
            g_cobba.reg[5] & 0x0FFFu, g_cobba.reg[6] & 0x0FFFu,
            g_cobba.reg[0x0D] & 0x0FFFu,
            g_cobba.addr & 0x0Fu, (unsigned)(g_cobba.rw != 0),
            (unsigned)(g_cobba_par.on != 0), g_cobba_par.agc,
            g_cobba_par.status, g_cobba_par.meas_a, g_cobba_par.meas_b,
            g_cobba_par.iq, seen & 0xFFFFu, g_cobba_par.ctrl[0],
            g_cobba_par.ctrl[1], g_cobba_par.latch[0], g_cobba_par.latch[1],
            g_cobba_par.latch[2], g_cobba_par.latch[4],
            g_cobba_par.latch[8], g_cobba_par.latch[12],
            (unsigned)g_rxstream_on, g_cobba_par.nwr_ctrl, g_cobba_par.nwr_port);
}


// PERIPHMAP structural "modeled?" flag (calypso_c54x.c records it at the PORTR/PORTW
// sites): set 1 ONLY where a real model produced/consumed the value — bare-knob
// constants and the default rv=0 fall-through stay 0 (= "we silently fake this").
extern int g_c54x_pmap_handled;
extern int g_rf_captrace_on;

// === DSP54_RFMODEL — synthetic RF/COBBA RX sample source on port 0x27 ====================
// The signal model lives in src/mad2/cobba.c (the stream is physically the COBBA RX ADC
// output; the bridge owns only the port dispatch + the synthesizer tap).
//
// TUNED CHANNEL: taken from the RF SYNTHESIZER PROGRAMMING, not from a scratch cell.
// Three scratch-cell heuristics were tried and all failed (mode cell [0xAC], plausibility,
// read-site PC — see docs/archive/HANDOFF-); the PLL word is the only source
// that cannot be stale, because it IS what moves the radio. The DSP builds a 32-bit
// divider word in ROM fn 0x3FFB (RX) / 0x4006 (TX) and ships it as a low/high pair on
// ports 0x31 / 0x32 — directly from 0x4020/0x4025 when the caller passes AR2=49, or
// queued at 0x402A for the RF sequencer to replay at 0x370C / 0xA23A. Both land here.
// The packing + offset live in DSP DARAM ([0x216A] config, [0x216B] RX offset) and are
// peeked live so the decode follows whatever the firmware itself is using.

// RX SAMPLE-STREAM ENABLE — DSP port 0x03 bit0 (the COBBA/RF control latch).
// RE'd from the mask ROM: the RX-mode setter 0x4414 ends with `A = port(3); A |= 5;
// port(3) = A` at 0x44A7-0x44AD (arm), and the end-of-window handler 0x44B6 — called from
// the vec16 ISR the moment the block countdown [0xAF] reaches 0 (0x33F1, mode 2) and from
// the RSSI ramp-complete (0x32C1) — opens with `A = port(3); A &= 0xFFFE; port(3) = A`
// (disarm) before reprogramming the AGC DACs on ports 0x0A/0x0B. Init clears the whole
// latch (`port(3) = 0` at 0x456A). So bit0 IS "the receiver is streaming samples", and
// the DSP itself closes it when a capture window ends.
// NOTE the value written carries bit0 unambiguously (|5 sets it, &~1 clears it) whatever
// the read returned, so latching writes is exact even though our port-3 READ is aliased to
// an HPI word rather than this latch.
/* port 0x03 bit0 (0 = receiver off); the storage is declared with the front-end
 * snapshot above so both the bridge and the bounded observer share one latch. */


/* DSP54_GATELOG (Unit 11 item 5): never-draining frame-loop sampler.
 * Read-only pre-step observer; moved verbatim out of the tick body. */
void dsp54_diag_gatelog_tick(struct Dsp54 *dsp, uint64_t dsp_steps)
{
    // DSP54_GATELOG: pin the never-draining frame loop. At ratio-1 every insn is observable;
    // sample the PC BEFORE stepping. The audio frame loop is gated at 0xDE10
    // (`if (*AR7- != 0) dgoto 0xdd83`): the loop walks AR7 down through the frame buffer and
    // re-enters the FIR math at 0xDD83 while the word it reads is nonzero. Log AR7 + data[AR7]
    // at the gate (first N hits) + per-window taken/not-taken counts + whether idle is reached.
    {
        static int gl_init = 0, gl_on = 0, gl_n = 0; static uint64_t gl_next = 0;
        static uint64_t gl_taken = 0, gl_nottaken = 0, gl_idle = 0;
        if (!gl_init) { gl_init = 1; gl_on = getenv("DSP54_GATELOG") ? 1 : 0; }
        if (gl_on) {
            Dsp54Status st; dsp54_diag_status(dsp, &st);
            static int e019_seen = 0;
            if (st.pc == 0xE019 && e019_seen < 6) { e019_seen++;
                uint16_t dp = st.st0 & 0x1FF;
                uint16_t a35 = (uint16_t)(dp*0x80 + 0x35);
                fprintf(stderr, "[dsp54] E019 #%d @%lluk DP=0x%03X -> @35=[0x%04X]=0x%04X accA=0x%08X (C=bit0=%d -> %s)\n",
                        e019_seen, (unsigned long long)(dsp_steps/1000), dp, a35,
                        dsp54_diag_data_peek(dsp, a35), st.acc_a, st.acc_a&1,
                        (st.acc_a&1)?"LOOP(e02b)":"fall-through");
            }
            static int de37_seen = 0;
            if (st.pc == 0xDE37 && de37_seen < 3) { de37_seen++;
                fprintf(stderr, "[dsp54] BIST-ENTRY #%d @%lluk pc=0xDE37 sp=0x%04X ret-stack:",
                        de37_seen, (unsigned long long)(dsp_steps/1000), st.sp);
                for (int k = 0; k < 10; k++)
                    fprintf(stderr, " 0x%04X", dsp54_diag_data_peek(dsp, (uint16_t)(st.sp + k)));
                fprintf(stderr, "\n");
            }
            if (st.pc == 0xDE10) {
                uint16_t ar7 = st.ar[7];
                uint16_t v   = dsp54_diag_data_peek(dsp, ar7);
                if (v) gl_taken++; else gl_nottaken++;
                if (gl_n < 40) { gl_n++;
                    fprintf(stderr, "[dsp54] GATE@DE10 #%d AR7=0x%04X *AR7=0x%04X -> %s "
                            "(AR1=0x%04X AR2=0x%04X AR3=0x%04X AR4=0x%04X AR5=0x%04X AR6=0x%04X)\n",
                            gl_n, ar7, v, v ? "loop(dd83)" : "EXIT(de12)",
                            st.ar[1], st.ar[2], st.ar[3], st.ar[4], st.ar[5], st.ar[6]);
                }
            }
            if (st.pc == 0x407C || st.pc == 0x408C) gl_idle++;
            if (dsp_steps >= gl_next) {
                gl_next = dsp_steps + 5000000u;
                fprintf(stderr, "[dsp54] GATELOG @%lluM: DE10 taken=%llu nottaken=%llu idle(407C/408C)=%llu\n",
                        (unsigned long long)(dsp_steps/1000000u),
                        (unsigned long long)gl_taken, (unsigned long long)gl_nottaken,
                        (unsigned long long)gl_idle);
            }
        }
    }
}

/* DSP54_SPLEAK: optional ratio-1 per-PC stack-delta diagnostic. */
static int g_spleak_enabled = -1; static const char *g_spleak_arg;

int dsp54_diag_spleak_enabled(void)
{
    if (g_spleak_enabled < 0) { g_spleak_arg = getenv("DSP54_SPLEAK"); g_spleak_enabled = g_spleak_arg && *g_spleak_arg; }
    return g_spleak_enabled;
}

int dsp54_diag_spleak_step(struct Dsp54 *dsp, uint64_t dsp_steps, int run,
                           unsigned ratio1_steps)
{
    // Attribute each ratio-1 slice's stack delta to its PC; exposes a leak.
    {
        static int sl_init = 0, sl_on = 0; static uint64_t sl_at = 8000000u;
        static int32_t *sl = 0; static uint16_t sl_prevpc = 0, sl_prevsp = 0; static int sl_have = 0;
        if (!sl_init) { sl_init = 1; if (dsp54_diag_spleak_enabled()) { sl_on = 1; long v = strtol(g_spleak_arg,0,0); if (v>1) sl_at=(uint64_t)v; sl = calloc(0x10000,sizeof *sl); } }
        if (sl_on && sl) {
            Dsp54Status st0; dsp54_diag_status(dsp, &st0);   // pc/sp BEFORE this step
            uint16_t pc_before = st0.pc, sp_before = st0.sp;
            if (run)
                dsp54_step(dsp, ratio1_steps);
            Dsp54Status st1; dsp54_diag_status(dsp, &st1);
            int16_t d = (int16_t)(st1.sp - sp_before);
            if (d) sl[pc_before] += d;
            static long long sl_tot = 0; static uint64_t sl_m2=0,sl_m1=0,sl_p1=0,sl_p2=0,sl_other=0;
            if (d) { sl_tot += d; switch(d){case -2:sl_m2++;break;case -1:sl_m1++;break;case 1:sl_p1++;break;case 2:sl_p2++;break;default:sl_other++;} }
            (void)sl_prevpc; (void)sl_have; (void)sl_prevsp;
            if (dsp_steps == sl_at) {
                fprintf(stderr, "[dsp54] SP-LEAK total net=%lld  hist: push2(-2)=%llu push1(-1)=%llu pop1(+1)=%llu pop2(+2)=%llu other=%llu\n",
                        sl_tot, (unsigned long long)sl_m2,(unsigned long long)sl_m1,(unsigned long long)sl_p1,(unsigned long long)sl_p2,(unsigned long long)sl_other);
                fprintf(stderr, "[dsp54] SP-LEAK per-PC net delta (top 20 most-negative) @%lluk:\n",
                        (unsigned long long)(dsp_steps/1000));
                long long sum_neg=0, sum_pos=0;
                for (uint32_t i=0;i<0x10000;i++){ if(sl[i]<0) sum_neg+=sl[i]; else sum_pos+=sl[i]; }
                fprintf(stderr,"    sum pushes(neg)=%lld sum pops(pos)=%lld\n", sum_neg, sum_pos);
                fprintf(stderr,"  TOP PUSH PCs (net negative):\n");
                int32_t saved[40]; uint32_t savedi[40]; int ns=0;
                for (int k=0;k<12;k++){ int32_t worst=0; uint32_t wi=0;
                    for (uint32_t i=0;i<0x10000;i++) if (sl[i]<worst){worst=sl[i];wi=i;}
                    if (!worst) break;
                    fprintf(stderr,"    pc=0x%04X net=%d\n", wi, worst); saved[ns]=sl[wi]; savedi[ns]=wi; ns++; sl[wi]=0; }
                fprintf(stderr,"  TOP POP PCs (net positive):\n");
                for (int k=0;k<12;k++){ int32_t best=0; uint32_t bi=0;
                    for (uint32_t i=0;i<0x10000;i++) if (sl[i]>best){best=sl[i];bi=i;}
                    if (!best) break;
                    fprintf(stderr,"    pc=0x%04X net=+%d\n", bi, best); sl[bi]=0; }
                for (int k=0;k<ns;k++) sl[savedi[k]]=saved[k];
            }
            return 1;
        }
    }
    return 0;
}
