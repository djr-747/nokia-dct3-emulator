#include "dsp54_bridge_diag.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_port_trace.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>
#include <errno.h>
#include "dct3_dsp54.h"
#include "mad2/cobba.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_hpi.h"
#include "dsp/host/dsp_comm_trace.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"

static struct {
    uint64_t count, allowed_count;
    int audit, unlocked;
} g_private_obs_policy;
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

uint64_t dsp54_diag_private_observation_count(void)
{
    return g_private_obs_policy.count;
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

int dsp54_diag_data_poke(struct Dsp54 *dsp, uint16_t addr, uint16_t value)
{
    if (!private_mutation_admit())
        return 0;
    if (!dsp || addr < 0x80u)
        return 0;
    dsp->chip.data[addr] = value;
    dsp54_note_mdi_write(dsp, addr);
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

/* A detached view has an address but no state to observe. */
static int rf_contract_peek(CobbaRfOwner *owner, CobbaRfContractState *out)
{
    if (!owner || !owner->state) {
        memset(out, 0, sizeof *out);
        return 0;
    }
    cobba_rf_contract_peek_state(owner, out);
    return 1;
}

void bridge_rf_contract_peek(CobbaRfOwner *owner, CobbaRfContractState *out)
{
    if (out)
        rf_contract_peek(host_obs_admit() ? owner : NULL, out);
}

int dsp54_diag_rf_alignment_snapshot(CobbaRfContractState *out)
{
    if (!out)
        return 0;
    if (!dsp54_diag_rf_alignment_trace_enabled() || !host_obs_admit())
        return rf_contract_peek(NULL, out);
    CobbaRfOwner owner = cobba_rf_owner_from_radio(dsp54_active_radio());
    return rf_contract_peek(&owner, out);
}

static Dsp54WindowObservation *active_window(void)
{
    Dsp54RfRuntime *runtime = g_bc ? g_bc->sem.rf_runtime : NULL;
    return runtime ? &runtime->window : NULL;
}

/* Label receive windows from observed writes, without reading DSP memory. */
void dsp54_diag_rf_window_note_core_write(const struct Dsp54 *dsp,
                                          uint16_t addr, uint16_t value)
{
    Dsp54WindowObservation *w = active_window();
    if (!w || g_bc->dsp != dsp)
        return;
    switch (addr) {
    case 0x00ACu:
        w->mode = value;
        w->mode_seen = true;
        break;
    case 0x194Cu:
        w->desc = value;
        w->desc_seen = true;
        break;
    case 0x00AFu:
        w->count = value;
        w->count_seen = true;
        break;
    case 0x00B1u:
        w->b1 = value;
        break;
    }
}

int rf_window_core_state(uint16_t *mode, uint16_t *desc,
                         uint16_t *count, uint16_t *b1)
{
    const Dsp54WindowObservation *w = active_window();
    if (mode)
        *mode = w ? w->mode : 0u;
    if (desc)
        *desc = w ? w->desc : 0u;
    if (count)
        *count = w ? w->count : 0u;
    if (b1)
        *b1 = w ? w->b1 : 0u;
    return w && w->mode_seen && w->desc_seen && w->count_seen;
}

/* The recorder sees the routed earpiece sample. It has no authority
 * over the sample clock, threaded playback or buzzer mixing. */
void dsp54_diag_pcm_sample(int16_t sample)
{
    static int initialized;
    static FILE *output;
    if (!initialized) {
        initialized = 1;
        const char *path = getenv("DSP54_PCMCAP");
        if (path && *path) {
            output = fopen(path, "wb");
            if (!output)
                perror("DSP54_PCMCAP");
        }
    }
    if (output && fwrite(&sample, sizeof sample, 1, output) != 1) {
        perror("DSP54_PCMCAP");
        fclose(output);
        output = NULL;
    }
}

/* ---- RF-window transport trace ---- */
/* The ROM's mode-2 receive counter is the semantic capture window.  Mode 2
 * is entered with 00AF still zero and remains selected briefly after the
 * counter reaches zero; those setup/tail blocks are real FIFO traffic, but
 * are not part of the 23-block command window (23 * 32 = 736 words). */
static bool rf_window_mode2_valid(const Dsp54WindowObservation *w)
{
    return w->ledger.mode2_active && w->count_seen &&
           w->count != 0u && w->count <= 23u;
}

static void rf_window_end_mode2(RfWindowLedger *ledger, const char *why)
{
    if (!ledger->mode2_active)
        return;
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    ledger->mode2_active = 0;
    ledger->mode2_exit_fifo = rf.fifo_count;
    ledger->mode2_exit_under = rf.fifo_underruns;
    ledger->mode2_exit_drop = rf.fifo_dropped;
    if (g_rf_windowtrace)
        fprintf(stderr,
                "[rf] WINDOW-MODE2 id=%u end=%s blocks=%u events=%u words=%u "
                "reads=%u fifo_reads=%u empty_enabled=%u disabled_reads=%u "
                "valid_blocks=%u valid_words=%u valid_reads=%u "
                "valid_fifo_reads=%u valid_empty_enabled=%u "
                "valid_disabled_reads=%u "
                "fifo=%u->%u under=%u->%u drop=%u->%u expected_words=736\n",
                ledger->id, why ? why : "unknown",
                ledger->mode2_blocks, ledger->mode2_clock_events,
                ledger->mode2_words, ledger->mode2.reads,
                ledger->mode2.fifo_reads, ledger->mode2.empty_enabled,
                ledger->mode2.disabled_reads,
                ledger->mode2_valid_blocks, ledger->mode2_valid_words,
                ledger->valid.reads,
                ledger->valid.fifo_reads,
                ledger->valid.empty_enabled,
                ledger->valid.disabled_reads,
                ledger->mode2_entry_fifo,
                ledger->mode2_exit_fifo, ledger->mode2_entry_under,
                ledger->mode2_exit_under, ledger->mode2_entry_drop,
                ledger->mode2_exit_drop);
}

static void rf_window_observe_mode(Dsp54WindowObservation *w)
{
    RfWindowLedger *ledger = &w->ledger;
    bool mode2 = w->mode == 2u && w->desc == 0x0040u;
    if (mode2 && !ledger->mode2_active) {
        CobbaRfContractState rf;
        dsp54_diag_rf_contract_state(&rf);
        ledger->mode2_active = 1;
        ledger->mode2_entry_fifo = rf.fifo_count;
        ledger->mode2_entry_under = rf.fifo_underruns;
        ledger->mode2_entry_drop = rf.fifo_dropped;
        if (g_rf_windowtrace)
            fprintf(stderr,
                    "[rf] WINDOW-MODE2-START id=%u fifo=%u under=%u drop=%u\n",
                    ledger->id, rf.fifo_count, rf.fifo_underruns,
                    rf.fifo_dropped);
    } else if (!mode2 && ledger->mode2_active) {
        rf_window_end_mode2(ledger, "mode-change");
    }
}

void rf_window_begin(void)
{
    dsp54_diag_rssi_sweep_window_begin();
    Dsp54WindowObservation *w = active_window();
    if (!w || !g_rf_windowtrace || w->ledger.active)
        return;
    CobbaRfContractState rf;
    RfWindowLedger *ledger = &w->ledger;
    memset(ledger, 0, sizeof *ledger);
    ledger->active = 1;
    ledger->id = ++g_rf_window_seq;
    dsp54_diag_rf_contract_state(&rf);
    ledger->entry_fifo = rf.fifo_count;
    ledger->entry_under = rf.fifo_underruns;
    ledger->entry_drop = rf.fifo_dropped;
    fprintf(stderr,
            "[rf] WINDOW-START id=%u fifo=%u under=%u drop=%u\n",
            ledger->id, rf.fifo_count, rf.fifo_underruns,
            rf.fifo_dropped);
}

static void count_window_read(RfWindowReads *reads, bool fifo, bool disabled, bool empty)
{
    reads->reads++;
    if (fifo)
        reads->fifo_reads++;
    if (disabled)
        reads->disabled_reads++;
    else if (empty)
        reads->empty_enabled++;
}

void rf_window_note_read(uint16_t sample)
{
    dsp54_diag_rssi_sweep_note_read(sample);
    Dsp54WindowObservation *w = active_window();
    if (!w || !w->ledger.active)
        return;
    RfWindowLedger *ledger = &w->ledger;
    rf_window_observe_mode(w);
    int disabled = !g_rxstream_on;
    CobbaRfOwner owner = cobba_rf_owner_from_radio(dsp54_active_radio());
    int from_fifo = owner.radio && cobba_rf_last_sample_from_fifo(&owner);
    int empty = owner.radio && cobba_rf_last_sample_empty(&owner);
    count_window_read(&ledger->all, from_fifo, disabled, empty);
    if (ledger->mode2_active)
        count_window_read(&ledger->mode2, from_fifo, disabled, empty);
    if (rf_window_mode2_valid(w))
        count_window_read(&ledger->valid, from_fifo, disabled, empty);
}

void rf_window_note_block(unsigned events)
{
    dsp54_diag_rssi_sweep_note_block(events);
    Dsp54WindowObservation *w = active_window();
    if (!w || !w->ledger.active)
        return;
    RfWindowLedger *ledger = &w->ledger;
    rf_window_observe_mode(w);
    ledger->blocks++;
    ledger->clock_events += events;
    ledger->words += 32u;
    if (ledger->mode2_active) {
        ledger->mode2_blocks++;
        ledger->mode2_clock_events += events;
        ledger->mode2_words += 32u;
        if (rf_window_mode2_valid(w)) {
            ledger->mode2_valid_blocks++;
            ledger->mode2_valid_words += 32u;
        }
    }
}

void rf_window_end(void)
{
    Dsp54WindowObservation *w = active_window();
    if (!w)
        return;
    /* A close and reopen can occur within a single host grant. */
    w->armed = false;
    RfWindowLedger *ledger = &w->ledger;
    if (!ledger->active)
        return;
    rf_window_end_mode2(ledger, "rx-off");
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    ledger->exit_fifo = rf.fifo_count;
    ledger->exit_under = rf.fifo_underruns;
    ledger->exit_drop = rf.fifo_dropped;
    if (g_rf_windowtrace)
        fprintf(stderr,
                "[rf] WINDOW-END id=%u blocks=%u events=%u words=%u reads=%u "
                "fifo_reads=%u empty_enabled=%u disabled_reads=%u "
                "fifo=%u->%u under=%u->%u drop=%u->%u\n",
                ledger->id, ledger->blocks, ledger->clock_events,
                ledger->words, ledger->all.reads, ledger->all.fifo_reads,
                ledger->all.empty_enabled, ledger->all.disabled_reads,
                ledger->entry_fifo, ledger->exit_fifo,
                ledger->entry_under, ledger->exit_under,
                ledger->entry_drop, ledger->exit_drop);
    ledger->active = 0;
}
