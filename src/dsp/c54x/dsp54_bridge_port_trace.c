#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_prelude.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "dsp54_capture_trace_format.h"
#include "dsp54_ports_trace.h"
#include "dct3_dsp54.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>

static int g_rf_lifecycle_on;
static unsigned g_rf_lifecycle_n, g_rf_lifecycle_max = 256u;
static uint64_t g_rf_lifecycle_after;

static void p27_write_trace_capture_producer(Dsp54P27Write *trace, const Dsp54 *core)
{
    Dsp54Status st;
    unsigned i;

    trace->producer_ar2 = 0u;
    trace->producer_count = 0u;
    trace->producer_hash = 2166136261u;
    trace->diag_rach_w1838 = 0u;
    trace->diag_rach_ra = 0u;
    trace->diag_rach_delta = 0u;
    trace->diag_rach_base = 0u;
    if (!core)
        return;
    memset(&st, 0, sizeof st);
    dsp54_diag_status(core, &st);
    trace->producer_ar2 = st.ar[2];
    trace->producer_count = 12u;
    for (i = 0; i < trace->producer_count; ++i) {
        uint16_t value = dsp54_diag_data_peek(
            core, (uint16_t)(trace->producer_ar2 + (uint16_t)i));
        trace->producer_words[i] = value;
        trace->producer_hash ^= value;
        trace->producer_hash *= 16777619u;
    }
    /* Observer-only correlation with the retired private schedule tuple.
     * These words are never returned to the production P21/P27 collector;
     * they exist only to identify the external timer transaction that owns
     * the same scheduled frame. */
    trace->diag_rach_w1838 = dsp54_diag_data_peek(core, 0x1838u);
    trace->diag_rach_ra = dsp54_diag_data_peek(core, 0x1967u);
    trace->diag_rach_delta = dsp54_diag_data_peek(core, 0x195eu);
    trace->diag_rach_base = dsp54_diag_data_peek(core, 0x195fu);
}

void p27_write_trace_observe(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                             uint16_t pa, uint16_t val)
{
    static unsigned sequence;
    Dsp54PortTrace *settings = &g_hot_env.port_trace;
    if (!settings->p27_write || !settings->write_remaining || !bridge)
        return;
    Dsp54P27Trace *trace = &bridge->trace.p27;
    Dsp54P27Write *row = &trace->transfer;

    /* Sample the request immediately before P21 consumes or clears it.
     * Any intervening port ends the observed run, including a new P21. */
    if (pa != 0x27u) {
        if (pa == 0x21u) {
            if ((val & 0x0e00u) == 0x0a00u)
                trace->start_stage = bridge->tx.script_stage;
            else if ((val & 0x0e00u) == 0x0600u)
                trace->req_valid = bridge->tx.request_valid;
        }
        if (row->active) {
            dsp54_trace_p27_transfer(trace, ++sequence);
            --settings->write_remaining;
            row->active = 0;
        }
        return;
    }
    const Dsp54 *core = bridge->dsp;
    CobbaRfContractState rf;
    uint16_t pc, mode, desc;
    uint64_t host, rtc, dsp;
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    pc = dsp54_diag_pc();
    mode = core ? dsp54_diag_data_peek(core, 0x00ACu) : 0u;
    desc = core ? dsp54_diag_data_peek(core, 0x194Cu) : 0u;
    host = bridge->sem.host_cycle;
    rtc = now.mono_cycles;
    dsp = now.dsp_steps;
    if (!row->active) {
        *row = (Dsp54P27Write){0};
        row->active = 1;
        row->hash = 2166136261u;
        row->first_pc = pc;
        row->first_mode = mode;
        row->first_desc = desc;
        row->first_host = host;
        row->first_rtc = rtc;
        row->first_dsp = dsp;
        row->first_fn = rf.frame;
        row->first_pos = rf.pos;
        p27_write_trace_capture_producer(row, core);
    }
    if (row->stored < DSP54_P27_TRACE_WORDS)
        row->values[row->stored++] = val;
    row->hash ^= val;
    row->hash *= 16777619u;
    ++row->words;
    row->last_pc = pc;
    row->last_mode = mode;
    row->last_desc = desc;
    row->last_host = host;
    row->last_rtc = rtc;
    row->last_dsp = dsp;
    row->last_fn = rf.frame;
    row->last_pos = rf.pos;
}

static void rf_capture_lifecycle_lazy(void)
{
    if (g_rf_lifecycle_on || g_rf_lifecycle_max == 0u)
        return;
    const char *v = getenv("DSP54_RF_CAPTURE_LIFECYCLE_TRACE");
    g_rf_lifecycle_on = v && *v && atoi(v) != 0 ? 1 : -1;
    v = getenv("DSP54_RF_CAPTURE_LIFECYCLE_TRACE_MAX");
    if (v && *v) { unsigned n = (unsigned)strtoul(v, 0, 0); if (n) g_rf_lifecycle_max = n; }
    v = getenv("DSP54_RF_CAPTURE_LIFECYCLE_TRACE_AFTER");
    if (v && *v) g_rf_lifecycle_after = strtoull(v, 0, 0);
}

void rf_capture_lifecycle_emit(Dsp54MachineStamp now, CobbaRfOwner *owner,
                               const char *event, const char *reason)
{
    CobbaRfCaptureSetupState cap;
    CobbaRfContractState rf;
    uint16_t life_mode, life_desc;
    rf_capture_lifecycle_lazy();
    if (g_rf_lifecycle_on != 1 || g_rf_lifecycle_n >= g_rf_lifecycle_max ||
        (now.dsp_steps < g_rf_lifecycle_after)) return;
    /* This observer intentionally records every P03 edge when opted in;
     * firmware mode/descriptor are context, not an event filter. */
    cobba_rf_capture_setup_state(owner, &cap);
    dsp54_diag_rf_contract_state(&rf);
    ++g_rf_lifecycle_n;
    life_mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
    life_desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
    dsp54_ports_trace_life(g_rf_lifecycle_n, event, reason,
                           g_host_cycle, now.mono_cycles, now.dsp_steps,
                           life_mode, life_desc, &rf, &cap,
                           g_rf_block_next, g_rxstream_on);
}

/* Share the bounded setup ledger across the P04, P29 and P27 stages. */
int rf_capture_setup_trace_take(Dsp54MachineStamp now)
{
    if (!g_hot_env.rf_capture_setup32_trace ||
        (now.dsp_steps < g_hot_env.rf_capture_setup32_trace_after) ||
        g_hot_env.rf_capture_setup32_trace_n >=
            g_hot_env.rf_capture_setup32_trace_max)
        return 0;
    ++g_hot_env.rf_capture_setup32_trace_n;
    return 1;
}

static void capture_trace_read(Dsp54CaptureTrace *trace, CobbaRfOwner *owner,
                               const CobbaRfCaptureSetupState *cap, int read_config)
{
    *trace = (Dsp54CaptureTrace){0};
    trace->phase_qs = *owner->bts_phase_qs;
    trace->air_qs = owner->bts->clock.qs + trace->phase_qs;
    if (read_config) {
        CobbaRfContractState rf;
        int available = dsp54_diag_host_observation_enabled();
        dsp54_diag_rf_contract_state(&rf);
        dsp54_ports_trace_rf_config(trace->config, available, rf.config_epoch);
    } else {
        memcpy(trace->config, "not-read", sizeof "not-read");
    }
    (void)cobba_rf_bts_rx_assignment_state(owner, &trace->assignment);
    cobba_rf_native_channel_state(owner->radio, &trace->native);
    trace->readout = g_rf_capture_readout_armed ? 1u : 0u;
    trace->synth_arfcn = owner->handset->synth_arfcn;
    trace->lock_fn = *owner->bts_lock_fn;
    trace->lock_read = *owner->bts_lock_read;
    if (cap->capture_epoch && cap->capture_count && cap->capture_count <= RF_CAPTURE_WORDS) {
        trace->src0_valid = 1u;
        trace->src0_fn = owner->radio->capture_src_fn[0];
        trace->src0_qs = owner->radio->capture_src_qs[0];
    }
}

void rf_capture_setup_trace_p04(
    Dsp54MachineStamp now, CobbaRfOwner *owner,
    const CobbaRfCaptureSetupState *before, const CobbaRfCaptureSetupState *after)
{
    if (!before || !after || !rf_capture_setup_trace_take(now))
        return;
    Dsp54CaptureTrace trace;
    capture_trace_read(&trace, owner, after, 1);
    dsp54_trace_capture_p04(g_host_cycle, now.dsp_steps, before, after, &trace);
}

void rf_capture_setup_trace_p29(Dsp54MachineStamp now, CobbaRfOwner *owner,
                                uint16_t value, unsigned old_stage,
                                unsigned capture_terminal)
{
    if (!g_hot_env.rf_capture_setup32 || !rf_capture_setup_trace_take(now))
        return;
    CobbaRfCaptureSetupState cap = {0};
    Dsp54CaptureTrace trace;
    cobba_rf_capture_setup_state(owner, &cap);
    capture_trace_read(&trace, owner, &cap, capture_terminal);
    const char *reason = !capture_terminal ? "nonterminal" :
        trace.readout ? "readout-armed" : cobba_rf_latched_capture_setup_arm_reason(owner);
    dsp54_trace_capture_p29(value, g_host_cycle, now.dsp_steps,
        capture_terminal != 0, old_stage, reason, &cap, &trace);
}

void rf_capture_setup_trace_p27(
    Dsp54MachineStamp now, CobbaRfOwner *owner,
    const CobbaRfCaptureSetupState *before, unsigned activated, unsigned discarded)
{
    CobbaRfCaptureSetupState after;
    const char *reason;

    /* A steady live FIFO read is not a setup attempt.  Report only a pending
     * setup or an activation/discard transition so the bounded window cannot
     * be consumed by thousands of ordinary P27 samples before UA. */
    if (!before || (!before->setup_pending && !activated && !discarded) ||
        !rf_capture_setup_trace_take(now))
        return;
    cobba_rf_capture_setup_state(owner, &after);
    if (activated)
        reason = discarded ? "activated-discarded" : "activated";
    else if (g_rf_capture_readout_armed)
        reason = "readout-armed";
    else if (!before->setup_pending)
        reason = "setup-not-pending";
    else if (!cobba_rf_latched_capture_available(owner))
        reason = "capture-unavailable";
    else
        reason = discarded ? "discarded" : "activation-rejected";
    dsp54_ports_trace_p27(g_host_cycle, now.dsp_steps, reason,
                          activated, discarded, before, &after);
}

/* Investigation-only assigned-channel handoff.  Some assigned P04 images
 * remain valid through the external P03 rising edge even when the expected
 * terminal P29 write is absent.  Reuse the single COBBA arm predicate rather
 * than duplicating its generation/configuration checks; the extra precheck
 * only prevents this opt-in from arming an unassigned TS0 image.  The default
 * P29 path is untouched and this helper never reads DSP/private/BTS cursor
 * state or changes the RF clock. */
void rf_capture_p03_assigned_handoff(Dsp54MachineStamp now, CobbaRfOwner *owner)
{
    CobbaRfCaptureSetupState cap;
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    const char *reason;
    unsigned eligible = 0u;
    unsigned armed = 0u;
    static unsigned trace_n;

    if ((!g_hot_env.rf_capture_p03_assigned_handoff &&
         !g_hot_env.rf_capture_p03_pipeline) ||
        !g_hot_env.rf_capture_setup32)
        return;

    memset(&cap, 0, sizeof cap);
    memset(&assignment, 0, sizeof assignment);
    memset(&native, 0, sizeof native);
    cobba_rf_capture_setup_state(owner, &cap);
    (void)cobba_rf_bts_rx_assignment_state(owner, &assignment);
    cobba_rf_native_channel_state(owner->radio, &native);
    if (!assignment.valid && g_hot_env.rf_capture_p03_setup_image &&
        g_port4_latch == 0x0834u) {
        /* Before a dedicated assignment exists (and again after release),
         * P04 owns the complete 672-word TS0 receive image: two 32-word
         * setup blocks followed by the 608-word decoder window.  P03 opens
         * that physical transfer.  Waiting for the trailing P29 success word
         * before arming the image made those setup reads come from arbitrary
         * live air and circularly required a lucky timer phase. */
        if (!cap.token_assignment_generation) {
            eligible = 1u;
            reason = cobba_rf_latched_capture_setup_arm_reason(owner);
            if (reason && strcmp(reason, "ok") == 0) {
                armed = cobba_rf_latched_capture_setup_arm(owner) ? 1u : 0u;
                if (!armed)
                    reason = "arm-rejected";
            }
        } else {
            reason = "assignment-invalid";
        }
    } else if (!assignment.valid) {
        reason = "assignment-invalid";
    } else if (g_hot_env.rf_capture_p03_pipeline) {
        /* COBBA owns the two physical buffer banks and selects the image for
         * the completed frame from the P04 slot-completion edge.  The bridge
         * neither observes nor supplies an air frame or result label. */
        eligible = 1u;
        armed = cobba_rf_latched_capture_setup_arm_completed_frame(owner) ? 1u : 0u;
        reason = armed ? "completed-frame-bank" : "completed-frame-bank-or-guard";
    } else if (!cap.token_valid)
        reason = "token-invalid";
    else if (!cap.token_assignment_generation)
        reason = "token-unassigned";
    else if (cap.token_assignment_generation != assignment.generation)
        reason = "assignment-generation";
    else {
        eligible = 1u;
        reason = cobba_rf_latched_capture_setup_arm_reason(owner);
        if (reason && strcmp(reason, "ok") == 0) {
            armed = cobba_rf_latched_capture_setup_arm(owner) ? 1u : 0u;
            if (!armed)
                reason = "arm-rejected";
        }
    }

    if (trace_n < 64u && rf_capture_setup_trace_take(now)) {
        dsp54_ports_trace_p03_handoff(g_host_cycle, now.dsp_steps,
            g_hot_env.rf_capture_p03_pipeline ? 1u : 0u,
            eligible, armed, reason, &cap, &assignment,
            native.generation, native.valid ? 1u : 0u,
            native.channel_type,
            assignment.locked ? 1u : 0u,
            assignment.config_frozen ? 1u : 0u,
            owner->handset->synth_arfcn, owner->bts->frozen ? 1u : 0u,
            *owner->bts_on, *owner->bts_locked,
            owner->bts->assignment_generation, owner->bts->epoch);
        ++trace_n;
    }
}

/* Investigation-only external receive-envelope ledger.  The generic port
 * logger exhausts its output budget long before a post-release P29
 * transaction.  Bound this observer by DSP step and quota so the raw port
 * ordering at that seam can be compared without consulting DSP PC/private
 * RAM, descriptors, MDI results, or BTS time.  It never participates in a
 * port decision. */
void p29trace_emit(Dsp54MachineStamp now, CobbaRfOwner *owner,
                   char dir, uint16_t pa, uint16_t val)
{
    CobbaRfCaptureSetupState cap;
    static unsigned trace_n;
    const Dsp54PortTrace *trace = &g_hot_env.port_trace;
    /* UNTIL is inclusive, matching AFTER; reversed or malformed ranges fail
     * closed in the shared diagnostic-edge parser.  Apply before quota use. */
    if (!trace->p29 || !owner || !owner->radio ||
        !dsp54_diag_edge_p29trace_admit(now.dsp_steps) ||
        trace_n >= trace->p29_max || (trace->p29_pa >= 0 && pa != trace->p29_pa) ||
        (trace->writes_only && dir != 'W'))
        return;
    cobba_rf_capture_setup_state(owner, &cap);
    dsp54_ports_trace_p29(trace_n++, dir, pa, val,
                          g_host_cycle, now.mono_cycles, now.dsp_steps,
                          g_port3_latch, g_port4_latch,
                          ctsi_fine_sample(now),
                          g_bc->rf_frame_counter.counter.top + 1u,
                          g_bc->rf_frame_counter.counter.top,
                          g_frame_tick_next, g_rf_block_next,
                          g_bc->rf_frame_counter.fine_deadline,
                          g_bc->rx_frame_next, g_bc->sch_frame_origin,
                          g_bc->rf_frame_counter.compare,
                          g_bc->rx.compare_selected,
                          g_bc->rx.capture_selected,
                          g_bc->rx.frame_hold,
                          g_bc->rx.epoch,
                          g_bc->rx.acquisition_step,
                          g_bc->rx.capture_step, &cap);
}

/* Finalize observed source groups independently of the per-word quota. */
static void p27_window_trace(Dsp54MachineStamp now,
                             const CobbaRfSampleResult *sample)
{
    static Dsp54P27WindowTrace window;
    static unsigned groups;
    const unsigned provenance = COBBA_RF_SAMPLE_STATUS_FIFO |
                                COBBA_RF_SAMPLE_STATUS_PROVENANCE;
    int available = (sample->status & provenance) == provenance &&
                    !(sample->status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC);
    int same = available && window.words &&
        sample->source_fn == window.first.source_fn &&
        sample->source_arfcn == window.first.source_arfcn &&
        sample->source == window.first.source &&
        sample->burst == window.first.burst &&
        sample->capture_epoch == window.first.capture_epoch &&
        ((sample->status ^ window.first.status) &
         COBBA_RF_SAMPLE_STATUS_CAPTURE) == 0u &&
        now.dsp_steps >= window.last_dsp &&
        g_host_cycle >= window.last_host &&
        sample->source_qs >= window.last.source_qs;

    if (groups >= 4096u)
        return;
    if (same && (sample->status & COBBA_RF_SAMPLE_STATUS_CAPTURE))
        same = sample->capture_index == window.last.capture_index + 1u;
    if (window.words && !same) {
        dsp54_ports_trace_p27_window(groups++, &window);
        window.words = 0u;
    }
    if (!available || groups >= 4096u)
        return;
    if (!window.words) {
        window.first = *sample;
        window.first_host = g_host_cycle;
        window.first_dsp = now.dsp_steps;
    }
    window.last = *sample;
    window.last_host = g_host_cycle;
    window.last_dsp = now.dsp_steps;
    window.words++;
}

/* Opt-in typed P27 source formatter for ordinary and admitted input. */
void p27_source_trace(Dsp54MachineStamp now, const CobbaRfSampleResult *sample)
{
    static unsigned p27_source_trace_n;
    const Dsp54PortTrace *trace = &g_hot_env.port_trace;
    if (!trace->p27_source || now.dsp_steps < trace->source_after ||
        !dsp54_diag_p27source_host_admit(g_host_cycle))
        return;
    p27_window_trace(now, sample);
    if (p27_source_trace_n < trace->source_max)
        dsp54_trace_p27_source(p27_source_trace_n++, g_host_cycle, now.dsp_steps,
                               sample, g_port3_latch, g_port4_latch,
                               g_rxstream_on ? 1u : 0u);
}

static CobbaRfOwner observed_radio(void)
{
    if (!host_obs_admit())
        return (CobbaRfOwner){0};
    return cobba_rf_owner_from_radio(dsp54_active_radio());
}

void dsp54_diag_rf_contract_state(struct CobbaRfContractState *out)
{
    if (!out)
        return;
    /* Keep the existing audit of the snapshot request and route access. */
    if (!host_obs_admit()) {
        memset(out, 0, sizeof *out);
        return;
    }
    CobbaRfOwner owner = observed_radio();
    if (!owner.radio) {
        memset(out, 0, sizeof *out);
        return;
    }
    cobba_rf_contract_peek_state(&owner, out);
}

Dsp54TraceAir dsp54_trace_air(void)
{
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    return (Dsp54TraceAir){
        .master_qs = rf.master_qs, .emitted_qs = rf.emitted_qs,
        .frame = rf.frame, .pos = rf.pos, .bts_locked = rf.bts_locked,
        .burst = rf.burst,
        .last_fcch_valid = rf.last_fcch_valid, .fcch_reference_valid = rf.fcch_reference_valid,
        .detector_synced = rf.detector_synced, .sch_capture_armed = rf.sch_capture_armed
    };
}

uint32_t dsp54_diag_rf_last_frame(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_last_frame(&owner) : 0u;
}

uint32_t dsp54_diag_rf_last_pos(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_last_pos(&owner) : 0u;
}

char dsp54_diag_rf_last_burst(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_last_burst(&owner) : 0;
}

uint32_t dsp54_diag_rf_time(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_time(&owner) : 0u;
}

int dsp54_diag_rf_bts_timeline(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_bts_timeline(&owner) : 0;
}

unsigned dsp54_diag_rf_fifo_count(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_fifo_count(&owner) : 0u;
}

uint32_t dsp54_diag_rf_fifo_dropped(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_fifo_dropped(&owner) : 0u;
}

uint32_t dsp54_diag_rf_fifo_underruns(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.radio ? cobba_rf_fifo_underruns(&owner) : 0u;
}

uint32_t dsp54_diag_rf_transport_last_seq(void)
{
    CobbaRfOwner owner = observed_radio();
    return owner.transport_last_seq
        ? cobba_rf_transport_last_seq(*owner.transport_last_seq) : UINT32_MAX;
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
/* Called only while RX is open. rf_window_end clears the arm at the
 * P03 closing edge, including a close and reopen in one host grant. */
void dsp54_diag_fifo_window(const Dsp54BridgeCtx *bridge, CobbaRfOwner *owner)
{
    if (!bridge->dsp || !bridge->sem.rf_runtime)
        return;
    Dsp54WindowObservation *w = &bridge->sem.rf_runtime->window;
    if (w->armed || w->mode != 2u)
        return;
    unsigned capture;
    if (w->desc == 0x0040u && w->count == 23u)
        capture = COBBA_FIFO_PROV_SCH;
    else if ((w->desc == 0x0050u || w->desc == 0x0060u) && w->count == 19u)
        capture = COBBA_FIFO_PROV_XCCH;
    else
        return;
    if (cobba_rf_fifo_prov_modes(owner) & capture) {
        cobba_rf_fifo_prov_arm_mode2(owner, w->desc, w->count, w->b1);
        w->armed = true;
    }
}
#endif

#if C54X_DIAGNOSTIC_BUILD
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_contract.h"
#include "harness/diagnostics/dsp54_voice_trace_edge.h"

void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            uint16_t frame_word)
{
    Dsp54Status status;
    CobbaRfContractState rf;
    Dsp54VoiceFrameSnapshot snapshot;
    uint64_t host_cycle = g_host_cycle;
    if (!dsp54_diag_voice_trace_edge_frame_admit(host_cycle) || !dsp)
        return;
    dsp54_diag_status(dsp, &status);
    dsp54_diag_rf_contract_state(&rf);
    snapshot = (Dsp54VoiceFrameSnapshot){
        dsp54_diag_data_peek(dsp, 0x00FEu), dsp54_diag_data_peek(dsp, 0x00AAu),
        dsp54_diag_data_peek(dsp, 0x0020u), frame_word,
        dsp54_diag_data_peek(dsp, 0x06BEu), dsp54_diag_data_peek(dsp, 0x1836u),
        dsp54_diag_data_peek(dsp, 0x1F2Bu), dsp54_diag_data_peek(dsp, 0x1F2Du),
        dsp54_diag_data_peek(dsp, 0x085Du), dsp54_diag_data_peek(dsp, 0x2169u),
        dsp54_diag_data_peek(dsp, 0x1F2Fu), dsp54_diag_data_peek(dsp, 0x01F9u),
        dsp54_diag_data_peek(dsp, 0x00EFu), status.pc, status.st1, status.ifr,
        status.ifr_known,
        status.imr, dsp54_diag_data_peek(dsp, 0x00ACu),
        dsp54_diag_data_peek(dsp, 0x194Cu), rf.frame, rf.pos,
        rf.burst ? rf.burst : '-', status.pmst,
        dsp54_diag_data_peek(dsp, 0x0022u),
        dsp54_diag_data_peek(dsp, 0x0032u),
        dsp54_diag_data_peek(dsp, 0x0031u),
        dsp54_diag_data_peek(dsp, 0x0023u),
        dsp54_diag_data_peek(dsp, 0x0038u),
        dsp54_diag_data_peek(dsp, 0x0039u),
        dsp54_diag_data_peek(dsp, 0x003Au),
        dsp54_diag_data_peek(dsp, 0x003Bu)
    };
    dsp54_diag_voice_trace_edge_frame(&snapshot, host_cycle, rtc_mono,
                                       dsp_steps, deadline, 0u);
}

void dsp54_diag_voice_dac(uint64_t rtc_mono, uint64_t dsp_steps,
                          uint16_t value)
{
    Dsp54Status status;
    Dsp54VoiceDacSnapshot snapshot;
    uint64_t host_cycle = g_host_cycle;
    if (!dsp54_diag_voice_trace_edge_dac_admit(host_cycle))
        return;
    memset(&snapshot, 0, sizeof snapshot);
    if (g_dsp) {
        dsp54_diag_status(g_dsp, &status);
        snapshot = (Dsp54VoiceDacSnapshot){
            status.pc, status.st1, status.ifr, status.ifr_known, status.imr,
            dsp54_diag_data_peek(g_dsp, 0x00FEu),
            dsp54_diag_data_peek(g_dsp, 0x00AAu),
            dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu)
        };
    }
    dsp54_diag_voice_trace_edge_dac(&snapshot, host_cycle, rtc_mono,
                                    dsp_steps, value);
}

#else

void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            uint16_t frame_word)
{
    (void)dsp;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)deadline;
    (void)frame_word;
}

void dsp54_diag_voice_dac(uint64_t rtc_mono, uint64_t dsp_steps,
                          uint16_t value)
{
    (void)rtc_mono;
    (void)dsp_steps;
    (void)value;
}

#endif
