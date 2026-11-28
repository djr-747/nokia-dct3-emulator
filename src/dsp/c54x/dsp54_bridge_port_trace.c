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

static int g_rxdiff_init;
static int g_rxdiff_on;
static int g_rxdiff_stage;
static uint32_t g_rxdiff_lo[2], g_rxdiff_hi[2];
static unsigned g_rxdiff_n[2];
static uint32_t g_rxdiff_frame[2] = { UINT32_MAX, UINT32_MAX };
static unsigned g_rxdiff_frame_n[2];

static int rxdiff_addr(uint16_t addr)
{
    if (g_rxdiff_stage == 2)
        return addr >= 0x1AE0u && addr <= 0x1B51u;
    if (g_rxdiff_stage)
        return (addr >= 0x1200u && addr <= 0x1447u) ||
               (addr >= 0x1798u && addr <= 0x179Bu) ||
               (addr >= 0x1DB4u && addr <= 0x1E25u);
    return (addr >= 0x1900u && addr <= 0x1BFFu) ||
           addr == 0x06E3u || addr == 0x194Au;
}

static void rxdiff_lazy_init(void)
{
    if (g_rxdiff_init) return;
    g_rxdiff_init = 1;
    const char *e = getenv("DSP54_RXDIFFTRACE");
    if (!e || !*e) return;
    {
        const char *stage = getenv("DSP54_RXDIFFSTAGE");
        g_rxdiff_stage = stage && *stage ? atoi(stage) : 0;
    }
    char *p = (char *)e;
    for (unsigned i = 0; i < 2u; ++i) {
        char *end;
        unsigned long lo = strtoul(p, &end, 0);
        if (end == p) return;
        g_rxdiff_lo[i] = g_rxdiff_hi[i] = (uint32_t)lo;
        if (*end == '-') {
            p = end + 1;
            unsigned long hi = strtoul(p, &end, 0);
            if (end == p) return;
            g_rxdiff_hi[i] = (uint32_t)hi;
        }
        if (i == 0u && *end == ',') { p = end + 1; continue; }
        break;
    }
    g_rxdiff_on = 1;
}

void dsp54_diag_rxdiff_write(struct Dsp54* dsp, uint16_t addr,
                             uint16_t old_val, uint16_t new_val)
{
    Dsp54Status st;

    rxdiff_lazy_init();
    if (!g_rxdiff_on || !rxdiff_addr(addr) || !dsp) return;
    dsp54_diag_status(dsp, &st);
    if (g_rxdiff_stage == 1 &&
        st.pc != 0x74E0u && st.pc != 0x5B1Cu && st.pc != 0x5CDCu &&
        st.pc != 0x51CFu && st.pc != 0x74B4u && st.pc != 0x516Eu &&
        st.pc != 0x517Eu)
        return;
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    unsigned w = 2u;
    for (unsigned i = 0; i < 2u; ++i)
        if (rf.frame >= g_rxdiff_lo[i] && rf.frame <= g_rxdiff_hi[i]) { w = i; break; }
    if (w == 2u || g_rxdiff_n[w] >= (g_rxdiff_stage ? 16384u : 4096u)) return;
    if (g_rxdiff_frame[w] != rf.frame) {
        g_rxdiff_frame[w] = rf.frame;
        g_rxdiff_frame_n[w] = 0u;
    }
    /* Keep both eras represented: a busy first frame must not consume the
     * entire quota before the later post-release frames are reached. */
    if (g_rxdiff_frame_n[w] >= (g_rxdiff_stage ? 2048u : 96u)) return;
    ++g_rxdiff_frame_n[w];
    fprintf(stderr,
            "[dsp54] RXDIFF w=%u n=%u frame=%u pos=%u burst=%c addr=%04x "
            "old=%04x new=%04x pc=%04x st1=%04x ifr=%04x imr=%04x "
            "mode=%04x desc=%04x 194a=%04x 194b=%04x 194c=%04x 195b=%04x "
            "19fe=%04x 19ff=%04x 1ae0=%04x 1b00=%04x st_ifr_known=%04x\n",
            w, g_rxdiff_n[w]++, rf.frame, rf.pos, rf.burst ? rf.burst : '-',
            addr, old_val, new_val, st.pc, st.st1, st.ifr, st.imr,
            dsp54_diag_data_peek(dsp, 0x00ACu), dsp54_diag_data_peek(dsp, 0x194Cu),
            dsp54_diag_data_peek(dsp, 0x194Au), dsp54_diag_data_peek(dsp, 0x194Bu),
            dsp54_diag_data_peek(dsp, 0x194Cu), dsp54_diag_data_peek(dsp, 0x195Bu),
            dsp54_diag_data_peek(dsp, 0x19FEu), dsp54_diag_data_peek(dsp, 0x19FFu),
            dsp54_diag_data_peek(dsp, 0x1AE0u), dsp54_diag_data_peek(dsp, 0x1B00u), st.ifr_known);
}

void dsp54_diag_daramtrace_write(struct Dsp54* dsp, uint16_t addr, uint16_t old_val, uint16_t new_val)
{
    dsp54_diag_rf_window_note_core_write(addr, new_val); uint64_t host_cycle = g_bc ? g_host_cycle : 0u;
    dsp54_diag_edge_daramtrace_write(dsp, addr, old_val, new_val, host_cycle, g_port3_latch,
                                     g_port4_latch, g_bc ? g_bc->sem.p27_val : 0u, g_bc && g_rxstream_on);
}

static int g_rf_lifecycle_on;
static unsigned g_rf_lifecycle_n, g_rf_lifecycle_max = 256u;
static uint64_t g_rf_lifecycle_after;

/* Observer-only ledger for the same port stream.  The knob is default OFF
 * and the collector may include private producer/PC labels for correlation;
 * none of those labels feed the production transaction above. */
#define P27_WRITE_TRACE_WORDS 64u
typedef struct {
    int active;
    unsigned words;
    unsigned stored;
    uint16_t values[P27_WRITE_TRACE_WORDS];
    uint32_t hash;
    uint16_t first_pc, last_pc;
    uint16_t first_mode, last_mode;
    uint16_t first_desc, last_desc;
    uint64_t first_host, last_host;
    uint64_t first_rtc, last_rtc;
    uint64_t first_dsp, last_dsp;
    uint32_t first_fn, last_fn;
    uint32_t first_pos, last_pos;
    uint16_t producer_ar2;
    uint16_t producer_words[12];
    unsigned producer_count;
    uint32_t producer_hash;
    uint16_t diag_rach_w1838;
    uint16_t diag_rach_ra;
    uint16_t diag_rach_delta;
    uint16_t diag_rach_base;
    uint16_t req_valid;
    uint16_t start_stage;
} P27WriteTrace;

static P27WriteTrace g_p27_write_trace;
static int g_p27_write_trace_init;
static int g_p27_write_trace_on;
static unsigned g_p27_write_trace_left = 64u;
static unsigned g_p27_write_trace_seq;

static void p27_write_trace_lazy(void)
{
    if (g_p27_write_trace_init)
        return;
    g_p27_write_trace_init = 1;
    {
        const char *v = getenv("DSP54_P27_WRITE_TRACE");
        g_p27_write_trace_on = v && *v && atoi(v) != 0;
    }
    {
        const char *v = getenv("DSP54_P27_WRITE_TRACE_MAX");
        if (v && *v) {
            unsigned n = (unsigned)strtoul(v, NULL, 0);
            if (n > 256u)
                n = 256u;
            if (n)
                g_p27_write_trace_left = n;
        }
    }
}

static void p27_write_trace_capture_producer(P27WriteTrace *trace)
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
    if (!g_dsp)
        return;
    memset(&st, 0, sizeof st);
    dsp54_diag_status(g_dsp, &st);
    trace->producer_ar2 = st.ar[2];
    trace->producer_count = 12u;
    for (i = 0; i < trace->producer_count; ++i) {
        uint16_t value = dsp54_diag_data_peek(
            g_dsp, (uint16_t)(trace->producer_ar2 + (uint16_t)i));
        trace->producer_words[i] = value;
        trace->producer_hash ^= value;
        trace->producer_hash *= 16777619u;
    }
    /* Observer-only correlation with the retired private schedule tuple.
     * These words are never returned to the production P21/P27 collector;
     * they exist only to identify the external timer transaction that owns
     * the same scheduled frame. */
    trace->diag_rach_w1838 = dsp54_diag_data_peek(g_dsp, 0x1838u);
    trace->diag_rach_ra = dsp54_diag_data_peek(g_dsp, 0x1967u);
    trace->diag_rach_delta = dsp54_diag_data_peek(g_dsp, 0x195eu);
    trace->diag_rach_base = dsp54_diag_data_peek(g_dsp, 0x195fu);
}

static void p27_write_trace_emit(void)
{
    uint16_t request_stage, request_valid;
    unsigned i;

    if (!g_p27_write_trace.active)
        return;
    if (!g_p27_write_trace_left) {
        g_p27_write_trace.active = 0;
        return;
    }
    dsp54_p27_tx_trace_request_state(&request_stage, &request_valid);
    g_p27_write_trace.req_valid = request_valid;
    g_p27_write_trace.start_stage = request_stage;
    fprintf(stderr,
            "[dsp54] P27-WRITE-TX #%u words=%u stored=%u hash=%08x "
            "pc=%04x-%04x host=%llu-%llu rtc=%llu-%llu dsp=%llu-%llu "
            "mode=%04x-%04x desc=%04x-%04x air=%u/%u-%u/%u "
            "diag_rach=%04x/%04x/%04x/%04x "
            "req=%u stage=%u "
            "producer_ar2=%04x producer_words=%u producer_hash=%08x producer=",
            ++g_p27_write_trace_seq, g_p27_write_trace.words,
            g_p27_write_trace.stored, g_p27_write_trace.hash,
            g_p27_write_trace.first_pc, g_p27_write_trace.last_pc,
            (unsigned long long)g_p27_write_trace.first_host,
            (unsigned long long)g_p27_write_trace.last_host,
            (unsigned long long)g_p27_write_trace.first_rtc,
            (unsigned long long)g_p27_write_trace.last_rtc,
            (unsigned long long)g_p27_write_trace.first_dsp,
            (unsigned long long)g_p27_write_trace.last_dsp,
            g_p27_write_trace.first_mode, g_p27_write_trace.last_mode,
            g_p27_write_trace.first_desc, g_p27_write_trace.last_desc,
            g_p27_write_trace.first_fn, g_p27_write_trace.first_pos,
            g_p27_write_trace.last_fn, g_p27_write_trace.last_pos,
            g_p27_write_trace.diag_rach_w1838,
            g_p27_write_trace.diag_rach_ra,
            g_p27_write_trace.diag_rach_delta,
            g_p27_write_trace.diag_rach_base,
            g_p27_write_trace.req_valid,
            g_p27_write_trace.start_stage,
            g_p27_write_trace.producer_ar2,
            g_p27_write_trace.producer_count,
            g_p27_write_trace.producer_hash);
    for (i = 0; i < g_p27_write_trace.producer_count; ++i)
        fprintf(stderr, "%s%04x", i ? "," : "",
                g_p27_write_trace.producer_words[i]);
    fputs(" p27_vals=", stderr);
    for (i = 0; i < g_p27_write_trace.stored; ++i)
        fprintf(stderr, "%s%04x", i ? "," : "", g_p27_write_trace.values[i]);
    if (g_p27_write_trace.stored < g_p27_write_trace.words)
        fputs(",...", stderr);
    fputc('\n', stderr);
    --g_p27_write_trace_left;
    g_p27_write_trace.active = 0;
}

void p27_write_trace_observe(Dsp54MachineStamp now, uint16_t pa, uint16_t val)
{
    CobbaRfContractState rf;
    uint16_t pc, mode, desc;
    uint64_t host, rtc, dsp;

    p27_write_trace_lazy();
    if (!g_p27_write_trace_on)
        return;
    /* Any other DSP-port write terminates the contiguous 0x27 transaction. */
    if (pa != 0x27u) {
        p27_write_trace_emit();
        return;
    }
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    pc = dsp54_diag_pc();
    mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
    desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
    host = g_host_cycle;
    rtc = now.mono_cycles;
    dsp = now.dsp_steps;
    if (!g_p27_write_trace.active) {
        memset(&g_p27_write_trace, 0, sizeof g_p27_write_trace);
        g_p27_write_trace.active = 1;
        g_p27_write_trace.hash = 2166136261u;
        g_p27_write_trace.first_pc = pc;
        g_p27_write_trace.first_mode = mode;
        g_p27_write_trace.first_desc = desc;
        g_p27_write_trace.first_host = host;
        g_p27_write_trace.first_rtc = rtc;
        g_p27_write_trace.first_dsp = dsp;
        g_p27_write_trace.first_fn = rf.frame;
        g_p27_write_trace.first_pos = rf.pos;
        p27_write_trace_capture_producer(&g_p27_write_trace);
    }
    if (g_p27_write_trace.stored < P27_WRITE_TRACE_WORDS)
        g_p27_write_trace.values[g_p27_write_trace.stored++] = val;
    g_p27_write_trace.hash ^= val;
    g_p27_write_trace.hash *= 16777619u;
    ++g_p27_write_trace.words;
    g_p27_write_trace.last_pc = pc;
    g_p27_write_trace.last_mode = mode;
    g_p27_write_trace.last_desc = desc;
    g_p27_write_trace.last_host = host;
    g_p27_write_trace.last_rtc = rtc;
    g_p27_write_trace.last_dsp = dsp;
    g_p27_write_trace.last_fn = rf.frame;
    g_p27_write_trace.last_pos = rf.pos;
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

void rf_capture_lifecycle_emit(Dsp54MachineStamp now, void *rf_arg, const char *event,
                                       const char *reason)
{
    struct CobbaRfState *rf_state = rf_arg;
    CobbaRfCaptureSetupState cap;
    CobbaRfContractState rf;
    uint16_t life_mode, life_desc;
    rf_capture_lifecycle_lazy();
    if (g_rf_lifecycle_on != 1 || g_rf_lifecycle_n >= g_rf_lifecycle_max ||
        (now.dsp_steps < g_rf_lifecycle_after)) return;
    /* This observer intentionally records every P03 edge when opted in;
     * firmware mode/descriptor are context, not an event filter. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
    cobba_rf_capture_setup_state(&cobba_owner, &cap);
    dsp54_diag_rf_contract_state(&rf);
    ++g_rf_lifecycle_n;
    life_mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
    life_desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
    dsp54_ports_trace_life(g_rf_lifecycle_n, event, reason,
                           g_host_cycle, now.mono_cycles, now.dsp_steps,
                           life_mode, life_desc, &rf, &cap,
                           g_rf_block_next, g_rf_block_retained_next,
                           g_rxstream_on);
}

/* Setup-generation observer used only by the bounded after-window ledger.
 * Keep the predicate side-effect free and in the same order as
 * cobba_rf_latched_capture_setup_arm(), so a row names the first guard which
 * would reject a P29 arm without duplicating or changing the production arm. */
static int rf_capture_setup_trace_take(Dsp54MachineStamp now)
{
    if (!g_hot_env.rf_capture_setup32_trace ||
        (now.dsp_steps < g_hot_env.rf_capture_setup32_trace_after) ||
        g_hot_env.rf_capture_setup32_trace_n >=
            g_hot_env.rf_capture_setup32_trace_max)
        return 0;
    ++g_hot_env.rf_capture_setup32_trace_n;
    return 1;
}

void rf_capture_setup_trace_p04(
    Dsp54MachineStamp now, void *rf_arg, const void *before_arg,
    const void *after_arg)
{
    struct CobbaRfState *rf_state = rf_arg;
    const CobbaRfCaptureSetupState *before = before_arg;
    const CobbaRfCaptureSetupState *after = after_arg;
    CobbaRfContractState rf;
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    char rf_config[16];
    int rf_contract_available;
    uint64_t air_qs;
    unsigned src0_valid;

    if (!before || !after || !rf_capture_setup_trace_take(now))
        return;
    air_qs = rf_state->bts.clock.qs + (uint64_t)rf_state->bts_phase_qs;
    src0_valid = after->capture_epoch != 0u && after->capture_count != 0u &&
                 after->capture_count <= RF_CAPTURE_WORDS;
    memset(&rf, 0, sizeof rf);
    memset(&assignment, 0, sizeof assignment);
    memset(&native, 0, sizeof native);
    rf_contract_available = dsp54_diag_host_observation_enabled();
    dsp54_diag_rf_contract_state(&rf);
    dsp54_ports_trace_rf_config(rf_config, rf_contract_available,
                                rf.config_epoch);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment);
    cobba_rf_native_channel_state(&rf_state->radio, &native);
    dsp54_trace_capture_p04(g_host_cycle, now.dsp_steps, before, after, rf_config,
        &assignment, native.generation, native.valid ? 1u : 0u,
        native.channel_type, rf_state->handset.synth_arfcn,
        g_rf_capture_readout_armed ? 1u : 0u, air_qs,
        rf_state->bts_phase_qs, rf_state->bts_lock_fn,
        rf_state->bts_lock_read, src0_valid,
        src0_valid ? rf_state->radio.capture_src_fn[0] : 0u,
        src0_valid ? rf_state->radio.capture_src_qs[0] : 0u);
}

void rf_capture_setup_trace_p29(Dsp54MachineStamp now, void *rf_arg, uint16_t value,
                                       unsigned old_stage, unsigned capture_terminal)
{
    struct CobbaRfState *rf_state = rf_arg;
    CobbaRfCaptureSetupState cap;
    CobbaRfContractState rf;
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    const char *reason;
    char rf_config[16];
    int rf_contract_available;
    uint64_t air_qs;
    unsigned src0_valid;

    if (!g_hot_env.rf_capture_setup32 ||
        !rf_capture_setup_trace_take(now))
        return;
    memset(&cap, 0, sizeof cap);
    memset(&rf, 0, sizeof rf);
    memset(&assignment, 0, sizeof assignment);
    memset(&native, 0, sizeof native);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
    cobba_rf_capture_setup_state(&cobba_owner, &cap);
    air_qs = rf_state->bts.clock.qs + (uint64_t)rf_state->bts_phase_qs;
    src0_valid = cap.capture_epoch != 0u && cap.capture_count != 0u &&
                 cap.capture_count <= RF_CAPTURE_WORDS;
    if (capture_terminal) {
        rf_contract_available = dsp54_diag_host_observation_enabled();
        dsp54_diag_rf_contract_state(&rf);
        dsp54_ports_trace_rf_config(rf_config, rf_contract_available,
                                    rf.config_epoch);
    } else {
        memcpy(rf_config, "not-read", sizeof "not-read");
    }
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf_state);
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner2, &assignment);
    cobba_rf_native_channel_state(&rf_state->radio, &native);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(rf_state);
    reason = capture_terminal
           ? (g_rf_capture_readout_armed
                  ? "readout-armed"
                  : cobba_rf_latched_capture_setup_arm_reason(&cobba_owner3))
           : "nonterminal";
    dsp54_trace_capture_p29(value, g_host_cycle, now.dsp_steps,
        capture_terminal ? 1u : 0u, old_stage,
        g_rf_capture_readout_armed ? 1u : 0u, reason, &cap, rf_config,
        &assignment, native.generation, native.valid ? 1u : 0u,
        native.channel_type, rf_state->handset.synth_arfcn, air_qs,
        rf_state->bts_phase_qs, rf_state->bts_lock_fn,
        rf_state->bts_lock_read, src0_valid,
        src0_valid ? rf_state->radio.capture_src_fn[0] : 0u,
        src0_valid ? rf_state->radio.capture_src_qs[0] : 0u);
}

void rf_capture_setup_trace_p27(
    Dsp54MachineStamp now, void *rf_arg, const void *before_arg,
    unsigned activated, unsigned discarded)
{
    struct CobbaRfState *rf = rf_arg;
    const CobbaRfCaptureSetupState *before = before_arg;
    CobbaRfCaptureSetupState after;
    const char *reason;

    /* A steady live FIFO read is not a setup attempt.  Report only a pending
     * setup or an activation/discard transition so the bounded window cannot
     * be consumed by thousands of ordinary P27 samples before UA. */
    if (!before || (!before->setup_pending && !activated && !discarded) ||
        !rf_capture_setup_trace_take(now))
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_capture_setup_state(&cobba_owner, &after);
    if (activated)
        reason = discarded ? "activated-discarded" : "activated";
    else if (g_rf_capture_readout_armed)
        reason = "readout-armed";
    else if (!before->setup_pending)
        reason = "setup-not-pending";
    else {
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
        if (!cobba_rf_latched_capture_available(&cobba_owner2))
            reason = "capture-unavailable";
        else
            reason = discarded ? "discarded" : "activation-rejected";
    }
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
void rf_capture_p03_assigned_handoff(Dsp54MachineStamp now, void *rf_arg)
{
    struct CobbaRfState *rf = rf_arg;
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
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_capture_setup_state(&cobba_owner, &cap);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner2, &assignment);
    cobba_rf_native_channel_state(&rf->radio, &native);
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
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(rf);
            reason = cobba_rf_latched_capture_setup_arm_reason(&cobba_owner3);
            if (reason && strcmp(reason, "ok") == 0) {
                CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(rf);
                armed = cobba_rf_latched_capture_setup_arm(&cobba_owner4) ? 1u : 0u;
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
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(rf);
        armed = cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner5) ? 1u : 0u;
        reason = armed ? "completed-frame-bank" : "completed-frame-bank-or-guard";
    } else if (!cap.token_valid)
        reason = "token-invalid";
    else if (!cap.token_assignment_generation)
        reason = "token-unassigned";
    else if (cap.token_assignment_generation != assignment.generation)
        reason = "assignment-generation";
    else {
        eligible = 1u;
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(rf);
        reason = cobba_rf_latched_capture_setup_arm_reason(&cobba_owner6);
        if (reason && strcmp(reason, "ok") == 0) {
            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(rf);
            armed = cobba_rf_latched_capture_setup_arm(&cobba_owner7) ? 1u : 0u;
            if (!armed)
                reason = "arm-rejected";
        }
    }

    if (g_hot_env.rf_capture_setup32_trace &&
        (now.dsp_steps >= g_hot_env.rf_capture_setup32_trace_after) &&
        trace_n < 64u) {
        dsp54_ports_trace_p03_handoff(g_host_cycle, now.dsp_steps,
            g_hot_env.rf_capture_p03_pipeline ? 1u : 0u,
            eligible, armed, reason, &cap, &assignment,
            native.generation, native.valid ? 1u : 0u,
            native.channel_type,
            assignment.locked ? 1u : 0u,
            assignment.config_frozen ? 1u : 0u,
            rf->handset.synth_arfcn, rf->bts.frozen ? 1u : 0u,
            rf->bts_on, rf->bts_locked,
            rf->bts.assignment_generation, rf->bts.epoch);
        ++trace_n;
    }
}

/* Investigation-only external receive-envelope ledger.  The generic port
 * logger exhausts its output budget long before a post-release P29
 * transaction.  Bound this observer by DSP step and quota so the raw port
 * ordering at that seam can be compared without consulting DSP PC/private
 * RAM, descriptors, MDI results, or BTS time.  It never participates in a
 * port decision. */
void p29trace_emit(Dsp54MachineStamp now, void *rf_arg, char dir, uint16_t pa, uint16_t val)
{
    struct CobbaRfState *rf = rf_arg;
    CobbaRfCaptureSetupState cap;
    static int trace_init;
    static int trace_on;
    static unsigned trace_n;
    static unsigned trace_max = 4096u;
    static int trace_pa = -1;
    static int trace_writes_only;

    if (!trace_init) {
        const char *e = getenv("DSP54_P29TRACE");
        const char *max = getenv("DSP54_P29TRACE_MAX");
        const char *port = getenv("DSP54_P29TRACE_PA");
        const char *writes = getenv("DSP54_P29TRACE_WRITES_ONLY");
        trace_on = e && *e && strtol(e, NULL, 0) != 0;
        trace_writes_only = writes && *writes && strtol(writes, NULL, 0) != 0;
        if (port && *port)
            trace_pa = (int)strtol(port, NULL, 0);
        if (max && *max) {
            unsigned long n = strtoul(max, NULL, 0);
            if (n)
                trace_max = n > 65536u ? 65536u : (unsigned)n;
        }
        trace_init = 1;
    }
    /* UNTIL is inclusive, matching AFTER; reversed or malformed ranges fail
     * closed in the shared diagnostic-edge parser.  Apply before quota use. */
    if (!trace_on || !dsp54_diag_edge_p29trace_admit(now.dsp_steps) ||
        trace_n >= trace_max || (trace_pa >= 0 && pa != trace_pa) ||
        (trace_writes_only && dir != 'W'))
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_capture_setup_state(&cobba_owner, &cap);
    dsp54_ports_trace_p29(trace_n++, dir, pa, val,
                          g_host_cycle, now.mono_cycles, now.dsp_steps,
                          g_port3_latch, g_port4_latch,
                          g_ctsi_counter_block.count,
                          g_ctsi_counter_block.period,
                          g_ctsi_counter_block.shadow_valid ? 1u : 0u,
                          g_ctsi_counter_block.shadow_period,
                          g_ctsi_counter_block.shadow_edges,
                          g_ctsi_epoch.p0e_last,
                          g_frame_tick_next, g_rf_block_next,
                          g_slottimer_deadline,
                          g_ctsi_free_frame_valid ? 1u : 0u,
                          g_ctsi_free_frame_next,
                          g_ctsi_free_frame_generation,
                          g_bc->ctsi_port0f_active_value,
                          g_bc->ctsi_port0f_active_phasebank,
                          g_bc->ctsi_port0f_phasebank_selected,
                          g_bc->ctsi_rx_frame_hold,
                          g_bc->fcch_epoch_stage,
                          g_bc->fcch_epoch_p29_stage,
                          g_bc->capture_p29_stage, &cap);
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
void p27_source_trace_with_observer(
    Dsp54MachineStamp now, const void *sample_arg,
    CobbaRfSampleObserverContext *observer)
{
    const CobbaRfSampleResult *sample = sample_arg;
    static int p27_source_trace_init;
    static int p27_source_trace_on;
    static uint64_t p27_source_trace_after;
    static unsigned p27_source_trace_n;
    static unsigned p27_source_trace_max = 131072u;
    dsp54_rf_signal_join_p27_observe(
        sample, observer, g_bc ? g_bc->rf_frame_counter.counter.epoch_generation
                               : 0u);
    if (!p27_source_trace_init) {
        const char *e = getenv("DSP54_P27SOURCE_TRACE");
        const char *after = getenv("DSP54_P27SOURCE_DSP_AFTER");
        const char *max = getenv("DSP54_P27SOURCE_MAX");
        p27_source_trace_init = 1;
        p27_source_trace_on = e && *e;
        if (after && *after)
            p27_source_trace_after = strtoull(after, NULL, 0);
        if (max && *max) {
            unsigned long n = strtoul(max, NULL, 0);
            if (n >= 1u && n <= 131072u)
                p27_source_trace_max = (unsigned)n;
        }
    }
    if (!p27_source_trace_on || now.dsp_steps < p27_source_trace_after ||
        !dsp54_diag_p27source_host_admit(g_host_cycle))
        return;
    p27_window_trace(now, sample);
    if (p27_source_trace_n < p27_source_trace_max) {
        unsigned fifo = (sample->status & COBBA_RF_SAMPLE_STATUS_FIFO) != 0u;
        unsigned have_source = fifo &&
            (sample->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
        unsigned from_capture = have_source &&
            (sample->status & COBBA_RF_SAMPLE_STATUS_CAPTURE);
        unsigned empty = (sample->status &
            (COBBA_RF_SAMPLE_STATUS_RX_CLOSED | COBBA_RF_SAMPLE_STATUS_UNDERRUN)) != 0u;
        /* Keep the legacy have/source-coordinate fields FIFO-scoped.
         * PRECLOCK_DIRECT still reports its explicit reason/source, while
         * these fields retain their historical absent/zero representation.
         * The atomic result supplies capture identity even when its source
         * coordinates are unavailable. No lazy observer accessors are used. */
        uint64_t src_qs = have_source ? sample->source_qs : 0u;
        uint32_t src_fn = have_source ? sample->source_fn : 0u;
        uint32_t src_pos = have_source ? sample->source_pos : 0u;
        uint32_t src_block = have_source ? sample->source_block : 0u;
        char src_burst = have_source ? sample->burst : '-';
        char src_lane = have_source ? sample->lane : '-';
        dsp54_trace_p27_source(p27_source_trace_n++, g_host_cycle,
            now.dsp_steps, sample->value, have_source ? 1u : 0u,
            from_capture ? 1u : 0u, sample->capture_epoch,
            sample->capture_index, src_qs, src_fn, src_pos,
            src_burst ? src_burst : '-',
            src_lane ? src_lane : '-', src_block, g_port3_latch,
            g_port4_latch,
            empty, fifo,
            g_rxstream_on ? 1u : 0u, sample->arfcn,
            sample->reason, sample->source_arfcn, sample->source,
            sample->diagnostic_provider, sample->diagnostic_window,
            sample->diagnostic_offset);
    }
}

void p27_source_trace(Dsp54MachineStamp now,
                      const void *sample_arg)
{
    p27_source_trace_with_observer(now, sample_arg, NULL);
}


static int rf_contract_state_snapshot(struct CobbaRfContractState *out,
                                      int require_host_observation)
{
    void *state;

    if (!out)
        return 0;
    if (require_host_observation && !host_obs_admit()) {
        memset(out, 0, sizeof *out);
        return 0;
    }
    state = dsp54_diag_rf_route();
    if (!state) {
        memset(out, 0, sizeof *out);
        return 0;
    }
    CobbaRfOwner owner = cobba_rf_owner_from_state(state);
    dsp54_diag_rf_contract_peek(&owner, out);
    return 1;
}

void dsp54_diag_rf_contract_state(struct CobbaRfContractState *out)
{
    void *state;

    if (!out)
        return;
    if (!host_obs_admit()) {
        memset(out, 0, sizeof *out);
        return;
    }
    state = dsp54_diag_rf_route();
    if (!state) {
        memset(out, 0, sizeof *out);
        return;
    }
    CobbaRfOwner owner = cobba_rf_owner_from_state(state);
    cobba_rf_contract_peek_state(&owner, out);
}

int dsp54_diag_rf_alignment_contract_state(struct CobbaRfContractState *out)
{
    if (!dsp54_diag_rf_alignment_trace_enabled()) {
        if (out)
            memset(out, 0, sizeof *out);
        return 0;
    }
    return rf_contract_state_snapshot(out, 0);
}

uint32_t dsp54_diag_rf_last_frame(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_last_frame(&cobba_owner) : 0u;
}

uint32_t dsp54_diag_rf_last_pos(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_last_pos(&cobba_owner) : 0u;
}

char dsp54_diag_rf_last_burst(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_last_burst(&cobba_owner) : 0;
}

uint32_t dsp54_diag_rf_time(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_time(&cobba_owner) : 0u;
}

int dsp54_diag_rf_bts_timeline(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_bts_timeline(&cobba_owner) : 0;
}

unsigned dsp54_diag_rf_fifo_count(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_count(&cobba_owner) : 0u;
}

uint32_t dsp54_diag_rf_fifo_dropped(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_dropped(&cobba_owner) : 0u;
}

uint32_t dsp54_diag_rf_fifo_underruns(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_underruns(&cobba_owner) : 0u;
}

uint32_t dsp54_diag_rf_transport_last_seq(void)
{
    CobbaRfState *st = dsp54_diag_rf_route();
    return st ? cobba_rf_transport_last_seq(st->transport_last_seq) : UINT32_MAX;
}

int dsp54_diag_rf_fifo_prov_mode2_enabled(void)
{
    /* These switches authorize one scoped, observation-only provenance
     * ledger.  Do not require DSP54_HOST_OBS: that broad unlock also admits
     * host state to unrelated bridge probes and can change timing decisions. */
    CobbaRfState *st = g_cobba_rf_route;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_prov_mode2_enabled(&cobba_owner) : 0;
}

int dsp54_diag_rf_fifo_prov_sch_enabled(void)
{
    CobbaRfState *st = g_cobba_rf_route;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_prov_sch_enabled(&cobba_owner) : 0;
}

int dsp54_diag_rf_fifo_prov_xcch_enabled(void)
{
    CobbaRfState *st = g_cobba_rf_route;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    return st ? cobba_rf_fifo_prov_xcch_enabled(&cobba_owner) : 0;
}

void dsp54_diag_rf_fifo_prov_arm_mode2(uint16_t desc, uint16_t win,
                                       uint16_t b1)
{
    CobbaRfState *st = g_cobba_rf_route;
    if (!st)
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_fifo_prov_arm_mode2(&cobba_owner, desc, win, b1);
}

int dsp54_diag_rf_last_sample_provenance(uint64_t *src_qs,
                                         uint32_t *src_fn,
                                         uint32_t *src_pos,
                                         char *src_burst,
                                         char *src_lane,
                                         uint32_t *src_block,
                                         unsigned *index)
{
    CobbaRfState *st = g_cobba_rf_route;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    if (!st || !cobba_rf_fifo_prov_mode2_enabled(&cobba_owner)) {
        if (src_qs)
            *src_qs = 0u;
        if (src_fn)
            *src_fn = 0u;
        if (src_pos)
            *src_pos = 0u;
        if (src_burst)
            *src_burst = 0;
        if (src_lane)
            *src_lane = 0;
        if (src_block)
            *src_block = 0u;
        if (index)
            *index = UINT_MAX;
        return 0;
    }
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
    return cobba_rf_last_sample_provenance(&cobba_owner2,
        src_qs, src_fn, src_pos, src_burst, src_lane, src_block, index);
}


#if C54X_DIAGNOSTIC_BUILD

#include <string.h>

#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_prelude.h"
#include "dct3_dsp54.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_contract.h"
#include "harness/diagnostics/dsp54_voice_trace_edge.h"

void dsp54_diag_voice_config(struct CobbaRadio *radio, uint64_t rtc_mono,
                             uint64_t dsp_steps, const uint8_t *payload,
                             unsigned length)
{
    CobbaRfNativeChannelState channel;
    Dsp54VoiceChannelSnapshot snapshot;
    uint64_t host_cycle = g_host_cycle;
    if (!dsp54_diag_voice_trace_edge_config_admit(host_cycle) || !radio)
        return;
    cobba_rf_native_channel_state(radio, &channel);
    snapshot = (Dsp54VoiceChannelSnapshot){
        channel.generation, channel.valid, channel.channel_type, channel.tn,
        channel.subslot, channel.tsc_valid, channel.arfcn_valid
    };
    dsp54_diag_voice_trace_edge_config(&snapshot, host_cycle, rtc_mono,
                                       dsp_steps, payload, length);
}

void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            unsigned long long frame_seq)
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
        dsp54_diag_data_peek(dsp, 0x0020u), dsp54_diag_data_peek(dsp, 0x0021u),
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
                                      dsp_steps, deadline, frame_seq);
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

void dsp54_diag_voice_config(struct CobbaRadio *radio, uint64_t rtc_mono,
                             uint64_t dsp_steps, const uint8_t *payload,
                             unsigned length)
{
    (void)radio;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)payload;
    (void)length;
}

void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            unsigned long long frame_seq)
{
    (void)dsp;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)deadline;
    (void)frame_seq;
}

void dsp54_diag_voice_dac(uint64_t rtc_mono, uint64_t dsp_steps,
                          uint16_t value)
{
    (void)rtc_mono;
    (void)dsp_steps;
    (void)value;
}

#endif
